/* SPDX-License-Identifier: MIT */
/* The ESP32-S3's 2.4 GHz radio as a raw transceiver; see s3_radio.h. Written from a description of the hardware's behaviour. */
#include "s3_radio.h"
#include <errno.h>
#include <string.h>

#define RING 16384u                    /* words per bank; sample n lies at word n % RING of the bank that was the engine's when it came */
#define MARK 0xa5a0055au               /* never received */
#define SLACK 32u                      /* samples from the interrupt's entry to the hand-over, at most */
#define TAIL 8u                        /* the words below the index that may not have reached the memory yet */

/* ---- what the stream needs of the machine; the host test brings its own ---- */
#ifdef ESP_PLATFORM
#include "esp_attr.h"
#include "esp_intr_alloc.h"
#include "esp_ipc_isr.h"
#include "esp_phy_init.h"
#include "esp_private/periph_ctrl.h"
#include "esp_private/phy.h"
#include "esp_private/regi2c_ctrl.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "heap_memory_layout.h"
#include "soc/sensitive_reg.h"
#include "xtensa/xtruntime.h"

#pragma GCC optimize("O2")

#define BANK_BASE 0x3fcc0000u          /* the second and third of the three the engines can use; the first is the heap's */
#define FIRST_BANK 1u
SOC_RESERVE_MEMORY_REGION(BANK_BASE, BANK_BASE + 0x20000, s3_radio_banks);

#define REG(a) (*(volatile uint32_t *)(a))
#define RXC REG(0x60033d5c)
#define RXI REG(0x60033d60)
#define TXC REG(0x60033d64)
#define SRC REG(0x60033d90)
#define USAGE REG(SENSITIVE_INTERNAL_SRAM_USAGE_3_REG)
#define SRC_IQ 0x000c2040u
#define ENG_RUN (1u << 31)
#define ENG_TRIGGER (1u << 19)
#define ENG_DONE (1u << 18)
#define ENG_CIRCULAR (1u << 17 | 1u << 14)
#define RX_16M (1u << 16)
#define RX_40M (1u << 15)

#define HW static inline __attribute__((always_inline))
HW uint32_t hw_cycle(void) { uint32_t c; __asm__ volatile("rsr.ccount %0" : "=a"(c)); return c; }
HW void hw_compare(uint32_t t) { __asm__ volatile("wsr.ccompare1 %0; esync" :: "a"(t)); }
HW uint32_t hw_mask(void) { uint32_t ps; __asm__ volatile("rsil %0, 5" : "=a"(ps) :: "memory"); return ps; }
HW void hw_unmask(uint32_t ps) { __asm__ volatile("wsr.ps %0; rsync" :: "a"(ps) : "memory"); }
HW uint32_t *hw_bank(uint32_t b) { return (uint32_t *)(BANK_BASE + b * 0x10000u); }
HW uint32_t hw_rx_index(void) { return RXI; }

/* The banks of the mask to the engines, the others to the CPU; in effect on return. */
HW void hw_own(uint32_t banks)
{
	__asm__ volatile("memw" ::: "memory");
	USAGE = banks << FIRST_BANK;
	(void)USAGE;
	__asm__ volatile("memw" ::: "memory");
}

HW uint32_t hw_rx_start(void)
{
	const uint32_t c = ENG_CIRCULAR | RX_16M;
	RXC = 0;
	SRC = SRC_IQ;
	RXC = c;
	hw_own(1);
	uint32_t t = hw_cycle();
	RXC = c | ENG_RUN;
	return t;
}

HW void hw_rx_halt(void) { RXC = 0; hw_own(0); }

/* Raises the stream's interrupt in the context of the other core's level 4 IPC interrupt (a2..a4 are free, call0): 64 cycles from now. */
void s3r_kick_asm(void *);
__asm__(".section .iram1.s3r_kick,\"ax\"\n\t.align 4\n\t.global s3r_kick_asm\n\t.type s3r_kick_asm, @function\n"
        "s3r_kick_asm:\n\trsr.ccount a3\n\taddi a3, a3, 64\n\twsr.ccompare1 a3\n\tesync\n\tret\n"
        "\t.size s3r_kick_asm, . - s3r_kick_asm\n\t.text\n");
static void hw_kick(void);
static int hw_stream_prepare(void);
static void hw_burst_isr(void);
static void hw_settled(void);
#else
#define IRAM_ATTR
#define DRAM_ATTR
#include "sim.h"
#endif

/* ---- the stream ---- */
static struct {
	s3r_run_fn fn;
	void *user;
	uint32_t start;                /* cycle of sample 0 */
	uint32_t end;                  /* the sample at which the running run is to end */
	volatile uint32_t next;        /* the first sample not delivered yet; it is the seam between the banks, too */
	volatile bool active;          /* the engine runs */
	volatile bool busy;            /* active, or the last call is not over */
	volatile uint32_t stop_due;    /* with stop_seq != 0: end the stream when the index is there */
	volatile uint32_t stop_seq;    /* counts the requests */
	volatile uint32_t overruns;
	volatile uint32_t worst;
	uint32_t marked;               /* so many blocks of the banks are as the stream wants them, apart from this: */
	uint32_t fix_bank, fix_at, fix_n;
} S;

/* Seams. The new bank is handed over at sample s >= end, s being known from the index to a few words only. The word s in the bank that is left
 * tells it exactly, if it can be told from a received one. Bank b only ever gets the runs k = b (mod 2), and 16 runs are one round: its other
 * blocks are written by nothing but the few words of a late hand-over. So all of them are filled with markers once, the first two before the stream
 * starts and one more in each of its first interrupts, and every interrupt puts back just the words its own lateness has cost - plus the SLACK words beyond the block for one that is S3R_LATE late, where
 * a run delivered 12 runs ago lies. The search then starts at the index read right before the hand-over and takes a few steps in whichever
 * direction. */
static inline __attribute__((always_inline)) void mark(uint32_t bank, uint32_t at, uint32_t n)
{
	/* `at` is a multiple of 8; up to 7 words more than asked for */
	uint32_t *w = hw_bank(bank);
	for (uint32_t i = 0; i < (n + 7) / 8; i++, at += 8) {
		uint32_t *p = w + at % RING;
		p[0] = MARK, p[1] = MARK, p[2] = MARK, p[3] = MARK;
		p[4] = MARK, p[5] = MARK, p[6] = MARK, p[7] = MARK;
	}
}

/* Block k lies behind run k, in the bank that the seam there leaves. */
#define BLOCKS (RING / S3R_RUN)
static inline __attribute__((always_inline)) void mark_block(void)
{
	mark(S.marked & 1, (S.marked + 1) * S3R_RUN, S3R_RUN);
	S.marked++;
}

static inline bool before(uint32_t a, uint32_t b) { return (int32_t)(a - b) < 0; }

static inline uint32_t cycle_of(uint32_t n) { return S.start + n * S3R_CYCLES_RX; }

/* When the interrupt is due next, as a sample; true: to end the stream there. */
static inline bool next_due(uint32_t *due)
{
	*due = S.end;
	if (!S.stop_seq) return false;
	uint32_t d = S.stop_due, seam = S.next;
	if (before(d, seam)) d = seam;         /* at once, even if the last seam was so late that it is past S.end */
	else if (before(S.end, d)) return false;
	*due = d;
	return true;
}

/* The interrupt at cycle t, or at once if that is past: a match in the past would come only after a whole turn of the counter. */
static inline void arm_at(uint32_t t)
{
	for (;;) {
		hw_compare(t);
		uint32_t now = hw_cycle();
		if (before(now, t)) return;
		t = now + 64;
	}
}

static inline void arm(void)
{
	uint32_t seq;
	do {                           /* again if a request came in between: its kick may have been overwritten */
		uint32_t due;
		seq = S.stop_seq;
		next_due(&due);
		arm_at(cycle_of(due));
	} while (seq != S.stop_seq);
}

/* The index as a sample number, once it has reached `due`, which it should have by now. */
static inline bool index_from(uint32_t due, uint32_t *index)
{
	uint32_t base = due - 2 * S3R_RUN, t0 = hw_cycle();
	do {
		*index = base + (hw_rx_index() - base) % RING;
		if (!before(*index, due)) return true;
	} while (hw_cycle() - t0 < 64 * S3R_CYCLES_RX);
	return false;
}

/* Ends the stream. The state is final before fn is called: from then on another one may be started. */
static inline void finish(uint32_t from, uint32_t n, const uint32_t *w)
{
	uint32_t i = from % RING, na = n < RING - i ? n : RING - i;
	hw_compare(hw_cycle() - 1);
	S.active = false;
	S.fn(S.user, from, w + i, na, w, n - na, true);
	S.busy = false;
}

static void IRAM_ATTR stream_isr(void *arg)
{
	(void)arg;
	const uint32_t now = hw_cycle();
	if (!S.active) {               /* a seam of a long burst, or a kick that came too late */
		hw_compare(now - 1);
		hw_burst_isr();
		return;
	}
	const uint32_t end = S.end, first = S.next, bank = (end / S3R_RUN + 1) & 1;
	const uint32_t *w = hw_bank(bank);
	const int32_t late = (int32_t)(now - cycle_of(end));
	uint32_t due, p;
	const bool last = next_due(&due);

	if (before(now, cycle_of(due))) {      /* kicked, to look at the time table again */
		arm();
		return;
	}
	if (late > (int32_t)(S3R_LATE * S3R_CYCLES_RX) || !index_from(due, &p)) goto overrun;

	if (last) {
		hw_rx_halt();
		if (before(end, p + SLACK)) S.fix_bank = bank, S.fix_at = end, S.fix_n = p + SLACK - end;
		p -= TAIL;
		if (before(p, first)) p = first;
		S.next = p;
		finish(first, p - first, w);
		return;
	}

	hw_own(1u << (bank ^ 1));
	const uint32_t lo = before(first, end) ? end : first, hi = end + S3R_LATE + SLACK;
	if (!before(p, hi)) goto overrun;
	if (before(p, lo)) p = lo;
	while (p != lo && w[(p - 1) % RING] == MARK) p--;
	while (p != hi && w[p % RING] != MARK) p++;
	if (p == hi) goto overrun;

	if (late > (int32_t)S.worst) S.worst = (uint32_t)late;
	S.next = p;
	S.end = end + S3R_RUN;
	const uint32_t n = p - first, i = first % RING, na = n < RING - i ? n : RING - i;
	S.fn(S.user, first, w + i, na, w, n - na, false);
	mark(bank, end, p - end);
	mark(bank, end + 3 * S3R_RUN, SLACK);
	if (S.marked < BLOCKS && S.marked == end / S3R_RUN + 1) mark_block();
	arm();
	return;

overrun:
	hw_rx_halt();
	S.marked = 0;
	S.overruns++;
	finish(first, 0, w);
}

int IRAM_ATTR s3r_stream_start(s3r_run_fn fn, void *user)
{
	if (S.active) return -EBUSY;
	int r = hw_stream_prepare();
	if (r) return r;
	while (S.marked < 2) mark_block();
	mark(S.fix_bank, S.fix_at, S.fix_n);
	S.fix_n = 0;
	mark(0, 2 * S3R_RUN, SLACK);
	mark(1, 3 * S3R_RUN, SLACK);
	S.fn = fn;
	S.user = user;
	S.next = 0;
	S.end = S3R_RUN;
	S.stop_seq = 0;
	hw_settled();
	uint32_t ps = hw_mask();
	S.start = hw_rx_start();
	S.busy = S.active = true;
	arm();
	hw_unmask(ps);
	return 0;
}

uint32_t IRAM_ATTR s3r_stream_cycle(uint32_t n) { return cycle_of(n); }

void IRAM_ATTR s3r_stream_stop_at(uint32_t n)
{
	if (!S.active) return;
	S.stop_due = n + 1 + TAIL;
	S.stop_seq++;
	hw_kick();
}

bool IRAM_ATTR s3r_streaming(void) { return S.busy; }

uint32_t s3r_stream_overruns(void) { return S.overruns; }

uint32_t s3r_stream_worst_late(void) { return __atomic_exchange_n(&S.worst, 0, __ATOMIC_RELAXED); }

#ifdef ESP_PLATFORM
void s3r_stream_stop(void)
{
	s3r_stream_stop_at(S.next - 2 * S3R_RUN);
	while (S.busy) {}
}

/* ---- the front end ---- */
void rom_pbus_workmode(void);
void rom_pbus_xpd_rx_on(unsigned on);
void rom_pbus_xpd_tx_on(unsigned a, unsigned b);
void rom_pbus_xpd_tx_off(void);
void rom_set_rxclk_en(unsigned on);
void rom_force_txon(unsigned on);
void rom_rx_gain_force(unsigned force, unsigned index);
void rom_set_tx_gain_mem(unsigned bt, unsigned n, const uint8_t *gain, const uint16_t *bb, const void *t1, const void *t2);
void stop_tx_tone(unsigned which);
void set_chanfreq(unsigned mhz, unsigned bw);
void set_rf_freq_offset(unsigned xtal, unsigned mhz, int khz);
unsigned rom_chip_i2c_readReg(unsigned block, unsigned host, unsigned reg);
void rom_chip_i2c_writeReg(unsigned block, unsigned host, unsigned reg, unsigned value);
extern uint8_t phy_param[];

#define TX_CTRL REG(0x60006000)        /* 1: transmitter forced on, 17:10: gain slot while forced, 25:18: the driver's first gain slot */
#define TX_CTRL2 REG(0x60006110)       /* 13:12: other ways of forcing it */
#define RX_GAIN_INFO REG(0x6001c02c)   /* 14:8: last index of the gain table */
/* The gain memory holds the receiver's table first, then from the driver's first slot on Wi-Fi's 14, two that nobody uses, Bluetooth's. */
#define OUR_SLOT ((TX_CTRL >> 18 & 0xffu) + 14u)
#define PLL 0x62, 1
#define PLL_FRACTION 0x63, 1
#define RX_FILTER 0x67, 0
#define SETTLE_MODE 20                 /* us */
#define SETTLE_TUNE 150
#define TX_STEPS 18

static const DRAM_ATTR uint8_t tx_gain[TX_STEPS] = {0, 16, 32, 48, 49, 81, 82, 115, 87, 119, 107, 95, 111, 127, 127, 127, 127, 127};
static const DRAM_ATTR uint16_t tx_bb[TX_STEPS] = {[14] = 0x80, 0x100, 0x20, 0xa0};

enum mode { MODE_UNKNOWN, MODE_RX, MODE_TX };
struct tuning { uint16_t mhz; uint8_t cap[2], fraction[3]; };

static struct {
	bool open, own_power, powered, suspended;
	int32_t xtal_ppb;
	intr_handle_t intr;
	int core;                      /* of the interrupt */
	enum mode mode;
	bool clean;                    /* nobody else has used the radio */
	uint32_t mhz, wanted_mhz;      /* tuned to now (0: not known), and by the last s3r_tune() */
	int64_t settled;               /* esp_timer time */
	int gain, filter;
	uint32_t step;
	int64_t gain_time;
	bool filter_known, filter_set, tx_gain_set;
	uint8_t filter_found[2];
} F = {.gain = -1, .filter = -1, .step = TX_STEPS - 1};

static struct tuning tunings[128];     /* by MHz mod 128 */
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

static void IRAM_ATTR settle_after(int us)
{
	int64_t t = esp_timer_get_time() + us + 1;
	if (t > F.settled) F.settled = t;
}

static void IRAM_ATTR wait_settled(void) { while (esp_timer_get_time() < F.settled) {} }

static void IRAM_ATTR force_tx(bool on)
{
	portENTER_CRITICAL_SAFE(&lock);
	TX_CTRL2 &= ~(3u << 12);
	TX_CTRL = on ? (TX_CTRL & ~(0xffu << 10)) | (OUR_SLOT & 0xffu) << 10 | 2 : TX_CTRL & ~2u;
	rom_force_txon(on);
	portEXIT_CRITICAL_SAFE(&lock);
}

static void IRAM_ATTR set_rx_gain(void)
{
	uint32_t top = RX_GAIN_INFO >> 8 & 0x7f, i = (uint32_t)F.gain;
	if (top > 82) top = 82;
	if (F.gain < 0) rom_rx_gain_force(0, 0);
	else rom_rx_gain_force(1, i < top ? i : top);
	F.gain_time = esp_timer_get_time();
}

static void IRAM_ATTR set_rx_filter(int code)
{
	regi2c_enter_critical();
	for (unsigned i = 0; i < 2; i++) {
		if (!F.filter_known) F.filter_found[i] = rom_chip_i2c_readReg(RX_FILTER, 4 + i);
		uint32_t v = F.filter_found[i];
		rom_chip_i2c_writeReg(RX_FILTER, 4 + i, code < 0 ? v : (v & ~0x3fu) | (uint32_t)code);
	}
	regi2c_exit_critical();
	F.filter_known = F.filter_set = true;
}

/* One slot, written by the ROM's function for the driver's slots: it takes its first slot from the register. */
static void IRAM_ATTR set_tx_gain(void)
{
	portENTER_CRITICAL_SAFE(&lock);
	const uint32_t theirs = TX_CTRL & 0xffu << 18, ours = (OUR_SLOT & 0xffu) << 18;
	TX_CTRL = (TX_CTRL & ~(0xffu << 18)) | ours;
	rom_set_tx_gain_mem(0, 1, &tx_gain[F.step], &tx_bb[F.step], phy_param + 0x124, phy_param + 0x14c);
	TX_CTRL = (TX_CTRL & ~(0xffu << 18)) | theirs;
	portEXIT_CRITICAL_SAFE(&lock);
	F.tx_gain_set = true;
}

static bool IRAM_ATTR pll_in_window(void)
{
	regi2c_enter_critical();
	unsigned v = rom_chip_i2c_readReg(PLL, 12);
	regi2c_exit_critical();
	return !(v >> 2 & 3);
}

static void IRAM_ATTR pll_restore(const struct tuning *t)
{
	regi2c_enter_critical();
	rom_chip_i2c_writeReg(PLL, 1, t->cap[0]);
	rom_chip_i2c_writeReg(PLL, 2, t->cap[1]);
	rom_chip_i2c_writeReg(PLL_FRACTION, 0, 0x07);
	for (unsigned i = 0; i < 3; i++) rom_chip_i2c_writeReg(PLL_FRACTION, 3 + i, t->fraction[i]);
	rom_chip_i2c_writeReg(PLL_FRACTION, 0, 0x17);
	regi2c_exit_critical();
	settle_after(SETTLE_TUNE);
}

/* Through the vendor's calibration, 1.2 ms; it lies in flash and may change the rest of the front end as well. */
static __attribute__((noinline)) int pll_calibrate(uint32_t mhz, struct tuning *t)
{
	int64_t mhz_ppb = -(int64_t)mhz * F.xtal_ppb;
	F.mode = MODE_UNKNOWN;
	F.filter_set = false;
	t->mhz = 0;
	set_chanfreq(2412, 0);
	set_rf_freq_offset(0, mhz, (int)((mhz_ppb + (mhz_ppb < 0 ? -500000 : 500000)) / 1000000));
	esp_rom_delay_us(50);
	settle_after(SETTLE_TUNE);
	if (!pll_in_window()) return -ERANGE;
	regi2c_enter_critical();
	for (unsigned i = 0; i < 2; i++) t->cap[i] = rom_chip_i2c_readReg(PLL, 1 + i);
	for (unsigned i = 0; i < 3; i++) t->fraction[i] = rom_chip_i2c_readReg(PLL_FRACTION, 3 + i);
	regi2c_exit_critical();
	t->mhz = mhz;
	return 0;
}

/* After somebody else: no test tone, and our frequency again. */
static int IRAM_ATTR reclaim(void)
{
	if (F.clean) return 0;
	stop_tx_tone(1);
	if (!F.mhz && F.wanted_mhz) {
		const struct tuning *t = &tunings[F.wanted_mhz % 128];
		if (t->mhz != F.wanted_mhz) return -EAGAIN;
		pll_restore(t);
		F.mhz = F.wanted_mhz;
	}
	F.clean = true;
	return 0;
}

static int IRAM_ATTR idle(void) { return !F.open || F.suspended ? -ENODEV : S.active ? -EBUSY : 0; }

int IRAM_ATTR s3r_tune(uint32_t mhz)
{
	int r = idle();
	if (r) return r;
	if (mhz < 2300 || mhz > 2600) return -EINVAL;
	struct tuning *t = &tunings[mhz % 128];
	if (F.mhz && !pll_in_window()) {       /* the calibration has aged: forget it */
		tunings[F.mhz % 128].mhz = 0;
		F.mhz = 0;
	}
	if (F.mhz == mhz) return 0;
	F.mhz = 0;
	if (t->mhz == mhz) pll_restore(t);
	else if ((r = pll_calibrate(mhz, t))) return r;
	F.mhz = F.wanted_mhz = mhz;
	return 0;
}

int IRAM_ATTR s3r_set_rx_gain(int index)
{
	if (index < -1) return -EINVAL;
	F.gain = index;
	if (F.mode == MODE_RX) set_rx_gain();
	return 0;
}

/* Re-apply the crystal's error (ppb) to every future tune. The cached per-MHz calibrations used the old value, so drop them;
 * the next s3r_tune() recalibrates. Not while a stream runs. */
int s3r_set_xtal_ppb(int32_t ppb)
{
	int r = idle();
	if (r) return r;
	F.xtal_ppb = ppb;
	memset(tunings, 0, sizeof tunings);
	F.mhz = 0;
	s3r_dirty();
	return 0;
}

int IRAM_ATTR s3r_set_rx_filter(int code)
{
	if (code < -1 || code > 63) return -EINVAL;
	F.filter = code;
	F.filter_set = false;
	if (F.mode == MODE_RX) set_rx_filter(code);
	return 0;
}

int IRAM_ATTR s3r_set_tx_step(int step)
{
	if (step < 0 || step >= TX_STEPS) return -EINVAL;
	if ((uint32_t)step != F.step) F.tx_gain_set = false;
	F.step = (uint32_t)step;
	if (F.mode == MODE_TX && !F.tx_gain_set) set_tx_gain();
	return 0;
}

int IRAM_ATTR s3r_rx_mode(void)
{
	int r = idle();
	if (r || (r = reclaim())) return r;
	if (F.mode != MODE_RX) {
		force_tx(false);
		rom_pbus_workmode();
		rom_pbus_xpd_tx_off();
		rom_pbus_xpd_rx_on(1);
		rom_set_rxclk_en(1);
		set_rx_gain();
		F.mode = MODE_RX;
		settle_after(SETTLE_MODE);
	}
	if (!F.filter_set) set_rx_filter(F.filter);
	return 0;
}

int IRAM_ATTR s3r_tx_mode(void)
{
	int r = idle();
	if (r || (r = reclaim())) return r;
	if (F.mode != MODE_TX) {
		rom_pbus_workmode();
		rom_pbus_xpd_rx_on(0);
		rom_pbus_xpd_tx_on(1, 0);
		if (!F.tx_gain_set) set_tx_gain();
		force_tx(true);
		F.mode = MODE_TX;
		settle_after(SETTLE_MODE);
	}
	return 0;
}

void IRAM_ATTR s3r_settled(void) { wait_settled(); }

void s3r_dirty(void)
{
	F.mode = MODE_UNKNOWN;
	F.clean = F.filter_known = F.filter_set = F.tx_gain_set = false;
	F.mhz = 0;
}

void s3r_release(void)
{
	if (!F.open) return;
	s3r_stream_stop();
	if (F.mode == MODE_TX) s3r_rx_mode();
	force_tx(false);
	rom_rx_gain_force(0, 0);
	if (F.filter_known) set_rx_filter(-1);
	s3r_dirty();
}

/* ---- power, interrupt ---- */
static void power(bool on)
{
	if (!F.own_power || F.powered == on) return;
	F.powered = on;
	if (on) {
		esp_wifi_bt_power_domain_on();
		wifi_module_enable();
		esp_phy_enable(PHY_MODEM_WIFI);
		phy_wifi_enable_set(1);
		phy_track_pll_deinit();        /* retunes once a second */
	} else {
		phy_wifi_enable_set(0);
		phy_track_pll_init();          /* esp_phy_disable() ends it once more and does not check */
		esp_phy_disable(PHY_MODEM_WIFI);
		wifi_module_disable();
		esp_wifi_bt_power_domain_off();
	}
}

int s3r_open(bool own_power, int32_t xtal_ppb)
{
	extern int _bss_end, _data_end, _iram_end;
	if (F.open) return -EBUSY;
	if (esp_rom_get_cpu_ticks_per_us() != 240) return -ENOTSUP;
	/* the program's own memory must end below the banks: see s3_radio.ld */
	if ((uintptr_t)&_bss_end > BANK_BASE || (uintptr_t)&_data_end > BANK_BASE || (uintptr_t)&_iram_end > BANK_BASE + 0x6f0000) return -ENOMEM;
	F.own_power = own_power;
	F.xtal_ppb = xtal_ppb;
	F.wanted_mhz = 0;
	F.settled = 0;
	memset(tunings, 0, sizeof tunings);
	S.marked = 0;
	s3r_dirty();
	F.open = F.suspended = true;
	return 0;
}

void s3r_close(void)
{
	if (!F.open) return;
	s3r_suspend();
	F.open = false;
	if (F.intr) esp_intr_free(F.intr);
	F.intr = NULL;
}

void s3r_suspend(void)
{
	if (!F.open || F.suspended) return;
	s3r_release();
	power(false);
	F.suspended = true;
}

void s3r_resume(void)
{
	if (!F.open || !F.suspended) return;
	power(true);
	hw_rx_halt();
	TXC = 0;
	F.suspended = false;
	s3r_dirty();
}

static __attribute__((noinline)) int install_interrupt(void)
{
	if (F.intr) esp_intr_free(F.intr);
	F.intr = NULL;
	hw_compare(hw_cycle() - 1);
	F.core = xPortGetCoreID();
	return esp_intr_alloc(ETS_INTERNAL_TIMER1_INTR_SOURCE, ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_LEVEL3, stream_isr, NULL, &F.intr) == ESP_OK ? 0 : -EIO;
}

/* The interrupt on this core. */
static int IRAM_ATTR own_interrupt(void) { return F.intr && F.core == xPortGetCoreID() ? 0 : install_interrupt(); }

static int IRAM_ATTR hw_stream_prepare(void)
{
	int r = idle();
	if (r) return r;
	if (F.mode != MODE_RX) return -EPERM;
	if ((r = own_interrupt())) return r;
	if (F.gain >= 0 && esp_timer_get_time() - F.gain_time > 20000) set_rx_gain();
	return 0;
}

static void IRAM_ATTR hw_settled(void) { wait_settled(); }

static void IRAM_ATTR hw_kick(void)
{
	uint32_t ps = hw_mask();
	bool here = xPortGetCoreID() == F.core;
	if (here) hw_compare(hw_cycle() + 64);
	hw_unmask(ps);
	if (!here) esp_ipc_isr_call(s3r_kick_asm, NULL);
}

/* ---- bursts ---- */
#define TX_MIN 32u
#define TX_MASKED (10 * 240)           /* cycles before the start with the interrupts masked */
#define TX_SETUP 240                   /* cycles before the start for the hand-over and the registers: a burst's first piece */
#define TX_SEAM 96                     /* the same at a seam, as short as it goes */
#define TX_GAP 112u                    /* between two pieces; > TX_SEAM, the rest is for the last words to leave */
#define TX_WRITE 5                     /* from reading CCOUNT to the write, without the delay loop */

uint32_t *IRAM_ATTR s3r_bank(int i)
{
	if (i < 0 || i > 1 || S.active) return NULL;
	S.marked = 0;
	return hw_bank((uint32_t)i);
}

static void IRAM_ATTR tx_halt(void)
{
	TXC = 0;
	RXC = 0;
	hw_own(0);
}

/* false: too late, nothing started */
static __attribute__((noinline)) bool IRAM_ATTR tx_start(uint32_t bank, uint32_t n, uint32_t at, int32_t setup)
{
	while ((int32_t)(at - hw_cycle()) > TX_MASKED) {}
	uint32_t ps = hw_mask();
	while ((int32_t)(at - hw_cycle()) > setup) {}
	bool ok = (int32_t)(at - hw_cycle()) > setup - 20;
	if (ok) {
		USAGE = 1u << (FIRST_BANK + bank);
		TXC = 0;
		ok = (int32_t)(at - hw_cycle()) > TX_WRITE + 8;
		uint32_t t;
		/* one cycle per turn of the loop */
		if (ok) __asm__ volatile("memw\n\trsr.ccount %0\n\tsub %0, %1, %0\n\taddi %0, %0, -%4\n\tloopgtz %0, 1f\n\tnop\n1:\ts32i %2, %3, 0\n\tmemw"
		                         : "=&a"(t) : "a"(at), "a"(ENG_RUN | n), "a"(&TXC), "i"(TX_WRITE) : "memory");
		else tx_halt();
	}
	hw_unmask(ps);
	return ok;
}

/* `done` only comes after a trigger pulse, 20 us after the start or later. */
static int IRAM_ATTR tx_finish(uint32_t n, uint32_t at)
{
	int r = 0;
	while (hw_cycle() - at < 20 * 240) {}
	TXC = ENG_RUN | ENG_TRIGGER | n;
	TXC = ENG_RUN | n;
	for (uint32_t t0 = hw_cycle();;) {
		uint32_t t = hw_cycle() - t0;
		if (TXC & ENG_DONE) break;
		if (t > n * S3R_CYCLES_TX + 200 * 240) {
			r = -EIO;
			break;
		}
	}
	tx_halt();
	return r;
}

int IRAM_ATTR s3r_burst(uint32_t n, uint32_t at)
{
	int r = idle();
	if (r) return r;
	if (F.mode != MODE_TX) return -EPERM;
	if (n < TX_MIN || n > S3R_TX_MAX) return -EINVAL;
	RXC = 0;
	wait_settled();
	return tx_start(0, n, at, TX_SETUP) ? tx_finish(n, at) : -ETIME;
}

/* A long burst: piece i from bank i % 2. The seams are the interrupt's, so that refill may last nearly as long as a piece. */
static struct {
	uint32_t total;
	int count;
	volatile int piece;            /* the one that plays */
	volatile int filled;           /* the last one that is ready */
	volatile uint32_t at;          /* the start of the one that plays */
	volatile bool playing;
} B;

static inline uint32_t piece_size(int i) { return i < B.count - 1 ? S3R_PIECE : B.total - (uint32_t)i * S3R_PIECE; }
static inline uint32_t piece_played(int i) { uint32_t n = piece_size(i); return n < TX_MIN ? TX_MIN : n; }
static inline uint32_t next_start(void) { return B.at + S3R_PIECE * S3R_CYCLES_TX + TX_GAP; }

static void IRAM_ATTR hw_burst_isr(void)
{
	if (!B.playing || B.piece == B.count - 1) return;
	const uint32_t at = next_start();
	const int i = B.piece + 1;
	if (before(hw_cycle(), at - TX_MASKED)) {
		arm_at(at - TX_MASKED);
		return;
	}
	if (B.filled < i || !tx_start((uint32_t)i % 2, piece_played(i), at, TX_SEAM)) {
		tx_halt();
		B.playing = false;
		return;
	}
	B.at = at;
	B.piece = i;
	if (i < B.count - 1) arm_at(next_start() - TX_MASKED);
}

static void IRAM_ATTR fill(int i, s3r_refill_fn refill, void *user)
{
	uint32_t *w = hw_bank((uint32_t)i % 2);
	refill(user, w, (uint32_t)i * S3R_PIECE, piece_size(i));
	for (uint32_t k = piece_size(i); k < TX_MIN; k++) w[k] = 0;
	B.filled = i;
}

int IRAM_ATTR s3r_burst_long(uint32_t total, uint32_t at, s3r_refill_fn refill, void *user)
{
	int r = idle();
	if (r) return r;
	if (F.mode != MODE_TX) return -EPERM;
	if (!total || !refill) return -EINVAL;
	if ((r = own_interrupt())) return r;
	S.marked = 0;
	B.total = total;
	B.count = (int)((total - 1) / S3R_PIECE) + 1;
	B.piece = 0;
	fill(0, refill, user);
	wait_settled();
	if ((int32_t)(at - hw_cycle()) < 2 * TX_SETUP) at = hw_cycle() + 2 * TX_SETUP;
	B.at = at;
	RXC = 0;
	if (!tx_start(0, piece_played(0), at, TX_SETUP)) return -ETIME;
	B.playing = true;
	if (B.count > 1) arm_at(next_start() - TX_MASKED);
	for (int i = 1; i < B.count && B.playing; i++) {
		while (B.playing && B.piece < i - 1) {}
		if (B.playing) fill(i, refill, user);
	}
	while (B.playing && B.piece < B.count - 1) {}
	if (!B.playing) return -EIO;
	B.playing = false;
	return tx_finish(piece_played(B.count - 1), B.at);
}

int s3r_capture(int rate_mhz, uint32_t count, const uint32_t **words)
{
	int r = idle();
	if (r) return r;
	if (F.mode != MODE_RX) return -EPERM;
	if ((rate_mhz != 16 && rate_mhz != 40 && rate_mhz != 80) || count < 64 || count > 16383) return -EINVAL;
	const uint32_t c = ENG_RUN | (rate_mhz == 16 ? RX_16M : rate_mhz == 40 ? RX_40M : 0) | count;
	S.marked = 0;
	wait_settled();
	RXC = 0;
	SRC = SRC_IQ;
	hw_own(1u << 1);
	RXC = c;
	RXC = c | ENG_TRIGGER;
	RXC = c;
	for (uint32_t t0 = hw_cycle();;) {
		uint32_t t = hw_cycle() - t0;
		if (RXC & ENG_DONE) break;
		if (t > count * 240 / rate_mhz + 200 * 240) {
			r = -EIO;
			break;
		}
	}
	hw_rx_halt();
	*words = hw_bank(1);
	return r;
}
#endif
