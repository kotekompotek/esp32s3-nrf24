/* SPDX-License-Identifier: MIT */
/* The radio's time. While it listens, an interrupt every 64 us on core 1 looks whether there is more than noise in the samples (nrf_gate)
 * and only then runs the front end and the hot half of the demodulator; tasks have the rest of the core. The radio task on core 1 turns the
 * radio round and sends. The frame task on core 0 is awake from an address hit to the frame's end and stages the acknowledgement. */
#include "nrf_radio.h"

#include <errno.h>
#include <math.h>
#include <string.h>

#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nrf_gate.h"
#include "nrf_share.h"
#include "s3_radio.h"

#define US 240                        /* CPU cycles */
#define ACK_AFTER_US 140u             /* a real nRF24 answers after 130 us, when the sender has just begun to listen */
#define PATH_US 1u                    /* antenna to sample and sample to antenna, together: measured with nrf_radio_exchange() */
#define TAIL_MAX 512u
#define FILTER 40                     /* the receiver's: 18 MHz wide */
#define SEND_WAIT_MS 300              /* for Wi-Fi or Bluetooth to go to sleep */
#define TONE_MAX_MS 5000              /* hard cap on the measurement tone: a bench tool, not a persistent carrier */

enum job { JOB_NONE, JOB_LISTEN, JOB_SEND };

static volatile enum job job;
static volatile bool stop_req, idle = true, ready, waiting, ack_heard;
static volatile int job_rc;
static const uint8_t *job_bits;
static volatile uint32_t job_n, job_listen_us;
static volatile bool ack_go;                        /* the ACK is to go */
static volatile enum { OPEN, REFUSED } verdict;     /* over the frame for whose end the stream stops */
static volatile bool ending;                        /* the stream stops at a frame's end and the front end turns for its ACK */
static volatile uint32_t end_at;                    /* that end, in the demodulator's samples */
static volatile bool yielding;                      /* Wi-Fi or Bluetooth wants the radio */
static volatile bool ended;                         /* the stream's last call was there */
static uint32_t stream_start, sent_end;             /* core 1 cycles */
static uint32_t stream_words;                       /* the stream's length, 0: until stopped */
static volatile uint32_t stream_from;               /* the demodulator's sample at the stream's start */
static struct nrf_front front;
/* on the heap: with Wi-Fi and Bluetooth there is little room for static data below the sample memory */
static struct nrf_demod *the_demod;
static struct nrf_mod *the_mod;
#define demod (*the_demod)
#define mod (*the_mod)
static struct nrf_gate gate;
static bool gate_off;                               /* everything goes to the demodulator */
static struct { int rate, dev, side; } mod_key = {-1, 0, 0};
static struct nrf_stats st;
static struct nrf_cfg cfg_now;
static uint8_t channel = 76;
static int rx_gain = NRF_RX_GAIN, tx_step = 7, set_gain = -2, set_step = -2;   /* wanted, and in the driver */
static TaskHandle_t radio_task, frame_task;
static struct nrf_pkt ack_pkt;
static nrf_radio_rx_fn_t rx_fn;
static nrf_radio_peek_fn_t peek_fn;
static void *rx_user;
static uint32_t *answer_wave;                       /* one made beforehand, for nrf_radio_answer() */
static uint32_t answer_words, answer_us, after_us = ACK_AFTER_US;

/* The next ACK, as far as one can tell, in bits. Its samples are made while the front end turns; changes counts, so that they are made again if
 * it was another one after all. */
static struct { volatile bool valid; volatile uint32_t changes; uint8_t pipe, pid, len, data[32]; volatile uint32_t n; uint8_t bits[NRF_BITS_MAX]; } staged;

/* The LO goes to the side of the band's middle: its leak and the image stay inside 2400-2483.5 MHz. */
static bool low_side(uint8_t ch) { return ch >= 41; }
static uint32_t lo_mhz(uint8_t ch) { return 2400u + ch + (low_side(ch) ? -NRF_IF_MHZ : NRF_IF_MHZ); }
static inline uint32_t cycles(void) { return (uint32_t)esp_cpu_get_cycle_count(); }
static inline uint32_t sample_cycles(void) { return demod.cfg.rate == NRF_250KBPS ? 240u : 60u; }   /* per sample of the demodulator */

/* ---- core 1 ---- */

extern void nrf_pie_save(void *);
extern void nrf_pie_restore(const void *);

extern void nrf_pie_copy(void *to, const void *from, size_t vectors);

/* Samples not demodulated yet, since only the next ones can tell whether a frame begins in them: raw ones, and before those some that
 * have been through the front end already. */
#define EARLY 64u
static DRAM_ATTR uint32_t __attribute__((aligned(16))) tail[TAIL_MAX + 8];
static uint32_t *tail_at = tail, n_tail;
static DRAM_ATTR int16_t __attribute__((aligned(16))) iq[2 * (EARLY + (TAIL_MAX + S3R_RUN + S3R_LATE) / 4 + 64)];   /* the first EARLY: from the run before */
static uint32_t n_early;
static uint32_t hang;                               /* runs to go on after the last loud one */

/* n samples pass unseen, but counted */
NRF_HOT static void pass(uint32_t n)
{
	const uint32_t all = front.n_held + n;
	front.n_held = all & 15u;
	nrf_demod_skip(&demod, n_early + all / 16u * 4u);
	n_early = 0;
}

/* na + nb samples after the tail: only the last ones are kept, as the new tail */
NRF_HOT static void leave(const uint32_t *a, uint32_t na, const uint32_t *b, uint32_t nb)
{
	const uint32_t keep = demod.cfg.rate == NRF_250KBPS ? TAIL_MAX : 192u, n = na + nb;

	if (n < keep) {                             /* a short one, before the stream's end: no frame begins here any more */
		pass(n_tail + n);
		n_tail = 0;
		return;
	}
	pass(n_tail + n - keep);
	n_tail = keep;
	if (nb == 0) {
		const uint32_t *const from = a + na - keep;
		const uint32_t odd = ((uintptr_t)from >> 2) & 3u;
		nrf_pie_copy(tail, from - odd, (keep + odd + 3) / 4);
		tail_at = tail + odd;
		return;
	}
	uint32_t k = 0;
	if (nb < keep) for (uint32_t i = na - (keep - nb); i < na; i++) tail[k++] = a[i];
	for (uint32_t i = nb < keep ? 0 : nb - keep; i < nb; i++) tail[k++] = b[i];
	tail_at = tail;
}

/* The front end over the tail and this run; behind EARLY in iq[]. Whether an nRF24 may be in it (sure: there is one). */
NRF_HOT static bool narrow(bool sure, const uint32_t *a, uint32_t na, const uint32_t *b, uint32_t nb, uint32_t *made)
{
	int16_t *const to = iq + 2 * EARLY;
	uint32_t k = 0;
	bool yes = sure;

	for (int i = 0; i < 3; i++) {
		const uint32_t *const w = i == 0 ? tail_at : i == 1 ? a : b, n = i == 0 ? n_tail : i == 1 ? na : nb;
		if (!n) continue;
		const size_t part = nrf_front_run(&front, w, n, to + 2 * k);
		if (!yes) yes = nrf_gate_narrow(&gate, demod.cfg.rate, w, to + 2 * k, part < n / 4 ? part : n / 4);
		k += part;
	}
	n_tail = 0;
	*made = k;
	return yes;
}

NRF_HOT static void on_run(void *user, uint32_t first, const uint32_t *a, uint32_t na, const uint32_t *b, uint32_t nb, bool last)
{
	static DRAM_ATTR uint32_t __attribute__((aligned(16))) vectors[40];
	const uint32_t t = cycles(), n = na + nb;
	BaseType_t woken = pdFALSE;
	uint32_t took;

	(void)user;
	if (n && n <= S3R_RUN + S3R_LATE && !stop_req) {
		const bool busy = ending || demod.done != demod.hits || gate_off;

		nrf_pie_save(vectors);
		if (busy || nrf_gate_run(&gate, a, na, b, nb) || waiting) {
			uint32_t k;
			if (narrow(busy, a, na, b, nb, &k)) hang = demod.cfg.rate == NRF_250KBPS ? 3 : 2;
			if (hang) {
				const bool only_end = last && ending;
				int16_t *const from = iq + 2 * (EARLY - n_early);
				hang--;
				if (last) {   /* what the front end holds back comes out */
					static const DRAM_ATTR uint32_t __attribute__((aligned(16))) zeros[40];
					k += nrf_front_run(&front, zeros, 32, iq + 2 * (EARLY + k));
				}
				if (only_end) nrf_demod_tail(&demod, from, n_early + k);
				else if (nrf_demod_hot(&demod, from, n_early + k)) {
					nrf_gate_frame(&gate);
					vTaskNotifyGiveFromISR(frame_task, &woken);
				}
				n_early = 0;
				st.busy_runs++;
			} else if (k >= EARLY) {
				nrf_demod_skip(&demod, n_early + k - EARLY);
				memcpy(iq, iq + 2 * k, EARLY * 4u);   /* the last EARLY of iq[EARLY .. EARLY + k) */
				n_early = EARLY;
			} else {
				nrf_demod_skip(&demod, n_early + k);
				n_early = 0;
			}
			st.loud_runs++;
		} else {
			hang = 0;
			leave(a, na, b, nb);
		}
		nrf_pie_restore(vectors);
	}
	if (last) {
		ended = true;
		vTaskNotifyGiveFromISR(radio_task, &woken);
	} else if (stop_req || (yielding && !ending && !waiting) || ack_go || (stream_words && first + n >= stream_words)) {
		s3r_stream_stop_at(first + n);
	}
	st.runs++;
	st.samples += n;
	took = cycles() - t;
	if (took > st.run_cyc) st.run_cyc = took;
	st.all_cyc += took;
	if (woken) portYIELD_FROM_ISR();
}

/* Listens until stop_req, the frame's end that ending promises, or for so many us. */
static void stream(uint32_t us)
{
	int rc;

	/* the sample count goes on from one stream to the next; the frame task only ever sees it grow */
	const uint32_t before = demod.n;
	front.n_held = 0;
	n_tail = n_early = hang = 0;
	stream_from = before;
	stream_words = us * 16u;
	ending = ended = false;
	rc = s3r_rx_mode();
	if (!rc) rc = s3r_stream_start(on_run, NULL);
	if (rc) {
		st.stream_errors++;
		st.last_error = (uint32_t)-rc;
		vTaskDelay(1);
		return;
	}
	if (us) st.rx_turn_us = (s3r_stream_cycle(0) - sent_end) / US;
	stream_start = s3r_stream_cycle(0) - before * sample_cycles();
	while (!ended && s3r_streaming()) ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
	st.stream_errors += s3r_stream_overruns() - st.overruns;
	st.overruns = s3r_stream_overruns();
}

static uint32_t wave_phase;
static NRF_FAST void refill(void *bits_n, uint32_t *to, uint32_t from, uint32_t n)
{
	const struct { const uint8_t *bits; uint32_t n; } *const w = bits_n;
	if (!from) wave_phase = 0;
	nrf_modulate_part(&mod, w->bits, w->n, from / mod.sps, n / mod.sps, &wave_phase, to);   /* S3R_PIECE is a multiple of every sps */
}

/* The stream has stopped at a packet's end: the front end turns, the ACK's samples are made, and core 0 checks the CRC, all at once; at the last
 * moment its word counts. */
static NRF_FAST void answer(uint32_t end)
{
	const uint32_t at = end + (after_us - PATH_US) * US, latest = end + 400u * US, t0 = cycles();
	const bool wave = answer_words;
	struct { const uint8_t *bits; uint32_t n; } w = {staged.bits, 0};
	uint32_t t, made = staged.changes - 1, words = 0;

	s3r_tx_mode();
	uint32_t *const to = s3r_bank(0);
	t = cycles();
	st.stop_us = (int32_t)(t0 - end) / US;
	st.turn_cost_us = (t - t0) / US;
	if (wave) nrf_pie_copy(to, answer_wave, (answer_words + 3) / 4);
	for (;;) {
		const bool go = ack_go;   /* first this, then what is staged */
		const uint32_t c = staged.changes, n = staged.n;
		if (!wave && staged.valid && made != c && n <= NRF_BITS_MAX) {
			w.n = n;
			words = n * mod.sps;
			if (words <= S3R_TX_MAX) refill(&w, to, 0, words);
			made = c;
			continue;
		}
		if (go) break;
		if (verdict != OPEN || stop_req || (int32_t)(cycles() - latest) >= 0) return;
	}
	st.verdict_us = (int32_t)(cycles() - end) / US;
	s3r_settled();
	t = cycles() + 4u * US;
	if ((int32_t)(at - t) > 0) t = at;
	if (wave) words = answer_words;
	if (words <= S3R_TX_MAX ? s3r_burst(words, t) : s3r_burst_long(words, t, refill, &w)) { st.acks_late++; return; }
	st.acks_sent++;
	if (t == at) st.acks_in_time++;
	st.turn_us = (int32_t)(t - end) / US + PATH_US;
	if (!st.turn_min_us || st.turn_us < st.turn_min_us) st.turn_min_us = st.turn_us;
	if (st.turn_us > st.turn_max_us) st.turn_max_us = st.turn_us;
}

/* The job's frame on the air. Longer than a memory bank (250 kbit/s): in pieces, with holes of half a microsecond, an eighth of a bit. */
static NRF_FAST int fire(void)
{
	struct { const uint8_t *bits; uint32_t n; } w = {job_bits, job_n};
	const uint32_t words = w.n * mod.sps;
	int rc = s3r_tx_mode();

	if (rc) return rc;
	if (words > S3R_TX_MAX) {
		rc = s3r_burst_long(words, cycles() + 8u * US, refill, &w);
		sent_end = cycles();
		return rc;
	}
	refill(&w, s3r_bank(0), 0, words);
	s3r_settled();
	for (int i = 0; i < 5; i++) {
		const uint32_t t = cycles() + 8u * US;
		rc = s3r_burst(words, t);
		sent_end = t + words * S3R_CYCLES_TX;
		if (rc != -ETIME) break;
	}
	return rc;
}

/* The radio for this job, on the channel; waits for a sleeping spell of Wi-Fi and Bluetooth. limit_ms 0: until stop_req. */
static int acquire(uint32_t limit_ms)
{
	const int64_t t = esp_timer_get_time();

	while (!stop_req) {
		if (nrf_share_take(1)) {
			int rc = s3r_tune(lo_mhz(channel));
			if (!rc && set_gain != rx_gain) { rc = s3r_set_rx_gain(rx_gain); set_gain = rx_gain; }
			if (!rc && set_step != tx_step) { rc = s3r_set_tx_step(tx_step); set_step = tx_step; }
			if (rc) { nrf_share_give(); vTaskDelay(1); }
			return rc;
		}
		if (limit_ms && esp_timer_get_time() - t > limit_ms * 1000) return -EBUSY;
		ulTaskNotifyTake(pdTRUE, 1);
	}
	return -ECANCELED;
}

static void yield_now(void)
{
	yielding = true;               /* the stream sees it within 64 us; a frame to be answered and an answer awaited come first */
}

static void radio_main(void *arg)
{
	(void)arg;
	for (;;) {
		const enum job j = job;

		if (j == JOB_NONE || stop_req) {
			job = JOB_NONE;
			idle = true;
			ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
			continue;
		}
		yielding = false;
		int rc = acquire(j == JOB_SEND ? SEND_WAIT_MS : 0);
		if (j == JOB_SEND) {
			if (!rc) {
				rc = fire();
				st.tx++;
				if (!rc && job_listen_us) stream(job_listen_us);
				nrf_share_give();
			}
			job_rc = rc;
			job = JOB_NONE;
			continue;
		}
		if (rc) { if (rc != -ECANCELED) { st.stream_errors++; st.last_error = (uint32_t)-rc; } continue; }
		stream(0);
		if ((ending || ack_go) && !stop_req) answer(stream_start + end_at * sample_cycles());
		ack_go = false;
		nrf_share_give();
	}
}

/* ---- core 0 ---- */

static uint32_t dev_of(enum nrf_rate r) { return r == NRF_2MBPS ? 320000u : 160000u; }

static void use_mod(enum nrf_rate rate, uint32_t dev)
{
	const int side = low_side(channel) ? NRF_IF_MHZ : -NRF_IF_MHZ;

	if (mod_key.rate == (int)rate && mod_key.dev == (int)dev && mod_key.side == side) return;
	nrf_mod_init(&mod, rate, dev, side, 300);
	mod_key.rate = rate;
	mod_key.dev = dev;
	mod_key.side = side;
}

/* The ACK for (pipe, pid) with this payload, unless it is there. */
NRF_FAST static void stage_ack(uint8_t pipe, uint8_t pid, const uint8_t *data, uint8_t len)
{
	if (ack_go) return;
	if (staged.valid && staged.pipe == pipe && staged.pid == pid && staged.len == len && !memcmp(staged.data, data, len)) return;
	staged.valid = false;
	staged.changes++;              /* what is being made of it now is not to be used */
	__sync_synchronize();
	staged.n = nrf_build(&demod.cfg, demod.cfg.addr[pipe], pid, false, data, len, staged.bits);
	staged.pipe = pipe;
	staged.pid = pid;
	staged.len = len;
	memcpy(staged.data, data, len);
	__sync_synchronize();
	staged.changes++;
	staged.valid = true;
}

NRF_FAST static void stage_next(uint8_t pipe, uint8_t pid)
{
	uint8_t data[32];
	const int len = waiting || !peek_fn ? -1 : peek_fn(rx_user, pipe, data);

	if (len >= 0) stage_ack(pipe, pid, data, (uint8_t)len);
}

/* Its CRC failed, or needs more time than there is. */
NRF_FAST static void refuse(void *user) { (void)user; if (!ack_go) verdict = REFUSED; }

/* A frame that wants an answer is on its way: the stream shall stop at its end. */
NRF_FAST static void prepare(void *user, uint8_t pipe, uint8_t pid, uint32_t end)
{
	const bool ble = demod.cfg.frame == NRF_FRAME_BLE;
	uint8_t data[32];

	(void)user;
	if (waiting || ack_go || job != JOB_LISTEN) return;
	if (ble ? !answer_words || (pid != 0 && pid != 6) : !peek_fn || peek_fn(rx_user, pipe, data) < 0) return;
	after_us = ble ? answer_us : ACK_AFTER_US;
	verdict = OPEN;
	end_at = end;
	ending = true;
	s3r_stream_stop_at((end - stream_from) * (demod.cfg.rate == NRF_250KBPS ? 16u : 4u) + 20u);
	if (!ble) stage_next(pipe, pid);
}

NRF_FAST static void on_packet(void *user, const struct nrf_pkt *p)
{
	uint8_t data[32];
	int len;

	(void)user;
	if (waiting) {
		ack_pkt = *p;
		ack_heard = true;
		stop_req = true;
		return;
	}
	len = rx_fn ? rx_fn(rx_user, p, data) : -1;
	if (verdict == REFUSED) return;   /* too late: the sender will repeat it and get its ACK then */
	if (len == NRF_RADIO_ANSWER && answer_words && !stop_req && job == JOB_LISTEN && !ack_go) {
		end_at = p->end;
		__atomic_store_n(&ack_go, true, __ATOMIC_RELEASE);
	}
	if (len < 0) return;
	stage_ack(p->pipe, p->pid, data, (uint8_t)len);
	if (stop_req || job != JOB_LISTEN) return;
	end_at = p->end;
	__atomic_store_n(&ack_go, true, __ATOMIC_RELEASE);
	/* then the next one's */
	while (ack_go && !stop_req && job == JOB_LISTEN) esp_rom_delay_us(5);
	stage_next(p->pipe, (p->pid + 1) & 3);
}

NRF_FAST static void frame_main(void *arg)
{
	(void)arg;
	for (;;) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		while (demod.done != demod.hits) {
			const uint32_t n = demod.n, t = cycles();
			if (nrf_demod_frame(&demod, on_packet, NULL)) {
				if (!ack_go) verdict = REFUSED;
				continue;
			}
			/* the frame's rest is on its way; a stream that stands still will not bring it */
			while (demod.n == n && cycles() - t < 400u * US) esp_rom_delay_us(2);
			if (demod.n == n) break;
		}
		st.syncs = demod.hits;
		st.good = demod.good;
		st.bad = demod.bad;
	}
}

/* ---- API: one task at a time ---- */

int nrf_radio_init(int32_t xtal_ppb)
{
	int rc;

	if (ready) return 0;
	if (!the_demod) the_demod = heap_caps_aligned_calloc(16, 1, sizeof(*the_demod), MALLOC_CAP_INTERNAL);
	if (!the_mod) the_mod = heap_caps_aligned_calloc(16, 1, sizeof(*the_mod), MALLOC_CAP_INTERNAL);
	if (!the_demod || !the_mod) return -ENOMEM;
	rc = s3r_open(true, xtal_ppb);
	if (!rc) rc = s3r_set_rx_filter(FILTER);
	if (rc) return rc;
	nrf_share_init(yield_now);
	rc = acquire(1);               /* so that a radio that does not work is noticed now; Wi-Fi or Bluetooth may have it already */
	if (!rc) nrf_share_give();
	else if (rc != -EBUSY) return rc;
	xTaskCreatePinnedToCore(frame_main, "nrf_frame", 4096, NULL, 19, &frame_task, 0);
	xTaskCreatePinnedToCore(radio_main, "nrf_radio", 4096, NULL, 20, &radio_task, 1);
	ready = true;
	return 0;
}

/* Change the crystal correction on the fly. The caller must have stopped listening; the next listen/channel retunes with it. */
int nrf_radio_set_xtal_ppb(int32_t ppb)
{
	return s3r_set_xtal_ppb(ppb);
}

void nrf_radio_on_receive(nrf_radio_rx_fn_t fn, nrf_radio_peek_fn_t peek, void *user)
{
	rx_fn = fn;
	peek_fn = peek;
	rx_user = user;
}

void nrf_radio_stop(void)
{
	const int64_t t = esp_timer_get_time();

	stop_req = true;
	while ((!idle || job != JOB_NONE) && esp_timer_get_time() - t < 500000) esp_rom_delay_us(5);
	stop_req = false;
}

static void start(enum job j)
{
	idle = false;
	job = j;
	xTaskNotifyGive(radio_task);
}

int nrf_radio_channel(uint8_t ch)
{
	if (ch > 125) return -EINVAL;
	if (ch == channel) return 0;
	nrf_radio_stop();
	channel = ch;
	staged.valid = false;
	front.low_side = low_side(ch);
	return 0;
}

int nrf_radio_rx_gain(int index) { if (index < -1) return -EINVAL; nrf_radio_stop(); rx_gain = index; return 0; }

int nrf_radio_tx_power(int step)
{
	if (step < 0 || step > 10) return -EINVAL;   /* above: more than an nRF24 has */
	nrf_radio_stop();
	tx_step = step;
	return 0;
}

static bool tx_allowed(uint8_t ch)
{
#ifdef NRF_TX_ISM_ONLY
	return ch >= 1 && ch <= 82;    /* inside 2400-2483.5 MHz */
#else
	return ch <= 125;
#endif
}

static void set_demod(const struct nrf_cfg *cfg)
{
	const uint32_t n = demod.n, good = demod.good, bad = demod.bad;

	cfg_now = *cfg;
	vTaskSuspendAll();             /* the frame task is on this core; the radio task stands still */
	nrf_demod_init(&demod, cfg);
	front.rate = cfg->rate;
	nrf_gate_init(&gate, cfg->rate);
	demod.n = demod.next_hit = n & ~(NRF_RING - 1u);
	demod.good = good;
	demod.bad = bad;
	demod.early = prepare;
	demod.weak = refuse;
	staged.valid = false;
	xTaskResumeAll();
}

int nrf_radio_listen(const struct nrf_cfg *cfg)
{
	if (cfg->frame != NRF_FRAME_BLE) use_mod(cfg->rate, dev_of(cfg->rate));
	nrf_radio_stop();
	waiting = false;
	ack_go = false;
	answer_words = 0;
	set_demod(cfg);
	start(JOB_LISTEN);
	return 0;
}

int nrf_radio_answer(uint32_t dev_hz, const uint8_t *bits, size_t n, uint32_t us)
{
	const size_t max = 7200;       /* 180 bits */

	if (!tx_allowed(channel)) return -EPERM;
	answer_words = 0;
	for (int i = 0; ack_go && i < 1000; i++) esp_rom_delay_us(5);
	staged.valid = false;
	use_mod(NRF_1MBPS, dev_hz);
	if (!answer_wave) answer_wave = heap_caps_aligned_alloc(16, max * 4, MALLOC_CAP_INTERNAL);
	if (!answer_wave) return -ENOMEM;
	answer_us = us;
	answer_words = nrf_modulate(&mod, bits, n, answer_wave, max);
	return answer_words ? 0 : -EINVAL;
}

uint32_t nrf_radio_heard_us(void) { return demod.n / (demod.cfg.rate == NRF_250KBPS ? 1u : 4u) % 1000000u; }
uint16_t nrf_radio_peak(void) { return demod.cfg.rate == NRF_250KBPS ? demod.peak / 8 : demod.peak / 4; }

static int send_bits(const uint8_t *bits, size_t n, uint32_t listen_us)
{
	if (!n || n > NRF_BITS_MAX) return -EINVAL;
	staged.valid = false;
	job_bits = bits;               /* the caller waits in sent() */
	job_n = n;
	job_listen_us = listen_us;
	start(JOB_SEND);
	return 0;
}

static int sent(void)
{
	for (const int64_t t = esp_timer_get_time(); !idle || job != JOB_NONE;) {
		if (esp_timer_get_time() - t < 4000) esp_rom_delay_us(5);
		else vTaskDelay(1);                    /* Wi-Fi or Bluetooth has the radio */
	}
	return job_rc;
}

int nrf_radio_send_bits(enum nrf_rate rate, uint32_t dev_hz, const uint8_t *bits, size_t n)
{
	int rc;

	if (!tx_allowed(channel)) return -EPERM;
	nrf_radio_stop();
	use_mod(rate, dev_hz);
	rc = send_bits(bits, n, 0);
	return rc ? rc : sent();
}

int nrf_radio_send(const struct nrf_cfg *cfg, const uint8_t *addr, uint8_t pid, bool no_ack, const uint8_t *data, uint8_t len, bool want_ack, struct nrf_pkt *ack)
{
	/* 130 us to the ACK, 250 (500) us for its address to begin, the longest ACK, and our own decoding */
	static const uint16_t wait[3] = {[NRF_1MBPS] = 850, [NRF_2MBPS] = 700, [NRF_250KBPS] = 2200};
	uint8_t bits[NRF_BITS_MAX];
	int rc;

	if (!tx_allowed(channel)) return -EPERM;
	nrf_radio_stop();
	use_mod(cfg->rate, dev_of(cfg->rate));
	if (want_ack) {
		set_demod(cfg);
		ack_heard = false;
		waiting = true;
	}
	rc = send_bits(bits, nrf_build(cfg, addr, pid, no_ack, data, len, bits), want_ack ? wait[cfg->rate] : 0);
	if (!rc) rc = sent();
	if (rc || !want_ack) { waiting = false; return rc; }
	for (int i = 0; i < 40 && !ack_heard && demod.done != demod.hits; i++) esp_rom_delay_us(10);
	waiting = false;
	stop_req = false;
	if (!ack_heard) return 1;
	st.acks_heard++;
	if (ack) *ack = ack_pkt;
	return 0;
}

int nrf_radio_exchange(uint32_t dev_hz, const uint8_t *bits, size_t n, const struct nrf_cfg *rx, uint32_t listen_us, struct nrf_pkt *answer)
{
	int rc;

	if (!tx_allowed(channel)) return -EPERM;
	nrf_radio_stop();
	use_mod(rx->rate, dev_hz);
	set_demod(rx);
	ack_heard = false;
	waiting = true;
	rc = send_bits(bits, n, listen_us);
	if (!rc) rc = sent();
	for (int i = 0; !rc && i < 40 && !ack_heard && demod.done != demod.hits; i++) esp_rom_delay_us(10);
	waiting = false;
	stop_req = false;
	if (rc) return rc;
	if (ack_heard) {
		*answer = ack_pkt;
		st.gap_cyc = stream_start + ack_pkt.end * (rx->rate == NRF_250KBPS ? 240u : 60u) - sent_end;
	}
	return ack_heard ? 0 : 1;
}

static inline int raw_i(uint32_t w) { return (int32_t)(w << 12) >> 22; }
#define BAND_SETTLE_US 100
#define BAND_GAIN 42        /* below NRF_RX_GAIN: a router in the same room overloads the receiver at 50 */
static inline int raw_q(uint32_t w) { return (int32_t)(w << 22) >> 22; }

int nrf_radio_level(float *rms, int *peak)
{
	enum { N = 8192 };
	const uint32_t *w;
	double p = 0, mi = 0, mq = 0;
	int rc, top = 0;

	nrf_radio_stop();
	rc = acquire(SEND_WAIT_MS);
	if (rc) return rc;
	rc = s3r_rx_mode();
	if (!rc) rc = s3r_capture(16, N, &w);
	nrf_share_give();
	if (rc) return rc;
	for (int i = 64; i < N; i++) {
		const int I = raw_i(w[i]), Q = raw_q(w[i]);
		p += I * I + Q * Q; mi += I; mq += Q;
		if (abs(I) > top) top = abs(I);
		if (abs(Q) > top) top = abs(Q);
	}
	const double n = N - 64;
	*rms = (float)sqrt(p / n - (mi / n) * (mi / n) - (mq / n) * (mq / n));
	*peak = top;
	return 0;
}

/* A bounded, in-band continuous carrier for bench measurement -- transmitter power, carrier frequency, or crystal calibration against an external
 * reference (SDR, frequency counter, power meter). The LO sits exactly on 2400 + ch MHz (with the current crystal correction applied), the
 * transmitter is forced on with no modulation, and it stops by itself after ms (capped at TONE_MAX_MS). Restricted to ch 1..82 so the carrier stays
 * inside 2400-2483.5 MHz. This is deliberately NOT the nRF24 const-carrier/jammer path: it is a short, self-stopping, single-channel test tone.
 * 0 or a negative errno. */
int nrf_radio_test_tone(uint8_t ch, uint32_t ms)
{
	int rc;

	if (ch < 1 || ch > 82) return -EPERM;         /* in-band only */
	if (ms > TONE_MAX_MS) ms = TONE_MAX_MS;        /* bench tool, not a persistent carrier */
	nrf_radio_stop();
	rc = acquire(SEND_WAIT_MS);
	if (rc) return rc;
	rc = s3r_tune(2400u + ch);                     /* LO exactly on the channel */
	if (!rc) rc = s3r_tx_mode();                   /* forces the transmitter on: carrier, no data */
	if (!rc) {
		s3r_settled();
		vTaskDelay(pdMS_TO_TICKS(ms ? ms : 1));    /* hold it, yielding so Wi-Fi/BT coexistence and the watchdog keep running */
	}
	s3r_rx_mode();                                 /* carrier off */
	nrf_share_give();
	return rc;
}

/* A fast occupancy sweep like the nRF24's RPD, for all 126 channels. For each one the receiver sits on it for a moment and the in-band power
 * is measured; busy[ch] is an exponential average (0..255) that rises on energy and decays without it, so a live view reads as a band. floor_lsb:
 * the amplitude that counts as a signal (0: an adaptive floor from the quietest channels). rms_out, if not NULL, gets the raw per-channel level.
 * Passive: receive only, nothing is sent. */
int nrf_radio_rpd(uint8_t busy[126], uint16_t *rms_out, int floor_lsb)
{
	enum { WORDS = 400 };          /* 10 us at 40 MS/s per channel: a whole sweep is about 2 ms of air plus tuning */
	uint16_t rms[126];
	const uint32_t *raw;
	int rc = 0;

	nrf_radio_stop();
	rc = acquire(SEND_WAIT_MS);
	if (rc) return rc;
	s3r_set_rx_filter(FILTER);
	for (int ch = 0; ch < 126 && !rc; ch++) {
		double p = 0, mi = 0, mq = 0;
		rc = s3r_tune(2400u + ch);          /* the LO on the channel: on-channel energy sits around DC */
		if (!rc) rc = s3r_rx_mode();
		if (!rc) rc = s3r_capture(40, WORDS, &raw);
		if (rc) break;
		for (int i = 64; i < WORDS; i++) { const int I = raw_i(raw[i]), Q = raw_q(raw[i]); p += (double)I * I + (double)Q * Q; mi += I; mq += Q; }
		const double n = WORDS - 64;
		const double v = p / n - (mi / n) * (mi / n) - (mq / n) * (mq / n);
		rms[ch] = (uint16_t)(v > 0 ? sqrt(v) : 0);
	}
	s3r_set_rx_filter(FILTER);
	nrf_share_give();
	if (rc) return rc;

	int floor = floor_lsb;
	if (floor <= 0) {                        /* the sixteenth-quietest channel plus a margin */
		uint16_t sorted[126];
		memcpy(sorted, rms, sizeof(sorted));
		for (int i = 0; i < 126; i++) for (int j = i + 1; j < 126; j++) if (sorted[j] < sorted[i]) { uint16_t t = sorted[i]; sorted[i] = sorted[j]; sorted[j] = t; }
		floor = sorted[16] + sorted[16] / 2 + 2;
	}
	for (int ch = 0; ch < 126; ch++) {
		const uint8_t hit = rms[ch] > floor ? 255u : 0u;
		busy[ch] = (uint8_t)((busy[ch] * 3u + hit) / 4u);   /* the same running average as the nRF24 scanner */
		if (rms_out) rms_out[ch] = rms[ch];
	}
	return 0;
}

int nrf_radio_band(struct nrf_band *b, uint32_t ms, bool wide)
{
	enum { SKIP = 64, WORDS = SKIP + 8 * NRF_BAND_FFT };
	const int width = wide ? 112 : 84;
	const int64_t t0 = esp_timer_get_time();
	int64_t last = t0;
	int rc = 0;

	nrf_radio_stop();
	for (uint32_t round = 0; !rc; round++) {
		const uint32_t *raw;
		if (b->floor == 0 && round == 60) nrf_band_set_floor(b);
		if (b->floor != 0 && esp_timer_get_time() - t0 >= (int64_t)ms * 1000) break;
		rc = acquire(SEND_WAIT_MS);
		if (rc) break;
		s3r_set_rx_filter(0);              /* the widest */
		s3r_set_rx_gain(BAND_GAIN);
		/* the LOs in two places by turns, so that an image does not always fall on the same channels */
		for (int centre = round & 1 ? NRF_BAND_HALF - 9 : NRF_BAND_HALF; centre - NRF_BAND_HALF < width && !rc; centre += 2 * NRF_BAND_HALF) {
			rc = s3r_tune(2400u + (uint32_t)centre);
			if (!rc) rc = s3r_rx_mode();
			esp_rom_delay_us(BAND_SETTLE_US);
			if (!rc) rc = s3r_capture(80, WORDS, &raw);
			if (!rc) nrf_band_add(b, centre, raw + SKIP, WORDS - SKIP);
		}
		s3r_set_rx_filter(FILTER);
		s3r_set_rx_gain(rx_gain);
		set_gain = rx_gain;
		nrf_share_give();
		if (esp_timer_get_time() - last > 20000) { vTaskDelay(1); last = esp_timer_get_time(); }
	}
	return rc;
}

int nrf_radio_spectrum(float db[126], int passes)
{
	enum { N = 40, SPAN = 14, WORDS = 4096 };    /* 40 points at 40 MS/s: 1 MHz bins */
	float win[N], c[N], s[N], pw[126] = {0};
	const uint32_t *raw;
	int rc = 0;

	nrf_radio_stop();
	for (int i = 0; i < N; i++) {
		win[i] = 0.5f - 0.5f * cosf((i + 0.5f) * 6.2831853f / N);
		c[i] = cosf(i * 6.2831853f / N);
		s[i] = sinf(i * 6.2831853f / N);
	}
	for (int first = 0; first < 126 && !rc; first += SPAN) {
		rc = acquire(SEND_WAIT_MS);
		if (rc) break;
		s3r_set_rx_filter(0);
		rc = s3r_tune(2400u + first + SPAN / 2);
		if (!rc) rc = s3r_rx_mode();
		esp_rom_delay_us(350);
		for (int k = 0; k < passes && !rc; k++) {
			rc = s3r_capture(40, WORDS, &raw);
			for (int at = 64; at + N <= WORDS && !rc; at += N) {
				float x[N], y[N];
				for (int i = 0; i < N; i++) { x[i] = raw_i(raw[at + i]) * win[i]; y[i] = raw_q(raw[at + i]) * win[i]; }
				for (int j = 0; j < SPAN && first + j < 126; j++) {
					const int f = (j - SPAN / 2 + N) % N;
					float re = 0, im = 0;
					if (f == 0) continue;   /* the LO's leak; filled in below */
					for (int i = 0, q = 0; i < N; i++, q = (q + f) % N) { re += x[i] * c[q] + y[i] * s[q]; im += y[i] * c[q] - x[i] * s[q]; }
					pw[first + j] += re * re + im * im;
				}
			}
			if (!yielding) vTaskDelay(1);
		}
		s3r_set_rx_filter(FILTER);
		nrf_share_give();
	}
	for (int f = SPAN / 2; f < 125; f += SPAN) pw[f] = (pw[f - 1] + pw[f + 1]) / 2;
	for (int i = 0; i < 126; i++) db[i] = 10 * log10f(pw[i] / (passes * 100.0f) / (512.0f * 512.0f * 400.0f) + 1e-12f);
	return rc;
}

void nrf_radio_stats(struct nrf_stats *s, bool clear)
{
	if (!ready) { memset(s, 0, sizeof(*s)); return; }
	st.syncs = demod.hits;
	st.good = demod.good;
	st.bad = demod.bad;
	st.floor = gate.floor / 1024.0f;
	*s = st;
	if (clear) { const uint32_t o = st.overruns; memset(&st, 0, sizeof(st)); st.overruns = o; demod.good = demod.bad = 0; }
}

bool nrf_radio_burst(struct nrf_burst *b, uint16_t thr) { return nrf_demod_burst(&demod, b, (uint16_t)(thr * (demod.cfg.rate == NRF_250KBPS ? 8 : 4))); }
bool nrf_radio_man(struct nrf_man *r, uint16_t thr) { return nrf_demod_man(&demod, r, (uint16_t)(thr * 4)); }
void nrf_radio_squelch(bool on) { gate_off = !on; }
