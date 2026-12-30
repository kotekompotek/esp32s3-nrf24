/* SPDX-License-Identifier: MIT */
#include "VirtualNRF24.h"
#include <Preferences.h>
#include "esp32-hal-spi.h"

#ifndef VNRF24_CE
#define VNRF24_CE -1
#endif
#ifndef VNRF24_CSN
#define VNRF24_CSN -1
#endif
#ifndef VNRF24_IRQ
#define VNRF24_IRQ -1
#endif
#ifndef VNRF24_RPD_LEVEL
#define VNRF24_RPD_LEVEL 40            /* LSB at the ADC; stands for the chip's -64 dBm, not calibrated */
#endif

VirtualNRF24Class VirtualNRF24;

static int pin_ce = VNRF24_CE, pin_csn = VNRF24_CSN, pin_irq = VNRF24_IRQ;
static nrf_chip the_chip;
static volatile bool up;
static int init_rc = 1;
static TaskHandle_t chip_task;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static void (*irq_fn)(void);
static void (*irq_arg_fn)(void *);
static void *irq_arg;
static int irq_mode;
static volatile bool irq_pending;

/* ---- the radio behind the chip ---- */

static int air_send(void *, const nrf_cfg *c, uint8_t ch, uint8_t power, const uint8_t *addr, uint8_t pid, bool no_ack, const uint8_t *d, uint8_t len, bool want, nrf_pkt *ack)
{
	static const uint8_t step[4] = {4, 6, 7, 10};   /* -18, -12, -6, 0 dBm by the vendor's ladder */
	int rc = nrf_radio_channel(ch);

	if (rc) return rc;
	nrf_radio_tx_power(step[power]);
	rc = nrf_radio_send(c, addr, pid, no_ack, d, len, want, ack);
	return rc;
}
static void air_listen(void *, const nrf_cfg *c, uint8_t ch, uint8_t) { if (nrf_radio_channel(ch) == 0) nrf_radio_listen(c); }
static void air_stop(void *) { nrf_radio_stop(); }
static void air_sleep(void *, uint32_t us) { if (us >= 2000) vTaskDelay(pdMS_TO_TICKS(us / 1000)); else delayMicroseconds(us); }
static bool air_carrier(void *) { return nrf_radio_peak() >= VNRF24_RPD_LEVEL; }
static void air_lock(void *, bool on) { if (on) portENTER_CRITICAL_SAFE(&mux); else portEXIT_CRITICAL_SAFE(&mux); }
static void air_wake(void *)
{
	if (!chip_task) return;
	if (xPortInIsrContext()) { BaseType_t w = pdFALSE; vTaskNotifyGiveFromISR(chip_task, &w); portYIELD_FROM_ISR(w); }
	else xTaskNotifyGive(chip_task);
}
/* inside the chip's lock: only noted here */
static void air_irq(void *, bool level) { if (level == (irq_mode == RISING)) irq_pending = true; }

static const nrf_air air = {nullptr, air_send, air_listen, air_stop, air_sleep, air_carrier, air_lock, air_wake, air_irq};

static void irq_deliver()
{
	if (!irq_pending) return;
	irq_pending = false;
	if (irq_fn) irq_fn();
	else if (irq_arg_fn) irq_arg_fn(irq_arg);
}

static int on_receive(void *, const nrf_pkt *p, uint8_t *ack)
{
	const int n = nrf_chip_receive(&the_chip, p, ack);
	if (irq_pending) air_wake(nullptr);
	return n;
}
static int on_peek(void *, uint8_t pipe, uint8_t *ack) { return nrf_chip_peek_ack(&the_chip, pipe, ack); }

static void chip_main(void *)
{
	for (;;) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		do irq_deliver(); while (nrf_chip_run(&the_chip));
		irq_deliver();
	}
}

void VirtualNRF24Class::attach(int ce, int csn, int irq) { pin_ce = ce; pin_csn = csn; pin_irq = irq; }
int VirtualNRF24Class::error() const { return init_rc; }
void VirtualNRF24Class::restore() { nrf_radio_stop(); nrf_radio_on_receive(on_receive, on_peek, nullptr); }
nrf_chip *VirtualNRF24Class::chip() { return &the_chip; }

bool VirtualNRF24Class::begin()
{
	if (up) return init_rc == 0;
	Preferences nvs;
	int32_t ppb = 0;

	/* the crystal's error, if somebody has measured and stored it */
	if (nvs.begin("board", true)) { ppb = nvs.getInt("xtal_ppb", 0); nvs.end(); }
	nrf_chip_init(&the_chip, &air);
	init_rc = nrf_radio_init(ppb);
	if (init_rc) log_e("radio: %d", init_rc);
	nrf_radio_on_receive(on_receive, on_peek, nullptr);
	xTaskCreatePinnedToCore(chip_main, "nrf_chip", 4096, nullptr, 10, &chip_task, 0);
	up = true;
	return init_rc == 0;
}

/* ---- the pins ---- */

extern "C" {
extern void __pinMode(uint8_t pin, uint8_t mode);
extern void __digitalWrite(uint8_t pin, uint8_t val);
extern int __digitalRead(uint8_t pin);
extern void __attachInterrupt(uint8_t pin, voidFuncPtr handler, int mode);
extern void __attachInterruptArg(uint8_t pin, voidFuncPtrArg handler, void *arg, int mode);
extern void __detachInterrupt(uint8_t pin);

static inline bool ours(uint8_t pin) { return pin == pin_ce || pin == pin_csn || pin == pin_irq; }

void pinMode(uint8_t pin, uint8_t mode) { if (!ours(pin)) __pinMode(pin, mode); }

void digitalWrite(uint8_t pin, uint8_t val)
{
	if (!ours(pin)) { __digitalWrite(pin, val); return; }
	if (!up && !VirtualNRF24.begin()) return;
	if (pin == pin_csn) nrf_chip_csn(&the_chip, val);
	else if (pin == pin_ce) {
		/* A scanner listens for 130 us and reads RPD: tuning takes longer here, so CE stays up until it was heard. */
		if (!val && (the_chip.reg[0] & 3) == 3 && the_chip.ce) {
			const uint32_t t = micros(), before = the_chip.listening ? 0 : nrf_radio_heard_us();
			while (micros() - t < 8000 && (!the_chip.listening || nrf_radio_heard_us() == before)) delayMicroseconds(10);
		}
		nrf_chip_ce(&the_chip, val);
	}
}

int digitalRead(uint8_t pin)
{
	if (!ours(pin)) return __digitalRead(pin);
	return pin == pin_ce ? the_chip.ce : pin == pin_csn ? !the_chip.selected : the_chip.irq_level;
}

void attachInterrupt(uint8_t pin, voidFuncPtr handler, int mode)
{
	if (pin != pin_irq) { __attachInterrupt(pin, handler, mode); return; }
	irq_mode = mode; irq_arg_fn = nullptr; irq_fn = handler;
}

void attachInterruptArg(uint8_t pin, voidFuncPtrArg handler, void *arg, int mode)
{
	if (pin != pin_irq) { __attachInterruptArg(pin, handler, arg, mode); return; }
	irq_mode = mode; irq_fn = nullptr; irq_arg = arg; irq_arg_fn = handler;
}

void detachInterrupt(uint8_t pin)
{
	if (pin != pin_irq) { __detachInterrupt(pin); return; }
	irq_fn = nullptr; irq_arg_fn = nullptr;
}

/* ---- SPI: while the virtual chip is selected the bytes go to it, else to the bus (linker option --wrap) ---- */

#define SEL (the_chip.selected)
#define X(b) nrf_chip_spi(&the_chip, (uint8_t)(b))

#define WRAP1(name, type) \
	type __real_##name(spi_t *spi, type data); \
	type __wrap_##name(spi_t *spi, type data) \
	{ \
		if (!SEL) return __real_##name(spi, data); \
		type out = 0; \
		for (int s = 8 * (int)sizeof(type) - 8; s >= 0; s -= 8) out |= (type)((type)X(data >> s) << s); \
		return out; \
	}
#define WRAPW(name, type) \
	void __real_##name(spi_t *spi, type data); \
	void __wrap_##name(spi_t *spi, type data) \
	{ \
		if (!SEL) { __real_##name(spi, data); return; } \
		for (int s = 8 * (int)sizeof(type) - 8; s >= 0; s -= 8) X(data >> s); \
	}
WRAP1(spiTransferByte, uint8_t)
WRAP1(spiTransferByteNL, uint8_t)
WRAP1(spiTransferWord, uint16_t)
WRAP1(spiTransferShortNL, uint16_t)
WRAP1(spiTransferLong, uint32_t)
WRAP1(spiTransferLongNL, uint32_t)
WRAPW(spiWriteByte, uint8_t)
WRAPW(spiWriteByteNL, uint8_t)
WRAPW(spiWriteWord, uint16_t)
WRAPW(spiWriteShortNL, uint16_t)
WRAPW(spiWriteLong, uint32_t)
WRAPW(spiWriteLongNL, uint32_t)

void __real_spiWriteNL(spi_t *spi, const void *data, uint32_t len);
void __wrap_spiWriteNL(spi_t *spi, const void *data, uint32_t len)
{
	if (!SEL) { __real_spiWriteNL(spi, data, len); return; }
	for (uint32_t i = 0; i < len; i++) X(((const uint8_t *)data)[i]);
}
void __real_spiTransferBytes(spi_t *spi, const uint8_t *data, uint8_t *out, uint32_t len);
void __wrap_spiTransferBytes(spi_t *spi, const uint8_t *data, uint8_t *out, uint32_t len)
{
	if (!SEL) { __real_spiTransferBytes(spi, data, out, len); return; }
	for (uint32_t i = 0; i < len; i++) { const uint8_t r = X(data ? data[i] : 0xff); if (out) out[i] = r; }
}
void __real_spiTransferBytesNL(spi_t *spi, const void *data, uint8_t *out, uint32_t len);
void __wrap_spiTransferBytesNL(spi_t *spi, const void *data, uint8_t *out, uint32_t len)
{
	if (!SEL) { __real_spiTransferBytesNL(spi, data, out, len); return; }
	for (uint32_t i = 0; i < len; i++) { const uint8_t r = X(data ? ((const uint8_t *)data)[i] : 0xff); if (out) out[i] = r; }
}
}
