/* SPDX-License-Identifier: MIT */
#include "loopgen.h"
#include <soc/soc.h>
extern "C" {
void rom_pbus_debugmode(void);
void rom_pbus_workmode(void);
void rom_pbus_force_test(unsigned, unsigned, unsigned);
void rom_loopback_mode_en(unsigned);
void rom_set_loopback_gain(unsigned, unsigned, unsigned);
void rom_set_rxclk_en(unsigned);
void pbus_rx_dco_cal(unsigned, int16_t *, unsigned, unsigned, unsigned);
void start_tx_tone_step(unsigned, int, unsigned, unsigned, int, unsigned, int);
void stop_tx_tone(unsigned);
}
#define TONE 0x60006040u                /* 9:0 frequency in 156.25 kHz, signed, 17:10 the level in quarter dB, signed, 18 on */
int16_t loop_dc[2];

int loop_on(int level)
{
	static int16_t dc[8];
	loop_off();
	rom_pbus_debugmode();
	rom_loopback_mode_en(1);
	REG_WRITE(0x6000607c, (REG_READ(0x6000607c) | BIT(27)) & ~(BIT(28) | BIT(12)));
	rom_set_loopback_gain(0x20, 0x104, 0x80 + level);
	dc[0] = dc[1] = 0x100;
	pbus_rx_dco_cal(4000, dc, 10, 0, 0);
	rom_pbus_force_test(1, 1, 0x1f1);
	rom_pbus_force_test(1, 1, 0x1f9);
	loop_dc[0] = dc[0]; loop_dc[1] = dc[1];
	start_tx_tone_step(1, 0, 127, 0, 0, 0, 0);
	REG_CLR_BIT(TONE, BIT(18));
	return dc[0] == 511 || dc[1] == 511 ? -1 : 0;
}

void loop_off()
{
	stop_tx_tone(1);
	rom_loopback_mode_en(0);
	rom_set_rxclk_en(1);
	rom_pbus_workmode();
}

static IRAM_ATTR __attribute__((noinline)) uint32_t play(const uint32_t *w, size_t n, uint32_t step, uint32_t idle)
{
	static portMUX_TYPE m = portMUX_INITIALIZER_UNLOCKED;
	portENTER_CRITICAL(&m);
	uint32_t t = ESP.getCycleCount() + 500;
	for (size_t i = 0; i < n; i++, t += step) {
		while ((int32_t)(ESP.getCycleCount() - t) < 0) { }
		REG_WRITE(TONE, w[i]);
	}
	while ((int32_t)(ESP.getCycleCount() - t) < 0) { }
	REG_WRITE(TONE, idle);
	portEXIT_CRITICAL(&m);
	return t;
}

uint32_t loop_send(enum nrf_rate rate, bool low_side, const uint8_t *bits, size_t n, int att, int offset_steps)
{
	static uint32_t w[NRF_BITS_MAX * 4];
	const uint32_t keep = (REG_READ(TONE) & 0xf0000000u) | BIT(18), per = rate == NRF_2MBPS ? 120 : rate == NRF_250KBPS ? 960 : 240;
	const uint32_t q = (rate == NRF_2MBPS ? 20 : rate == NRF_250KBPS ? 160 : 40) / 4;
	int32_t step[4][8];
	for (int k = 0; k < 4; k++) nrf_mod_steps(rate, rate == NRF_2MBPS ? 320000 : 160000, low_side ? 4 : -4, q * k + q / 2, step[k]);
	float left = 0;   /* the step is coarse: what rounding drops goes into the next quarter bit, so the mean frequency is right */
	for (size_t i = 0; i < n; i++) {
		const int p = (i ? bits[i - 1] : !bits[0]) << 2 | bits[i] << 1 | (i + 1 < n ? bits[i + 1] : !bits[i]);
		for (int k = 0; k < 4; k++) {
			const float hz = (float)step[k][p] * (40e6f / 4294967296.0f);
			const int x = lrintf(hz / 156250.0f + left);
			left += hz / 156250.0f - x;
			w[i * 4 + k] = keep | ((uint32_t)(-att) & 0xff) << 10 | ((uint32_t)(x + offset_steps) & 0x3ff);
		}
	}
	return play(w, n * 4, per / 4, REG_READ(TONE) & 0xf0000000u);
}
