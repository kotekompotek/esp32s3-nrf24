/* SPDX-License-Identifier: MIT */
#include "nrf_gate.h"

#define BLOCK 128u                    /* samples: 8 us */

#ifdef ESP_PLATFORM
extern uint32_t nrf_pie_power(const uint32_t *w, size_t vectors, const int16_t *k);
NRF_HOT uint32_t nrf_gate_power(const uint32_t *w, size_t vectors)
{
	static const DRAM_ATTR int16_t __attribute__((aligned(16))) k[8] = {64, 4096, 64, 4096, 64, 4096, 64, 4096};
	return nrf_pie_power(w, vectors, k);
}
extern uint32_t nrf_pie_power16(const int16_t *iq, size_t vectors);
NRF_HOT static uint32_t power16(const int16_t *iq, size_t vectors) { return nrf_pie_power16(iq, vectors); }
#else
static uint32_t power16(const int16_t *iq, size_t vectors)
{
	uint64_t s = 0;
	for (size_t i = 0; i < 8 * vectors; i++) s += (uint32_t)(iq[i] * iq[i]);
	return (uint32_t)(s >> 4);
}
uint32_t nrf_gate_power(const uint32_t *w, size_t vectors)
{
	uint64_t s = 0;
	for (size_t v = 0; v < vectors; v++, w += 8) {
		for (int i = 0; i < 4; i++) {
			const int32_t x = (int32_t)(w[i] << 22) >> 22, y = (int32_t)(w[i] << 12) >> 22;
			s += (uint32_t)(x * x + y * y);
		}
	}
	return (uint32_t)s;
}
#endif

void nrf_gate_init(struct nrf_gate *g, enum nrf_rate rate)
{
	*g = (struct nrf_gate){.shift = 0, .shift_all = rate == NRF_250KBPS ? 3 : 2};
}

NRF_HOT bool nrf_gate_run(struct nrf_gate *g, const uint32_t *a, size_t na, const uint32_t *b, size_t nb)
{
	uint32_t sum = 0, blocks = 0, top = 0;
	bool open;

	for (int piece = 0; piece < 2; piece++, a = b, na = nb) {
		const size_t skip = -((uintptr_t)a >> 2) & 3u;
		if (na < skip + BLOCK) continue;
		a += skip;
		for (size_t n = (na - skip) / BLOCK; n; n--, a += BLOCK) {
			const uint32_t p = nrf_gate_power(a, BLOCK / 8) << 4;
			sum += p;
			blocks++;
			if (p > top) top = p;
		}
	}
	if (!blocks) return true;                      /* too short to tell */
	const uint32_t mean = sum / blocks;
	if (g->keep) g->keep--;
	if (!g->floor || g->learn) {                   /* the quietest of the first runs, and let everything pass meanwhile */
		if (!g->floor) { g->floor = mean ? mean : 1; g->learn = 8; }
		if (mean < g->floor) g->floor = mean ? mean : 1;
		g->learn--;
		return true;
	}
	open = top > g->floor + (g->floor >> g->shift) || mean > g->floor + (g->floor >> g->shift_all);
	if (mean < g->floor) g->floor -= (g->floor - mean) / 16;
	else if (!open) g->floor += (mean - g->floor) / 64;
	else if (!g->keep) g->floor += g->floor / 256 + 1;   /* a loud band without frames becomes the noise: doubles in 11 ms */
	if (!g->floor) g->floor = 1;
	return open;
}

NRF_HOT bool nrf_gate_narrow(const struct nrf_gate *g, enum nrf_rate rate, const uint32_t *w, const int16_t *iq, size_t n)
{
	/* The front end adds up 12, 8 or 4 samples: its gain squared / 16 times the 32 samples of a block against the 64 looked at in the raw ones,
	 * times 0.45 (0.4 at 250 kbit/s, where the front end lets four times the channel through); in 1/64 */
	static const NRF_CONST uint32_t part[3] = {130, 58, 13};
	const uint32_t loud = rate == NRF_250KBPS ? 0 : g->floor / 16 + g->floor / 32;

	w = (const uint32_t *)((uintptr_t)w & ~(uintptr_t)15);
	for (; n >= BLOCK / 4; n -= BLOCK / 4, w += BLOCK, iq += BLOCK / 2) {
		const uint32_t wide = nrf_gate_power(w, BLOCK / 8);
		if (wide > loud && power16(iq, BLOCK / 16) > (uint32_t)((uint64_t)wide * part[rate] >> 6)) return true;
	}
	return false;
}
