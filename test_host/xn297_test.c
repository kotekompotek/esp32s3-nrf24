/* SPDX-License-Identifier: MIT */
/* XN297 frames over phy_test's made-up channel, through the raw capture and the decoder. */
#define main phy_main
#include "phy_test.c"
#undef main
#include "xn297.h"

static size_t put(uint8_t *bits, size_t n, const uint8_t *p, size_t nb) { for (size_t i = 0; i < nb; i++) bits[n++] = p[i / 8] >> (7 - i % 8) & 1; return n; }

int main(void)
{
	/* the published vector: address 01..05, payload 01..05, scrambled; CRC 74D8 ^ 8C88 */
	static const uint8_t air[] = {0xE6, 0xB5, 0x48, 0xE8, 0x84, 0x3C, 0xA5, 0xA6, 0x2D, 0x0E, 0xF8, 0x50};
	static const uint8_t want[] = {5, 4, 3, 2, 1, 0x80, 0x40, 0xC0, 0x20, 0xA0};
	static struct nrf_demod d;
	static uint8_t bits[NRF_BITS_MAX];
	struct xn297_frame f;
	int fail = 0;

	const bool v = xn297_decode(air, sizeof(air), &f) && f.bits == 80 && f.scrambled && !f.enhanced && !memcmp(f.data, want, 10);
	printf("published vector: %s\n", v ? "ok" : "FAIL"); fail += !v;

	const struct nrf_cfg old1 = {.frame = NRF_FRAME_SB, .aw = 3, .pipes = 1, .plen = {32}, .addr = {{0x71, 0x0f, 0x55}}};
	const struct nrf_cfg old2 = {.frame = NRF_FRAME_SB, .aw = 3, .pipes = 1, .plen = {32}, .addr = {{0x55, 0x0f, 0x71}}};
	const struct nrf_cfg now = {.frame = NRF_FRAME_SB, .aw = 4, .pipes = 2, .plen = {0, 32}, .addr = {{0}, {0, 0x55, 0x0f, 0x71}}, .any = true};
	const struct nrf_cfg *cs[] = {&old1, &old2, &now};
	const char *names[] = {"old 550f71", "old 710f55", "any"};
	for (int k = 0; k < 3; k++) for (int rate = 0; rate < 3; rate++) {
		int ok = 0;
		for (int t = 0; t < 100; t++) {
			struct nrf_cfg c = *cs[k]; c.rate = rate;
			uint8_t lead[2] = {rand(), (rand() & 0xf0) | 0x0c}, start[3] = {0x71, 0x0f, 0x55}, tail[28];
			for (int i = 0; i < 28; i++) tail[i] = rand();
			size_t n = put(bits, 0, lead, 16); n = put(bits, n, start, 24); n = put(bits, n, air, 96); n = put(bits, n, tail, 27 * 8);
			ok += fly(&c, bits, n, rate == 1 ? 320000 : 160000, 1, 60, 25, 30000, &d) >= 1 && xn297_decode(got.data, got.len, &f) && f.bits == 80 && !memcmp(f.data, want, 10);
		}
		printf("%-10s rate %d: %d of 100\n", names[k], rate, ok);
		if (k == 2 && ok < 95) fail++;
	}
	int wrong = 0;
	for (int t = 0; t < 100000; t++) { uint8_t r[33]; for (int i = 0; i < 33; i++) r[i] = rand() >> 4; wrong += xn297_decode(r, 33, &f); }
	printf("noise taken for a frame: %d of 100000\n", wrong);

	/* the sniff command's filter against an ordinary nRF24 frame with an address it does not know */
	for (int s = 0; s < 2; s++) {
		int hits = 0;
		for (int t = 0; t < 100; t++) {
			struct nrf_cfg tx = {.aw = 5, .crc = 2, .dpl = 63, .pipes = 1}, rx = {.aw = 2, .dpl = 63, .pipes = 1, .addr = {{s ? 0xaa : 0x55, s ? 0x55 : 0xaa}}};
			uint8_t data[10]; for (int i = 0; i < 5; i++) tx.addr[0][i] = rand() >> 4; for (int i = 0; i < 10; i++) data[i] = rand() >> 4;
			hits += fly(&rx, bits, nrf_build(&tx, tx.addr[0], 0, 0, data, 10, bits), 160000, 1, 60, 25, 0, &d) > 0;
		}
		printf("sniff %s on nRF24 frames with random addresses: %d of 100\n", s ? "aa55" : "55aa", hits);
	}
	printf(fail ? "FAILED\n" : "PASSED\n");
	return fail != 0;
}
