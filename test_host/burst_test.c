/* SPDX-License-Identifier: MIT */
/* nRF24 frames with one unknown address among random ones, cut out as bursts: tools/bursts.py has to find it. */
#define main phy_main
#include "phy_test.c"
#undef main
int main(void)
{
	static struct nrf_demod d; static uint8_t bits[NRF_BITS_MAX];
	static const int name[] = {1, 2, 250};
	const struct nrf_cfg rx = {.aw = 5, .crc = 2, .pipes = 1, .addr = {{0xe7, 0xe7, 0xe7, 0xe7, 0xe7}}};
	for (int rate = 0; rate < 3; rate++) for (int t = 0; t < 100; t++) {
		struct nrf_cfg tx = {.rate = rate, .aw = 5, .crc = 2, .dpl = 63, .pipes = 1, .addr = {{0x13, 0x5a, 0x9c, 0x27, 0xb4}}}, c = rx;
		struct nrf_burst b = {0}; uint8_t data[10];
		for (int i = 0; i < 10; i++) data[i] = rand() >> 4;
		c.rate = rate;

		fly(&c, bits, nrf_build(&tx, tx.addr[0], t & 3, 0, data, 10, bits), rate == 1 ? 320000 : 160000, 1, 60, 25, 30000, &d);
		static const int16_t __attribute__((aligned(16))) quiet[2 * 256]; nrf_demod_hot(&d, quiet, 256);   /* so that it ends */
		if (!nrf_demod_burst(&d, &b, 25 * (rate == 2 ? 8 : 4))) continue;
		printf("B 40 %d 0 %u %u %u ", name[rate], b.low, b.high, b.n);
		for (int i = 0; i < (b.n + 7) / 8; i++) printf("%02x", b.bits[i]);
		printf("\n");
	}
}
