/* SPDX-License-Identifier: MIT */
/* The PHY against itself over a made-up channel: noise, carrier offset, DC leak, random sample phase.
 * gcc -O2 -I../lib/S3NRF24/src -I../lib/VirtualNRF24/src phy_test.c ../lib/S3NRF24/src/nrf_phy.c -lm -o phy_test */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "nrf_phy.h"

static double gauss(void)
{
	double u = (rand() + 1.0) / (RAND_MAX + 2.0), v = (rand() + 1.0) / (RAND_MAX + 2.0);
	return sqrt(-2 * log(u)) * cos(2 * M_PI * v);
}
static struct nrf_pkt got;
static int n_got;
static void on(void *u, const struct nrf_pkt *p) { (void)u; got = *p; n_got++; }
static uint32_t stop; static bool stop_set, tail;
static void early(void *u, uint8_t pipe, uint8_t pid, uint32_t end) { (void)u; (void)pipe; (void)pid; stop = end; stop_set = true; }
static int sx(uint32_t v) { return (int)(v & 0x3ff) - ((v & 0x200) ? 1024 : 0); }

/* One frame through the channel. snr_db: signal to noise in 1 MHz (Eb/N0 at 1 Mbit/s). */
static int fly(const struct nrf_cfg *c, const uint8_t *bits, size_t nb, uint32_t dev, int low, double amp, double snr_db, double cfo, struct nrf_demod *d)
{
	static uint32_t tx[NRF_BITS_MAX * 160], rx[80000];
	static int16_t iq[80000];
	static struct nrf_mod m;
	struct nrf_front f = {.low_side = low, .rate = c->rate};
	const double ph0 = rand() * 6.28 / RAND_MAX, frac = rand() * 2.5 / RAND_MAX, sigma = amp * sqrt(16.0 / pow(10, snr_db / 10) / 2);
	size_t n, nr, k = 0;

	nrf_mod_init(&m, c->rate, dev, low ? 4 : -4, 300);
	n = nrf_modulate(&m, bits, nb, tx, NRF_BITS_MAX * 160);
	nr = n * 2 / 5 + 800;
	for (size_t i = 0; i < nr; i++) {
		double I = 6, Q = -9, t = (i - 400.0) * 2.5 + frac;   /* the LO's leak */
		if (t >= 0 && t < n - 1) {
			const size_t j = (size_t)t; const double g = t - j, a = ph0 + 2 * M_PI * cfo * i / 16e6;
			const double x = sx(tx[j]) * (1 - g) + sx(tx[j + 1]) * g, y = sx(tx[j] >> 10) * (1 - g) + sx(tx[j + 1] >> 10) * g;
			I += (x * cos(a) - y * sin(a)) * amp / 300; Q += (x * sin(a) + y * cos(a)) * amp / 300;
		}
		I += sigma * gauss(); Q += sigma * gauss();
		I = fmax(-511, fmin(511, I)); Q = fmax(-511, fmin(511, Q));
		rx[i] = ((uint32_t)lrint(Q) & 0x3ff) | ((uint32_t)lrint(I) & 0x3ff) << 10;
	}
	nrf_demod_init(d, c);
	d->early = early;
	stop_set = tail = false;
	n_got = 0;
	while (k < nr) {   /* uneven pieces, as the ring gives them */
		size_t part = 1 + rand() % 900; if (part > nr - k) part = nr - k;
		const size_t o = nrf_front_run(&f, rx + k, part, iq);
		if (stop_set && c->rate != NRF_250KBPS && (int32_t)(stop - d->n) <= 256 && rand() % 2) tail = true;
		if (tail) {   /* the frame's last samples: as the radio does it before an ACK */
			nrf_demod_tail(d, iq, o);
			while (nrf_demod_frame(d, on, NULL)) { }
			if ((int32_t)(d->n - stop) > 4) return n_got;
		} else nrf_demod_run(d, iq, o, on, NULL);
		k += part;
	}
	return n_got;
}

/* phy_test: the shapes and BLE; phy_test 0|1|2: loss against noise at 1 Mbit/s, 2 Mbit/s, 250 kbit/s */
int main(int argc, char **argv)
{
	const int only = argc > 1 ? atoi(argv[1]) : -1;
	static struct nrf_demod d;
	static uint8_t bits[NRF_BITS_MAX];
	struct nrf_cfg c = {.rate = NRF_1MBPS, .frame = NRF_FRAME_ESB, .aw = 5, .crc = 2, .dpl = 0x3f, .pipes = 3,
			    .addr = {{0xe7, 0xe7, 0xe7, 0xe7, 0xe7}, {0xc2, 0xc2, 0xc2, 0xc2, 0xc2}}};
	uint8_t data[40];
	int fail = 0;

	/* CRC-16 "123456789" = 0x29b1 (CCITT-FALSE), CRC-8 poly 7 start ff = 0xfb */
	{ uint8_t b[72]; for (int i = 0; i < 72; i++) b[i] = ("123456789"[i / 8] >> (7 - i % 8)) & 1;
	  printf("crc16 %04x crc8 %02x\n", nrf_crc_bits(b, 72, 2), nrf_crc_bits(b, 72, 1)); if (nrf_crc_bits(b, 72, 2) != 0x29b1 || nrf_crc_bits(b, 72, 1) != 0xfb) fail++; }

	/* every shape, clean */
	int shapes = 0;
	for (int rate = 0; rate < 3 && only < 0; rate++) for (int fr = 0; fr < 2; fr++) for (int aw = 3; aw <= 5; aw++) for (int crc = 1; crc <= 2; crc++) for (int dpl = 0; dpl < 2; dpl++)
	for (int low = 0; low < 2; low++) for (int pipe = 0; pipe < 2; pipe++) for (int len = fr ? 1 : 0; len <= 32; len += 31 - 15 * !!len) {
		c.rate = rate; c.frame = fr; c.aw = aw; c.crc = crc; c.dpl = dpl ? 0x3f : 0;
		for (int i = 0; i < 6; i++) c.plen[i] = len;
		for (int i = 0; i < len; i++) data[i] = rand();
		const size_t nb = nrf_build(&c, c.addr[pipe], len & 3, len & 1, data, len, bits);
		const int ok = fly(&c, bits, nb, rate == 1 ? 320000 : 160000, low, 100, 40, 20000, &d) == 1 && got.len == len && !memcmp(got.data, data, len) && got.pipe == pipe;
		shapes++; if (!ok) { fail++; printf("FAIL rate %d frame %d aw %d crc %d dpl %d low %d pipe %d len %d: got %d\n", rate, fr, aw, crc, dpl, low, pipe, len, n_got); }
	}
	printf("%d shapes, %d failed\n", shapes, fail);

	/* loss against noise and offset, 32-byte payload */
	c.frame = NRF_FRAME_ESB; c.aw = 5; c.crc = 2; c.dpl = 0x3f;
	for (int rate = only < 0 ? 3 : only; rate < 3 && rate <= only; rate++) {
		c.rate = rate;
		for (int cfo = 0; cfo <= 80000; cfo += 40000) {
			printf("%s, offset %2d kHz: received of 100 at SNR(1 MHz)", rate == 0 ? "1M" : rate == 1 ? "2M" : "250k", cfo / 1000);
			for (int snr = 10; snr <= 25; snr += 3) {
				int ok = 0;
				for (int t = 0; t < 100; t++) {
					for (int i = 0; i < 32; i++) data[i] = rand();
					const size_t nb = nrf_build(&c, c.addr[0], t & 3, 0, data, 32, bits);
					ok += fly(&c, bits, nb, rate == 1 ? 320000 : 160000, 1, 60, snr, cfo, &d) == 1 && !memcmp(got.data, data, 32);
				}
				printf("  %d dB: %d", snr, ok);
			}
			printf("\n");
		}
	}
	/* BLE */
	if (only < 0) { int ok = 0; c.rate = NRF_1MBPS; c.frame = NRF_FRAME_BLE; c.ble_ch = 37;
	  for (int t = 0; t < 100; t++) { uint8_t pdu[39] = {0x42, 37}; for (int i = 2; i < 39; i++) pdu[i] = rand();
	    const size_t nb = ble_build(37, pdu, 39, bits); ok += fly(&c, bits, nb, 250000, 1, 60, 22, 30000, &d) == 1 && got.len == 39 && !memcmp(got.data, pdu, 39); }
	  printf("BLE: %d of 100, offset read as %d Hz (30000)\n", ok, (int)got.cfo_hz); if (ok < 95) fail++; }
	printf(fail ? "FAILED\n" : "PASSED\n");
	return fail != 0;
}
