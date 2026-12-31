/* SPDX-License-Identifier: MIT */
/* Manchester FSK frames of random content with noise and a carrier offset: the receiver has to return them bit by bit, and nothing out of noise. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "nrf_phy.h"

static double uni(void) { return (rand() + 1.0) / (RAND_MAX + 2.0); }
static double gauss(void) { return sqrt(-2 * log(uni())) * cos(2 * M_PI * uni()); }
static int16_t __attribute__((aligned(16))) iq[2 * 16];
static struct nrf_demod d;
static struct nrf_man r;
static int frames, right, wrong_bits, false_ones, quality;
static uint8_t want[20]; static int want_n;

static void feed(double i, double q, double noise)
{
	static int k;
	iq[2 * k] = (int16_t)lrint(q + noise * gauss()); iq[2 * k + 1] = (int16_t)lrint(i + noise * gauss());
	if (++k < 16) return;
	k = 0;
	(void)nrf_demod_hot(&d, iq, 16);
	while (nrf_demod_man(&d, &r, 60)) {
		if (!want_n) { false_ones += r.quality >= 50; continue; }
		int bad = 0;
		for (int b = 0; b < want_n; b++) bad += b >= r.n || ((r.bits[b / 8] ^ want[b / 8]) >> (7 - b % 8) & 1);
		frames++; right += !bad; wrong_bits += bad; quality += r.quality;
	}
}

int main(void)
{
	const struct nrf_cfg c = {.rate = NRF_2MBPS, .aw = 5, .crc = 2, .pipes = 1, .addr = {{0xe7, 0xe7, 0xe7, 0xe7, 0xe7}}};
	int failed = 0;
	for (int dev = 160000; dev <= 500000; dev += 170000) for (int off = -100000; off <= 100000; off += 100000) for (int snr = 8; snr <= 20; snr += 6) {
		const double amp = 400, noise = amp / pow(10, snr / 20.0) / sqrt(2);
		double ph = 0;
		nrf_demod_init(&d, &c); memset(&r, 0, sizeof(r)); r.sync = 0xa304; r.sync_bits = 16;
		frames = right = wrong_bits = quality = 0;
		for (int t = 0; t < 100; t++) {
			want_n = 120; want[0] = 0xa3; want[1] = 0x04;
			for (int i = 2; i < 20; i++) want[i] = (uint8_t)(rand() >> 4);
			const int gap = 600 + rand() % 97;
			for (int i = 0; i < gap; i++) feed(0, 0, 4);
			double f = 0;
			for (int s = -64; s < want_n * 16; s++) {   /* a steady tone first, then the frame; the edges rounded as by a filter */
				const int b = s < 0 ? 1 : (want[s / 128] >> (7 - s / 16 % 8) & 1) ^ (s % 16 >= 8);
				f += ((b ? dev : -dev) - f) * 0.5;
				ph += 2 * M_PI * (f + off) / 4e6;
				feed(amp * cos(ph), amp * sin(ph), noise);
			}
			for (int i = 0; i < 400; i++) feed(0, 0, 4);
		}
		const int need = snr >= 14 ? 99 : 80;
		printf("deviation %3d kHz, offset %4d kHz, SNR %2d dB: %3d frames, %3d right, %d wrong bits, quality %d%s\n", dev / 1000, off / 1000, snr, frames, right, wrong_bits, frames ? quality / frames : 0, right < need ? "  BAD" : "");
		failed += right < need;
	}
	want_n = 0; nrf_demod_init(&d, &c); memset(&r, 0, sizeof(r)); r.sync = 0xa304; r.sync_bits = 16;
	for (int i = 0; i < 4000000; i++) feed(0, 0, 200);
	printf("one second of loud noise: %d frames with quality >= 50\n", false_ones);
	failed += false_ones > 0;
	printf(failed ? "FAILED\n" : "PASSED\n");
	return failed != 0;
}
