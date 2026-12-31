/* SPDX-License-Identifier: MIT */
/* The band survey on made-up captures: noise, a Wi-Fi-like block, narrow hops, a strong signal with an I/Q image and an LO leak. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "nrf_band.h"

static double uni(void) { return (rand() + 1.0) / (RAND_MAX + 2.0); }
static double gauss(void) { return sqrt(-2 * log(uni())) * cos(2 * M_PI * uni()); }
#define LEN 1024
static struct nrf_band b;
static int bad;

static uint32_t word(double i, double q)
{
	long a = lrint(i), c = lrint(q);
	a = a > 511 ? 511 : a < -512 ? -512 : a; c = c > 511 ? 511 : c < -512 ? -512 : c;
	return ((uint32_t)c & 0x3ff) | ((uint32_t)a & 0x3ff) << 10;
}

/* f0, f1: from where to where the signal reaches, MHz from 2400; amp 0: none. image: its share on the other side of the LO */
static void capture(int centre, double f0, double f1, double amp, double image)
{
	static uint32_t w[LEN];
	double fr[24], ph[24];
	const int tones = f1 - f0 < 1 ? 1 : 24;
	for (int t = 0; t < tones; t++) { fr[t] = (tones == 1 ? (f0 + f1) / 2 : f0 + (f1 - f0) * (t + .5) / tones) - centre; ph[t] = 2 * M_PI * uni(); }
	for (int k = 0; k < LEN; k++) {
		double i = 20 + 3 * gauss(), q = -15 + 3 * gauss();
		if (amp > 0) for (int t = 0; t < tones; t++) {
			if (fabs(fr[t]) > 38) continue;
			const double a = 2 * M_PI * fr[t] * k / 80 + ph[t], g = amp / sqrt(tones);
			i += g * (1 + image) * cos(a); q += g * (1 - image) * sin(a);
		}
		w[k] = word(i, q);
	}
	nrf_band_add(&b, centre, w, LEN);
}

static void expect(const char *what, double got, double lo, double hi)
{
	const int ok = got >= lo && got <= hi;
	printf("%-52s %7.3f  (%.3f..%.3f)%s\n", what, got, lo, hi, ok ? "" : "  BAD");
	bad += !ok;
}

int main(void)
{
	static const int centre[] = {14, 42, 70};
	for (int r = 0; r < 20; r++) for (int c = 0; c < 3; c++) capture(centre[c], 0, 0, 0, 0);
	nrf_band_set_floor(&b);
	for (int r = 0; r < 400; r++) for (int c = 0; c < 3; c++) capture(centre[c], 0, 0, 0, 0);
	double worst = 0;
	for (int i = 0; i < 84; i++) worst = fmax(worst, nrf_band_share(&b, i, i));
	expect("noise alone, the worst channel", worst, 0, 0.001);

	nrf_band_clear(&b);
	for (int r = 0; r < 2000; r++) {
		const double u = uni(); const int hop = 60 + rand() % 20;
		for (int c = 0; c < 3; c++) {
			if (u < 0.30) capture(centre[c], 28.5, 45.5, 60, 0);           /* Wi-Fi on 7 (2442 is 42): 2437 +- 8.5, 30 % of the time */
			else if (u < 0.50) capture(centre[c], hop, hop, 40, 0);        /* a hopper on 60..79, 20 % */
			else capture(centre[c], 0, 0, 0, 0);
		}
	}
	expect("Wi-Fi block 2430..2444 of 30 %", nrf_band_share(&b, 30, 44), 0.27, 0.33);
	expect("hopper over 60..79, 20 % / 20 channels", nrf_band_share(&b, 60, 79), 0.008, 0.035);
	expect("quiet part 2..24", nrf_band_share(&b, 2, 24), 0, 0.002);
	expect("Wi-Fi channel 6", nrf_band_wifi(&b, 6), 0.25, 0.33);
	expect("Wi-Fi channel 1", nrf_band_wifi(&b, 1), 0, 0.01);
	const int q = nrf_band_quiet(&b, 1, NULL, 0, 0), q2 = nrf_band_quiet(&b, 1, &q, 1, 8);
	expect("quietest channel", q, 1, 24);
	expect("the next one, 8 or more away", abs(q2 - q), 8, 82);

	nrf_band_clear(&b);
	for (int r = 0; r < 300; r++) capture(14, 20, 20, 300, 0.02);              /* strong, image 34 dB down at 8 */
	expect("strong signal at 20", nrf_band_share(&b, 20, 20), 0.99, 1);
	expect("its image at 8", nrf_band_share(&b, 8, 8), 0, 0.01);
	expect("the LO's place, 14", nrf_band_share(&b, 14, 14), 0, 0.01);
	expect("its skirt at 24", nrf_band_share(&b, 24, 24), 0, 0.01);
	nrf_band_clear(&b);
	for (int r = 0; r < 1000; r++) capture(14, 12, 26, r % 5 ? 0 : 900, 0);     /* a near router, far too loud, a fifth of the time */
	expect("overloaded: the signal at 14..24", nrf_band_share(&b, 14, 24), 0.12, 0.21);
	expect("overloaded: nothing at 0..8", nrf_band_share(&b, 0, 8), 0, 0.01);
	nrf_band_clear(&b);
	for (int r = 0; r < 1000; r++) capture(98, 60, 72, r % 5 ? 0 : 900, 0);     /* the same router, outside the window */
	expect("overloaded from outside: nothing at 90..110", nrf_band_share(&b, 90, 110), 0, 0.005);
	printf(bad ? "FAILED\n" : "PASSED\n");
	return bad != 0;
}
