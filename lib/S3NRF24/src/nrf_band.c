/* SPDX-License-Identifier: MIT */
#include "nrf_band.h"
#include <math.h>
#include <stdbool.h>
#include <string.h>

#define N NRF_BAND_FFT
#define OVER_NOISE 12.0f   /* dB over the mean noise: noise alone gets there once in ten million looks */
#define FULL 480           /* the ADC's end is 511 */
#define OVERLOADED 12.0f   /* dB: with the ADC at its end the signal is smeared over the band; only what is this near to the strongest is real */
#define UNDER_TOP 28.0f    /* dB: what is this far below the strongest signal of the moment may be its image or its skirt */

static float window[N], co[N / 2], si[N / 2];
static uint8_t turned[N];

static void prepare(void)
{
	if (window[N / 2] > 0) return;
	for (uint32_t i = 0; i < N; i++) {
		uint32_t r = 0;
		for (uint32_t k = 1, v = i; k < N; k <<= 1, v >>= 1) r = r << 1 | (v & 1);
		turned[i] = (uint8_t)r;
		window[i] = 0.5f - 0.5f * cosf(((float)i + 0.5f) * 6.2831853f / N);
	}
	for (uint32_t i = 0; i < N / 2; i++) { co[i] = cosf((float)i * 6.2831853f / N); si[i] = -sinf((float)i * 6.2831853f / N); }
}

static void fft(float *re, float *im)
{
	for (uint32_t half = 1, step = N / 2; half < N; half <<= 1, step >>= 1)
		for (uint32_t k = 0; k < half; k++) {
			const float c = co[k * step], s = si[k * step];
			for (uint32_t a = k; a < N; a += 2 * half) {
				const uint32_t b = a + half;
				const float x = re[b] * c - im[b] * s, y = re[b] * s + im[b] * c;
				re[b] = re[a] - x; im[b] = im[a] - y;
				re[a] += x; im[a] += y;
			}
		}
}

static float db_of(float p) { return 10 * log10f(p + 1e-12f); }

void nrf_band_add(struct nrf_band *b, int centre, const uint32_t *w, uint32_t n)
{
	int32_t mi = 0, mq = 0;

	prepare();
	n -= n % N;
	if (!n) return;
	for (uint32_t i = 0; i < n; i++) { mq += (int32_t)(w[i] << 22) >> 22; mi += (int32_t)(w[i] << 12) >> 22; }
	bool before = false;
	const float oi = (float)mi / (float)n, oq = (float)mq / (float)n;      /* the LO's leak */
	for (uint32_t at = 0; at < n; at += N) {
		float re[N], im[N], p[2 * NRF_BAND_HALF + 1], most = 0;
		bool clip = false;
		for (uint32_t i = 0; i < N; i++) {
			const int32_t q = (int32_t)(w[at + i] << 22) >> 22, v = (int32_t)(w[at + i] << 12) >> 22;
			clip |= q > FULL || q < -FULL || v > FULL || v < -FULL;
			re[turned[i]] = ((float)v - oi) * window[i];
			im[turned[i]] = ((float)q - oq) * window[i];
		}
		fft(re, im);
		for (int d = -NRF_BAND_HALF; d <= NRF_BAND_HALF; d++) {        /* between the two bins next to it */
			const float x = (float)d * 1.6f + N, lo = floorf(x), part = x - lo;
			const uint32_t k = (uint32_t)lo % N, l = (k + 1) % N;
			const float v = ((re[k] * re[k] + im[k] * im[k]) * (1 - part) + (re[l] * re[l] + im[l] * im[l]) * part) / (512.0f * 512.0f * N * N / 4);
			p[d + NRF_BAND_HALF] = v;
		}
		for (uint32_t k = 2; k < N - 1; k++) {  /* the whole capture, +-40 MHz: a strong neighbour disturbs from outside the window too */
			const float v = (re[k] * re[k] + im[k] * im[k]) / (512.0f * 512.0f * N * N / 4);
			if (v > most) most = v;
		}
		p[NRF_BAND_HALF] = (p[NRF_BAND_HALF - 1] + p[NRF_BAND_HALF + 1]) / 2;
		b->looks++;
		b->clipped += clip;
		const bool over = clip || before;      /* the receiver needs a moment to recover */
		const float under = db_of(most) - (over ? OVERLOADED : UNDER_TOP);
		before = clip;
		for (int d = -NRF_BAND_HALF; d < NRF_BAND_HALF; d++) {
			const int ch = centre + d;
			if (ch < 0 || ch >= (int)NRF_BAND_CH) continue;
			const float v = db_of(p[d + NRF_BAND_HALF]);
			const int h = (int)(v + 120);
			b->hist[h < 0 ? 0 : h > 119 ? 119 : h]++;
			if (b->floor == 0) continue;
			const bool some = v >= b->floor + OVER_NOISE, is = some && v >= under;
			if ((over || some) && !is) continue;   /* cannot be told: neither busy nor free */
			b->seen[ch]++;
			if (!is) continue;
			b->busy[ch]++;
			if (b->top[ch] == 0 || v > b->top[ch]) b->top[ch] = v;
		}
	}
}

void nrf_band_set_floor(struct nrf_band *b)
{
	uint32_t all = 0, sum = 0;
	int i = 0;

	for (int k = 0; k < 120; k++) all += b->hist[k];
	if (!all) return;
	for (; i < 119 && (sum += b->hist[i]) < all / 4; i++) {
	}
	nrf_band_clear(b);
	b->floor = (float)i - 119.5f + 5.4f;   /* a quarter of noise lies 5.4 dB below its mean */
}

void nrf_band_clear(struct nrf_band *b)
{
	const float f = b->floor;
	memset(b, 0, sizeof(*b));
	b->floor = f;
}

void nrf_band_merge(struct nrf_band *to, const struct nrf_band *from)
{
	for (uint32_t i = 0; i < NRF_BAND_CH; i++) {
		to->seen[i] += from->seen[i];
		to->busy[i] += from->busy[i];
		if (from->top[i] != 0 && (to->top[i] == 0 || from->top[i] > to->top[i])) to->top[i] = from->top[i];
	}
	for (uint32_t i = 0; i < 120; i++) to->hist[i] += from->hist[i];
	to->looks += from->looks;
	to->clipped += from->clipped;
	to->floor = from->floor;
}

float nrf_band_share(const struct nrf_band *b, int from, int to)
{
	float sum = 0;
	int n = 0;

	for (int i = from < 0 ? 0 : from; i <= to && i < (int)NRF_BAND_CH; i++)
		if (b->seen[i]) { sum += (float)b->busy[i] / (float)b->seen[i]; n++; }
	return n ? sum / (float)n : 0;
}

int nrf_band_quiet(const struct nrf_band *b, int width, const int *not_near, int n, int apart)
{
	int best = -1;
	float least = 1e9f;

	for (int ch = width; ch + width <= 83; ch++) {
		bool near = !b->seen[ch];
		for (int i = 0; i < n; i++) near |= ch - not_near[i] < apart && not_near[i] - ch < apart;
		if (near) continue;
		/* its own MHz count in full; the next few a little: hoppers and Wi-Fi do not end sharply */
		const float v = nrf_band_share(b, ch - width, ch + width) + 0.25f * nrf_band_share(b, ch - width - 3, ch + width + 3);
		if (v < least) { least = v; best = ch; }
	}
	return best;
}

float nrf_band_wifi(const struct nrf_band *b, int c) { return nrf_band_share(b, 7 + 5 * c - 9, 7 + 5 * c + 9); }
