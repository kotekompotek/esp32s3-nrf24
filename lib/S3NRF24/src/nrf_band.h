/* SPDX-License-Identifier: MIT */
/* How much of the time each MHz of the band is in use, from short captures. Plain C, no hardware: also runs in test_host/. */
#ifndef NRF_BAND_H_
#define NRF_BAND_H_
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define NRF_BAND_CH 126u
#define NRF_BAND_FFT 128u        /* at 80 MS/s: 1.6 us, 0.625 MHz a bin */
#define NRF_BAND_HALF 14         /* MHz used on either side of the LO */

struct nrf_band {
	uint32_t seen[NRF_BAND_CH], busy[NRF_BAND_CH];   /* looks that could tell, and those that found a signal */
	float top[NRF_BAND_CH];      /* the strongest, dB below full scale */
	uint32_t hist[120];          /* all looks by level, 1 dB steps from -120 dB */
	uint32_t looks, clipped;     /* transforms, and those with the ADC at its end */
	float floor;                 /* mean noise in a bin, dB; 0: not known yet, nothing is counted */
};

/* One capture at 80 MS/s, raw words as from s3r_capture(), with the LO at 2400 + centre MHz. */
void nrf_band_add(struct nrf_band *b, int centre, const uint32_t *w, uint32_t n);
/* Takes the noise level from what has been seen, and starts to count (again). */
void nrf_band_set_floor(struct nrf_band *b);
void nrf_band_clear(struct nrf_band *b);                 /* keeps the floor */
void nrf_band_merge(struct nrf_band *to, const struct nrf_band *from);
float nrf_band_share(const struct nrf_band *b, int from, int to);   /* 0..1, the mean of these channels */
/* The quietest nRF24 channel, width MHz wide (1; 2 at 2 Mbit/s), that stays inside 2400-2483.5 MHz and `apart` or more from the n in not[]. -1: none */
int nrf_band_quiet(const struct nrf_band *b, int width, const int *not_near, int n, int apart);
float nrf_band_wifi(const struct nrf_band *b, int wifi_channel);    /* the share over a 20 MHz Wi-Fi channel, 1..13 */

#ifdef __cplusplus
}
#endif
#endif
