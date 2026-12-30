/* SPDX-License-Identifier: MIT */
/* The receiver's squelch: is there anything in these samples but noise? It looks at every second group of four samples and costs
 * a twentieth of what the demodulator does, so most of the time the CPU is free. */
#ifndef NRF_GATE_H_
#define NRF_GATE_H_
#include "nrf_phy.h"
#ifdef __cplusplus
extern "C" {
#endif

struct nrf_gate {
	uint32_t floor;              /* the noise: power of 64 samples, times 16; 0: not known yet */
	uint32_t keep;               /* runs for which a loud band must not pass for noise: there are frames in it */
	uint32_t learn;              /* runs measured while the floor is not known */
	uint8_t shift;               /* open above floor * (1 + 1 / 2^shift) in a block of 8 us ... */
	uint8_t shift_all;           /* ... or this over the whole run */
};
void nrf_gate_init(struct nrf_gate *g, enum nrf_rate rate);
/* One run of raw samples in one or two pieces. True: more than noise. */
bool nrf_gate_run(struct nrf_gate *g, const uint32_t *a, size_t na, const uint32_t *b, size_t nb);
static inline void nrf_gate_frame(struct nrf_gate *g) { g->keep = 800; }     /* an address was found: 50 ms */
/* Is anything in the front end's output (n pairs from iq on, made of the raw samples from w on) that is narrow enough for an nRF24? Wi-Fi is
 * loud in 20 MHz and has little of it in the channel. */
bool nrf_gate_narrow(const struct nrf_gate *g, enum nrf_rate rate, const uint32_t *w, const int16_t *iq, size_t n);
uint32_t nrf_gate_power(const uint32_t *w, size_t vectors);  /* of every second vector of four words; w 16-byte aligned */

#ifdef __cplusplus
}
#endif
#endif
