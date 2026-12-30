/* SPDX-License-Identifier: MIT */
/* One radio for nRF24, Wi-Fi and Bluetooth. Their drivers switch it on when they need it and off while they sleep, with esp_phy_enable() and
 * esp_phy_disable(). The linker puts nrf_share.c in front of these two (link.py): whenever a driver wakes up the radio is handed over to
 * it, and while all of them sleep it is ours. */
#ifndef NRF_SHARE_H_
#define NRF_SHARE_H_
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
void nrf_share_init(void (*yield)(void));   /* yield: called when a driver wants the radio; it is to be given up at once */
bool nrf_share_wanted(void);                /* a driver has the radio or waits for it */
bool nrf_share_take(uint32_t ms);           /* the radio for us, switched on; false: not to be had. From one task at a time */
void nrf_share_give(void);                  /* stays on until a driver comes */
struct nrf_share_stats { uint32_t handovers, longest_us; uint64_t away_us; };
void nrf_share_stats(struct nrf_share_stats *s);
#ifdef __cplusplus
}
#endif
#endif
