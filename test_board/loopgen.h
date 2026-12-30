/* SPDX-License-Identifier: MIT */
/* A test transmitter inside the chip: the calibration's tone generator, moved in frequency by the CPU as an nRF24 modulates, goes through the
 * radio's internal loopback into the receiver. So the whole receive path (mixer output, filter, ADC, stream, demodulator, protocol) can be
 * tested with real frames on one board and without an antenna. */
#pragma once
#include <Arduino.h>
#include <nrf_phy.h>
int loop_on(int level = 0x10);          /* after the channel is set; again after every transmission. The DC offset it found is in loop_dc */
void loop_off();                        /* the caller then sets a channel or gain again */
extern int16_t loop_dc[2];
/* The bits as a frame, `att` (0..127) in quarter dB below the generator's full level. Interrupts of this core are masked meanwhile. Returns the CCOUNT at the end. */
uint32_t loop_send(enum nrf_rate rate, bool low_side, const uint8_t *bits, size_t n, int att, int offset_steps = 0);
