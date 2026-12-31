/* SPDX-License-Identifier: MIT */
/* The nRF24 PHY on the ESP32-S3's own radio. */
#ifndef NRF_RADIO_H_
#define NRF_RADIO_H_

#include "nrf_band.h"
#include "nrf_phy.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef NRF_RX_GAIN
#define NRF_RX_GAIN 50                 /* index into the radio's gain table */
#endif

struct nrf_stats {
	uint32_t runs, loud_runs, busy_runs;        /* of 64 us; those with more than noise; those the demodulator got */
	uint32_t stream_errors, last_error, overruns;
	uint32_t syncs, good, bad;
	uint32_t tx, acks_sent, acks_in_time, acks_late, acks_heard;
	uint32_t turn_us, turn_min_us, turn_max_us; /* a packet's end to our ACK's first sample */
	uint32_t rx_turn_us;                        /* our frame's end to the receiver being on */
	uint32_t run_cyc;                           /* worst cycles per run */
	uint32_t gap_cyc;                           /* nrf_radio_exchange(): from our frame's end to the answer's end */
	int32_t stop_us, verdict_us;                /* of the last ACK, after the packet's end: receiver stopped, CRC good */
	uint32_t turn_cost_us;                      /* its switch to sending */
	float floor;                                /* the noise, mean power per sample, LSB^2 */
	uint64_t all_cyc, samples;                  /* sums: core 1's load is all_cyc / (15 samples) */
};

/* A good packet; returns -1 or the length of the ACK's payload in ack[]. On the frame task. */
#define NRF_RADIO_ANSWER -2   /* or this: send what nrf_radio_answer() has laid ready */
typedef int (*nrf_radio_rx_fn_t)(void *user, const struct nrf_pkt *p, uint8_t ack[32]);
/* What the ACK on that pipe would carry now: -1 none, else the length. */
typedef int (*nrf_radio_peek_fn_t)(void *user, uint8_t pipe, uint8_t ack[32]);

/* xtal_ppb: the crystal's error. 0 or a negative errno. */
int nrf_radio_init(int32_t xtal_ppb);
/* Change the crystal correction after init (stop listening first). 0 or a negative errno. */
int nrf_radio_set_xtal_ppb(int32_t ppb);
void nrf_radio_on_receive(nrf_radio_rx_fn_t fn, nrf_radio_peek_fn_t peek, void *user);
int nrf_radio_channel(uint8_t ch);     /* 2400 + ch MHz, 0..125. With NRF_TX_ISM_ONLY defined sending is for 1..82 only */
int nrf_radio_rx_gain(int index);
int nrf_radio_tx_power(int step);      /* 0 (weakest) .. 10 (about 0 dBm by the vendor's table, not measured) */
/* A bounded in-band continuous carrier on 2400 + ch MHz (ch 1..82) for ms (capped at 5000) at the current tx power, for bench measurement or
 * crystal calibration with an external reference. Stops by itself. Not the nRF24 const-carrier/jammer. 0 or a negative errno (-EPERM out of band). */
int nrf_radio_test_tone(uint8_t ch, uint32_t ms);
int nrf_radio_listen(const struct nrf_cfg *cfg);
void nrf_radio_stop(void);
/* One frame; want_ack: then listens for the acknowledgement. 0 done, 1 no ACK, -EPERM: channel outside the band, -EBUSY: Wi-Fi or Bluetooth has
 * the radio. */
int nrf_radio_send(const struct nrf_cfg *cfg, const uint8_t *addr, uint8_t pid, bool no_ack, const uint8_t *data, uint8_t len, bool want_ack, struct nrf_pkt *ack);
int nrf_radio_send_bits(enum nrf_rate rate, uint32_t dev_hz, const uint8_t *bits, size_t n);
/* The same, then listens listen_us for one frame of rx: 0 heard, 1 not. */
int nrf_radio_exchange(uint32_t dev_hz, const uint8_t *bits, size_t n, const struct nrf_cfg *rx, uint32_t listen_us, struct nrf_pkt *answer);
/* Lays a frame ready while listening (the listener is to be running): it goes out after_us behind a packet for which the receive
 * function returns NRF_RADIO_ANSWER. */
int nrf_radio_answer(uint32_t dev_hz, const uint8_t *bits, size_t n, uint32_t after_us);
uint32_t nrf_radio_heard_us(void);     /* grows while the receiver runs */
uint16_t nrf_radio_peak(void);         /* largest level since nrf_radio_listen(), LSB at the ADC */
int nrf_radio_spectrum(float db[126], int passes);   /* 1 MHz steps from 2400 MHz, dB below full scale */
/* Adds about ms of looking around to b: 2400..2483 MHz, or with wide up to 2511. If b has no noise level yet, it is taken first. Receive only. */
int nrf_radio_band(struct nrf_band *b, uint32_t ms, bool wide);
/* Occupancy of all 126 channels like the nRF24's RPD; busy[] is kept as a running average between calls. Receive only. */
int nrf_radio_rpd(uint8_t busy[126], uint16_t *rms_out, int floor_lsb);
int nrf_radio_level(float *rms, int *peak);
/* While listening with the squelch off: nrf_demod_burst() on what is being received. thr as nrf_radio_peak(). */
bool nrf_radio_man(struct nrf_man *r, uint16_t thr);   /* Manchester frames; listen at NRF_2MBPS, squelch off, thr in ADC LSB */
bool nrf_radio_burst(struct nrf_burst *b, uint16_t thr);
void nrf_radio_squelch(bool on);        /* off: every sample goes to the demodulator, for tests */
void nrf_radio_stats(struct nrf_stats *s, bool clear);

#ifdef __cplusplus
}
#endif
#endif
