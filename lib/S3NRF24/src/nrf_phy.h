/* SPDX-License-Identifier: MIT */
/* nRF24L01+ physical layer in software: (Enhanced) ShockBurst framing, GFSK modulator, streaming demodulator.
 * Plain C, no hardware: the same code runs on the ESP32-S3 and in test_host/. */
#ifndef NRF_PHY_H_
#define NRF_PHY_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef ESP_PLATFORM
#include "esp_attr.h"
#define NRF_HOT IRAM_ATTR __attribute__((noinline, optimize("O3")))
#define NRF_FAST IRAM_ATTR __attribute__((optimize("O2")))   /* on the way to the ACK: a miss in the flash cache costs a microsecond */
#define NRF_CONST DRAM_ATTR
#else
#define NRF_HOT
#define NRF_FAST
#define NRF_CONST
#endif

#define NRF_IF_MHZ 4            /* the LO stands this far beside the channel, so its DC leak stays out of the signal */
#define NRF_TX_HZ 40000000u     /* DAC rate */
#define NRF_RX_HZ 16000000u     /* ADC rate; the demodulator works at a quarter of it */
#define NRF_BITS_MAX 400        /* longest frame: BLE advert 376, nRF24 32-byte payload 329 */
#define NRF_PIPES 6

enum nrf_rate { NRF_1MBPS = 0, NRF_2MBPS = 1, NRF_250KBPS = 2 };
enum nrf_frame { NRF_FRAME_ESB = 0, /* 9-bit packet control field */ NRF_FRAME_SB = 1, /* plain: EN_AA = 0 */ NRF_FRAME_BLE = 2 };

struct nrf_cfg {
	enum nrf_rate rate;
	enum nrf_frame frame;
	uint8_t aw;                  /* address width 3..5 */
	uint8_t crc;                 /* CRC bytes 0..2 */
	uint8_t dpl;                 /* pipes with the payload length in the control field, bit mask */
	uint8_t plen[NRF_PIPES];     /* static payload length per pipe */
	uint8_t pipes;               /* enabled pipes, bit mask */
	uint8_t addr[NRF_PIPES][5];  /* as in the registers: [0] is the LSByte, sent last */
	uint8_t ble_ch;              /* BLE channel index (37..39) for the whitening */
	bool any;                    /* raw capture: aw 4, pipe 1 only, plain frame, no CRC. The address's LSByte may be anything and comes as data[0] */
};

struct nrf_pkt {
	uint8_t pipe, len, pid;
	bool no_ack;
	uint8_t data[40];
	int32_t cfo_hz;              /* the sender's carrier minus ours */
	uint32_t amp;                /* mean amplitude at the ADC, LSB */
	uint32_t end;                /* sample after the last bit (4 MS/s; 1 MS/s at 250 kbit/s) */
};

/* Frames, one bit per byte, in the order on the air. Return the number of bits. */
size_t nrf_build(const struct nrf_cfg *c, const uint8_t *addr, uint8_t pid, bool no_ack, const uint8_t *data, uint8_t len, uint8_t *bits);
size_t ble_build(uint8_t ch, const uint8_t *pdu, uint8_t len, uint8_t *bits); /* pdu: 2 header bytes + payload */

/* Modulator: words for the DAC (I in 9:0, Q in 19:10) at 40 MS/s. if_mhz: where the signal lies beside the LO. A bit's curve only depends on
 * the bits next to it: eight of them, turned to where the phase has got. */
struct nrf_mod {
	int16_t __attribute__((aligned(16))) curve[8][160][2]; /* by (previous, this, next bit): I, Q from phase 0 on, 64 x the amplitude */
	int16_t unit[1024][2];       /* one turn, amplitude 16384 */
	uint32_t turn[8];            /* the phase a bit adds */
	uint32_t sps;
	bool have_unit;
};
/* m: zeroed before the first call; 16-byte aligned */
void nrf_mod_init(struct nrf_mod *m, enum nrf_rate rate, uint32_t dev_hz, int if_mhz, int amplitude);
/* The phase steps (2^32: one turn) at sample i of a bit, for the eight cases. */
void nrf_mod_steps(enum nrf_rate rate, uint32_t dev_hz, int if_mhz, uint32_t i, int32_t step[8]);
/* The frame's samples, whole bits: count of them from bit `from` on; *phase carries on from one piece to the next, from 0. out: 16-byte aligned. */
void nrf_modulate_part(const struct nrf_mod *m, const uint8_t *bits, size_t n, size_t from, size_t count, uint32_t *phase, uint32_t *out);
size_t nrf_modulate(const struct nrf_mod *m, const uint8_t *bits, size_t n, uint32_t *out, size_t max); /* all; 0: more than max */
void nrf_turn_c(const int16_t *curve, uint32_t *out, size_t vectors, const int16_t *k);   /* what nrf_pie_turn() does */

/* Front end: raw words (Q in 9:0, I in 19:10) at 16 MS/s to samples at 4 MS/s around the channel: fs/4 shift and a sum of four,
 * whose zeros lie on the LO leak and on the image. */
struct nrf_front {
	uint32_t __attribute__((aligned(16))) held[40];
	int16_t __attribute__((aligned(16))) sums[16];   /* the vector version's memory */
	uint32_t n_held;
	int32_t x1, y1, x2, y2;
	enum nrf_rate rate;          /* as the demodulator's */
	bool low_side;               /* the signal lies 4 MHz above the LO (LO on the low side) */
};
size_t nrf_front_run(struct nrf_front *f, const uint32_t *w, size_t n, int16_t *iq); /* returns pairs (Q, I) written; iq: 16-byte aligned */
size_t nrf_front_c(struct nrf_front *f, const uint32_t *w, size_t n, int16_t *iq);   /* the same without the vector unit */

/* Back end. Two halves which may run on two cores: nrf_demod_hot() makes soft bits and looks for addresses all the time,
 * nrf_demod_frame() reads the frame behind a hit out of the ring of soft bits. */
#define NRF_RING 4096u
#define NRF_HITS 8u
struct nrf_hit { uint32_t at, word; };   /* sample of the sync word's last bit */
struct nrf_phase { int32_t i, q, m1, m2; uint32_t reg; };
struct nrf_demod {
	struct nrf_cfg cfg;
	/* the hot half's */
	int32_t x1, y1, d1, d2, si, sq;
	struct nrf_phase phase[4];
	uint32_t sn, next_hit;
	uint32_t sps, mask, sync[2];     /* the first 32 address bits: pipe 0, pipes 1-5 */
	bool use[2];
	uint16_t peak;                   /* largest level since the start */
	volatile uint32_t n;             /* samples done */
	volatile uint32_t hits;          /* hits written */
	struct nrf_hit hit[NRF_HITS];
	uint16_t amp[NRF_RING / 16];
	int32_t m[NRF_RING];             /* soft bits */
	/* the frame half's */
	uint32_t done, best, word, need, after;
	int32_t thr;
	float swing;                     /* level of a bit between equal ones */
	uint8_t group;
	bool locked;
	uint32_t good, bad;
	uint32_t got, checked, crc;      /* bits read so far, and how far the CRC is */
	uint8_t bits[32 + NRF_BITS_MAX];
	uint8_t early_pipe, early_pid;
	bool answer;
	/* the control field of a frame that wants an ACK is in, the CRC not yet: time to prepare (may be NULL). end: the sample at which the
	 * sender stops. Bluetooth: pipe 0, pid the PDU's type. */
	void (*early)(void *user, uint8_t pipe, uint8_t pid, uint32_t end);
	void (*weak)(void *user);        /* the plain reading failed, the thorough one begins: too slow for an ACK (may be NULL) */
};
typedef void (*nrf_pkt_fn_t)(void *user, const struct nrf_pkt *p);
void nrf_demod_init(struct nrf_demod *d, const struct nrf_cfg *cfg);
/* True: a new hit. */
bool nrf_demod_hot(struct nrf_demod *d, const int16_t *iq, size_t n);
/* n samples (a multiple of 4) were not worth looking at. */
static inline void nrf_demod_skip(struct nrf_demod *d, uint32_t n) { d->n += d->cfg.rate == NRF_250KBPS ? n / 4 : n; }
/* Instead of it for the last samples of a frame that nrf_demod_frame() is reading: no search, a quarter of the time. From
 * then on only this, until nrf_demod_init(): the search has lost its thread. */
void nrf_demod_tail(struct nrf_demod *d, const int16_t *iq, size_t n);
/* Works on the oldest hit. False: nothing (more) to do until new samples have come. */
bool nrf_demod_frame(struct nrf_demod *d, nrf_pkt_fn_t fn, void *user);
/* Both, for one thread. */
void nrf_demod_run(struct nrf_demod *d, const int16_t *iq, size_t n, nrf_pkt_fn_t fn, void *user);

/* Any transmission louder than thr (in units of peak), whatever its framing: its bits, cut out of the ring. Zeroed before the first call;
 * to be called more often than every half ring. True: one more. A steady level (low close to high) tells FSK from Wi-Fi. */
struct nrf_burst {
	uint32_t at, from;           /* the next sample to look at; where the burst began */
	uint16_t low, high, last;    /* its levels, without the edges */
	bool in, late;
	uint16_t n;                  /* bits, a few from before the start and behind the end among them */
	uint8_t bits[128];           /* MSB first */
};
bool nrf_demod_burst(const struct nrf_demod *d, struct nrf_burst *b, uint16_t thr);

/* Manchester-coded FSK with a known start, as toy remotes use: a bit is 16 samples at 4 MS/s (250 kbit/s), 1 = high then low. To be used
 * with cfg.rate = NRF_2MBPS, whose soft bits follow the frequency closely. Zeroed but for sync and sync_bits before the first call; to be called
 * more often than every half ring. True: one more frame. */
#define NRF_MAN_BITS 160u
struct nrf_man {
	uint32_t sync;               /* the first bits of the frame, the last one in bit 0 */
	uint8_t sync_bits;           /* 8..32 */
	uint32_t at, reg[16], end;   /* the search; the last sample of the start */
	int64_t d;
	uint32_t run;
	bool hit;
	uint32_t amp, sum;           /* the frame so far, read as it comes: the ring is short */
	uint16_t level;              /* mean, in units of peak */
	uint8_t quality;             /* percent: about 100 for a clean signal, 25 for noise */
	uint8_t weak;                /* bits hard to tell, each judged by itself: the level may change within a frame */
	uint16_t n;                  /* bits, the start among them */
	uint8_t bits[NRF_MAN_BITS / 8], unsure[NRF_MAN_BITS / 8];   /* MSB first */
};
bool nrf_demod_man(const struct nrf_demod *d, struct nrf_man *r, uint16_t thr);

uint16_t nrf_crc_bits(const uint8_t *bits, size_t n, uint8_t bytes);

#ifdef __cplusplus
}
#endif
#endif
