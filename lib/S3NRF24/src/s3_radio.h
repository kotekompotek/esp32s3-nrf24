/* SPDX-License-Identifier: MIT */
/* The ESP32-S3's 2.4 GHz radio as a raw transceiver: a gapless receive stream at 16 MS/s served from an interrupt, and bursts at 40 MS/s
 * that start at a given CPU cycle. One user at a time; the calls are not reentrant. Everything returns 0 or a negative errno:
 * -ENODEV not open, -EBUSY a stream runs, -EAGAIN s3r_tune() first, -EPERM the front end is in the other mode, -EINVAL argument, -EIO the hardware did not answer.
 * Cycles are the calling core's CCOUNT: call from tasks that are pinned to a core. CPU at 240 MHz, no frequency scaling. The memory
 * 0x3fcc0000..0x3fce0000 is taken from the heap; link with s3_radio.ld, which checks that the program does not reach into it. */
#ifndef S3_RADIO_H_
#define S3_RADIO_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define S3R_RUN 1024u                  /* samples per call of the stream's function: 64 us */
#define S3R_LATE 1024u                 /* samples the interrupt may come late before anything is lost */
#define S3R_TX_MAX 16383u              /* words per burst */
#define S3R_CYCLES_RX 15u              /* CPU cycles per received sample */
#define S3R_CYCLES_TX 6u

/* -ENOTSUP: not at 240 MHz; -ENOMEM: the program reaches into the sample memory.
 * own_power: true: nobody else runs the radio, switch it on. false: the Wi-Fi or Bluetooth driver has it on. xtal_ppb: the crystal's error. */
/* The radio starts out suspended: s3r_resume() switches it on. */
int s3r_open(bool own_power, int32_t xtal_ppb);
int s3r_set_xtal_ppb(int32_t ppb);    /* change the crystal correction after open; retune to apply. -EBUSY while a stream runs */
void s3r_close(void);
/* Between the two the radio is somebody else's, and off if it was ours to power. Settings and calibrations stay. Not during a stream. */
void s3r_suspend(void);
void s3r_resume(void);
/* Forget what is known of the front end: somebody else has used the radio in between. The next s3r_rx_mode() sets everything again. */
void s3r_dirty(void);
/* Back to what a driver expects: automatic gain, the filter registers as found by the first s3r_rx_mode() after s3r_dirty(), nothing forced. */
void s3r_release(void);

int s3r_tune(uint32_t mhz);            /* 2300..2600; quick from the second time on. Then s3r_rx_mode() or s3r_tx_mode(). -ERANGE: the VCO does not get there */
int s3r_set_rx_gain(int index);        /* -1: automatic; limited to the last index of the gain table */
int s3r_set_rx_filter(int code);       /* 0..63, -1: as found */
int s3r_set_tx_step(int step);         /* 0..17 */

int s3r_rx_mode(void);                 /* front end to receive. The settling time goes by afterwards: whatever needs it waits for it. */
int s3r_tx_mode(void);                 /* front end to transmit; in IRAM and quick, but for the first call after s3r_dirty() */
void s3r_settled(void);                /* waits for the rest of it */

/* The stream. fn runs in the interrupt, on the core that called s3r_stream_start(): n samples in one or two pieces (n = na + nb), the first of them
 * is sample number `first` since the start (32 bit, wraps). The pieces are only valid during the call. last: the stream has ended with this call.
 * Neither fn nor what it uses may be in flash. Needs s3r_rx_mode(). The first start on a core installs the interrupt (slow, not from IRAM), and the
 * first one after an overrun, a capture, a burst or s3r_bank() prepares some of the memory (~10 us) and leaves the rest to the first
 * interrupts; others take a few us. */
typedef void (*s3r_run_fn)(void *user, uint32_t first, const uint32_t *a, uint32_t na, const uint32_t *b, uint32_t nb, bool last);
int s3r_stream_start(s3r_run_fn fn, void *user);
/* The CPU cycle (CCOUNT of the stream's core) at which sample number n was taken. */
uint32_t s3r_stream_cycle(uint32_t n);
/* End the stream as soon as sample n is in memory; the call with last = true then comes for the rest. From the interrupt or either core, also when n is already past.
 * The last request counts. From the other core it goes through that core's level 4 IPC interrupt (esp_ipc_isr_call()). */
void s3r_stream_stop_at(uint32_t n);
/* End it now, from a task; returns when it has ended. The last call may be left out. No-op without a stream. */
void s3r_stream_stop(void);
bool s3r_streaming(void);              /* true until the last call of fn is over */
/* Samples were lost (the interrupt came later than S3R_LATE): the stream has ended by itself, after a last call with n = 0. Counts them. */
uint32_t s3r_stream_overruns(void);
/* The longest delay of the interrupt behind its time, in cycles, since the last call. Run ends only, not stops. */
uint32_t s3r_stream_worst_late(void);

/* The burst memory is the stream's: bank 0 or 1, 16384 words, 16-byte aligned, to be filled while no stream runs (NULL: one does). Ask again after
 * every stream before writing: the next one has to know. */
uint32_t *s3r_bank(int i);
static inline uint32_t s3r_tx_word(int i, int q) { return ((uint32_t)i & 0x3ffu) | ((uint32_t)q & 0x3ffu) << 10; }
/* In transmit mode: words 0..n - 1 of bank 0, n = 32..S3R_TX_MAX, the first leaves at CPU cycle `at`. Returns when the burst is over (20 us
 * after the start at the earliest). -ETIME: `at` was past, before the front end had settled or less than 1 us ahead, nothing sent. Interrupts of
 * this core are masked only from shortly before `at` to the start. */
int s3r_burst(uint32_t n, uint32_t at);
/* A burst of any length in pieces of S3R_PIECE words, the last one shorter. refill(user, words, from, n) writes words from .. from + n - 1 of it; it is
 * called in the task with interrupts on, for piece 0 before the start and for each of the others while the one before it plays (408 us). 0.47 us of
 * silence between the pieces; the interrupts are masked for 10 us before each of them. A last piece below 32 words is filled up with zeros. `at`: the
 * start, or later if the first piece is not ready by then. -EIO: refill or the interrupt came too late, the burst was cut short. The first call on a
 * core installs the interrupt (slow). */
#define S3R_PIECE 16320u
typedef void (*s3r_refill_fn)(void *user, uint32_t *words, uint32_t from, uint32_t n);
int s3r_burst_long(uint32_t total, uint32_t at, s3r_refill_fn refill, void *user);

/* One-shot capture without the interrupt: *words valid until the next call of anything here. rate_mhz: 16, 40 or 80; count 64..16383.
 * Needs s3r_rx_mode(). The words are in bank 1. */
int s3r_capture(int rate_mhz, uint32_t count, const uint32_t **words);

#ifdef __cplusplus
}
#endif
#endif
