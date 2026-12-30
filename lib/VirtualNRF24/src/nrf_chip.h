/* SPDX-License-Identifier: MIT */
/* A virtual nRF24L01+: SPI commands, registers, FIFOs, CE and IRQ as in the product specification. The radio is behind
 * struct nrf_air, so the chip runs on the ESP32-S3's radio and in the host tests alike. */
#ifndef NRF_CHIP_H_
#define NRF_CHIP_H_

#include "nrf_phy.h"

#ifdef __cplusplus
extern "C" {
#endif

struct nrf_chip;

struct nrf_air {
	void *ctx;
	/* one transmission, then up to wait_us for the ACK if want_ack: 0 done (ack filled), 1 no ACK, < 0 error */
	int (*send)(void *ctx, const struct nrf_cfg *c, uint8_t ch, uint8_t power, const uint8_t *addr, uint8_t pid, bool no_ack,
		    const uint8_t *data, uint8_t len, bool want_ack, struct nrf_pkt *ack);
	void (*listen)(void *ctx, const struct nrf_cfg *c, uint8_t ch, uint8_t ack_pipes); /* packets come to nrf_chip_receive() */
	void (*stop)(void *ctx);
	void (*sleep_us)(void *ctx, uint32_t us);
	bool (*carrier)(void *ctx);                /* received power above the RPD level since listen() */
	void (*lock)(void *ctx, bool on);          /* short critical section, also from interrupts */
	void (*wake)(void *ctx);                   /* nrf_chip_run() has something to do */
	void (*irq)(void *ctx, bool level);        /* the IRQ pin, active low */
};

struct nrf_fifo_entry { uint8_t len, pipe; bool no_ack; uint8_t data[32]; };

struct nrf_chip {
	const struct nrf_air *air;
	uint8_t reg[0x1e];
	uint8_t addr_p0[5], addr_p1[5], addr_tx[5];
	struct nrf_fifo_entry tx[3], rx[3];
	uint8_t n_tx, n_rx;
	bool reuse, ce, pulse, selected, irq_level, listening;
	uint8_t cmd, pos, buf[33];
	uint8_t pid, last_pid[NRF_PIPES], ack_out;  /* ack_out: pipes whose ACK payload is on its way */
	uint16_t last_sum[NRF_PIPES];
	uint32_t gen, listen_gen, tx_gen;
	volatile bool in_tx;
};

void nrf_chip_init(struct nrf_chip *n, const struct nrf_air *air);
void nrf_chip_csn(struct nrf_chip *n, bool level);
uint8_t nrf_chip_spi(struct nrf_chip *n, uint8_t mosi);
void nrf_chip_ce(struct nrf_chip *n, bool level);
/* The chip's own work, from its task: true if it did something (call again). */
bool nrf_chip_run(struct nrf_chip *n);
/* A packet with a good CRC while listening. Returns -1: no ACK, else the length of the ACK's payload in ack[]. */
int nrf_chip_receive(struct nrf_chip *n, const struct nrf_pkt *p, uint8_t ack[32]);
/* What the ACK to the next packet on that pipe would carry: -1 no ACK. Changes nothing. */
int nrf_chip_peek_ack(struct nrf_chip *n, uint8_t pipe, uint8_t ack[32]);

#ifdef __cplusplus
}
#endif
#endif
