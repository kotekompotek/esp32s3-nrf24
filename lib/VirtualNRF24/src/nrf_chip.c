/* SPDX-License-Identifier: MIT */
#include "nrf_chip.h"

#include <string.h>

enum { CONFIG, EN_AA, EN_RXADDR, SETUP_AW, SETUP_RETR, RF_CH, RF_SETUP, STATUS, OBSERVE_TX, RPD, RX_ADDR_P0, RX_ADDR_P1, RX_ADDR_P2,
       TX_ADDR = 0x10, RX_PW_P0 = 0x11, FIFO_STATUS = 0x17, DYNPD = 0x1c, FEATURE = 0x1d };
enum { PRIM_RX = 1, PWR_UP = 2, CRCO = 4, EN_CRC = 8 };
enum { TX_FULL = 1, MAX_RT = 0x10, TX_DS = 0x20, RX_DR = 0x40 };
enum { EN_DYN_ACK = 1, EN_ACK_PAY = 2, EN_DPL = 4 };

#define LOCK(n) (n)->air->lock((n)->air->ctx, true)
#define UNLOCK(n) (n)->air->lock((n)->air->ctx, false)

void nrf_chip_init(struct nrf_chip *n, const struct nrf_air *air)
{
	static const uint8_t start[0x1e] = {[CONFIG] = 0x08, [EN_AA] = 0x3f, [EN_RXADDR] = 0x03, [SETUP_AW] = 0x03, [SETUP_RETR] = 0x03, [RF_CH] = 0x02,
					    [RF_SETUP] = 0x0e, [RX_ADDR_P2] = 0xc3, 0xc4, 0xc5, 0xc6};
	memset(n, 0, sizeof(*n));
	n->air = air;
	memcpy(n->reg, start, sizeof(start));
	memset(n->addr_p0, 0xe7, 5);
	memset(n->addr_tx, 0xe7, 5);
	memset(n->addr_p1, 0xc2, 5);
	memset(n->last_pid, 0xff, sizeof(n->last_pid));
	n->irq_level = true;
}

/* All below: with the lock held, unless said otherwise. */

NRF_FAST static uint8_t status(const struct nrf_chip *n)
{
	return (uint8_t)((n->reg[STATUS] & 0x70) | (n->n_rx ? n->rx[0].pipe : 7) << 1 | (n->n_tx == 3 ? TX_FULL : 0));
}

NRF_FAST static void irq_update(struct nrf_chip *n)
{
	const bool level = !(n->reg[STATUS] & ~n->reg[CONFIG] & 0x70);

	if (level != n->irq_level) {
		n->irq_level = level;
		if (n->air->irq) n->air->irq(n->air->ctx, level);
	}
}

NRF_FAST static void pop(struct nrf_fifo_entry *f, uint8_t *count, uint8_t at)
{
	if (at >= *count) return;
	(*count)--;
	for (; at < *count; at++) f[at] = f[at + 1];
}

NRF_FAST static bool push(struct nrf_fifo_entry *f, uint8_t *count, const uint8_t *d, uint8_t len, uint8_t pipe, bool no_ack)
{
	if (*count == 3 || len > 32) return false;
	f[*count].len = len;
	f[*count].pipe = pipe;
	f[*count].no_ack = no_ack;
	memcpy(f[*count].data, d, len);
	(*count)++;
	return true;
}

static uint8_t read_reg(struct nrf_chip *n, uint8_t r, uint8_t at)
{
	switch (r) {
	case RX_ADDR_P0: return at < 5 ? n->addr_p0[at] : 0;
	case RX_ADDR_P1: return at < 5 ? n->addr_p1[at] : 0;
	case TX_ADDR: return at < 5 ? n->addr_tx[at] : 0;
	case STATUS: return status(n);
	case RPD: return n->air->carrier && n->air->carrier(n->air->ctx);
	case FIFO_STATUS:
		return (uint8_t)((n->n_rx == 0) | (n->n_rx == 3) << 1 | (n->n_tx == 0) << 4 | (n->n_tx == 3) << 5 | n->reuse << 6);
	default: return r < sizeof(n->reg) ? n->reg[r] : 0;
	}
}

static void write_reg(struct nrf_chip *n, uint8_t r, const uint8_t *d, uint8_t len)
{
	static const uint8_t mask[0x1e] = {[CONFIG] = 0x7f, [EN_AA] = 0x3f, [EN_RXADDR] = 0x3f, [SETUP_AW] = 3, [SETUP_RETR] = 0xff, [RF_CH] = 0x7f,
					   [RF_SETUP] = 0xbf, [RX_ADDR_P2] = 0xff, 0xff, 0xff, 0xff, [RX_PW_P0] = 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f,
					   [DYNPD] = 0x3f, [FEATURE] = 7};
	if (!len) return;
	switch (r) {
	case RX_ADDR_P0: memcpy(n->addr_p0, d, len < 5 ? len : 5); break;
	case RX_ADDR_P1: memcpy(n->addr_p1, d, len < 5 ? len : 5); break;
	case TX_ADDR: memcpy(n->addr_tx, d, len < 5 ? len : 5); return;
	case STATUS:   /* ones clear the flags */
		n->reg[STATUS] &= (uint8_t)~(d[0] & 0x70);
		irq_update(n);
		return;
	default:
		if (r >= sizeof(n->reg) || !mask[r]) return;
		if (r == RF_CH) n->reg[OBSERVE_TX] &= 0x0f;
		if (n->reg[r] == (d[0] & mask[r])) return;
		n->reg[r] = d[0] & mask[r];
		if (r == CONFIG) irq_update(n);
	}
	n->gen++;
}

/* A command ends with CSN going high. */
static void execute(struct nrf_chip *n)
{
	const uint8_t c = n->cmd, len = n->pos ? (uint8_t)(n->pos - 1) : 0;

	if (!n->pos) return;
	if ((c & 0xe0) == 0x20) write_reg(n, c & 0x1f, n->buf, len);
	else if (c == 0x61) {
		if (len) { pop(n->rx, &n->n_rx, 0); }
	} else if (c == 0xa0 || c == 0xb0) {
		if (len && push(n->tx, &n->n_tx, n->buf, len > 32 ? 32 : len, 0xff, c == 0xb0 && (n->reg[FEATURE] & EN_DYN_ACK))) n->reuse = false;
	} else if ((c & 0xf8) == 0xa8) {
		if (len && (c & 7) < NRF_PIPES) push(n->tx, &n->n_tx, n->buf, len > 32 ? 32 : len, c & 7, false);
	} else if (c == 0xe1) { n->n_tx = 0; n->reuse = false; n->ack_out = 0; n->tx_gen++; }
	else if (c == 0xe2) n->n_rx = 0;
	else if (c == 0xe3) n->reuse = true;
}

/* ---- the pins: any task or interrupt ---- */

void nrf_chip_csn(struct nrf_chip *n, bool level)
{
	bool wake;

	LOCK(n);
	if (level && n->selected) execute(n);
	n->selected = !level;
	n->pos = 0;
	n->cmd = 0xff;
	wake = level;
	UNLOCK(n);
	if (wake) n->air->wake(n->air->ctx);
}

uint8_t nrf_chip_spi(struct nrf_chip *n, uint8_t in)
{
	uint8_t out = 0;

	LOCK(n);
	if (!n->selected) out = 0xff;
	else if (n->pos == 0) {
		n->cmd = in;
		n->pos = 1;
		out = status(n);
	} else {
		const uint8_t at = (uint8_t)(n->pos - 1), c = n->cmd;
		if ((c & 0xe0) == 0) out = read_reg(n, c & 0x1f, at);
		else if (c == 0x61) out = n->n_rx && at < n->rx[0].len ? n->rx[0].data[at] : 0;
		else if (c == 0x60) out = n->n_rx ? n->rx[0].len : 0;
		if (at < sizeof(n->buf)) { n->buf[at] = in; n->pos++; }
	}
	UNLOCK(n);
	return out;
}

void nrf_chip_ce(struct nrf_chip *n, bool level)
{
	LOCK(n);
	if (level && !n->ce) n->pulse = true;   /* 10 us are enough for one packet */
	n->ce = level;
	UNLOCK(n);
	n->air->wake(n->air->ctx);
}

/* ---- the chip's own work ---- */

static void config(const struct nrf_chip *n, struct nrf_cfg *c)
{
	const uint8_t *r = n->reg;

	memset(c, 0, sizeof(*c));
	c->rate = r[RF_SETUP] & 0x20 ? NRF_250KBPS : r[RF_SETUP] & 0x08 ? NRF_2MBPS : NRF_1MBPS;
	c->aw = r[SETUP_AW] ? r[SETUP_AW] + 2 : 2;   /* SETUP_AW 0 is the chips' illegal value that firmware abuses for 2-byte promiscuous receive */
	c->crc = (r[CONFIG] & EN_CRC) || r[EN_AA] ? (r[CONFIG] & CRCO ? 2 : 1) : 0;
	/* no automatic acknowledgement and no retransmission: the nRF2401's frame without a control field */
	c->frame = !r[EN_AA] && !(r[SETUP_RETR] & 15) ? NRF_FRAME_SB : NRF_FRAME_ESB;
	c->dpl = r[FEATURE] & EN_DPL ? r[DYNPD] : 0;
	c->pipes = r[EN_RXADDR];
	for (int i = 0; i < NRF_PIPES; i++) {
		const uint8_t w = r[RX_PW_P0 + i];
		c->plen[i] = w > 32 ? 32 : w;
		if (!w && !(c->dpl >> i & 1)) c->pipes &= (uint8_t)~(1u << i);   /* length 0: pipe not used */
		memcpy(c->addr[i], i ? n->addr_p1 : n->addr_p0, 5);
		if (i > 1) c->addr[i][0] = r[RX_ADDR_P0 + i];
	}
}

static bool transmit(struct nrf_chip *n)
{
	struct nrf_fifo_entry e;
	struct nrf_pkt ack;
	struct nrf_cfg c;
	uint8_t addr[5], ch, power, arc, tries = 0;
	uint32_t gen, ard;
	bool want, more = true;
	int rc = 0;

	LOCK(n);
	/* A continuous unmodulated carrier (RF_SETUP CONT_WAVE, bit 7, driven by
	 * RF24::startConstCarrier / stopConstCarrier) is the nRF24 jammer primitive.
	 * It is accepted -- the bit is stored, the calls do not hang -- but this
	 * software radio deliberately emits nothing for it: the library is
	 * receive / benign-TX only and does not jam. The guard below keeps the
	 * carrier silent even if a payload happens to be queued in that mode. */
	if (!(n->reg[CONFIG] & PWR_UP) || (n->reg[CONFIG] & PRIM_RX) || !n->n_tx || !(n->ce || n->pulse) || (n->reg[STATUS] & MAX_RT) || (n->reg[RF_SETUP] & 0x80)) {
		UNLOCK(n);
		return false;
	}
	n->pulse = false;
	n->in_tx = true;
	e = n->tx[0];
	config(n, &c);
	memcpy(addr, n->addr_tx, 5);
	ch = n->reg[RF_CH];
	power = n->reg[RF_SETUP] >> 1 & 3;
	arc = n->reg[SETUP_RETR] & 15;
	ard = ((n->reg[SETUP_RETR] >> 4) + 1u) * 250u;
	want = (n->reg[EN_AA] & 1) && !e.no_ack && c.frame == NRF_FRAME_ESB;
	if (!n->reuse) n->pid = (n->pid + 1) & 3;
	gen = n->tx_gen;
	n->reg[OBSERVE_TX] &= 0xf0;
	UNLOCK(n);
	/* the ACK: on pipe 0, its length always from its control field */
	c.pipes = 1;
	c.dpl = 1;
	while (more) {
		rc = n->air->send(n->air->ctx, &c, ch, power, addr, n->pid, e.no_ack, e.data, e.len, want, &ack);
		if (!want || rc != 1 || tries == arc) break;
		tries++;
		n->air->sleep_us(n->air->ctx, ard);
		LOCK(n);
		n->reg[OBSERVE_TX] = (n->reg[OBSERVE_TX] & 0xf0) | tries;
		more = gen == n->tx_gen && (n->reg[CONFIG] & (PWR_UP | PRIM_RX)) == PWR_UP;
		UNLOCK(n);
	}
	LOCK(n);
	if (gen == n->tx_gen) {
		if (rc == 0) {
			if (!n->reuse) pop(n->tx, &n->n_tx, 0);
			n->reg[STATUS] |= TX_DS;
			if (want && ack.len && push(n->rx, &n->n_rx, ack.data, ack.len, 0, false)) n->reg[STATUS] |= RX_DR;
		} else {
			if ((n->reg[OBSERVE_TX] >> 4) < 15) n->reg[OBSERVE_TX] += 0x10;
			n->reg[STATUS] |= MAX_RT;
		}
		irq_update(n);
	}
	n->in_tx = false;
	UNLOCK(n);
	return true;
}

NRF_FAST int nrf_chip_receive(struct nrf_chip *n, const struct nrf_pkt *p, uint8_t ack[32])
{
	uint16_t sum = p->len;
	const uint8_t bit = (uint8_t)(1u << p->pipe);
	int ret = -1;

	for (int i = 0; i < p->len; i++) sum = (uint16_t)(sum * 31u + p->data[i]);
	LOCK(n);
	const bool esb = n->reg[EN_AA] || (n->reg[SETUP_RETR] & 15), acks = (n->reg[EN_AA] & bit) && !p->no_ack;
	const bool again = esb && (n->reg[EN_AA] & bit) && n->last_pid[p->pipe] == p->pid && n->last_sum[p->pipe] == sum;

	if (!again) {
		if (n->ack_out & bit) {   /* a new packet: the last ACK's payload has arrived */
			for (uint8_t i = 0; i < n->n_tx; i++) if (n->tx[i].pipe == p->pipe) { pop(n->tx, &n->n_tx, i); break; }
			n->ack_out &= (uint8_t)~bit;
			n->reg[STATUS] |= TX_DS;
		}
		if (!push(n->rx, &n->n_rx, p->data, p->len, p->pipe, false)) {   /* full: lost, and not acknowledged */
			irq_update(n);
			UNLOCK(n);
			return -1;
		}
		n->last_pid[p->pipe] = p->pid;
		n->last_sum[p->pipe] = sum;
		n->reg[STATUS] |= RX_DR;
		irq_update(n);
	}
	if (acks) {
		ret = 0;
		if (n->reg[FEATURE] & EN_ACK_PAY) for (uint8_t i = 0; i < n->n_tx; i++) if (n->tx[i].pipe == p->pipe) {
			ret = n->tx[i].len;
			memcpy(ack, n->tx[i].data, 32);
			n->ack_out |= bit;
			break;
		}
	}
	UNLOCK(n);
	return ret;
}

NRF_FAST int nrf_chip_peek_ack(struct nrf_chip *n, uint8_t pipe, uint8_t ack[32])
{
	const uint8_t bit = (uint8_t)(1u << pipe);
	bool skip;
	int ret = -1;

	LOCK(n);
	skip = n->ack_out & bit;       /* that one will have arrived when the next packet comes */
	if (n->reg[EN_AA] & bit) {
		ret = 0;
		if (n->reg[FEATURE] & EN_ACK_PAY) for (uint8_t i = 0; i < n->n_tx; i++) if (n->tx[i].pipe == pipe) {
			if (skip) { skip = false; continue; }
			ret = n->tx[i].len;
			memcpy(ack, n->tx[i].data, 32);
			break;
		}
	}
	UNLOCK(n);
	return ret;
}

bool nrf_chip_run(struct nrf_chip *n)
{
	struct nrf_cfg c;
	bool rx;
	uint8_t ch, aa;
	uint32_t gen;

	LOCK(n);
	rx = (n->reg[CONFIG] & (PWR_UP | PRIM_RX)) == (PWR_UP | PRIM_RX) && n->ce;
	if (n->reg[CONFIG] & PRIM_RX) n->pulse = false;
	config(n, &c);
	ch = n->reg[RF_CH];
	aa = n->reg[EN_AA];
	gen = n->gen;
	UNLOCK(n);
	if (n->listening && (!rx || gen != n->listen_gen)) {
		n->air->stop(n->air->ctx);
		n->listening = false;
		return true;
	}
	if (rx && !n->listening) {
		n->listen_gen = gen;
		n->listening = true;
		n->air->listen(n->air->ctx, &c, ch, aa);
		return true;
	}
	return !rx && transmit(n);
}
