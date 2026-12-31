/* SPDX-License-Identifier: MIT */
#include "nrf_phy.h"

#include <math.h>
#include <string.h>

/* ---- framing ---- */

NRF_FAST static size_t put_msb(uint8_t *b, size_t n, uint32_t v, int bits)
{
	while (bits--) b[n++] = (v >> bits) & 1u;
	return n;
}

static size_t put_lsb(uint8_t *b, size_t n, uint32_t v, int bits)
{
	for (int i = 0; i < bits; i++) b[n++] = (v >> i) & 1u;
	return n;
}

/* CRC-16-CCITT (0x1021, start 0xffff) or CRC-8 (0x07, start 0xff), bit by bit: the control field has 9 bits. */
NRF_FAST uint16_t nrf_crc_bits(const uint8_t *bits, size_t n, uint8_t bytes)
{
	const uint32_t top = bytes == 1 ? 0x80u : 0x8000u, poly = bytes == 1 ? 0x07u : 0x1021u, all = bytes == 1 ? 0xffu : 0xffffu;
	uint32_t c = all;

	for (size_t i = 0; i < n; i++) {
		const bool x = ((c & top) != 0) ^ (bits[i] & 1u);
		c = (c << 1) & all;
		if (x) c ^= poly;
	}
	return (uint16_t)c;
}

NRF_FAST size_t nrf_build(const struct nrf_cfg *c, const uint8_t *addr, uint8_t pid, bool no_ack, const uint8_t *data, uint8_t len, uint8_t *bits)
{
	const uint8_t pre = addr[c->aw - 1] & 0x80 ? 0xaa : 0x55;
	const size_t pre_bits = c->aw == 2 ? 16 : 8;   /* a 2-byte address is 16 bits short of the 32-bit sync word, so a second preamble byte fills it */
	size_t n = 0;
	if (c->aw == 2) n = put_msb(bits, n, pre, 8);
	n = put_msb(bits, n, pre, 8);

	for (int i = c->aw - 1; i >= 0; i--) n = put_msb(bits, n, addr[i], 8);
	if (c->frame == NRF_FRAME_ESB) {
		n = put_msb(bits, n, len, 6);
		n = put_msb(bits, n, pid & 3u, 2);
		n = put_msb(bits, n, no_ack, 1);
	}
	for (int i = 0; i < len; i++) n = put_msb(bits, n, data[i], 8);
	if (c->crc) n = put_msb(bits, n, nrf_crc_bits(bits + pre_bits, n - pre_bits, c->crc), c->crc * 8);
	return n;
}

NRF_FAST static void ble_whiten(uint8_t ch, uint8_t *bits, size_t n)
{
	uint8_t l = 0x40 | ch;   /* position 0 is bit 6 */

	for (size_t i = 0; i < n; i++) {
		const uint8_t out = l & 1u;
		bits[i] ^= out;
		l >>= 1;
		if (out) l ^= 0x44;
	}
}

NRF_FAST static uint32_t ble_crc(const uint8_t *bits, size_t n)
{
	uint32_t c = 0x555555;   /* bit 23 is position 0's mirror: shift left, 0x00065b */

	for (size_t i = 0; i < n; i++) {
		const uint32_t x = ((c >> 23) ^ bits[i]) & 1u;
		c = (c << 1) & 0xffffff;
		if (x) c ^= 0x00065b;
	}
	return c;
}

size_t ble_build(uint8_t ch, const uint8_t *pdu, uint8_t len, uint8_t *bits)
{
	size_t n = put_msb(bits, 0, 0x55, 8), start;

	n = put_lsb(bits, n, 0x8e89bed6u, 32);
	start = n;
	for (int i = 0; i < len; i++) n = put_lsb(bits, n, pdu[i], 8);
	n = put_msb(bits, n, ble_crc(bits + start, n - start), 24);
	ble_whiten(ch, bits + start, n - start);
	return n;
}

/* ---- modulator ---- */

static uint32_t samples_per_bit(enum nrf_rate rate) { return rate == NRF_2MBPS ? 20 : rate == NRF_250KBPS ? 160 : 40; }

void nrf_mod_steps(enum nrf_rate rate, uint32_t dev_hz, int if_mhz, uint32_t i, int32_t step[8])
{
	const float k = 2.0f * (float)M_PI * 0.5f / sqrtf(2.0f * logf(2.0f)) / sqrtf(2.0f);   /* Gauss, BT = 0.5 */
	const int32_t lo = (int32_t)(4294967296LL * if_mhz / (int32_t)(NRF_TX_HZ / 1000000u));
	const float dev = (float)dev_hz * (4294967296.0f / (float)NRF_TX_HZ), sps = (float)samples_per_bit(rate);
	const float t = ((float)i + 0.5f) / sps - 0.5f;
	float edge[4], g[3];   /* the smoothed bit borders, then what the bits before, at and after weigh here */

	for (int b = 0; b < 4; b++) edge[b] = 0.5f * erff(k * (t + 1.5f - (float)b));
	for (int b = 0; b < 3; b++) g[b] = edge[b] - edge[b + 1];
	for (int p = 0; p < 8; p++) {
		const float f = (p & 4 ? g[0] : -g[0]) + (p & 2 ? g[1] : -g[1]) + (p & 1 ? g[2] : -g[2]);
		step[p] = lo + (int32_t)lrintf(f * dev);
	}
}

static void on_circle(int16_t z[2], uint32_t phase, float radius)
{
	const float a = (float)(int32_t)phase * (2.0f * (float)M_PI / 4294967296.0f);
	z[0] = (int16_t)lrintf(radius * cosf(a));
	z[1] = (int16_t)lrintf(radius * sinf(a));
}

void nrf_mod_init(struct nrf_mod *m, enum nrf_rate rate, uint32_t dev_hz, int if_mhz, int amplitude)
{
	int32_t step[8];

	m->sps = samples_per_bit(rate);
	if (!m->have_unit) for (uint32_t i = 0; i < 1024; i++) on_circle(m->unit[i], i << 22, 16384.0f);
	m->have_unit = true;
	memset(m->turn, 0, sizeof(m->turn));
	for (uint32_t i = 0; i < m->sps; i++) {
		nrf_mod_steps(rate, dev_hz, if_mhz, i, step);
		for (int p = 0; p < 8; p++) {
			on_circle(m->curve[p][i], m->turn[p], 64.0f * (float)amplitude);
			m->turn[p] += (uint32_t)step[p];
		}
	}
}

/* k: the turn (I, Q) x 4, then two masks */
void nrf_turn_c(const int16_t *curve, uint32_t *out, size_t vectors, const int16_t *k)
{
	for (size_t i = 0; i < 4 * vectors; i++, curve += 2) {
		const int32_t x = (curve[0] * k[0] - curve[1] * k[1]) >> 20, y = (curve[0] * k[1] + curve[1] * k[0]) >> 20;
		out[i] = ((uint32_t)x & 0x3ffu) | ((uint32_t)y & 0x3ffu) << 10;
	}
}
#ifdef ESP_PLATFORM
extern void nrf_pie_turn(const int16_t *curve, uint32_t *out, size_t vectors, const int16_t *k);
#define TURN nrf_pie_turn
#else
#define TURN nrf_turn_c
#endif

NRF_HOT void nrf_modulate_part(const struct nrf_mod *m, const uint8_t *bits, size_t n, size_t from, size_t count, uint32_t *phase, uint32_t *out)
{
	int16_t __attribute__((aligned(16))) k[24];
	uint32_t ph = *phase;

	for (int i = 0; i < 4; i++) {
		k[8 + 2 * i] = k[17 + 2 * i] = 0x3ff;
		k[9 + 2 * i] = k[16 + 2 * i] = 0;
	}
	for (size_t b = from; b < from + count; b++, out += m->sps) {
		const uint32_t prev = b ? bits[b - 1] : bits[0] ^ 1u, next = b + 1 < n ? bits[b + 1] : bits[b];
		const uint32_t p = prev << 2 | (uint32_t)bits[b] << 1 | next;
		const int16_t *u = m->unit[(ph + (1u << 21)) >> 22];

		k[0] = k[2] = k[4] = k[6] = u[0];
		k[1] = k[3] = k[5] = k[7] = u[1];
		TURN(m->curve[p][0], out, m->sps / 4, k);
		ph += m->turn[p];
	}
	*phase = ph;
}

size_t nrf_modulate(const struct nrf_mod *m, const uint8_t *bits, size_t n, uint32_t *out, size_t max)
{
	uint32_t phase = 0;

	if (n * m->sps > max) return 0;
	nrf_modulate_part(m, bits, n, 0, n, &phase, out);
	return n * m->sps;
}

/* ---- front end ---- */

/* taps: the sum over the last 3 (1 Mbit/s), 2 (2 Mbit/s) or 1 results, the detector's own filter; done here it costs four additions. */
static inline __attribute__((always_inline)) int16_t *four(struct nrf_front *f, const uint32_t *w, size_t n, int16_t *iq, const bool low, const int taps)
{
	int32_t x1 = f->x1, y1 = f->y1, x2 = f->x2, y2 = f->y2;

	for (; n >= 4; n -= 4, w += 4) {
		const uint32_t w0 = w[0] ^ 0x80200u, w1 = w[1] ^ 0x80200u, w2 = w[2] ^ 0x80200u, w3 = w[3] ^ 0x80200u;
#define UI(v) ((int32_t)(((v) >> 10) & 0x3ffu))
#define UQ(v) ((int32_t)((v) & 0x3ffu))
		const int32_t qd = UQ(w1) - UQ(w3), id = UI(w1) - UI(w3);
		const int32_t x = UI(w0) - UI(w2) + (low ? qd : -qd), y = UQ(w0) - UQ(w2) - (low ? id : -id);
		if (taps == 3) {
			*iq++ = (int16_t)(y + y1 + y2); *iq++ = (int16_t)(x + x1 + x2);
			x2 = x1; y2 = y1;
		} else if (taps == 2) {
			*iq++ = (int16_t)(y + y1); *iq++ = (int16_t)(x + x1);
		} else {
			*iq++ = (int16_t)y; *iq++ = (int16_t)x;
		}
		x1 = x; y1 = y;
	}
	f->x1 = x1; f->y1 = y1; f->x2 = x2; f->y2 = y2;
	return iq;
}

NRF_HOT static int16_t *fours(struct nrf_front *f, const uint32_t *w, size_t n, int16_t *iq)
{
	if (f->low_side) return f->rate == NRF_1MBPS ? four(f, w, n, iq, true, 3) : f->rate == NRF_2MBPS ? four(f, w, n, iq, true, 2) : four(f, w, n, iq, true, 1);
	return f->rate == NRF_1MBPS ? four(f, w, n, iq, false, 3) : f->rate == NRF_2MBPS ? four(f, w, n, iq, false, 2) : four(f, w, n, iq, false, 1);
}

NRF_HOT size_t nrf_front_c(struct nrf_front *f, const uint32_t *w, size_t n, int16_t *iq)
{
	int16_t *const start = iq;

	while (f->n_held && n) {
		f->held[f->n_held++] = *w++;
		n--;
		if (f->n_held == 4) {
			iq = fours(f, f->held, 4, iq);
			f->n_held = 0;
		}
	}
	iq = fours(f, w, n, iq);
	w += n & ~(size_t)3;
	n &= 3;
	while (n--) f->held[f->n_held++] = *w++;
	return (size_t)(iq - start) / 2;
}

#ifdef ESP_PLATFORM
extern void nrf_pie_four(const uint32_t *w, int16_t *iq, size_t groups, const int16_t *k);
extern void nrf_pie_sum3(int16_t *iq, size_t vectors, int16_t *state);
extern void nrf_pie_sum2(int16_t *iq, size_t vectors, int16_t *state);

NRF_HOT static int16_t *groups(struct nrf_front *f, const uint32_t *w, size_t n, int16_t *iq)
{
	static const DRAM_ATTR int16_t __attribute__((aligned(16))) k[2][24] = {
		{64, 4096, 64, 4096, 64, 4096, 64, 4096, 0, -1, 0, -1, 0, -1, 0, -1, 1, 1, 1, 1, 1, 1, 1, 1},
		{64, 4096, 64, 4096, 64, 4096, 64, 4096, 0, 1, 0, 1, 0, 1, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1}};

	nrf_pie_four(w, iq, n, k[f->low_side]);
	if (f->rate == NRF_1MBPS) nrf_pie_sum3(iq, n, f->sums);
	else if (f->rate == NRF_2MBPS) nrf_pie_sum2(iq, n, f->sums);
	return iq + 8 * n;
}

NRF_HOT size_t nrf_front_run(struct nrf_front *f, const uint32_t *w, size_t n, int16_t *iq)
{
	int16_t *const start = iq;
	size_t part;

	if (f->n_held) {   /* what was left, filled up to whole groups */
		part = -f->n_held & 15u;
		if (part > n) part = n;
		for (size_t i = 0; i < part; i++) f->held[f->n_held++] = w[i];
		w += part;
		n -= part;
		if (f->n_held & 15u) return 0;
		iq = groups(f, f->held, f->n_held / 16, iq);
		f->n_held = 0;
	}
	part = n > 8 ? (n - 8) / 16 : 0;   /* not a word past the end: the engine may own what follows */
	if (part) iq = groups(f, w, part, iq);
	for (size_t i = part * 16; i < n; i++) f->held[f->n_held++] = w[i];
	return (size_t)(iq - start) / 2;
}
#else
size_t nrf_front_run(struct nrf_front *f, const uint32_t *w, size_t n, int16_t *iq) { return nrf_front_c(f, w, n, iq); }
#endif

/* ---- back end ---- */

#define RM (NRF_RING - 1u)

void nrf_demod_init(struct nrf_demod *d, const struct nrf_cfg *cfg)
{
	memset(d, 0, sizeof(*d));
	d->cfg = *cfg;
	d->sps = cfg->rate == NRF_2MBPS ? 2 : 4;
	d->mask = cfg->frame != NRF_FRAME_BLE && cfg->aw < 5 ? 0xffffff00u : 0xffffffffu;   /* pipes 2-5 differ in the LSByte */
	if (cfg->frame == NRF_FRAME_BLE) {
		for (int i = 0; i < 32; i++) d->sync[0] = d->sync[0] << 1 | ((0x8e89bed6u >> i) & 1u);
		d->use[0] = true;
	} else {
		/* the MSBytes, which pipes 1-5 share; a 3-byte address gets its preamble's last byte in front */
		const uint8_t top = cfg->aw >= 4 ? 4 : cfg->aw;
		for (int g = 0; g < 2; g++) {
			const uint8_t *a = cfg->addr[g];
			if (cfg->aw == 3) d->sync[g] = a[2] & 0x80 ? 0xaa : 0x55;
			else if (cfg->aw == 2) { const uint8_t pre = a[1] & 0x80 ? 0xaa : 0x55; d->sync[g] = pre; d->sync[g] = d->sync[g] << 8 | pre; }   /* two preamble bytes, then the two address bytes */
			for (int i = 0; i < top; i++) d->sync[g] = d->sync[g] << 8 | a[cfg->aw - 1 - i];
			d->use[g] = g == 0 ? cfg->pipes & 1u : (cfg->pipes & 0x3eu) != 0;
		}
	}
	/* one that is not used looks for the same as the other, not for its zeros */
	if (!d->use[1]) d->sync[1] = d->sync[0];
	else if (!d->use[0]) d->sync[0] = d->sync[1];
}

/* Short addresses: is the sync word's last byte one of pipes 1-5? */
NRF_FAST static bool known(const struct nrf_demod *d, uint32_t r)
{
	if (d->mask == 0xffffffffu || d->cfg.any) return true;
	for (int i = 1; i < NRF_PIPES; i++) if ((d->cfg.pipes >> i & 1) && d->cfg.addr[i][0] == (uint8_t)r) return true;
	return false;
}

/* Bit k after the sync word (from -32 on). */
NRF_FAST static int32_t soft(const struct nrf_demod *d, int32_t k) { return d->m[(d->best + (uint32_t)((k + 1) * (int32_t)d->sps)) & RM] - d->thr; }

/* The Gauss filter and ours smear a bit into its neighbours; a quarter of them taken off undoes most of it. next: is the bit behind in? */
NRF_FAST static bool hard(const struct nrf_demod *d, int32_t k, bool next) { return soft(d, k) * 4 > soft(d, k - 1) + (next ? soft(d, k + 1) : 0); }

/* The level of a bit with 0, 1, 2 equal neighbours, in 1/64 */
static const NRF_CONST uint8_t shape[3][3] = {{24, 47, 64}, {22, 47, 64}, {40, 53, 64}};

/* The most likely bits (Viterbi over the smear, state: the last two bits). For frames whose plain reading fails the CRC. */
NRF_FAST static void likely(const struct nrf_demod *d, uint8_t *b, uint32_t n)
{
	const uint8_t *x = shape[d->cfg.rate];
	uint8_t from[NRF_BITS_MAX];
	float cost[4], lev[3];
	const uint32_t w = d->word;

	for (int i = 0; i < 3; i++) lev[i] = d->swing * x[i] / 64.0f;
	for (int i = 0; i < 4; i++) cost[i] = i == (int)(w & 3u) ? 0 : 1e30f;
	/* step i brings bit i in and judges bit i - 1 */
	for (uint32_t i = 0; i <= n; i++) {
		const float v = (float)soft(d, (int32_t)i - 1);
		float now[4];
		uint8_t f = 0;
		for (int s = 0; s < 4; s++) {   /* s: bit i - 1, bit i */
			const int mid = s >> 1, last = s & 1;
			float c[2];
			for (int old = 0; old < 2; old++) {
				const float l = lev[(old == mid) + (last == mid)], e = v - (mid ? l : -l);
				c[old] = cost[old << 1 | mid] + e * e;
			}
			const int pick = c[1] < c[0];
			now[s] = c[pick];
			f |= (uint8_t)(pick << s);
		}
		memcpy(cost, now, sizeof(cost));
		from[i] = f;
	}
	int s = 0;
	for (int i = 1; i < 4; i++) if (cost[i] < cost[s]) s = i;
	for (int32_t i = (int32_t)n; i > 0; i--) {
		b[i - 1] = (uint8_t)(s >> 1);
		s = (from[i] >> s & 1) << 1 | s >> 1;
	}
}

NRF_FAST static uint32_t take(const uint8_t *b, int n)
{
	uint32_t v = 0;
	while (n--) v = v << 1 | *b++;
	return v;
}

/* The CRC over the address, the body and the CRC itself comes out as nothing; kept up with the bits so that little is left for the end. */
NRF_FAST static void check(struct nrf_demod *d)
{
	const uint32_t top = d->cfg.crc == 1 ? 0x80u : 0x8000u, poly = d->cfg.crc == 1 ? 0x07u : 0x1021u;
	const uint32_t to = 32 + d->got;
	uint32_t c = d->crc;

	if (!d->cfg.crc || d->cfg.frame == NRF_FRAME_BLE) return;
	for (uint32_t i = d->checked; i < to; i++) {
		const uint32_t x = (c & top) != 0;
		c <<= 1;
		if (x ^ d->bits[i]) c ^= poly;
	}
	d->crc = c & (2 * top - 1);
	d->checked = to;
}

/* The bits that are in, each with its next neighbour; the frame's last two wait for read_out(). */
NRF_FAST static void gather(struct nrf_demod *d)
{
	const uint32_t have = (d->n - 1 - d->best) / d->sps, to = have < d->need ? have : d->need;   /* have: the last whole bit is have - 1 */

	for (; d->got + 2 < to + (have > d->need); d->got++) d->bits[32 + d->got] = hard(d, (int32_t)d->got, true);
	check(d);
}

/* Where the sender stops: the sample that comes in then. */
NRF_FAST static uint32_t frame_end(const struct nrf_demod *d) { return d->best + d->need * d->sps + (d->cfg.rate == NRF_250KBPS); }

/* The whole frame is in the ring. */
/* way: bit 0: the likely bits instead of the plain ones, bit 1: the last bit the other way round. The phase step over the last bit ends
 * where the sender does, so that bit alone may be wrong in a strong signal too. */
NRF_FAST static bool finish(struct nrf_demod *d, struct nrf_pkt *p, int way)
{
	uint8_t tmp[32 + NRF_BITS_MAX], *b = d->bits;
	const struct nrf_cfg *c = &d->cfg;

	memset(p, 0, sizeof(*p));
	if (way || c->frame == NRF_FRAME_BLE) b = memcpy(tmp, d->bits, 32 + d->need);
	if (way & 1) likely(d, b + 32, d->need);
	if (way & 2) b[31 + d->need] ^= 1u;
	if (c->frame == NRF_FRAME_BLE) {
		ble_whiten(c->ble_ch, b + 32, d->need);
		if (ble_crc(b + 32, d->need - 24) != take(b + 32 + d->need - 24, 24)) return false;
		p->len = (uint8_t)((d->need - 24) / 8);
		for (int i = 0; i < p->len; i++) for (int k = 0; k < 8; k++) p->data[i] |= (uint8_t)(b[32 + i * 8 + k] << k);
	} else {
		const uint32_t a0 = c->aw == 3 ? 8 : c->aw == 2 ? 16 : 0, addr_end = a0 + c->aw * 8u, body = addr_end + (c->frame == NRF_FRAME_ESB ? 9 : 0) - (c->any ? 8 : 0);
		const uint32_t total = 32 + d->need, crc_at = total - c->crc * 8u;
		const uint8_t lsb = (uint8_t)take(b + addr_end - 8, 8);
		int pipe = -1;

		if (d->group == 0) pipe = c->addr[0][0] == lsb ? 0 : -1;
		else for (int i = 1; i < NRF_PIPES; i++) if ((c->pipes >> i & 1) && (c->any || c->addr[i][0] == lsb)) { pipe = i; break; }
		if (pipe < 0) return false;
		if (c->crc && (way ? nrf_crc_bits(b + a0, crc_at - a0, c->crc) != take(b + crc_at, c->crc * 8) : d->crc != 0)) return false;
		p->pipe = (uint8_t)pipe;
		if (c->frame == NRF_FRAME_ESB) {
			p->pid = (uint8_t)take(b + addr_end + 6, 2);
			p->no_ack = b[addr_end + 8];
		}
		p->len = (uint8_t)((crc_at - body) / 8);
		for (int i = 0; i < p->len; i++) p->data[i] = (uint8_t)take(b + body + i * 8, 8);
	}
	p->end = frame_end(d);
	return true;
}

NRF_FAST static bool read_out(struct nrf_demod *d, struct nrf_pkt *p, void *user)
{
	int32_t *const last = &d->m[(d->best + d->need * d->sps) & RM];

	*last = d->m[(d->best + d->need * d->sps - 1) & RM];
	for (; d->got < d->need; d->got++) d->bits[32 + d->got] = hard(d, (int32_t)d->got, d->got + 1 < d->need);
	check(d);
	if (finish(d, p, 0)) return true;
	if (!d->cfg.crc && d->cfg.frame != NRF_FRAME_BLE) return false;
	if (finish(d, p, 2)) return true;
	if (d->weak) d->weak(user);
	return finish(d, p, 1) || finish(d, p, 3);
}

/* Bits after the sync word: known at once, or from the length field once it is in. 0: not yet, -1: no such frame. */
NRF_FAST static int32_t frame_bits(struct nrf_demod *d)
{
	const struct nrf_cfg *c = &d->cfg;
	const uint32_t have = (d->n - 1 - d->best) / d->sps;

	if (c->frame == NRF_FRAME_BLE) {
		uint8_t b[16];
		uint32_t len = 0;
		if (have < 17) return 0;
		for (uint32_t i = 0; i < 16; i++) b[i] = hard(d, (int32_t)i, true);
		ble_whiten(c->ble_ch, b, 16);
		for (int i = 0; i < 8; i++) len |= (uint32_t)b[8 + i] << i;
		d->early_pipe = 0;
		d->early_pid = take(b, 1) | take(b + 1, 1) << 1 | take(b + 2, 1) << 2 | take(b + 3, 1) << 3;
		d->answer = true;
		return len > 37 ? -1 : (int32_t)(16 + len * 8 + 24);
	}
	const int32_t rest = c->aw == 5 ? 8 : 0;   /* the address's last byte */
	uint32_t len;
	uint8_t lsb = (uint8_t)d->word;
	int pipe = -1;
	if (have < (uint32_t)rest + (c->frame == NRF_FRAME_ESB ? 9 : 0) + 1) return 0;
	if (rest) for (int i = 0; i < 8; i++) lsb = (uint8_t)(lsb << 1 | hard(d, i, true));
	if (d->group == 0) pipe = c->addr[0][0] == lsb ? 0 : -1;
	else for (int i = 1; i < NRF_PIPES; i++) if ((c->pipes >> i & 1) && (c->any || c->addr[i][0] == lsb)) { pipe = i; break; }
	if (pipe < 0) return -1;
	len = c->plen[pipe];
	if (c->frame == NRF_FRAME_ESB) {
		uint32_t pcf = 0;
		for (int i = 0; i < 9; i++) pcf = pcf << 1 | hard(d, rest + i, true);
		if (c->dpl >> pipe & 1) len = pcf >> 3;
		d->early_pipe = (uint8_t)pipe;
		d->early_pid = pcf >> 1 & 3;
		d->answer = !(pcf & 1);
	}
	return len > 32 ? -1 : (int32_t)(rest + (c->frame == NRF_FRAME_ESB ? 9 : 0) + len * 8 + c->crc * 8u);
}

/* Around the hit the phase with the widest eye over the sync word. Swing and slicing level: the line through the levels its bits should
 * have by their neighbours, so an address with more ones than zeros does not pull it. */
NRF_FAST static void lock_on(struct nrf_demod *d, uint32_t hit)
{
	const uint8_t *lev = shape[d->cfg.rate];
	int32_t x[32], sx = 0, sxx = 0;
	float best = -1;

	for (int i = 1; i < 31; i++) {
		const uint32_t w = d->word >> (i - 1), b = w >> 1 & 1;
		const int32_t l = lev[((w & 1) == b) + ((w >> 2 & 1) == b)];
		x[i] = b ? l : -l;
		sx += x[i];
		sxx += x[i] * x[i];
	}
	d->best = hit;
	d->thr = 0;
	d->swing = 0;
	for (uint32_t c = hit; c < hit + d->sps; c++) {
		float sv = 0, sxv = 0;
		for (uint32_t i = 1; i < 31; i++) {
			const float v = (float)d->m[(c - i * d->sps) & RM];
			sv += v;
			sxv += v * (float)x[i];
		}
		const float slope = (sxv * 30 - sv * (float)sx) / ((float)sxx * 30 - (float)sx * (float)sx);
		if (slope > best) {
			best = slope;
			d->best = c;
			d->swing = slope * 64;
			d->thr = (int32_t)((sv - slope * (float)sx) / 30);
		}
	}
}

/* The sender's offset: the middle phase step of ones and zeros, against the measured amplitude. Rough. */
NRF_FAST static void measure(const struct nrf_demod *d, struct nrf_pkt *p)
{
	const uint32_t a = d->amp[(d->best & RM) / 16];
	/* m, the mean of ones and zeros: A^2 sin(offset) cos(deviation), the deviation's part being about 0.65 at h = 0.32 over a bit (0.30 at
	 * Bluetooth's 0.5) and 0.55 over the single samples of 250 kbit/s */
	const bool slow = d->cfg.rate == NRF_250KBPS;
	const float part = d->cfg.frame == NRF_FRAME_BLE ? 0.30f : 0.65f;
	const float a2 = (float)a * (float)a * (slow ? 3 * 0.55f : d->sps == 4 ? 9 * part : 4 * part), lag = slow ? 1.0f : (float)d->sps;
	float s = a2 > 0 ? (float)d->thr / a2 : 0;

	s = s > 1 ? 1 : s < -1 ? -1 : s;
	s += s * s * s * (0.1667f + 0.4f * s * s);   /* about asin(s) */
	p->amp = slow ? a / 8 : a / 4;
	p->cfo_hz = (int32_t)(s / (6.2832f * lag) * (slow ? 1e6f : 4e6f));
}

NRF_FAST bool nrf_demod_frame(struct nrf_demod *d, nrf_pkt_fn_t fn, void *user)
{
	const uint32_t hits = __atomic_load_n(&d->hits, __ATOMIC_ACQUIRE);
	const uint32_t n = __atomic_load_n(&d->n, __ATOMIC_ACQUIRE);
	struct nrf_pkt p;
	uint32_t at;

	if (d->done == hits) return false;
	if (hits - d->done > NRF_HITS) d->done = hits - NRF_HITS;
	at = d->hit[d->done % NRF_HITS].at;
	if (!d->locked) {
		if (n - at > NRF_RING / 2 || (d->after && (int32_t)(at - d->after) < 0)) goto next;   /* too old, or inside the last frame */
		if (n < at + d->sps) return false;
		d->word = d->hit[d->done % NRF_HITS].word;
		d->group = !(d->use[0] && d->word == d->sync[0]);
		lock_on(d, at);
		if (d->mask != 0xffffffffu && d->group) {
			/* The hit may come from a poor sample phase that took one pipe's last byte for another's: read again in the best one */
			uint32_t w = d->word >> 8;
			for (int i = -8; i < 0; i++) w = w << 1 | hard(d, i, i < -1 || n - d->best > d->sps);
			if (known(d, w)) d->word = w;
		}
		d->need = 0;
		d->locked = true;
	}
	if (!d->need) {
		d->answer = false;
		const int32_t bits = frame_bits(d);
		if (bits == 0) return false;
		if (bits < 0) { d->bad++; goto next; }
		d->need = (uint32_t)bits;
		d->got = 0;
		d->crc = d->cfg.crc == 1 ? 0xffu : 0xffffu;
		d->checked = d->cfg.aw == 3 ? 8 : 0;   /* a short address has a byte of preamble before it */
		for (uint32_t i = 0; i < 32; i++) d->bits[i] = (d->word >> (31 - i)) & 1u;
		if (d->early && d->answer) d->early(user, d->early_pipe, d->early_pid, frame_end(d));
	}
	if (n <= d->best + d->need * d->sps) { gather(d); return false; }
	if (n - (d->best - 32 * d->sps) < NRF_RING && read_out(d, &p, user)) {
		d->good++;
		d->after = p.end;
		measure(d, &p);
		if (fn) fn(user, &p);
	} else {
		d->bad++;
	}
next:
	d->locked = false;
	d->done++;
	return true;
}

/* A hit: once per sync word, not once per phase. */
NRF_FAST static bool note(struct nrf_demod *d, uint32_t k, uint32_t r)
{
	const uint32_t h = d->hits;

	if ((int32_t)(k - d->next_hit) < 0 || (!(d->use[0] && r == d->sync[0]) && !known(d, r))) return false;
	d->next_hit = k + d->sps;
	d->hit[h % NRF_HITS] = (struct nrf_hit){k - d->sps, r};
	__atomic_store_n(&d->hits, h + 1, __ATOMIC_RELEASE);
	return true;
}

/* The level, every 16 samples: enough for the frame's middle. scale: 256 / the front end's taps. */
NRF_HOT static void levels(struct nrf_demod *d, const int16_t *iq, size_t n, uint32_t scale)
{
	const uint32_t k = d->n;

	for (size_t j = (16u - (k & 15u)) & 15u; j < n; j += 16) {
		const int32_t x = iq[2 * j], y = iq[2 * j + 1], a = x < 0 ? -x : x, b = y < 0 ? -y : y;
		const int32_t hi = a > b ? a : b, lo = a > b ? b : a;
		const uint16_t level = (uint16_t)((uint32_t)(hi + (lo * 3 >> 3)) * scale >> 8);
		d->amp[((k + j) & RM) / 16] = level;
		if (level > d->peak) d->peak = level;
	}
}

/* One sample phase: every step-th sample. The soft bit is the phase step over one bit (h = 0.32: about 58 degrees), times the power.
 * The bit before, now that both its neighbours are in, goes less a quarter of them into the register: that undoes the smear and halves
 * the sender's offset. A loop per phase keeps all it needs in registers. Returns the samples left behind a match, 0 at the end. */
static inline __attribute__((always_inline)) size_t phase_run(struct nrf_demod *d, struct nrf_phase *ph, const int16_t *iq, int32_t *m, size_t n, const int step)
{
	const uint32_t s0 = d->sync[0], s1 = d->sync[1], mask = d->mask;
	int32_t i1 = ph->i, q1 = ph->q, m1 = ph->m1, m2 = ph->m2;
	uint32_t r = ph->reg;

	while (n) {
		const int32_t q = iq[0], i = iq[1], v = q * i1 - i * q1;
		*m = v;
		r = r << 1 | (uint32_t)(v + m2 - 4 * m1) >> 31;
		m2 = m1; m1 = v; i1 = i; q1 = q;
		iq += 2 * step;
		m += step;
		n--;
		if (__builtin_expect(r == s0, 0)) break;
		if (__builtin_expect(((r ^ s1) & mask) == 0, 0)) break;
	}
	ph->i = i1; ph->q = q1; ph->m1 = m1; ph->m2 = m2; ph->reg = r;
	return n;
}

NRF_HOT static size_t phase4(struct nrf_demod *d, struct nrf_phase *ph, const int16_t *iq, int32_t *m, size_t n) { return phase_run(d, ph, iq, m, n, 4); }
NRF_HOT static size_t phase2(struct nrf_demod *d, struct nrf_phase *ph, const int16_t *iq, int32_t *m, size_t n) { return phase_run(d, ph, iq, m, n, 2); }

/* 1 and 2 Mbit/s */
NRF_HOT static bool hot(struct nrf_demod *d, const int16_t *iq, size_t n)
{
	const uint32_t sps = d->sps, s0 = d->sync[0], s1 = d->sync[1], mask = d->mask;
	bool found = false;

	levels(d, iq, n, sps == 4 ? 85 : 128);
	while (n) {
		const uint32_t k = d->n, room = NRF_RING - (k & RM);
		const size_t part = n < room ? n : room;
		struct nrf_hit seen[8];
		size_t n_seen = 0;

		for (uint32_t o = 0; o < sps && o < part; o++) {
			struct nrf_phase *ph = &d->phase[(k + o) & (sps - 1)];
			const size_t all = (part - o + sps - 1) / sps;
			size_t left = all;
			while (left) {
				const size_t at = o + (all - left) * sps;
				left = sps == 4 ? phase4(d, ph, iq + 2 * at, &d->m[(k & RM) + at], left) : phase2(d, ph, iq + 2 * at, &d->m[(k & RM) + at], left);
				if ((ph->reg == s0 || ((ph->reg ^ s1) & mask) == 0) && n_seen < 8) {
					struct nrf_hit h = {k + o + (all - left - 1) * sps, ph->reg};
					size_t j = n_seen++;
					for (; j && (int32_t)(seen[j - 1].at - h.at) > 0; j--) seen[j] = seen[j - 1];   /* in the order of time */
					seen[j] = h;
				}
			}
		}
		__atomic_store_n(&d->n, k + part, __ATOMIC_RELEASE);
		for (size_t i = 0; i < n_seen; i++) found |= note(d, seen[i].at, seen[i].word);
		iq += 2 * part;
		n -= part;
	}
	return found;
}

/* 250 kbit/s (h = 1.28) at 1 MS/s: over a whole bit the phase turns too far, so three steps of one sample each. */
NRF_HOT static bool hot_slow(struct nrf_demod *d, const int16_t *iq, size_t n)
{
	int32_t *const ring = d->m, x1 = d->x1, y1 = d->y1, d1 = d->d1, d2 = d->d2;
	uint32_t k = d->n;
	bool found = false;

	levels(d, iq, n, 256);
	for (; n; n--, iq += 2, k++) {
		const int32_t y = iq[0], x = iq[1], v = y * x1 - x * y1, m = v + d1 + d2;
		const int32_t e = m + ring[(k - 8) & RM] - 4 * ring[(k - 4) & RM];
		uint32_t *const reg = &d->phase[k & 3].reg, r = *reg << 1 | (uint32_t)e >> 31;
		x1 = x; y1 = y; d2 = d1; d1 = v;
		ring[k & RM] = m;
		*reg = r;
		if (__builtin_expect(r == d->sync[0] || ((r ^ d->sync[1]) & d->mask) == 0, 0)) found |= note(d, k, r);
	}
	d->x1 = x1; d->y1 = y1; d->d1 = d1; d->d2 = d2;
	__atomic_store_n(&d->n, k, __ATOMIC_RELEASE);
	return found;
}

NRF_HOT void nrf_demod_tail(struct nrf_demod *d, const int16_t *iq, size_t n)
{
	const uint32_t sps = d->sps, k = d->n;

	if (d->cfg.rate == NRF_250KBPS) { (void)nrf_demod_hot(d, iq, n); return; }
	for (uint32_t p = 0; p < 2; p++) {   /* the frame's sample phase, and the one before it for the last bit */
		const uint32_t phase = (d->best - p) & (sps - 1);
		struct nrf_phase *ph = &d->phase[phase];
		int32_t i1 = ph->i, q1 = ph->q;
		for (uint32_t o = (phase - k) & (sps - 1); o < n; o += sps) {
			const int32_t q = iq[2 * o], i = iq[2 * o + 1];
			d->m[(k + o) & RM] = q * i1 - i * q1;
			i1 = i; q1 = q;
		}
		ph->i = i1; ph->q = q1;
	}
	__atomic_store_n(&d->n, k + n, __ATOMIC_RELEASE);
}

NRF_HOT bool nrf_demod_hot(struct nrf_demod *d, const int16_t *iq, size_t n)
{
	int16_t low[2 * 32];
	bool found = false;

	if (d->cfg.rate != NRF_250KBPS) return hot(d, iq, n);
	while (n) {   /* four samples in one, then as at 1 Mbit/s with a quarter of the rate */
		size_t k = 0;
		for (; n && k < 32; n--, iq += 2) {
			d->si += iq[0]; d->sq += iq[1];
			if (++d->sn < 4) continue;
			low[2 * k] = (int16_t)(d->si >> 1); low[2 * k + 1] = (int16_t)(d->sq >> 1);
			d->si = d->sq = 0; d->sn = 0; k++;
		}
		if (k) found |= hot_slow(d, low, k);
	}
	return found;
}

void nrf_demod_run(struct nrf_demod *d, const int16_t *iq, size_t n, nrf_pkt_fn_t fn, void *user)
{
	while (n) {
		const size_t part = n < 256 ? n : 256;
		(void)nrf_demod_hot(d, iq, part);
		while (nrf_demod_frame(d, fn, user)) {
		}
		iq += 2 * part;
		n -= part;
	}
}

static void cut_out(const struct nrf_demod *d, struct nrf_burst *b, uint32_t from, uint32_t to)
{
	const uint32_t sps = d->sps == 2 ? 2 : 4;
	uint32_t best = 0;
	uint64_t widest = 0;

	for (uint32_t p = 0; p < sps; p++) {
		uint64_t sum = 0;
		for (uint32_t k = from + p; (int32_t)(to - k) > 0; k += sps) { const int32_t v = d->m[k & RM]; sum += (uint32_t)(v < 0 ? -v : v); }
		if (sum > widest) { widest = sum; best = p; }
	}
	memset(b->bits, 0, sizeof(b->bits));
	b->n = 0;
	for (uint32_t k = from + best; (int32_t)(to - k) > 0 && b->n < sizeof(b->bits) * 8; k += sps, b->n++) {
		const int64_t e = (int64_t)d->m[(k + sps) & RM] + d->m[(k - sps) & RM] - 4 * (int64_t)d->m[k & RM];
		if (e < 0) b->bits[b->n / 8] |= (uint8_t)(0x80u >> (b->n % 8));
	}
}

bool nrf_demod_burst(const struct nrf_demod *d, struct nrf_burst *b, uint16_t thr)
{
	const uint32_t n = __atomic_load_n(&d->n, __ATOMIC_ACQUIRE), sps = d->sps == 2 ? 2 : 4;

	if (n - b->at > NRF_RING - 512) { b->at = n & ~15u; b->in = b->late = false; }   /* the first call, or too slow */
	for (; n - b->at >= 32 && n - b->at < NRF_RING; b->at += 16) {
		const uint16_t a = d->amp[(b->at & RM) / 16];
		if (!b->in) {
			if (a < thr) { b->late = false; continue; }
			if (b->late) continue;                    /* the rest of one that was too long */
			b->in = true;
			b->from = b->at;
			b->low = 0xffff;
			b->high = b->last = 0;
			continue;
		}
		if (a >= thr && b->at - b->from < 3000) {
			if (b->last) { if (b->last < b->low) b->low = b->last; if (b->last > b->high) b->high = b->last; }
			b->last = a;
			continue;
		}
		b->in = false;
		b->late = a >= thr;
		if (b->late || b->at - b->from < 40 * sps || b->low > b->high) continue;
		cut_out(d, b, b->from - 24, b->at + 8);
		b->at += 16;
		return true;
	}
	return false;
}

/* First half minus second half of the bit that ends with sample k: the carrier's offset falls out. */
NRF_HOT static int64_t man_bit(const struct nrf_demod *d, uint32_t k)
{
	int64_t s = 0;
	for (uint32_t i = 0; i < 8; i++) s += (int64_t)d->m[(k - 15 + i) & RM] - d->m[(k - 7 + i) & RM];
	return s;
}

static inline uint64_t man_abs(int64_t v) { return (uint64_t)(v < 0 ? -v : v); }

/* The next bit of the frame, which ends with sample k. */
NRF_HOT static void man_take(const struct nrf_demod *d, struct nrf_man *r, uint32_t k)
{
	const int64_t v = man_bit(d, k);
	const uint8_t bit = (uint8_t)(0x80u >> (r->n % 8));
	int64_t mean = 0;
	uint64_t all = 1;

	for (uint32_t j = 0; j < 16; j++) mean += d->m[(k - j) & RM];
	mean /= 16;
	for (uint32_t j = 0; j < 16; j++) all += man_abs(d->m[(k - j) & RM] - mean);
	const uint32_t clean = (uint32_t)(man_abs(v) * 100 / all);
	if (v > 0) r->bits[r->n / 8] |= bit;
	if (clean < 50) { r->unsure[r->n / 8] |= bit; r->weak++; }
	r->sum += clean;
	r->amp += d->amp[(k & RM) / 16];
	r->n++;
}

static void man_done(struct nrf_man *r)
{
	r->quality = (uint8_t)(r->sum / r->n);
	r->level = (uint16_t)(r->amp / r->n);
}

NRF_HOT bool nrf_demod_man(const struct nrf_demod *d, struct nrf_man *r, uint16_t thr)
{
	const uint32_t n = __atomic_load_n(&d->n, __ATOMIC_ACQUIRE), mask = r->sync_bits < 32 ? (1u << r->sync_bits) - 1 : ~0u;

	if (n - r->at > NRF_RING - 512) { r->at = n & ~15u; r->run = 0; r->hit = false; }   /* the first call, or too slow */
	for (;;) {
		if (r->hit) {   /* to the end of the level, or as much as there is room for */
			while (r->n < NRF_MAN_BITS) {
				const uint32_t k = r->end + 16;
				if ((int32_t)(n - k) < 32) return false;
				if (d->amp[((k - 8) & RM) / 16] < thr && d->amp[((k + 8) & RM) / 16] < thr) break;   /* one dip is not the end */
				man_take(d, r, k);
				r->end = k;
				r->at = k & ~15u;
			}
			man_done(r);
			r->hit = false;
			r->run = 0;
			r->at = r->end & ~15u;
			return true;
		}
		if ((int32_t)(n - r->at) < 32) return false;
		if (d->amp[(r->at & RM) / 16] < thr) { r->run = 0; r->at += 16; continue; }
		if (!r->run) r->d = man_bit(d, r->at - 1);
		for (uint32_t k = r->at; k < r->at + 16; k++) {
			uint32_t *const reg = &r->reg[k & 15];
			r->d += 2 * (int64_t)d->m[(k - 8) & RM] - d->m[(k - 16) & RM] - d->m[k & RM];
			*reg = *reg << 1 | (r->d > 0);
			if (__builtin_expect(((*reg ^ r->sync) & mask) != 0 || r->run < 16u * (r->sync_bits - 1u), 1)) continue;
			uint64_t best = 0;
			for (uint32_t o = 0; o < 8; o++) {   /* the phase with the widest eye */
				uint64_t s = 0;
				for (uint32_t i = 0; i < r->sync_bits; i++) s += man_abs(man_bit(d, k + o - 16 * i));
				if (s > best) { best = s; r->end = k + o; }
			}
			r->hit = true;
			r->n = 0;
			r->sum = r->amp = 0;
			r->weak = 0;
			memset(r->bits, 0, sizeof(r->bits));
			memset(r->unsure, 0, sizeof(r->unsure));
			for (uint32_t i = r->sync_bits; i--;) man_take(d, r, r->end - 16 * i);
			break;
		}
		if (!r->hit) { r->run += 16; r->at += 16; }
	}
}
