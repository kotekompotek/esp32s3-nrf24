/* SPDX-License-Identifier: MIT */
#include "xn297.h"
#include <string.h>

#define BITS_MIN 32u    /* 3 address bytes and one of payload */

uint8_t xn297_rev(uint8_t b)
{
	uint8_t r = 0;
	for (int i = 0; i < 8; i++) r = (uint8_t)(r << 1 | (b >> i & 1));
	return r;
}

static unsigned bit(const uint8_t *p, size_t i) { return p[i / 8] >> (7 - i % 8) & 1u; }

static uint16_t word(const uint8_t *p, size_t at)
{
	uint16_t v = 0;
	for (size_t i = 0; i < 16; i++) v = (uint16_t)(v << 1 | bit(p, at + i));
	return v;
}

bool xn297_decode(const uint8_t *raw, size_t len, struct xn297_frame *f)
{
	uint8_t white[40] = {0}, state = 0x71;   /* x^7 + x^3 + 1 */

	if (len > sizeof(white)) len = sizeof(white);
	for (size_t i = 0; i < len * 8; i++) {
		const unsigned out = state >> 6 & 1u;
		white[i / 8] |= (uint8_t)(out << (7 - i % 8));
		state = (uint8_t)((state << 1 | (out ^ (state >> 2 & 1u))) & 0x7f);
	}
	for (int scrambled = 1; scrambled >= 0; scrambled--) {
		uint16_t crc = 0xffff;
		for (size_t n = 0; n + 16 <= len * 8; n++) {
			if (n >= BITS_MIN && (n % 8 == 0 || (n % 8 == 2 && n >= BITS_MIN + 8))
			    && (uint16_t)(~crc ^ (scrambled ? word(white, n) : 0)) == word(raw, n)) {
				memset(f, 0, sizeof(*f));
				f->bits = (uint16_t)n;
				f->scrambled = scrambled;
				f->enhanced = n % 8 == 2;
				for (size_t i = 0; i < n; i++) f->data[i / 8] |= (uint8_t)((bit(raw, i) ^ (scrambled ? bit(white, i) : 0)) << (7 - i % 8));
				return true;
			}
			const unsigned b = bit(raw, n) ^ (scrambled ? bit(white, n) : 0);
			crc = (uint16_t)(crc << 1 ^ (((crc >> 15) ^ b) & 1u ? 0x1021 : 0));
		}
	}
	return false;
}
