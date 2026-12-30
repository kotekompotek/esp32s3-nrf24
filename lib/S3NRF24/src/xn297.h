/* SPDX-License-Identifier: MIT */
/* XN297 framing on top of a raw capture (nrf_cfg.any): finds the frame's length by its CRC and takes the whitening off. Plain C. */
#ifndef XN297_H_
#define XN297_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
struct xn297_frame {
	uint16_t bits;      /* address + control field + payload, without the CRC */
	bool scrambled;
	bool enhanced;      /* with the 10-bit control field, so bits % 8 == 2 */
	uint8_t data[40];   /* those bits, unwhitened, in the order on the air. Address: as is; payload bytes: each turned round (xn297_rev) */
};
/* raw: what followed the 71 0F 55 on the air. The CRC does not tell where the address ends. */
bool xn297_decode(const uint8_t *raw, size_t len, struct xn297_frame *f);
uint8_t xn297_rev(uint8_t b);
#ifdef __cplusplus
}
#endif
#endif
