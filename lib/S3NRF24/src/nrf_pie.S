/* SPDX-License-Identifier: MIT */
/* The receiver's front end on the ESP32-S3's vector unit; nrf_front_c() in nrf_phy.c says the same in C. */
#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#if CONFIG_IDF_TARGET_ESP32S3

/* void nrf_pie_four(const uint32_t *w, int16_t *iq, size_t groups, const int16_t *k)
 * groups of 16 raw words (Q 9:0, I 19:10; any word address) to 4 complex samples (Q, I), iq 16-byte aligned. Reads up to 32 bytes
 * past the end. k, aligned, 3 x 8: (64, 4096) x 4 to unpack; (0, 1 or -1) x 4 to turn by +-90 degrees; 1 x 8.
 *   z = w << 6: Q is the left-justified low half; the high half times 4096 >> 6 left-justifies I
 *   out = (z0 - z2) + (+-j) (z1 - z3), >> 6 */
	.section .iram1.nrf_pie, "ax"
	.align 4
	.global nrf_pie_four
	.type nrf_pie_four, @function
nrf_pie_four:
	entry	a1, 32
	ee.vld.128.ip	q5, a5, 16
	ee.vld.128.ip	q6, a5, 16
	ee.vld.128.ip	q7, a5, 16
	ssai	6
	ee.ld.128.usar.ip	q4, a2, 16
	ee.vld.128.ip	q0, a2, 16
	loopnez	a4, .Lfour_end
	ee.src.q.ld.ip	q1, a2, 16, q4, q0
	ee.src.q.ld.ip	q2, a2, 16, q0, q1
	ee.src.q.ld.ip	q3, a2, 16, q1, q2
	ee.src.q	q2, q2, q3		/* the four vectors: q4 q0 q1 q2 */
	ee.vsl.32	q4, q4
	ee.vsl.32	q0, q0
	ee.vsl.32	q1, q1
	ee.vsl.32	q2, q2
	ee.vmul.s16	q4, q4, q5
	ee.vmul.s16	q0, q0, q5
	ee.vmul.s16	q1, q1, q5
	ee.vmul.s16	q2, q2, q5
	ee.vunzip.32	q4, q0
	ee.vunzip.32	q1, q2
	ee.vunzip.32	q4, q1			/* z0, z2 */
	ee.vunzip.32	q0, q2			/* z1, z3 */
	ee.vsubs.s16	q4, q4, q1
	ee.vsubs.s16	q0, q0, q2
	ee.vmul.s16	q4, q4, q7
	ee.cmul.s16	q1, q0, q6, 0
	ee.cmul.s16	q1, q0, q6, 1
	ee.vadds.s16	q4, q4, q1
	ee.vst.128.ip	q4, a3, 16
	ee.orq	q4, q3, q3
	ee.vld.128.ip	q0, a2, 16
.Lfour_end:
	retw.n
	.size nrf_pie_four, . - nrf_pie_four

/* void nrf_pie_sum3(int16_t *iq, size_t vectors, int16_t *state): each complex sample plus the two before it, in place.
 * state, aligned, 2 x 8: the last vector, and the last sums of two. */
	.align 4
	.global nrf_pie_sum3
	.type nrf_pie_sum3, @function
nrf_pie_sum3:
	entry	a1, 32
	movi.n	a5, 12
	wur.sar_byte	a5
	mov.n	a6, a4
	ee.vld.128.ip	q0, a6, 16
	ee.vld.128.ip	q1, a6, 16
	mov.n	a7, a2
	loopnez	a3, .Lsum3_end
	ee.vld.128.ip	q2, a2, 16
	ee.src.q	q3, q0, q2
	ee.vadds.s16	q3, q3, q2
	ee.orq	q0, q2, q2
	ee.src.q	q4, q1, q3
	ee.vadds.s16	q4, q4, q2
	ee.orq	q1, q3, q3
	ee.vst.128.ip	q4, a7, 16
.Lsum3_end:
	ee.vst.128.ip	q0, a4, 16
	ee.vst.128.ip	q1, a4, 16
	retw.n
	.size nrf_pie_sum3, . - nrf_pie_sum3

/* void nrf_pie_sum2(int16_t *iq, size_t vectors, int16_t *state): each plus the one before it. */
	.align 4
	.global nrf_pie_sum2
	.type nrf_pie_sum2, @function
nrf_pie_sum2:
	entry	a1, 32
	movi.n	a5, 12
	wur.sar_byte	a5
	ee.vld.128.ip	q0, a4, 0
	mov.n	a7, a2
	loopnez	a3, .Lsum2_end
	ee.vld.128.ip	q2, a2, 16
	ee.src.q	q3, q0, q2
	ee.vadds.s16	q3, q3, q2
	ee.orq	q0, q2, q2
	ee.vst.128.ip	q3, a7, 16
.Lsum2_end:
	ee.vst.128.ip	q0, a4, 0
	retw.n
	.size nrf_pie_sum2, . - nrf_pie_sum2

/* uint32_t nrf_pie_power(const uint32_t *w, size_t vectors, const int16_t *k): the sum of I^2 + Q^2 over every second 16-byte vector.
 * w and k aligned, k: (64, 4096) x 4 as above. */
	.align 4
	.global nrf_pie_power
	.type nrf_pie_power, @function
nrf_pie_power:
	entry	a1, 32
	ee.vld.128.ip	q5, a4, 0
	ssai	6
	movi.n	a6, 32
	ee.zero.accx
	loopnez	a3, .Lpower_end
	ee.vld.128.xp	q0, a2, a6
	ee.vsl.32	q0, q0
	ee.vmul.s16	q0, q0, q5
	ee.vmulas.s16.accx	q0, q0
.Lpower_end:
	movi.n	a7, 12
	ee.srs.accx	a2, a7, 0
	retw.n
	.size nrf_pie_power, . - nrf_pie_power

/* uint32_t nrf_pie_power16(const int16_t *iq, size_t vectors): the sum of the squares, / 16. */
	.align 4
	.global nrf_pie_power16
	.type nrf_pie_power16, @function
nrf_pie_power16:
	entry	a1, 32
	ee.zero.accx
	loopnez	a3, .Lpower16_end
	ee.vld.128.ip	q0, a2, 16
	ee.vmulas.s16.accx	q0, q0
.Lpower16_end:
	movi.n	a7, 4
	ee.srs.accx	a2, a7, 0
	retw.n
	.size nrf_pie_power16, . - nrf_pie_power16

/* void nrf_pie_turn(const int16_t *curve, uint32_t *out, size_t vectors, const int16_t *k): nrf_turn_c() in nrf_phy.c. All aligned.
 * Four samples (I, Q) times the turn, >> 20; then I in 9:0 and Q in 19:10. */
	.align 4
	.global nrf_pie_turn
	.type nrf_pie_turn, @function
nrf_pie_turn:
	entry	a1, 32
	ee.vld.128.ip	q5, a5, 16
	ee.vld.128.ip	q6, a5, 16
	ee.vld.128.ip	q7, a5, 16
	loopnez	a4, .Lturn_end
	ee.vld.128.ip	q0, a2, 16
	ssai	20
	ee.cmul.s16	q1, q0, q5, 0
	ee.cmul.s16	q1, q0, q5, 1
	ssai	6
	ee.andq	q3, q1, q7
	ee.andq	q2, q1, q6
	ee.vsr.32	q3, q3
	ee.orq	q2, q2, q3
	ee.vst.128.ip	q2, a3, 16
.Lturn_end:
	retw.n
	.size nrf_pie_turn, . - nrf_pie_turn

/* void nrf_pie_copy(void *to, const void *from, size_t vectors): both aligned. */
	.align 4
	.global nrf_pie_copy
	.type nrf_pie_copy, @function
nrf_pie_copy:
	entry	a1, 32
	loopnez	a4, .Lcopy_end
	ee.vld.128.ip	q0, a3, 16
	ee.vst.128.ip	q0, a2, 16
.Lcopy_end:
	retw.n
	.size nrf_pie_copy, . - nrf_pie_copy

/* void nrf_pie_save(void *), nrf_pie_restore(const void *): 176 bytes, aligned. An interrupt that uses the vector unit takes it from
 * whichever task had it. Returns and takes CPENABLE too. */
	.align 4
	.global nrf_pie_save
	.type nrf_pie_save, @function
nrf_pie_save:
	entry	a1, 32
	rsr.cpenable	a3
	movi.n	a4, 8
	or	a4, a4, a3
	wsr.cpenable	a4
	rsync
	rur.sar_byte	a5
	rur.accx_0	a6
	rur.accx_1	a7
	s32i.n	a3, a2, 0
	s32i.n	a5, a2, 4
	s32i.n	a6, a2, 8
	s32i.n	a7, a2, 12
	addi	a2, a2, 16
	ee.vst.128.ip	q0, a2, 16
	ee.vst.128.ip	q1, a2, 16
	ee.vst.128.ip	q2, a2, 16
	ee.vst.128.ip	q3, a2, 16
	ee.vst.128.ip	q4, a2, 16
	ee.vst.128.ip	q5, a2, 16
	ee.vst.128.ip	q6, a2, 16
	ee.vst.128.ip	q7, a2, 16
	retw.n
	.size nrf_pie_save, . - nrf_pie_save

	.align 4
	.global nrf_pie_restore
	.type nrf_pie_restore, @function
nrf_pie_restore:
	entry	a1, 32
	l32i.n	a3, a2, 0
	l32i.n	a5, a2, 4
	l32i.n	a6, a2, 8
	l32i.n	a7, a2, 12
	addi	a2, a2, 16
	ee.vld.128.ip	q0, a2, 16
	ee.vld.128.ip	q1, a2, 16
	ee.vld.128.ip	q2, a2, 16
	ee.vld.128.ip	q3, a2, 16
	ee.vld.128.ip	q4, a2, 16
	ee.vld.128.ip	q5, a2, 16
	ee.vld.128.ip	q6, a2, 16
	ee.vld.128.ip	q7, a2, 16
	wur.sar_byte	a5
	wur.accx_0	a6
	wur.accx_1	a7
	wsr.cpenable	a3
	rsync
	retw.n
	.size nrf_pie_restore, . - nrf_pie_restore
#endif
#endif
