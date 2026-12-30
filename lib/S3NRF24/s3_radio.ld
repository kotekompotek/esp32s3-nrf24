/* SPDX-License-Identifier: MIT */
/* The radio's sample memory is 0x3fcc0000..0x3fce0000 (0x403b0000.. on the instruction bus): the program's static image has to end below it.
 * Use: -Wl,-T,s3_radio.ld or -T s3_radio.ld in addition to the normal linker scripts. */
ASSERT(_bss_end <= 0x3fcc0000, "s3_radio: .bss reaches into the sample memory at 0x3fcc0000")
ASSERT(_data_end <= 0x3fcc0000, "s3_radio: .data reaches into the sample memory at 0x3fcc0000")
ASSERT(_iram_end <= 0x403b0000, "s3_radio: IRAM code reaches into the sample memory at 0x403b0000")
