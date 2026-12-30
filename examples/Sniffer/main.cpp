/* SPDX-License-Identifier: MIT */
/* Passive 2.4 GHz sniffer on a bare ESP32-S3 (no nRF24L01+ chip). RECEIVE ONLY.
 *
 * Sets a 2-byte "address" (SETUP_AW=0 promiscuous) and no CRC, so it catches any nRF24-style packet whose bytes line up with the chosen
 * 2-byte sync, then prints the raw payload. Meant for reverse-engineering your OWN devices: reading what they send. It does not and will
 * not inject or spoof anything — there is no transmit path here.
 *
 * Set SNIFF_SYNC to the two bytes you expect right after the preamble (your device's first address bytes), and SNIFF_CH to its channel.
 * With 0xAA/0x55 it keys on the preamble itself and will trigger on a lot of noise: that is expected without a CRC. */
#include <Arduino.h>
#include <S3NRF24.h>

#ifndef SNIFF_CH
#define SNIFF_CH 76
#endif
static const uint8_t SNIFF_SYNC[2] = {0xA2, 0x76};   /* change to your device's bytes */

static S3NRF24 radio;

void setup()
{
	Serial.begin(115200);
	delay(300);
	if (!radio.begin(SNIFF_CH, S3NRF24::Rate1M)) { Serial.printf("radio: %d\n", radio.error()); return; }
	radio.setAddressWidth(2);     /* promiscuous: match any sender with this 2-byte sync */
	radio.setCrc(0);              /* accept whatever we find */
	radio.setAutoAck(false);      /* never answer: receive only */
	radio.openPipe(0, SNIFF_SYNC);
	radio.startListening();
	Serial.printf("sniffing ch %d (%.3f GHz), sync %02X %02X, receive only\n", SNIFF_CH, 2.400f + SNIFF_CH * 0.001f, SNIFF_SYNC[0], SNIFF_SYNC[1]);
}

void loop()
{
	S3NRF24::Packet p;
	while (radio.read(p)) {
		Serial.printf("[ch %d  %+ld Hz  lvl %u]  ", SNIFF_CH, (long)p.offsetHz, p.level);
		for (int i = 0; i < p.len; i++) Serial.printf("%02X ", p.data[i]);
		Serial.println();
	}
}
