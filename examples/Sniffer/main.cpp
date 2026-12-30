/* SPDX-License-Identifier: MIT */
/* NOTE: the 2-byte mode hears only senders in the same 2-byte mode (two preamble bytes, two of address), not an ordinary nRF24 with a 3-5 byte
 * address. For devices with an unknown address use the console's `burst` command, see docs/interop_testing.md. */
/* Passive 2.4 GHz sniffer on a bare ESP32-S3 (no nRF24L01+ chip), driven by the virtual chip's IRQ pin. RECEIVE ONLY.
 *
 * Uses the RF24 library over VirtualNRF24, so the sketch reads exactly like one written for a real module: it waits on the
 * IRQ pin with attachInterrupt() instead of polling. A 2-byte address (SETUP_AW=0) and no CRC
 * make it print whatever a sender in the same 2-byte mode transmits, from loop(). Meant
 * for reverse-engineering your OWN devices: reading what they send. There is no transmit path here -- it never injects,
 * answers or spoofs anything.
 *
 * The pins are build flags; nothing is connected to them:
 *   -DVNRF24_CE=4 -DVNRF24_CSN=5 -DVNRF24_IRQ=6
 * As on a real nRF24L01+, RF24::begin() leaves all three IRQ sources masked, so the sketch unmasks the receive one with
 * maskIRQ() before it can fire.
 *
 * Set SNIFF_SYNC to the two bytes you expect right after the preamble (your device's first address bytes), and SNIFF_CH to
 * its channel. With 0xAA/0x55 it keys on the preamble itself and will trigger on a lot of noise: that is expected without a CRC. */
#include <Arduino.h>
#include <RF24.h>
#include <VirtualNRF24.h>

#ifndef SNIFF_CH
#define SNIFF_CH 76
#endif
#ifndef VNRF24_IRQ
#error "Sniffer waits on the IRQ pin: build with -DVNRF24_IRQ=<pin> (and -DVNRF24_CE / -DVNRF24_CSN)."
#endif
static const uint8_t SNIFF_SYNC[2] = {0xA2, 0x76};   /* change to your device's bytes */

static RF24 radio(VNRF24_CE, VNRF24_CSN);
static volatile bool pending;
static void IRAM_ATTR on_irq() { pending = true; }   /* the virtual chip pulled IRQ low: a packet is waiting */

void setup()
{
	Serial.begin(115200);
	delay(300);
	if (!radio.begin() || !radio.isChipConnected()) { Serial.println("radio: begin failed"); return; }
	radio.setChannel(SNIFF_CH);
	radio.setDataRate(RF24_1MBPS);
	radio.setAddressWidth(2);           /* matches senders in the 2-byte mode with this sync */
	radio.disableCRC();                 /* accept whatever we find */
	radio.setAutoAck(false);            /* never answer: receive only */
	radio.enableDynamicPayloads();      /* each packet carries its own length */
	radio.openReadingPipe(0, SNIFF_SYNC);
	radio.maskIRQ(true, true, false);   /* mask TX_DS and MAX_RT, keep RX_DR: we only receive */
	attachInterrupt(VNRF24_IRQ, on_irq, FALLING);
	radio.startListening();
	Serial.printf("sniffing ch %d (%.3f GHz), sync %02X %02X, IRQ on pin %d, receive only\n",
		SNIFF_CH, 2.400f + SNIFF_CH * 0.001f, SNIFF_SYNC[0], SNIFF_SYNC[1], VNRF24_IRQ);
}

void loop()
{
	if (!pending) return;               /* nothing until the IRQ fires */
	pending = false;

	uint8_t pipe;
	while (radio.available(&pipe)) {    /* drain every packet the interrupt announced */
		uint8_t len = radio.getDynamicPayloadSize();
		if (len == 0 || len > 32) { radio.flush_rx(); break; }
		uint8_t data[32];
		radio.read(data, len);
		Serial.printf("[ch %d  pipe %u]  ", SNIFF_CH, pipe);
		for (uint8_t i = 0; i < len; i++) Serial.printf("%02X ", data[i]);
		Serial.println();
	}
}
