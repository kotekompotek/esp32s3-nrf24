/* SPDX-License-Identifier: MIT */
/* ACK payloads over VirtualNRF24: the answering board rides data back on the auto-ack, with no separate transmit. Reads
 * exactly like an RF24 sketch for a real module. Two boards.
 *   pio run -e ackpayload_tx -t upload   # asks
 *   pio run -e ackpayload    -t upload   # answers (default)
 * Pins are build flags; nothing is connected: -DVNRF24_CE=4 -DVNRF24_CSN=5
 *
 * nRF24 ACK payloads are one packet behind: the payload queued now goes out with the acknowledgement of the NEXT packet
 * received, so the first answer is the preloaded one. */
#include <Arduino.h>
#include <RF24.h>
#include <VirtualNRF24.h>

#ifndef AP_CH
#define AP_CH 76
#endif
static RF24 radio(VNRF24_CE, VNRF24_CSN);
static const uint8_t ADDR[6] = "Pong1";

void setup()
{
	Serial.begin(115200);
	delay(300);
	if (!radio.begin()) { Serial.println("radio: begin failed"); return; }
	radio.setChannel(AP_CH);
	radio.setDataRate(RF24_1MBPS);
	radio.enableDynamicPayloads();
	radio.enableAckPayload();
#ifdef ROLE_TX
	radio.openWritingPipe(ADDR);
	radio.stopListening();
	Serial.printf("asking on ch %d\n", AP_CH);
#else
	radio.openReadingPipe(1, ADDR);
	radio.startListening();
	radio.writeAckPayload(1, "hi", 2);        /* the first answer, before any request has come */
	Serial.printf("answering on ch %d with ack payloads\n", AP_CH);
#endif
}

#ifdef ROLE_TX
void loop()
{
	static uint32_t n = 0;
	if (radio.write(&n, sizeof n)) {
		char reply[33] = {0};
		uint8_t len = 0;
		if (radio.isAckPayloadAvailable()) {
			len = radio.getDynamicPayloadSize();
			if (len > 32) len = 32;
			radio.read(reply, len);
		}
		Serial.printf("sent %lu, ack payload: \"%.*s\"\n", (unsigned long)n, len, reply);
	} else {
		Serial.printf("sent %lu, no ack\n", (unsigned long)n);
	}
	n++;
	delay(500);
}
#else
void loop()
{
	uint8_t pipe;
	if (radio.available(&pipe)) {
		uint32_t n = 0;
		uint8_t len = radio.getDynamicPayloadSize();
		if (len > 4) len = 4;
		radio.read(&n, len);
		char reply[16];
		const int rl = snprintf(reply, sizeof reply, "ack %lu", (unsigned long)n);
		radio.writeAckPayload(pipe, reply, rl);   /* rides the acknowledgement of the next packet */
		Serial.printf("got %lu, queued reply \"%s\"\n", (unsigned long)n, reply);
	}
}
#endif
