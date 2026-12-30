/* SPDX-License-Identifier: MIT */
/* Enhanced ShockBurst ping with auto-ack on a bare ESP32-S3 (no nRF24L01+ chip). Two boards.
 *
 * The ping board sends an incrementing number and ESB waits for the hardware acknowledgement -- the "pong" -- then prints
 * whether it was acked, how long send() took, and how many tries it needed. The pong board only listens; the acknowledgement
 * is automatic. Build the two roles from this one sketch:
 *   pio run -e pingpong_tx -t upload     # the ping board
 *   pio run -e pingpong    -t upload     # the pong board (default)
 * Keep both on the same channel; they already agree on the address. */
#include <Arduino.h>
#include <S3NRF24.h>

#ifndef PP_CH
#define PP_CH 76
#endif
static const uint8_t ADDR[5] = {'P', 'o', 'n', 'g', '1'};
static S3NRF24 radio;

void setup()
{
	Serial.begin(115200);
	delay(300);
	if (!radio.begin(PP_CH, S3NRF24::Rate1M)) { Serial.printf("radio: %d\n", radio.error()); return; }
	radio.openPipe(1, ADDR);
#ifdef ROLE_TX
	radio.stopListening();
	Serial.printf("ping on ch %d, sending to Pong1\n", PP_CH);
#else
	radio.startListening();
	Serial.printf("pong on ch %d, listening as Pong1 (auto-ack)\n", PP_CH);
#endif
}

#ifdef ROLE_TX
void loop()
{
	static uint32_t n = 0;
	const uint32_t t = micros();
	const S3NRF24::Result r = radio.send(ADDR, &n, sizeof n);
	const uint32_t dt = micros() - t;
	Serial.printf("sent %lu: %s in %lu us (%u tries)\n", (unsigned long)n,
		r == S3NRF24::Ok ? "acked" : r == S3NRF24::NoAck ? "no ack" : "error",
		(unsigned long)dt, radio.lastRetries());
	n++;
	delay(500);
}
#else
void loop()
{
	S3NRF24::Packet p;
	while (radio.read(p)) {
		uint32_t n = 0;
		memcpy(&n, p.data, p.len < 4 ? p.len : 4);
		Serial.printf("got %lu (pipe %u, %u bytes)\n", (unsigned long)n, p.pipe, p.len);
	}
}
#endif
