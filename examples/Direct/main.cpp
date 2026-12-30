/* SPDX-License-Identifier: MIT */
/* S3NRF24 without any emulation. It listens on "2Node"; a line typed into the serial monitor goes to "1Node".
 * The other side: any nRF24L01+ with RF24, channel 76, 1 Mbit/s, dynamic payloads, 5-byte addresses, CRC 16.
 *   /scan  the band    /ch N  the channel    /rate 250|1000|2000    /info  counters */
#include <Arduino.h>
#include <S3NRF24.h>

static S3NRF24 radio;
static const uint8_t here[] = "2Node", there[] = "1Node";

static void command(const String &s)
{
	if (s == "/scan") {
		static float db[126];
		const bool ok = radio.spectrum(db);
		Serial.printf("spectrum: %s\n", ok ? "ok" : "failed");
		for (int i = 0; ok && i < 126; i++) Serial.printf("%d:%.0f%c", i, db[i], i % 14 == 13 ? '\n' : ' ');
	} else if (s.startsWith("/ch ")) {
		Serial.printf("channel: %s\n", radio.setChannel(s.substring(4).toInt()) ? "ok" : "refused");
	} else if (s.startsWith("/rate ")) {
		const int r = s.substring(6).toInt();
		Serial.printf("rate: %s\n", radio.setRate(r == 250 ? S3NRF24::Rate250k : r == 2000 ? S3NRF24::Rate2M : S3NRF24::Rate1M) ? "ok" : "refused");
	} else if (s == "/info") {
		Serial.printf("listening %d, waiting %u, lost %lu, peak %u, error %d, free heap %lu\n", radio.listening(), radio.available(),
			(unsigned long)radio.lost(), radio.peakLevel(), radio.error(), (unsigned long)ESP.getFreeHeap());
	} else {
		const bool ack = !s.startsWith("!");      /* "!text": without asking for an answer */
		const uint32_t t = micros();
		const S3NRF24::Result r = radio.send(there, s.c_str() + !ack, min<size_t>(s.length() - !ack, 32), ack);
		Serial.printf("send: %d (0 ok, 1 no answer), %u retries, %lu us\n", r, radio.lastRetries(), (unsigned long)(micros() - t));
	}
}

void setup()
{
	Serial.begin(115200);
	if (!radio.begin(76, S3NRF24::Rate1M)) { Serial.printf("radio: %d\n", radio.error()); return; }
	radio.openPipe(1, here);
	radio.startListening();
}

void loop()
{
	static String line;
	S3NRF24::Packet p;

	while (radio.read(p)) {
		Serial.printf("pipe %u, %u bytes, level %u, %+ld Hz%s: ", p.pipe, p.len, p.level, (long)p.offsetHz, p.isAckPayload ? ", with the ACK" : "");
		Serial.write(p.data, p.len);
		Serial.println();
	}
	while (Serial.available()) {
		const char c = Serial.read();
		if (c != '\n' && c != '\r') line += c;
		else if (line.length()) { command(line); line = ""; }
	}
}
