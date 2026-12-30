/* SPDX-License-Identifier: MIT */
/* A 2.4 GHz occupancy scan on a bare ESP32-S3, no nRF24L01+ chip.
 *
 * This reproduces the "NRF Spectrum" tool of offensive-security firmwares (e.g. Bruce's nrf_spectrum / scanChannels): it sweeps every
 * channel, asks "is there energy here?", and keeps a running average so a live view reads as a band. It only listens — nothing is sent.
 *
 * Two ways are shown. S3NRF24::spectrum() gives a calibrated-shape dB curve; nrf_radio_rpd() is the faster carrier-detect sweep that the
 * nRF24's own RPD scanner uses. The jammer and the mouse/keyboard-injection tools that those firmwares also build on the nRF24 are NOT
 * here on purpose: one is a denial-of-service transmitter, the other attacks other people's devices. */
#include <Arduino.h>
#include <S3NRF24.h>

static S3NRF24 radio;

void setup()
{
	Serial.begin(115200);
	delay(300);
	if (!radio.begin()) { Serial.printf("radio: %d\n", radio.error()); return; }
	Serial.println("2.4 GHz occupancy, channel 0 (2400 MHz) at the left, 125 (2525 MHz) at the right. Receive only.");
}

void loop()
{
	static uint8_t busy[126];
	static const char *bar = " .:-=+*#%@";
	uint16_t rms[126];

	if (nrf_radio_rpd(busy, rms, 0)) { Serial.println("radio busy (Wi-Fi/BT has it) or error"); delay(500); return; }

	int top = 0;
	char line[127];
	for (int i = 0; i < 126; i++) { line[i] = bar[busy[i] * 9 / 255]; if (busy[i] > busy[top]) top = i; }
	line[126] = 0;
	Serial.printf("%s  peak ch %d = %.3f GHz\n", line, top, 2.400f + top * 0.001f);
	delay(120);
}
