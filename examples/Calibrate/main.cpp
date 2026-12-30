/* SPDX-License-Identifier: MIT */
/* Measure the ESP32-S3 crystal against a reference transmitter and store the correction. RECEIVE ONLY.
 *
 * The software radio tunes from the chip's crystal, which is a few ppm off nominal. On its own that does not matter (it talks
 * to a copy of itself), but to interoperate with a real nRF24L01+ the carrier has to line up. This sketch listens to a
 * reference device already sending on CAL_CH / CAL_ADDR, averages the measured carrier offset, converts it to parts per
 * billion, applies it live and re-measures, then stores it in Preferences ("board"/"xtal_ppb") so every later begin() uses it.
 *
 * The reference can be a real nRF24L01+ module or a second ESP32-S3 running any transmitter on this channel and address
 * (e.g. RF24's GettingStarted as the transmitter). There is no transmit path here -- it only listens.
 *
 * A second S3 shares nothing but still has its own crystal, so calibrating one to the other aligns the pair; a real nRF24 is
 * the better reference. Re-run after a large temperature change. */
#include <Arduino.h>
#include <S3NRF24.h>

#ifndef CAL_CH
#define CAL_CH 76
#endif
#ifndef CAL_RATE
#define CAL_RATE S3NRF24::Rate1M
#endif
static const uint8_t CAL_ADDR[5] = {'1', 'N', 'o', 'd', 'e'};   /* the reference's address, RF24 byte order */

static S3NRF24 radio;

/* Median carrier offset over up to `want` packets within `ms`. Returns the count used; 0 if too few were heard. */
static int measure(int32_t &median_hz, int want, uint32_t ms)
{
	static int32_t v[128];
	if (want > 128) want = 128;
	int n = 0;
	for (uint32_t t = millis(); n < want && millis() - t < ms;) {
		S3NRF24::Packet p;
		if (radio.read(p)) v[n++] = p.offsetHz;
		else delay(1);
	}
	if (n < 8) return 0;
	for (int i = 1; i < n; i++) { int32_t k = v[i], j = i - 1; while (j >= 0 && v[j] > k) { v[j + 1] = v[j]; j--; } v[j + 1] = k; }
	median_hz = v[n / 2];
	return n;
}

void setup()
{
	Serial.begin(115200);
	delay(300);
	if (!radio.begin(CAL_CH, CAL_RATE)) { Serial.printf("radio: %d\n", radio.error()); return; }
	radio.setAutoAck(false);               /* only listen: never answer the reference */
	radio.openPipe(1, CAL_ADDR);
	radio.startListening();

	const double carrier_hz = (2400.0 + CAL_CH) * 1e6;
	Serial.printf("crystal calibration on ch %d (%.3f GHz), current correction %ld ppb\n",
		CAL_CH, 2.400f + CAL_CH * 0.001f, (long)radio.crystalPpb());
	Serial.println("send from the reference device now (any traffic on this channel and address)...");

	int32_t before;
	int n = measure(before, 64, 10000);
	if (!n) { Serial.println("no reference heard: nothing to calibrate"); return; }

	/* lowering our tune (higher ppb) raises the measured offset, so null it: */
	const int32_t delta = (int32_t)lround(-(double)before * 1e9 / carrier_hz);
	const int32_t want = radio.crystalPpb() + delta;
	Serial.printf("heard %d packets, median offset %ld Hz -> adjust %+ld ppb -> %ld ppb\n", n, (long)before, (long)delta, (long)want);

	radio.setCrystalPpb(want, false);      /* apply live, not stored yet */
	int32_t after;
	if (!measure(after, 64, 10000)) { Serial.println("reference went quiet; not stored"); return; }

	Serial.printf("residual offset now %ld Hz\n", (long)after);
	if (labs(after) <= labs(before)) {
		radio.setCrystalPpb(want, true);   /* good: store it */
		Serial.printf("stored xtal_ppb = %ld; every begin() uses it from now on\n", (long)want);
	} else {
		radio.setCrystalPpb(radio.crystalPpb() - delta, false);   /* worse: undo */
		Serial.println("offset grew -- reference too noisy or unstable; nothing stored, try again");
	}
}

void loop() {}
