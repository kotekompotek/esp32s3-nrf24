/* SPDX-License-Identifier: MIT */
/* Tests on one board, without an nRF24 and without an antenna: frames made by the calibration's tone generator go through the radio's
 * internal loopback, mixer, filter and ADC, and come out of the library. SELFTEST_RF24: through RF24 and the virtual chip, else through
 * S3NRF24. Commands: a letter per test, or "all". */
#include <Arduino.h>
#include <esp_freertos_hooks.h>
#include <nrf_radio.h>
#include <s3_radio.h>
#include "loopgen.h"

static const uint8_t base[5] = {0x31, 0x4e, 0x6f, 0x64, 0x65};
static uint8_t address[6][5];
struct Got { uint8_t pipe, len, data[32]; uint16_t level; int32_t offset; };
struct Setup { nrf_rate rate = NRF_1MBPS; uint8_t ch = 60, aw = 5, crc = 2, fixed = 0; bool ack = false; };

#ifdef SELFTEST_RF24
#include <RF24.h>
#include <VirtualNRF24.h>
static RF24 radio(VNRF24_CE, VNRF24_CSN);
static const char *const what = "RF24 on VirtualNRF24";
static bool lib_begin() { return radio.begin() && radio.isChipConnected(); }
static bool lib_setup(const Setup &s)
{
	static const rf24_datarate_e rates[3] = {RF24_1MBPS, RF24_2MBPS, RF24_250KBPS};
	radio.stopListening();
	radio.setChannel(s.ch);
	radio.setRetries(5, 15);
	radio.setAutoAck(s.ack);
	if (!radio.setDataRate(rates[s.rate])) return false;
	radio.setCRCLength(s.crc == 2 ? RF24_CRC_16 : RF24_CRC_8);
	radio.setAddressWidth(s.aw);
	if (s.fixed) { radio.disableDynamicPayloads(); radio.setPayloadSize(s.fixed); }
	else radio.enableDynamicPayloads();
	for (uint8_t p = 0; p < 6; p++) radio.openReadingPipe(p, address[p]);
	radio.startListening();
	return true;
}
static bool lib_read(Got &g)
{
	if (!radio.available(&g.pipe)) return false;
	g.len = radio.getDynamicPayloadSize();
	if (!g.len) return false;
	radio.read(g.data, g.len);
	g.level = 0; g.offset = 0;
	return true;
}
static uint8_t lib_len(const Setup &s, uint8_t n) { return s.fixed ? s.fixed : n; }
#else
#include <S3NRF24.h>
static S3NRF24 radio;
static const char *const what = "S3NRF24";
static bool lib_begin() { return radio.begin(60); }
static bool lib_setup(const Setup &s)
{
	radio.stopListening();
	bool ok = radio.setChannel(s.ch) && radio.setRate((S3NRF24::Rate)s.rate) && radio.setAddressWidth(s.aw) && radio.setPayloadSize(s.fixed);
	ok = ok && radio.setAutoAck(s.ack) && radio.setCrc(s.crc);
	for (uint8_t p = 0; p < 6; p++) ok = ok && radio.openPipe(p, address[p]);
	radio.startListening();
	return ok;
}
static bool lib_read(Got &g)
{
	S3NRF24::Packet p;
	if (!radio.read(p)) return false;
	g.pipe = p.pipe; g.len = p.len; memcpy(g.data, p.data, 32); g.level = p.level; g.offset = p.offsetHz;
	return true;
}
static uint8_t lib_len(const Setup &s, uint8_t n) { return s.fixed ? s.fixed : n; }
#endif

static bool wait_on(const Setup &s)
{
	nrf_radio_stop();
	loop_off();
	s3r_dirty();                       /* the driver shall set up everything again */
	if (!lib_setup(s)) return false;
	const uint32_t from = nrf_radio_heard_us(), t = millis();
	while (nrf_radio_heard_us() == from && millis() - t < 50) delayMicroseconds(50);
	return true;
}

static const char *const rate_name[3] = {"1M", "2M", "250k"};
static bool explain;                      /* say what was lost */
struct Score { int sent = 0, right = 0, wrong = 0; int64_t level = 0, offset = 0; };
/* n frames, one after the other */
static void frames(const Setup &s, Score &r, int n, int att = 10, int pipe = -1, int len = -1, int level = 0x10)
{
	nrf_cfg c = {};
	uint8_t bits[NRF_BITS_MAX], d[32];
	Got g;

	c.rate = s.rate; c.aw = s.aw; c.crc = s.crc; c.dpl = s.fixed ? 0 : 63;
	loop_on(level);
	delay(1);
	while (lib_read(g)) { }
	for (int i = 0; i < n; i++) {
		const uint8_t l = lib_len(s, len >= 0 ? len : 1 + esp_random() % 32), p = pipe >= 0 ? pipe : esp_random() % 6;
		bool ok = false;
		esp_fill_random(d, sizeof(d));
		loop_send(s.rate, s.ch >= 41, bits, nrf_build(&c, address[p], r.sent & 3, !s.ack, d, l, bits), att);
		r.sent++;
		const uint32_t t = micros();
		while (!ok && micros() - t < 1500) {
			if (!lib_read(g)) continue;
			ok = g.len == l && g.pipe == p && !memcmp(g.data, d, l);
			if (!ok) r.wrong++;
		}
		if (!ok && explain) {
			nrf_stats z;
			nrf_radio_stats(&z, true);
			Serial.printf("  lost: %s, address %d, CRC %d, fixed %d, pipe %d, length %d, level %u: addresses found %lu, good %lu, CRC failed %lu\n", rate_name[s.rate], s.aw, s.crc, s.fixed, p, l, nrf_radio_peak(),
				(unsigned long)z.syncs, (unsigned long)z.good, (unsigned long)z.bad);
			Serial.print("   ");
			for (int k = 0; k < l; k++) Serial.printf(" %02x", d[k]);
			Serial.println();
		} else if (explain) { nrf_stats z; nrf_radio_stats(&z, true); }
		if (ok) { r.right++; r.level += g.level; r.offset += g.offset; }
	}
}
static int weak_level = 0, quiet = 110;   /* a channel without Wi-Fi: 2510 MHz */
static int all_sent, all_right, all_wrong;
static void add(const Score &r) { all_sent += r.sent; all_right += r.right; all_wrong += r.wrong; }

static void channels()
{
	for (int rate = 0; rate < 3; rate++) {
		Score r; String bad;
		for (int ch = 0; ch < 126; ch++) {
			Setup s; s.rate = (nrf_rate)rate; s.ch = ch;
			const int before = r.right, sent = r.sent;
			if (!wait_on(s)) { bad += " refused:" + String(ch); continue; }
			frames(s, r, 6);
			if (r.right - before != r.sent - sent) bad += " " + String(ch) + ":" + String(r.right - before);
		}
		Serial.printf("channels 0..125, %s: %d of %d right, %d wrong%s%s\n", rate_name[rate], r.right, r.sent, r.wrong, bad.length() ? "; incomplete" : "", bad.c_str());
		add(r);
	}
}

static void shapes()
{
	explain = true;
	for (int rate = 0; rate < 3; rate++) {
		Score r; int refused = 0;
		for (int aw = 2; aw <= 5; aw++) for (int crc = 1; crc <= 2; crc++) for (int fixed = 0; fixed < 2; fixed++) {
			for (int k = 0; k < (fixed ? 3 : 1); k++) {
				Setup s; s.rate = (nrf_rate)rate; s.aw = aw; s.crc = crc; s.ch = quiet - 14 + aw * 3 + crc; s.fixed = fixed ? (const uint8_t[]){1, 17, 32}[k] : 0;
				if (!wait_on(s)) { refused++; continue; }
				if (fixed) frames(s, r, 8);
				else for (int len = 1; len <= 32; len++) frames(s, r, 1, 10, len % 6, len);
			}
		}
		Serial.printf("shapes (addresses 2-5, CRC 1-2, pipes 0-5, lengths 1-32 dynamic and fixed), %s: %d of %d right, %d wrong, %d refused\n", rate_name[rate], r.right, r.sent, r.wrong, refused);
		add(r);
	}
	explain = false;
}

/* Down to the noise, with the squelch and without */
static void weak()
{
	for (int rate = 0; rate < 3; rate++) for (int squelch = 1; squelch >= 0; squelch--) {
		nrf_radio_squelch(squelch);
		Setup s; s.rate = (nrf_rate)rate; s.ch = quiet;
		if (!wait_on(s)) continue;
		Serial.printf("weak, %s, squelch %s, level at the ADC and frames right:", rate_name[rate], squelch ? "on " : "off");
		for (int k = 0; k < 10; k++) {
			Score r;
			frames(s, r, 50, 82 + k * 5, -1, -1, weak_level);
			Serial.printf("  %.1f %d%%", r.right ? (double)r.level / r.right : 0.0, r.right * 2);
		}
		Serial.println();
	}
	nrf_radio_squelch(true);
}

/* The answers go out through the antenna: only on a channel inside the band */
static void acks()
{
	for (int rate = 0; rate < 3; rate++) {
		Setup s; s.rate = (nrf_rate)rate; s.ack = true; s.ch = 76;
		nrf_stats z;
		Score r;
		if (!wait_on(s)) continue;
		nrf_radio_stats(&z, true);
		for (int i = 0; i < 100; i++) { frames(s, r, 1); delay(1); }
		nrf_radio_stats(&z, true);
		Serial.printf("answers, %s: %d of %d frames right, %lu answers, %lu of them in time, %lu late; %lu..%lu us after the frame; last stop %ld, turn %lu, verdict %ld us\n", rate_name[rate], r.right, r.sent,
			(unsigned long)z.acks_sent, (unsigned long)z.acks_in_time, (unsigned long)z.acks_late, (unsigned long)z.turn_min_us, (unsigned long)z.turn_max_us, (long)z.stop_us, (unsigned long)z.turn_cost_us, (long)z.verdict_us);
		add(r);
	}
}

/* What tasks have of core 1 */
static volatile uint32_t spins;
static void spinner(void *) { for (;;) { spins = spins + 1; } }
static uint32_t count_spins(uint32_t ms) { const uint32_t a = spins; vTaskDelay(pdMS_TO_TICKS(ms)); return spins - a; }
static void load()
{
	TaskHandle_t h;
	nrf_stats z;
	xTaskCreatePinnedToCore(spinner, "spin", 2048, nullptr, 0, &h, 1);
	nrf_radio_stop(); delay(20);
	const uint32_t free_run = count_spins(500);
	for (int rate = 0; rate < 3; rate++) for (int squelch = 1; squelch >= 0; squelch--) {
		Setup s; s.rate = (nrf_rate)rate;
		nrf_radio_squelch(squelch);
		wait_on(s); delay(50);
		nrf_radio_stats(&z, true);
		const uint32_t got = count_spins(500);
		nrf_radio_stats(&z, true);
		Serial.printf("load, listening, %s, squelch %s: %.1f%% of core 1 (%.1f%% in the demodulator; loud %.1f%%, demodulated %.1f%% of the time; worst run %lu us), lost streams %lu, noise %.1f\n", rate_name[rate], squelch ? "on " : "off",
			100.0 - 100.0 * got / free_run, 100.0 * z.all_cyc / (15.0 * z.samples), 100.0 * z.loud_runs / z.runs, 100.0 * z.busy_runs / z.runs, (unsigned long)z.run_cyc / 240, (unsigned long)z.stream_errors, z.floor);
	}
	nrf_radio_squelch(true);
	vTaskDelete(h);
}

#ifdef SELFTEST_RF24
static volatile uint32_t irq_hits;
static void IRAM_ATTR on_irq() { irq_hits++; }
static void irqtest()
{
	/* The virtual chip drives the IRQ pin and VirtualNRF24 turns it into a real attachInterrupt() callback.
	 * As on a real nRF24, the firmware must unmask the sources first (RF24::begin leaves them all masked). */
	Setup s; s.ch = 76; s.ack = false;
	if (!wait_on(s)) { Serial.println("irq: setup failed"); return; }
	radio.maskIRQ(false, false, false);
	attachInterrupt(VNRF24_IRQ, on_irq, FALLING);

	Score r; irq_hits = 0;
	frames(s, r, 10);                                   /* each received frame raises RX_DR */
	const uint32_t rx = irq_hits;

	s.ack = true; wait_on(s); radio.maskIRQ(false, false, false);
	radio.stopListening(); radio.setRetries(3, 5); radio.openWritingPipe(address[0]);
	irq_hits = 0; int val = 42; radio.write(&val, 4);   /* no responder -> the retries run out -> MAX_RT */
	const uint32_t tx = irq_hits;
	detachInterrupt(VNRF24_IRQ);

	Serial.printf("irq: %d of %d frames received; RX_DR raised the handler %lu, MAX_RT raised it %lu -> %s\n",
		r.right, r.sent, (unsigned long)rx, (unsigned long)tx,
		(rx == (uint32_t)r.right && r.right > 0 && tx > 0) ? "ok" : "FAIL");
}
#endif

#ifndef SELFTEST_RF24
/* The crystal correction (ppb) shifts both the loopback's transmit and its receive tune by the same amount, so reception stays
 * perfect here regardless of the value: this checks the live setter retunes cleanly across the band, not the ppb-to-Hz scale,
 * which needs a second, independent radio (see examples/Calibrate). */
static void xtal()
{
	Setup s; Score a, b, c;
	if (wait_on(s)) frames(s, a, 20);
	const bool ok1 = radio.setCrystalPpb(20000);     /* +20 ppm */
	frames(s, b, 20);
	const bool ok2 = radio.setCrystalPpb(0);
	frames(s, c, 20);
	Serial.printf("xtal: setCrystalPpb %d/%d, ppb now %ld; loopback 0ppb %d/%d, +20000ppb %d/%d, back-0 %d/%d -> %s\n",
		ok1, ok2, (long)radio.crystalPpb(), a.right, a.sent, b.right, b.sent, c.right, c.sent,
		(ok1 && ok2 && b.sent > 0 && b.right == b.sent && c.right == c.sent) ? "ok" : "FAIL");
}
#endif

static void run(char c)
{
	const uint32_t t = millis();
	switch (c) {
	case 'c': channels(); break;
	case 's': shapes(); break;
	case 'w': weak(); break;
	case 'a': acks(); break;
	case 'l': load(); break;
#ifndef SELFTEST_RF24
	case 'x': xtal(); break;
#endif
#ifdef SELFTEST_RF24
	case 'i': irqtest(); break;
#endif
	default: Serial.println("c channels, s shapes, w weak signals, a answers, l load, all"); return;
	}
	nrf_stats z;
	nrf_radio_stats(&z, true);
	Serial.printf("(%lu ms, stream errors %lu, last %lu)\n", (unsigned long)(millis() - t), (unsigned long)z.stream_errors, (unsigned long)z.last_error);
}

void setup()
{
	Serial.begin(115200);
	for (int p = 0; p < 6; p++) { memcpy(address[p], base, 5); address[p][0] += p; if (!p) address[0][4] ^= 0x5a, address[0][2] ^= 0x33, address[0][1] ^= 0xc1; }
	delay(300);
	Serial.printf("%s: %s, free heap %lu\n", what, lib_begin() ? "ready" : "NO RADIO", (unsigned long)ESP.getFreeHeap());
}

void loop()
{
	if (!Serial.available()) { delay(5); return; }
	String l = Serial.readStringUntil('\n');
	l.trim();
	all_sent = all_right = all_wrong = 0;
	if (l[0] == 'q') { quiet = l.substring(1).toInt(); l = ""; }
	if (l[0] == 'w' && l.length() > 1) { weak_level = strtol(l.c_str() + 1, nullptr, 16); l = "w"; }
	if (l == "all") l = "cswal";
	for (char c : l) run(c);
	Serial.printf("total %d of %d right, %d wrong. end\n", all_right, all_sent, all_wrong);
}
