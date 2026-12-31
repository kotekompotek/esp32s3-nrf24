/* SPDX-License-Identifier: MIT */
/* Test console: the unmodified RF24 library on the virtual chip, and the raw radio for BLE tests. Type `help`. */
#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include <VirtualNRF24.h>
#include <s3_radio.h>
#include <errno.h>
#include "xn297.h"

static RF24 radio(VNRF24_CE, VNRF24_CSN);
static uint8_t address[5] = {0xe7, 0xe7, 0xe7, 0xe7, 0xe7};

static void help()
{
	Serial.print("info | details | stats | level | gain N | step N (raw power step) | spectrum [passes] | occupancy [s] (live band, RPD) | scan (RF24 way, RPD)\n"
		"ch N | rate 1|2|250 | pa 0..3 | addr E7E7E7E7E7 (as on the air) | ack 0|1 | dpl 0|1 | size N | retries D N\n"
		"tx TEXT [xN] | rx [seconds]\n"
		"sniff CH [rate] [SYNC4hex] | hunt [rate] [SYNC4hex]   senders in the 2-byte address mode only; for unknown devices: burst\n"
		"band [s]   live: how much of the time each MHz is busy, and the quietest channels for nRF24 and Wi-Fi | band S raw: as a table\n"
		"xn297 CH|all [rate] [ms per channel]   frames of XN297 devices, checked by their CRC | squelch 0|1\n"
		"man CH [SYNChex] [ms] [level]   Manchester FSK frames at 250 kbit/s that begin with SYNC (toy remotes; default 304e)\n"
		"quad [CH] [ms] [level]   the author's toy quadcopter remote: its sticks, whenever they change\n"
		"burst CH|all [rate] [ms per channel] [level]   raw bits of every steady transmission, for tools/bursts.py\n"
		"tone CH [ms] (bounded in-band carrier for power/frequency measurement & xtal calibration, ch 1..82, <=5000 ms)\n"
		"ble rx [s] [37|38|39] | ble tx [s] [deviation Hz] [step]   BLE adverts through the nRF24 receiver and modulator\n"
		"ble scan [s] [us] [step]   active scan: SCAN_REQ [us] behind an advert (150); counts the answers; step -1: sends none\n"
		"ble ping [s] [deviation Hz] [step]   scannable adverts; counts the SCAN_REQ answers of an active scanner\n"
		"ble long [s] [step]   four adverts in the four pieces of one long transmission, names S3-part1..4\n"
		"bench | pie   the vector code against the plain one\n");
}

static void stats(bool clear)
{
	nrf_stats s;
	nrf_radio_stats(&s, clear);
	Serial.printf("runs %lu, stream errors %lu (last %lu) | syncs %lu good %lu bad %lu | tx %lu, ACKs sent %lu late %lu heard %lu\n",
		s.runs, s.stream_errors, s.last_error, s.syncs, s.good, s.bad, s.tx, s.acks_sent, s.acks_late, s.acks_heard);
	Serial.printf("packet end to our ACK: last %lu, %lu..%lu us; our frame's end to RX on: %lu us | worst run of 64 us: %lu us, louder than noise %.0f %%, demodulated %.0f %% | mean load %.0f %%\nlast ACK: receiver stopped after %ld us, switched in %lu us, CRC checked after %ld us\n",
		s.turn_us, s.turn_min_us, s.turn_max_us, s.rx_turn_us, s.run_cyc / 240, 100.0 * s.loud_runs / (s.runs ? s.runs : 1), 100.0 * s.busy_runs / (s.runs ? s.runs : 1),
		s.samples ? s.all_cyc * 100.0 / (s.samples * 15.0) : 0.0, s.stop_us, s.turn_cost_us, s.verdict_us);
}

/* a key ends a test; the rest of the command's own line end does not */
static bool key() { bool k = false; while (Serial.available()) { const int c = Serial.read(); k |= c != '\r' && c != '\n'; } return k; }

static void rx(uint32_t s)
{
	uint32_t n = 0;
	stats(true);
	radio.openReadingPipe(1, address);
	radio.startListening();
	for (uint32_t t = millis(); millis() - t < s * 1000 && !key();) {
		uint8_t pipe, b[33] = {0};
		if (!radio.available(&pipe)) { delay(1); continue; }
		const uint8_t len = radio.isAckPayloadAvailable() ? radio.getDynamicPayloadSize() : radio.getPayloadSize();
		radio.read(b, len);
		if (n++ < 50) { Serial.printf("pipe %u len %u: ", pipe, len); for (int i = 0; i < len; i++) Serial.printf("%02x", b[i]); Serial.printf(" \"%s\"\n", b); }
	}
	radio.stopListening();
	Serial.printf("%lu packets\n", n);
	stats(false);
}

/* ---- BLE: the nRF24's 1 Mbit/s GFSK is close enough to exchange adverts with any Bluetooth device ---- */

static const uint8_t ble_mhz[3] = {2, 26, 80};
static QueueHandle_t ble_q;
static int ble_in(void *, const nrf_pkt *p, uint8_t *) { xQueueSend(ble_q, p, 0); return -1; }

static void ble_rx(uint32_t s, int only)
{
	uint32_t total = 0, ours = 0;
	if (!ble_q) ble_q = xQueueCreate(24, sizeof(nrf_pkt));
	stats(true);
	nrf_radio_on_receive(ble_in, nullptr, nullptr);
	for (uint32_t t = millis(), k = 0; millis() - t < s * 1000 && !key(); k++) {
		const int i = only ? only - 37 : k % 3;
		nrf_cfg c = {};
		c.rate = NRF_1MBPS; c.frame = NRF_FRAME_BLE; c.ble_ch = 37 + i;
		nrf_radio_channel(ble_mhz[i]);
		nrf_radio_listen(&c);
		uint32_t n = 0;
		for (uint32_t u = millis(); millis() - u < 1000;) {
			nrf_pkt p;
			if (xQueueReceive(ble_q, &p, 2) != pdTRUE) continue;
			n++;
			/* other people's adverts are only counted; shown is only the PC's test advert */
			for (int j = 8; j + 7 <= p.len; j++) if (!memcmp(p.data + j, "PC-TEST", 7) && ours++ < 5)
				Serial.printf("  test advert: type %u len %u offset %ld Hz level %lu: \"%.*s\"\n", p.data[0] & 15, p.len, p.cfo_hz, p.amp, p.len - j, (const char *)p.data + j);
		}
		nrf_radio_stop();
		total += n;
		Serial.printf("ble ch %d: %lu adverts with a good CRC, peak level %u\n", 37 + i, n, nrf_radio_peak());
	}
	Serial.printf("total %lu, test adverts %lu\n", total, ours);
	stats(false);
}

static void ble_tx(uint32_t s, uint32_t dev, int step)
{
	/* ADV_NONCONN_IND, random static address, flags, name */
	uint8_t pdu[39] = {0x42, 0}, bits[NRF_BITS_MAX], n = 2;
	const uint8_t adva[6] = {0x24, 0x4c, 0x01, 0x24, 0xf0, 0xc3};
	const char name[] = "S3-nRF24";
	uint32_t sent = 0, err = 0;
	int rc = 0;

	memcpy(pdu + n, adva, 6); n += 6;
	pdu[n++] = 2; pdu[n++] = 1; pdu[n++] = 6;
	pdu[n++] = sizeof(name); pdu[n++] = 9; memcpy(pdu + n, name, 8); n += 8;
	pdu[1] = n - 2;
	nrf_radio_tx_power(step);
	for (uint32_t t = millis(); millis() - t < s * 1000 && !key();) {
		for (int i = 0; i < 3; i++) {
			const size_t nb = ble_build(37 + i, pdu, n, bits);
			int r = nrf_radio_channel(ble_mhz[i]);
			if (!r) r = nrf_radio_send_bits(NRF_1MBPS, dev, bits, nb);
			if (r) { err++; rc = r; } else sent++;
		}
		delay(20);
	}
	Serial.printf("ble tx: %lu sent, %lu errors (%d), deviation %lu Hz, step %d\n", sent, err, rc, dev, step);
}

/* What a frame at 250 kbit/s needs: a transmission longer than a memory bank. Each piece carries an advert of its own; the fourth is
 * modulated while the third plays. */
static nrf_mod *long_mod;
static void long_piece(void *, uint32_t *w, uint32_t from, uint32_t n)
{
	const int part = 1 + from / S3R_PIECE;
	uint8_t pdu[39] = {0x42, 0}, bits[NRF_BITS_MAX], k = 2;
	const uint8_t adva[6] = {(uint8_t)(0x30 + part), 0x4c, 0x01, 0x24, 0xf0, 0xc3};
	memcpy(pdu + k, adva, 6); k += 6;
	pdu[k++] = 9; pdu[k++] = 9; memcpy(pdu + k, "S3-part", 7); k += 7; pdu[k++] = '0' + part;
	pdu[1] = k - 2;
	const size_t used = nrf_modulate(long_mod, bits, ble_build(37, pdu, k, bits), w + 200, n - 200);
	memset(w, 0, 200 * 4); memset(w + 200 + used, 0, (n - 200 - used) * 4);
}
static void ble_long(uint32_t s, int step)
{
	uint32_t sent = 0, err = 0; int rc = 0;
	nrf_radio_stop(); nrf_radio_channel(ble_mhz[0]); nrf_radio_tx_power(step);
	if (!long_mod) long_mod = (nrf_mod *)heap_caps_aligned_calloc(16, 1, sizeof(nrf_mod), MALLOC_CAP_INTERNAL);
	if (!long_mod) { Serial.println("ble long: no memory"); return; }
	nrf_mod_init(long_mod, NRF_1MBPS, 250000, -NRF_IF_MHZ, 300);
	/* past the radio layer, which would have set these */
	s3r_tune(2400 + ble_mhz[0] + NRF_IF_MHZ); s3r_set_tx_step(step);
	for (uint32_t t = millis(); millis() - t < s * 1000 && !key();) {
		int r = s3r_tx_mode();
		if (!r) r = s3r_burst_long(4 * S3R_PIECE, ESP.getCycleCount() + 240 * 200, long_piece, nullptr);
		if (r) { err++; rc = r; } else sent++;
		s3r_rx_mode();
		delay(20);
	}
	Serial.printf("ble long: %lu sent, %lu errors (%d)\n", sent, err, rc);
}

/* An active scan as every phone does it: SCAN_REQ after_us (150 by the standard, +-2) behind an advert's end; a device that hears it in
 * time sends SCAN_RSP. That is the ACK's way (receive, turn, send at the microsecond) tested by equipment that is not ours. */
static struct { uint8_t adv[6]; bool random, mute; volatile bool ready; volatile uint32_t adverts, rsp, new_adv; volatile int64_t at; } target;
static int scan_in(void *, const nrf_pkt *p, uint8_t *)
{
	const uint8_t type = p->data[0] & 15;
	const int64_t now = esp_timer_get_time();
	if (p->len < 8 || (type != 0 && type != 6 && type != 4)) return -1;
	const bool known = target.ready && !memcmp(p->data + 2, target.adv, 6);
	/* advert's end + 150 + 176 (SCAN_REQ) + 150 + at most 376 us (SCAN_RSP), and our own reading */
	if (type == 4) { if (known && now - target.at < 1200) { target.rsp++; target.at = 0; } return -1; }
	if (known) { target.adverts++; target.at = now; return target.mute ? -1 : NRF_RADIO_ANSWER; }
	if (!target.new_adv && p->amp >= 12) { memcpy(target.adv, p->data + 2, 6); target.random = p->data[0] & 0x40; target.new_adv = 1; }
	return -1;
}
static void ble_scan(uint32_t s, uint32_t us, int step)
{
	uint32_t targets = 0;
	nrf_radio_tx_power(step < 0 ? 0 : step);
	stats(true);
	nrf_radio_on_receive(scan_in, nullptr, nullptr);
	target.adverts = target.rsp = 0;
	target.mute = step < 0;
	for (uint32_t t = millis(), k = 0; millis() - t < s * 1000 && !key(); k++) {
		nrf_cfg c = {}; c.rate = NRF_1MBPS; c.frame = NRF_FRAME_BLE; c.ble_ch = 37 + k % 3;
		target.ready = false; target.new_adv = 0;
		nrf_radio_channel(ble_mhz[k % 3]);
		nrf_radio_listen(&c);
		uint32_t left = 1000;   /* a second for a device to turn up, then three with it */
		for (uint32_t u = millis(); millis() - u < left; delay(1)) {
			if (!target.new_adv || target.ready) continue;
			uint8_t pdu[14] = {(uint8_t)(0x43 | (target.random ? 0x80 : 0)), 12, 0x24, 0x4c, 0x01, 0x24, 0xf0, 0xc3}, bits[NRF_BITS_MAX];
			memcpy(pdu + 8, target.adv, 6);
			if (!target.mute && nrf_radio_answer(250000, bits, ble_build(c.ble_ch, pdu, 14, bits), us)) continue;
			targets++; target.ready = true; left = millis() - u + 3000;
		}
		nrf_radio_stop();
	}
	nrf_stats z; nrf_radio_stats(&z, false);
	Serial.printf("ble scan at %lu us%s: %lu devices, %lu of their adverts, SCAN_REQ sent %lu (in time %lu), SCAN_RSP right after %lu\n", us, target.mute ? " MUTE" : "",
		targets, target.adverts, z.acks_sent, z.acks_in_time, target.rsp);
	stats(false);
}

/* A scannable advert: an actively scanning Bluetooth device answers it with SCAN_REQ after 150 us. That tests sending,
 * receiving and the turnaround against equipment that is not ours. */
static void ble_ping(uint32_t s, uint32_t dev, int step)
{
	uint8_t pdu[39] = {0x46, 0}, bits[NRF_BITS_MAX], n = 2;
	const uint8_t adva[6] = {0x24, 0x4c, 0x01, 0x24, 0xf0, 0xc3};
	uint32_t sent[3] = {0}, req[3] = {0}, err = 0;
	int64_t cfo = 0, level = 0;
	float gap = 0, lo = 1e9f, hi = -1e9f;

	memcpy(pdu + n, adva, 6); n += 6;
	pdu[n++] = 9; pdu[n++] = 9; memcpy(pdu + n, "S3-nRF24", 8); n += 8;
	pdu[1] = n - 2;
	nrf_radio_tx_power(step);
	stats(true);
	for (uint32_t t = millis(); millis() - t < s * 1000 && !key();) {
		for (int i = 0; i < 3; i++) {
			nrf_cfg c = {}; nrf_pkt p;
			c.rate = NRF_1MBPS; c.frame = NRF_FRAME_BLE; c.ble_ch = 37 + i;
			const size_t nb = ble_build(37 + i, pdu, n, bits);
			int r = nrf_radio_channel(ble_mhz[i]);
			if (!r) r = nrf_radio_exchange(dev, bits, nb, &c, 600, &p);
			if (r < 0) { err++; continue; }
			sent[i]++;
			if (r == 0 && (p.data[0] & 15) == 3 && p.len == 14 && !memcmp(p.data + 8, adva, 6)) { req[i]++; cfo += p.cfo_hz; level += p.amp; nrf_stats z; nrf_radio_stats(&z, false); const float g = z.gap_cyc / 240.0f - 176; gap += g; if (g < lo) lo = g; if (g > hi) hi = g; }
		}
		delay(15);
	}
	const uint32_t all = req[0] + req[1] + req[2];
	Serial.printf("ble ping: SCAN_REQ to our address after %lu/%lu/%lu of %lu/%lu/%lu adverts (ch 37/38/39), %lu errors, offset %ld Hz, level %ld; the pause read as %.2f us (%.2f..%.2f), 150 by the standard\n",
		req[0], req[1], req[2], sent[0], sent[1], sent[2], err, all ? (long)(cfo / all) : 0, all ? (long)(level / all) : 0, all ? gap / all : 0, lo, hi);
	stats(false);
}

/* The vector front end against the C one: every rate, side and word address, uneven pieces; noise over the ADC's half range (beyond it the
 * vector one clips). Then the cycles of both and of the detector for one run. */
extern "C" void nrf_pie_turn(const int16_t *, uint32_t *, size_t, const int16_t *);
static void pie()
{
	enum { N = 4096 };
	uint32_t *w = (uint32_t *)heap_caps_aligned_alloc(16, (N + 16) * 4, MALLOC_CAP_INTERNAL);
	int16_t *a = (int16_t *)heap_caps_aligned_alloc(16, N + 128, MALLOC_CAP_INTERNAL), *b = (int16_t *)heap_caps_aligned_alloc(16, N + 128, MALLOC_CAP_INTERNAL);
	static nrf_front f, g;
	uint32_t runs = 0, wrong = 0;
	if (!w || !a || !b) { Serial.println("pie: no memory"); free(w); free(a); free(b); return; }
	for (int i = 0; i < N + 16; i++) { const uint32_t r = esp_random(); w[i] = ((r & 0x1ff) - 256 & 0x3ff) | ((r >> 9 & 0x1ff) - 256 & 0x3ff) << 10 | (r & 0xfff00000); }
	for (int rate = 0; rate < 3; rate++) for (int low = 0; low < 2; low++) for (int off = 0; off < 4; off++) for (int t = 0; t < 8; t++) {
		size_t na = 0, nb = 0;
		memset(&f, 0, sizeof(f)); memset(&g, 0, sizeof(g));
		f.rate = g.rate = (nrf_rate)rate; f.low_side = g.low_side = low;
		for (size_t k = 0; k < N;) { size_t p = t ? 1 + esp_random() % 700 : 1024; if (p > N - k) p = N - k; na += nrf_front_run(&f, w + off + k, p, a + 2 * na); k += p; }
		nb = nrf_front_c(&g, w + off, N, b);
		runs++;
		if (na + 6 < nb || na > nb || memcmp(a, b, na * 4)) { if (wrong++ < 3) { size_t i = 0; while (i < na * 2 && a[i] == b[i]) i++; Serial.printf("rate %d low %d off %d: %u of %u, differs at %u: %d %d\n", rate, low, off, na, nb, i, a[i], b[i]); } }
	}
	for (int t = 0; t < 500; t++) {   /* the modulator's turn, against the same in C */
		int16_t __attribute__((aligned(16))) k[24];
		const size_t v = 1 + esp_random() % 40;
		const float x = (esp_random() & 0xffff) * (float)(2 * M_PI / 65536);
		for (int i = 0; i < 4; i++) { k[2 * i] = lrintf(16384 * cosf(x)); k[2 * i + 1] = lrintf(16384 * sinf(x)); k[8 + 2 * i] = k[17 + 2 * i] = 0x3ff; k[9 + 2 * i] = k[16 + 2 * i] = 0; }
		int16_t *const in = (int16_t *)w;
		for (size_t i = 0; i < 4 * v; i++) { const float y = (esp_random() & 0xffff) * (float)(2 * M_PI / 65536), r = 64 * (esp_random() % 512); in[2 * i] = lrintf(r * cosf(y)); in[2 * i + 1] = lrintf(r * sinf(y)); }
		nrf_pie_turn(in, (uint32_t *)a, v, k); nrf_turn_c(in, (uint32_t *)b, v, k);
		runs++;
		if (memcmp(a, b, v * 16)) wrong++;
	}
	nrf_demod *const dp = (nrf_demod *)heap_caps_malloc(sizeof(nrf_demod), MALLOC_CAP_INTERNAL); nrf_cfg c = {};
	if (!dp) { Serial.println("pie: no memory for the detector"); free(w); free(a); free(b); return; }
	nrf_demod &d = *dp; c.aw = 5; c.crc = 2; c.pipes = 3; c.dpl = 63; memset(c.addr[0], 0xe7, 5); memset(c.addr[1], 0xc2, 5);
	uint32_t cyc[3][3];
	for (int rate = 0; rate < 3; rate++) {
		c.rate = (nrf_rate)rate; f.rate = g.rate = c.rate; f.n_held = 0; nrf_demod_init(&d, &c);
		portDISABLE_INTERRUPTS();
		uint32_t t0 = ESP.getCycleCount(); nrf_front_c(&g, w, 1024, b);
		uint32_t t1 = ESP.getCycleCount(); size_t k = nrf_front_run(&f, w, 1024, a);
		uint32_t t2 = ESP.getCycleCount(); nrf_demod_hot(&d, a, k);
		uint32_t t3 = ESP.getCycleCount();
		portENABLE_INTERRUPTS();
		cyc[rate][0] = t1 - t0; cyc[rate][1] = t2 - t1; cyc[rate][2] = t3 - t2;
	}
	Serial.printf("pie: %lu runs, %lu wrong\ncycles for 1024 samples (budget 15360), front in C / front / detector: 1M %lu / %lu / %lu, 2M %lu / %lu / %lu, 250k %lu / %lu / %lu\n", runs, wrong,
		cyc[0][0], cyc[0][1], cyc[0][2], cyc[1][0], cyc[1][1], cyc[1][2], cyc[2][0], cyc[2][1], cyc[2][2]);
	free(w); free(a); free(b); free(dp);
}

static void spectrum(int passes)
{
	static float db[126];
	const int rc = nrf_radio_spectrum(db, passes);
	if (rc) { Serial.printf("spectrum: %d\n", rc); return; }
	for (int i = 0; i < 126; i++) Serial.printf("%s%d:%.0f", i % 14 ? " " : "\n", i, db[i]);
	Serial.print("\n(channel:dB below full scale)\n");
}

/* The band as it is used: the share of time each MHz is busy, live, then the sum and the quietest channels. */
static void band(int seconds, bool raw)
{
	static nrf_band now, sum;
	static float smooth[84];
	memset(&now, 0, sizeof(now)); memset(&sum, 0, sizeof(sum)); memset(smooth, 0, sizeof(smooth));
	const uint32_t t0 = millis();
	bool drawn = false;
	while (millis() - t0 < (uint32_t)seconds * 1000 && !key()) {
		const int rc = nrf_radio_band(&now, 250, raw);
		if (rc) { Serial.printf("band: %d\n", rc); return; }
		nrf_band_merge(&sum, &now);
		if (!raw) {
			for (int i = 0; i < 84; i++) { const float v = nrf_band_share(&now, i, i); smooth[i] += (v > smooth[i] ? 0.6f : 0.25f) * (v - smooth[i]); }
			static const float step[] = {0.50f, 0.30f, 0.18f, 0.10f, 0.06f, 0.03f, 0.01f};
			if (drawn) Serial.print("\x1b[10A");
			drawn = true;
			for (float s : step) {
				char l[85];
				for (int i = 0; i < 84; i++) l[i] = smooth[i] >= s ? '#' : ' ';
				l[84] = 0;
				Serial.printf("%3.0f%% |%s|\n", s * 100, l);
			}
			Serial.print("2400  0---------10--------20--------30--------40--------50--------60--------70--------80---\n"
				"Wi-Fi             1    2    3    4    5    6    7    8    9    10   11   12   13\n");
			Serial.printf("quietest so far: ch %d   (any key: stop)      \n", nrf_band_quiet(&sum, 1, nullptr, 0, 0));
		}
		nrf_band_clear(&now);
	}
	if (raw) for (int i = 0; i < 112; i++) Serial.printf("V %d %.4f %.0f %lu\n", i, nrf_band_share(&sum, i, i), sum.top[i], (unsigned long)sum.seen[i]);
	int q[3];
	for (int i = 0; i < 3; i++) q[i] = nrf_band_quiet(&sum, 1, q, i, 8);
	Serial.printf("quietest nRF24 channels:");
	for (int c : q) if (c >= 0) Serial.printf("  %d (%d MHz, busy %.1f%%)", c, 2400 + c, 100 * nrf_band_share(&sum, c - 1, c + 1));
	Serial.printf("\nWi-Fi channels, busy:");
	int best = 1;
	for (int c : {1, 6, 11}) { Serial.printf("  %d: %.1f%%", c, 100 * nrf_band_wifi(&sum, c)); if (nrf_band_wifi(&sum, c) < nrf_band_wifi(&sum, best)) best = c; }
	Serial.printf("  -> %d\nnoise %.0f dB below full scale, %lu looks, %.1f%% overloaded; band done\n", best, sum.floor, (unsigned long)sum.looks, sum.looks ? 100.0 * sum.clipped / sum.looks : 0.0);
}

/* A live occupancy band like Bruce's NRF Spectrum (nrf_spectrum): all 126 channels, the busiest highlighted, for `seconds`. Receive only. */
static void occupancy(int seconds)
{
	static uint8_t busy[126];
	uint16_t rms[126];
	static const char *bar = " .:-=+*#%@";

	nrf_radio_stop();
	for (uint32_t t = millis(); millis() - t < (uint32_t)seconds * 1000 && !Serial.available();) {
		if (nrf_radio_rpd(busy, rms, 0)) { Serial.println("occupancy: radio busy or error"); return; }
		int top = 0;
		for (int i = 1; i < 126; i++) if (busy[i] > busy[top]) top = i;
		char line[127];
		for (int i = 0; i < 126; i++) line[i] = bar[busy[i] * 9 / 255];
		line[126] = 0;
		Serial.printf("%s\n  busiest ch %d (%.3f GHz) %d%%, relative to the noise floor; 2400 MHz at the left\n", line, top, 2.400f + top * 0.001f, busy[top] * 100 / 255);
		delay(120);
	}
}

/* as RF24's scanner example */
static void scan()
{
	uint8_t v[126] = {0};
	const uint32_t t = millis();
	radio.setAutoAck(false);
	for (int r = 0; r < 10; r++) for (int i = 0; i < 126; i++) { radio.setChannel(i); radio.startListening(); delayMicroseconds(128); radio.stopListening(); v[i] += radio.testRPD(); }
	for (int i = 0; i < 126; i++) Serial.print(v[i], HEX);
	Serial.printf("\n10 passes in %lu ms\n", millis() - t);
	radio.setAutoAck(true);
}

/* ---- 2-byte sync, no CRC, dynamic length. Hears only senders in the same 2-byte mode: an ordinary nRF24 sends one preamble byte and a
 *      3-5 byte address, which the 32-bit sync word (two of preamble, two of address) does not match. Receive only. ---- */
static QueueHandle_t sniff_q;
static int sniff_in(void *, const nrf_pkt *p, uint8_t *) { if (sniff_q) xQueueSend(sniff_q, p, 0); return -1; }

static void sniff_cfg(nrf_cfg &c, int rate, const uint8_t sync[2])
{
	c = {};
	c.rate = rate == 2 ? NRF_2MBPS : rate == 250 ? NRF_250KBPS : NRF_1MBPS;
	c.aw = 2; c.crc = 0; c.pipes = 1; c.dpl = 63;
	c.addr[0][0] = sync[0]; c.addr[0][1] = sync[1];
}

static void sniff(uint8_t ch, int rate, const uint8_t sync[2], uint32_t ms)
{
	if (!sniff_q) sniff_q = xQueueCreate(64, sizeof(nrf_pkt));
	nrf_radio_stop();
	nrf_radio_on_receive(sniff_in, nullptr, nullptr);
	nrf_cfg c; sniff_cfg(c, rate, sync);
	if (nrf_radio_channel(ch) || nrf_radio_listen(&c)) { Serial.println("sniff: radio busy"); nrf_radio_stop(); VirtualNRF24.restore(); return; }
	Serial.printf("sniff ch %u (%.3f GHz) %s, sync %02X%02X, CRC off -- move/power the device...\n",
		ch, 2.400f + ch * 0.001f, rate == 2 ? "2M" : rate == 250 ? "250k" : "1M", sync[0], sync[1]);
	uint32_t n = 0;
	for (uint32_t t = millis(); millis() - t < ms && !key();) {
		nrf_pkt p;
		if (xQueueReceive(sniff_q, &p, 5) != pdTRUE) continue;
		if (n++ < 200) {
			Serial.printf("  lvl %4lu off %+6ld len %2u: ", (unsigned long)p.amp, (long)p.cfo_hz, p.len);
			for (int i = 0; i < p.len; i++) Serial.printf("%02x", p.data[i]);
			Serial.println();
		}
	}
	nrf_radio_stop();
	VirtualNRF24.restore();
	Serial.printf("sniff ch %u: %lu packets, peak level %u\n", ch, n, nrf_radio_peak());
}

/* ---- XN297 receiver for your OWN devices. The chip starts its frames with the 28 bits C710F55; the demodulator looks for the last
 *      24 of them and takes whatever follows (nrf_cfg.any), xn297_decode() finds the length by the CRC. ch < 0: all channels in turn. ---- */
static void xn297(int ch, int rate, uint32_t ms)
{
	if (!sniff_q) sniff_q = xQueueCreate(64, sizeof(nrf_pkt));
	const int from = ch < 0 ? 1 : ch, to = ch < 0 ? 83 : ch;
	uint32_t starts = 0, good = 0;
	Serial.printf("xn297 %s, ch %d..%d, %lu ms each\n", rate == 2 ? "2M" : rate == 250 ? "250k" : "1M", from, to, (unsigned long)ms);
	for (int c0 = from; c0 <= to; c0++) {
		nrf_cfg c = {};
		c.rate = rate == 250 ? NRF_250KBPS : rate == 2 ? NRF_2MBPS : NRF_1MBPS;
		c.frame = NRF_FRAME_SB; c.aw = 4; c.pipes = 2; c.plen[1] = 32; c.any = true;
		c.addr[1][3] = 0x71; c.addr[1][2] = 0x0f; c.addr[1][1] = 0x55;
		nrf_radio_stop();
		xQueueReset(sniff_q);
		nrf_radio_on_receive(sniff_in, nullptr, nullptr);
		if (nrf_radio_channel(c0) || nrf_radio_listen(&c)) { Serial.println("xn297: radio busy"); break; }
		bool quit = false;
		for (uint32_t t = millis(); millis() - t < ms && !(quit = key());) {
			nrf_pkt p; xn297_frame f;
			if (xQueueReceive(sniff_q, &p, 5) != pdTRUE) continue;
			starts++;
			if (!xn297_decode(p.data, p.len, &f)) continue;
			if (good++ >= 200) continue;
			Serial.printf("  ch %2d lvl %4lu off %+6ld %s%s %3u bits: ", c0, (unsigned long)p.amp, (long)p.cfo_hz, f.scrambled ? "scr" : "plain", f.enhanced ? " enh" : "", f.bits);
			for (int i = 0; i < (f.bits + 7) / 8; i++) Serial.printf("%02x", f.data[i]);
			Serial.println();
		}
		if (quit) break;
	}
	nrf_radio_stop();
	VirtualNRF24.restore();
	Serial.printf("xn297 done: %lu starts, %lu with a good CRC (1 start in 600 passes by chance: look for repeats)\n", (unsigned long)starts, (unsigned long)good);
}

/* The remote's frame, sent on ch 43, 54, 65, 75 in turn: 30 4e, then seven bytes whose XOR is bb: check, height stick (00 down, 3e middle,
 * ff up), three more axes (01 middle), two bytes of flags. The bytes come twice; the first readable copy counts. */
static bool quad_copy(const nrf_man &r, uint8_t v[7])
{
	uint32_t w = 0;
	for (int i = 0; i + 56 < r.n; i++) {
		w = w << 1 | (r.bits[i / 8] >> (7 - i % 8) & 1);
		if (i < 15 || (w & 0xffff) != 0x304e) continue;
		uint8_t x = 0, unsure = 0;
		for (int k = 0; k < 7; k++) {
			v[k] = 0;
			for (int j = 0; j < 8; j++) {
				const int b = i + 1 + 8 * k + j;
				v[k] = (uint8_t)(v[k] << 1 | (r.bits[b / 8] >> (7 - b % 8) & 1));
				unsure |= r.unsure[b / 8] >> (7 - b % 8) & 1;
			}
			x ^= v[k];
		}
		if (x == 0xbb && !unsure) return true;
	}
	return false;
}

static void quad(int ch, uint32_t ms, int thr)
{
	nrf_cfg c = {};
	c.rate = NRF_2MBPS; c.aw = 5; c.crc = 2; c.pipes = 1; memset(c.addr[0], 0xe7, 5);
	nrf_radio_stop();
	nrf_radio_on_receive(nullptr, nullptr, nullptr);
	nrf_radio_squelch(false);
	if (nrf_radio_channel(ch) || nrf_radio_listen(&c)) Serial.println("quad: radio busy");
	else {
		Serial.printf("quad ch %d, %lu ms\n", ch, (unsigned long)ms);
		nrf_man r = {};
		r.sync = 0x304e; r.sync_bits = 16;
		uint32_t hits = 0, good = 0;
		uint8_t v[7], last[7] = {};
		const uint32_t t0 = millis();
		while (millis() - t0 < ms) {
			if (!nrf_radio_man(&r, (uint16_t)thr)) { delayMicroseconds(20); if (key()) break; continue; }
			hits++;
			if (!quad_copy(r, v)) continue;
			good++;
			if (good > 1 && !memcmp(v, last, 7)) continue;
			memcpy(last, v, 7);
			Serial.printf("Q %lu level %u  height %3u  axes %4d %4d %4d  flags %02x %02x\n", (unsigned long)(millis() - t0), r.level / 4,
				v[1], (int8_t)v[2], (int8_t)v[3], (int8_t)v[4], v[5], v[6]);
		}
		Serial.printf("quad done: %lu starts, %lu with a good check\n", (unsigned long)hits, (unsigned long)good);
	}
	nrf_radio_stop();
	nrf_radio_squelch(true);
	VirtualNRF24.restore();
}

/* Manchester frames that begin with sync, as they come: M ms level quality% unsure-bits bits hex mask (the unsure bits). */
static void man(int ch, uint32_t sync, int sync_bits, uint32_t ms, int thr)
{
	nrf_cfg c = {};
	c.rate = NRF_2MBPS; c.aw = 5; c.crc = 2; c.pipes = 1; memset(c.addr[0], 0xe7, 5);
	nrf_radio_stop();
	nrf_radio_on_receive(nullptr, nullptr, nullptr);
	nrf_radio_squelch(false);
	if (nrf_radio_channel(ch) || nrf_radio_listen(&c)) Serial.println("man: radio busy");
	else {
		Serial.printf("man ch %d, start %0*lx, %lu ms, louder than %d\n", ch, sync_bits / 4, (unsigned long)sync, (unsigned long)ms, thr);
		nrf_man r = {};
		r.sync = sync; r.sync_bits = (uint8_t)sync_bits;
		uint32_t hits = 0, good = 0;
		const uint32_t t0 = millis();
		while (millis() - t0 < ms) {
			if (!nrf_radio_man(&r, (uint16_t)thr)) { delayMicroseconds(20); if (key()) break; continue; }
			hits++;
			if (r.quality < 50 || r.n < sync_bits + 16) continue;
			good++;
			char s[NRF_MAN_BITS / 4 + 1], x[NRF_MAN_BITS / 4 + 1]; int k = 0;
			for (int i = 0; i + 4 <= r.n; i += 4) {
				const int sh = i % 8 ? 0 : 4;
				x[k] = "0123456789abcdef"[r.unsure[i / 8] >> sh & 15];
				s[k++] = "0123456789abcdef"[r.bits[i / 8] >> sh & 15];
			}
			s[k] = x[k] = 0;
			Serial.printf("M %lu %u %u %u %u %s %s\n", (unsigned long)(millis() - t0), r.level / 4, r.quality, r.weak, r.n, s, x);
		}
		Serial.printf("man done: %lu starts, %lu clean\n", (unsigned long)hits, (unsigned long)good);
	}
	nrf_radio_stop();
	nrf_radio_squelch(true);
	VirtualNRF24.restore();
}

/* Every steady transmission louder than thr as raw bits, whatever its framing; tools/bursts.py reads them. ch < 0: all channels. */
static void burst(int ch, int rate, uint32_t ms, int thr)
{
	struct kept { uint32_t us; uint16_t low, high, n; uint8_t bits[128]; };
	const int max = 48, from = ch < 0 ? 1 : ch, to = ch < 0 ? 83 : ch;
	kept *const k = (kept *)malloc(max * sizeof(kept));
	if (!k) { Serial.println("burst: no memory"); return; }
	Serial.printf("burst rate %d, ch %d..%d, %lu ms each, louder than %d\n", rate, from, to, (unsigned long)ms, thr);
	nrf_radio_squelch(false);
	for (int c0 = from; c0 <= to; c0++) {
		nrf_cfg c = {};
		c.rate = rate == 250 ? NRF_250KBPS : rate == 2 ? NRF_2MBPS : NRF_1MBPS;
		c.aw = 5; c.crc = 2; c.pipes = 1; memset(c.addr[0], 0xe7, 5);
		nrf_radio_stop();
		nrf_radio_on_receive(nullptr, nullptr, nullptr);
		if (nrf_radio_channel(c0) || nrf_radio_listen(&c)) { Serial.println("burst: radio busy"); break; }
		nrf_burst b = {};
		int n = 0; uint32_t unsteady = 0;
		const uint32_t t0 = micros(), unit = rate == 250 ? 8 : 4;
		while (micros() - t0 < ms * 1000 && n < max) {
			if (!nrf_radio_burst(&b, thr)) { delayMicroseconds(20); continue; }
			if (b.low * 2 < b.high) { unsteady++; continue; }
			k[n].us = micros() - t0; k[n].low = b.low / unit; k[n].high = b.high / unit; k[n].n = b.n; memcpy(k[n++].bits, b.bits, sizeof(b.bits));
		}
		const uint16_t peak = nrf_radio_peak();
		nrf_radio_stop();
		if (n || unsteady) Serial.printf("ch %d: %d steady, %lu not, peak %u\n", c0, n, (unsigned long)unsteady, peak);
		for (int i = 0; i < n; i++) {
			Serial.printf("B %d %d %lu %u %u %u ", c0, rate, (unsigned long)k[i].us, k[i].low, k[i].high, k[i].n);
			for (int j = 0; j < (k[i].n + 7) / 8; j++) Serial.printf("%02x", k[i].bits[j]);
			Serial.println();
		}
		if (key()) break;
	}
	free(k);
	nrf_radio_stop();
	nrf_radio_squelch(true);
	VirtualNRF24.restore();
	Serial.println("burst done");
}

/* Sweep 0..83 (the band) at one rate, dwell briefly, report where packets land -- find the device's channel. */
static void hunt(int rate, const uint8_t sync[2])
{
	if (!sniff_q) sniff_q = xQueueCreate(64, sizeof(nrf_pkt));
	nrf_radio_stop();
	nrf_radio_on_receive(sniff_in, nullptr, nullptr);
	Serial.printf("hunt %s, sync %02X%02X: sweeping ch 0..83, keep the device transmitting...\n", rate == 2 ? "2M" : rate == 250 ? "250k" : "1M", sync[0], sync[1]);
	uint32_t best = 0; int best_ch = -1;
	for (int ch = 0; ch <= 83 && !key(); ch++) {
		nrf_cfg c; sniff_cfg(c, rate, sync);
		if (nrf_radio_channel(ch) || nrf_radio_listen(&c)) continue;
		uint32_t n = 0;
		for (uint32_t t = millis(); millis() - t < 150;) { nrf_pkt p; if (xQueueReceive(sniff_q, &p, 5) == pdTRUE) n++; }
		const uint16_t pk = nrf_radio_peak();
		nrf_radio_stop();
		if (n) Serial.printf("  ch %2d: %lu packets, peak %u\n", ch, n, pk);
		if (n > best) { best = n; best_ch = ch; }
	}
	VirtualNRF24.restore();
	if (best_ch >= 0) Serial.printf("hunt: busiest ch %d with %lu packets -- try: sniff %d %s\n", best_ch, best, best_ch, rate == 2 ? "2" : rate == 250 ? "250" : "1");
	else Serial.println("hunt: no packets on any channel (wrong rate/sync, hopping, or not nRF24 framing) -- try the other rate, or occupancy to see raw energy");
}

static void run(String l)
{
	l.trim();
	String a = l.indexOf(' ') < 0 ? l : l.substring(0, l.indexOf(' ')), r = l.substring(a.length());
	r.trim();
	const int v = r.toInt();
	if (a == "help") help();
	else if (a == "stats") stats(false);
	else if (a == "gain") Serial.printf("gain: %d\n", nrf_radio_rx_gain(v));
	else if (a == "step") Serial.printf("step: %d\n", nrf_radio_tx_power(v));
	else if (a == "ch") { radio.setChannel(v); Serial.println(radio.getChannel()); }
	else if (a == "rate") Serial.println(radio.setDataRate(v == 2 ? RF24_2MBPS : v == 250 ? RF24_250KBPS : RF24_1MBPS));
	else if (a == "pa") radio.setPALevel(v);
	else if (a == "ack") radio.setAutoAck((bool)v);
	else if (a == "dpl") { if (v) radio.enableDynamicPayloads(); else radio.disableDynamicPayloads(); }
	else if (a == "size") radio.setPayloadSize(v);
	else if (a == "retries") { int d = 5, n = 15; sscanf(r.c_str(), "%d %d", &d, &n); radio.setRetries(d, n); }
	else if (a == "details") radio.printPrettyDetails();
	else if (a == "pie") pie();
	else if (a == "scan") scan();
	else if (a == "level") { nrf_radio_channel(radio.getChannel()); float f; int p; const int rc = nrf_radio_level(&f, &p); Serial.printf("level: rc %d rms %.1f peak %d of 512\n", rc, f, p); }
	else if (a == "band") band(v ? v : 20, r.endsWith("raw"));
	else if (a == "spectrum") spectrum(v ? v : 20);
	else if (a == "occupancy") occupancy(v ? v : 5);
	else if (a == "tone") { int ch = r.length() ? (int)r.toInt() : 40, ms = 2000; sscanf(r.c_str(), "%*d %d", &ms); int rc = nrf_radio_test_tone((uint8_t)ch, (uint32_t)ms); Serial.printf("tone ch %d (%.3f GHz) %d ms -> %s (measure with an external SDR/counter)\n", ch, 2.400 + ch * 0.001, ms, rc == 0 ? "ok" : rc == -EPERM ? "out of band (use ch 1..82)" : "radio busy/error"); }
	else if (a == "sniff") { int ch = 76, rt = 1; char sh[8] = "55aa"; sscanf(r.c_str(), "%d %d %7s", &ch, &rt, sh); unsigned s0 = 0x55, s1 = 0xaa; sscanf(sh, "%2x%2x", &s0, &s1); const uint8_t sy[2] = {(uint8_t)s0, (uint8_t)s1}; sniff((uint8_t)ch, rt, sy, 15000); }
	else if (a == "hunt") { int rt = v ? v : 1; char sh[8] = "55aa"; sscanf(r.c_str(), "%*d %7s", sh); if (r.indexOf(' ') < 0 && r.length() && !r.toInt()) r.toCharArray(sh, 8); unsigned s0 = 0x55, s1 = 0xaa; sscanf(sh, "%2x%2x", &s0, &s1); const uint8_t sy[2] = {(uint8_t)s0, (uint8_t)s1}; hunt(rt, sy); }
	else if (a == "man") { int ch = 54, ms = 5000, th = 40; char sh[9] = "304e"; sscanf(r.c_str(), "%d %8s %d %d", &ch, sh, &ms, &th); const int sb = 4 * (int)strlen(sh); if (ch < 0 || ch > 83 || sb < 8) Serial.println("man CH [SYNC: 2..8 hex digits] [ms] [level]"); else man(ch, strtoul(sh, nullptr, 16), sb, ms, th); }
	else if (a == "quad") { int ch = 54, ms = 10000, th = 40; sscanf(r.c_str(), "%d %d %d", &ch, &ms, &th); if (ch < 0 || ch > 83) Serial.println("quad [CH] [ms] [level]"); else quad(ch, ms, th); }
	else if (a == "burst") { int ch = -1, rt = 1, ms = 0, th = 40; if (r.length() && !r.startsWith("all")) ch = (int)r.toInt(); sscanf(r.c_str(), "%*s %d %d %d", &rt, &ms, &th); burst(ch > 125 ? 125 : ch, rt, ms > 0 ? ms : ch < 0 ? 150 : 5000, th); }
	else if (a == "squelch") { nrf_radio_squelch(v != 0); Serial.printf("squelch %s\n", v ? "on" : "off: noise goes to the demodulator too"); }
	else if (a == "xn297") { int ch = -1, rt = 1, ms = 0; if (!r.startsWith("all")) ch = r.length() ? (int)r.toInt() : -1; sscanf(r.c_str(), "%*s %d %d", &rt, &ms); xn297(ch > 83 ? 83 : ch, rt, ms > 0 ? ms : ch < 0 ? 300 : 15000); }
	else if (a == "addr") {
		if (r.length() == 10) for (int i = 0; i < 5; i++) address[4 - i] = strtoul(r.substring(i * 2, i * 2 + 2).c_str(), nullptr, 16);
		Serial.printf("address on the air: %02X%02X%02X%02X%02X\n", address[4], address[3], address[2], address[1], address[0]);
	} else if (a == "info") Serial.printf("chip connected %d, P variant %d, radio %d, ch %u, heap %u\n", radio.isChipConnected(), radio.isPVariant(), VirtualNRF24.error(), radio.getChannel(), ESP.getFreeHeap());
	else if (a == "rx") rx(v ? v : 10);
	else if (a == "tx") {
		int n = 1, x = r.lastIndexOf(" x"), ok = 0, tries = 0;
		if (x > 0 && r.substring(x + 2).toInt()) { n = r.substring(x + 2).toInt(); r = r.substring(0, x); }
		radio.stopListening();
		radio.openWritingPipe(address);
		const uint32_t t = micros();
		for (int i = 0; i < n; i++) { if (radio.write(r.c_str(), r.length())) ok++; else radio.flush_tx(); tries += radio.getARC(); }
		Serial.printf("%d of %d write() returned true, %d retries, %lu us each\n", ok, n, tries, (micros() - t) / n);
		stats(false);
	} else if (a == "ble") {
		int s = 0, x = 0, p = 10; char m[6] = "";
		sscanf(r.c_str(), "%5s %d %d %d", m, &s, &x, &p);
		if (!strcmp(m, "rx")) ble_rx(s ? s : 6, x);
		else if (!strcmp(m, "tx")) ble_tx(s ? s : 10, x ? x : 160000, p);
		else if (!strcmp(m, "long")) ble_long(s ? s : 10, x ? x : 10);
		else if (!strcmp(m, "ping")) ble_ping(s ? s : 10, x ? x : 160000, p);
		else if (!strcmp(m, "scan")) ble_scan(s ? s : 10, x ? x : 150, p);
		VirtualNRF24.restore();
	} else if (a == "bench") {
		struct buf { nrf_mod m; uint32_t out[2920]; } *const x = (buf *)heap_caps_aligned_calloc(16, 1, sizeof(buf), MALLOC_CAP_INTERNAL); uint8_t bits[73];
		if (!x) { Serial.println("bench: no memory"); return; }
		for (int i = 0; i < 73; i++) bits[i] = i & 1;
		nrf_mod_init(&x->m, NRF_1MBPS, 160000, 4, 300);
		const uint32_t t = ESP.getCycleCount(); const size_t n = nrf_modulate(&x->m, bits, 73, x->out, 2920);
		Serial.printf("ACK frame: %u samples in %lu us\n", n, (ESP.getCycleCount() - t) / 240);
		free(x);
		/* the parts of a transaction */
		nrf_cfg c = {}; c.aw = 5; c.crc = 2; c.pipes = 1; c.dpl = 63; memset(c.addr[0], 0xe7, 5);
		nrf_pkt p; uint8_t d[8] = {0};
#define TIME(what, call) do { const uint32_t u = micros(); const int rc = (call); Serial.printf("%-28s %6lu us (rc %d)\n", what, micros() - u, rc); } while (0)
		TIME("channel 60", nrf_radio_channel(60)); TIME("channel 62", nrf_radio_channel(62)); TIME("channel 60 again", nrf_radio_channel(60)); TIME("channel 62 again", nrf_radio_channel(62));
		TIME("listen", nrf_radio_listen(&c)); delay(20); TIME("stop", (nrf_radio_stop(), 0));
		for (int i = 0; i < 3; i++) TIME("send, no ACK", nrf_radio_send(&c, c.addr[0], i, true, d, 8, false, &p));
		for (int i = 0; i < 3; i++) TIME("send, wait for an ACK", nrf_radio_send(&c, c.addr[0], i, false, d, 8, true, &p));
		c.rate = NRF_2MBPS; TIME("the first at 2 Mbit/s", nrf_radio_send(&c, c.addr[0], 0, true, d, 8, false, &p));
		c.rate = NRF_250KBPS; TIME("the first at 250 kbit/s", nrf_radio_send(&c, c.addr[0], 0, true, d, 8, false, &p));
		TIME("the second", nrf_radio_send(&c, c.addr[0], 0, true, d, 8, false, &p));
		VirtualNRF24.restore();
	} else Serial.println("? try help");
}

void setup()
{
	Serial.begin(115200);
	delay(300);
	const bool ok = radio.begin();
	radio.enableDynamicPayloads();
	Serial.printf("\nvirtual nRF24 on ESP32-S3: RF24::begin() = %d, radio %d\nnrf> ", ok, VirtualNRF24.error());
}

void loop()
{
	static String line;
	while (Serial.available()) {
		const char c = Serial.read();
		if (c == '\r' || c == '\n') { if (line.length()) { Serial.println(line); run(line); line = ""; Serial.print("nrf> "); } }
		else line += c;
	}
	delay(5);
}
