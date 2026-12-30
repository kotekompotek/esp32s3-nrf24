/* SPDX-License-Identifier: MIT */
/* S3NRF24 (no chip, its own API) talks to the unmodified RF24 library, which drives a virtual chip; between them the modulator, a noisy
 * made-up channel and the demodulator. RF24=path/to/RF24 sh direct_test.sh */
#define main chip_main
#include "chip_test.cpp"
#undef main
#include "S3NRF24.h"
#include <errno.h>

static nrf_radio_rx_fn_t rx_fn; static nrf_radio_peek_fn_t peek_fn; static void *rx_user;
static int direct(const nrf_pkt *p, uint8_t *ack)
{
	uint8_t early[32]; const int e = peek_fn(rx_user, p->pipe, early), n = rx_fn(rx_user, p, ack);
	/* what was staged beforehand is what goes out, unless it was a repetition */
	static int8_t last = -1; if (n >= 0 && last != p->pid && (e != n || memcmp(early, ack, n))) printf("peek %d, ACK %d\n", e, n); last = p->pid;
	return n;
}
extern "C" {
int nrf_radio_init(int32_t) { return 0; }
void nrf_radio_on_receive(nrf_radio_rx_fn_t f, nrf_radio_peek_fn_t p, void *u) { rx_fn = f; peek_fn = p; rx_user = u; B.direct = direct; }
int nrf_radio_channel(uint8_t ch) { B.on = false; B.ch = ch; return 0; }
int nrf_radio_tx_power(int s) { return s > 10 ? -EINVAL : 0; }
int nrf_radio_listen(const nrf_cfg *c) { air_listen(&B, c, B.ch, 0); return 0; }
void nrf_radio_stop(void) { B.on = false; }
int nrf_radio_send(const nrf_cfg *c, const uint8_t *addr, uint8_t pid, bool no_ack, const uint8_t *d, uint8_t len, bool want, nrf_pkt *ack)
{ if (B.ch < 1 || B.ch > 82) return -EPERM; B.on = false; const int r = air_send(&B, c, B.ch, 0, addr, pid, no_ack, d, len, want, ack); pump(); return r; }
uint16_t nrf_radio_peak(void) { return 0; }
int nrf_radio_set_xtal_ppb(int32_t) { return 0; }
int nrf_radio_test_tone(uint8_t, uint32_t) { return 0; }
int nrf_radio_spectrum(float *, int) { return 0; }
}

int main()
{
	const uint8_t addr[][6] = {"1Node", "2Node"};
	uint8_t b[33], d[32];
	for (int rate = 0; rate < 3; rate++) {
		setup(A, B); setup(B, A); B.on = false; B.direct = nullptr; snr_db = 40; loss = 0;
		RF24 a(CE_A, CSN_A);
		S3NRF24 s; S3NRF24::Packet p;
		CHECK(!s.setChannel(5)); CHECK(s.send(addr[0], "x", 1) == S3NRF24::RadioError);
		CHECK(a.begin()); a.setChannel(60); a.setDataRate((rf24_datarate_e)rate);
		CHECK(s.begin(60, (S3NRF24::Rate)rate, 0));
		/* fixed length, as GettingStarted has it */
		a.setPayloadSize(4); CHECK(s.setPayloadSize(4)); a.openWritingPipe(addr[0]); a.openReadingPipe(1, addr[1]); a.stopListening();
		CHECK(s.openPipe(1, addr[0])); s.startListening();
		for (uint32_t i = 0; i < 20; i++) { CHECK(a.write(&i, 4)); CHECK(s.available() == 1); CHECK(s.read(p)); CHECK(p.pipe == 1 && p.len == 4 && !memcmp(p.data, &i, 4) && !p.isAckPayload && !p.noAck); CHECK(!s.read(p)); }
		a.startListening();
		for (uint32_t i = 0; i < 20; i++) { CHECK(s.send(addr[1], &i, 4) == S3NRF24::Ok); CHECK(s.lastRetries() == 0); CHECK(a.available()); a.read(b, 4); CHECK(!memcmp(b, &i, 4)); CHECK(s.listening()); }
		CHECK(s.send(addr[1], "ab", 2) == S3NRF24::Ok); CHECK(a.available()); a.read(b, 4); CHECK(!memcmp(b, "ab\0\0", 4));   /* filled up */
		CHECK(s.send(addr[1], "abcde", 5) == S3NRF24::BadArgument);
		/* dynamic lengths, both ways */
		a.enableDynamicPayloads(); CHECK(s.setPayloadSize(0));
		for (int len = 1; len <= 32; len++) {
			for (auto &q : d) q = rand();
			a.stopListening(); CHECK(a.write(d, len)); CHECK(s.read(p)); CHECK(p.len == len && !memcmp(p.data, d, len));
			a.startListening(); CHECK(s.send(addr[1], d, len) == S3NRF24::Ok); CHECK(a.available()); CHECK(a.getDynamicPayloadSize() == len); a.read(b, len); CHECK(!memcmp(b, d, len));
		}
		/* payloads in the ACK, both ways */
		a.enableAckPayload(); a.stopListening();
		CHECK(s.queueAckPayload(1, "one", 3)); CHECK(s.queueAckPayload(1, "two!", 4)); CHECK(s.queueAckPayload(1, "3", 1)); CHECK(!s.queueAckPayload(1, "4", 1));
		for (const char *w : {"one", "two!", "3"}) { CHECK(a.write("ping", 4)); CHECK(s.read(p)); CHECK(a.available()); const int n = a.getDynamicPayloadSize(); a.read(b, n); CHECK(n == (int)strlen(w) && !memcmp(b, w, n)); }
		CHECK(a.write("ping", 4)); CHECK(!a.available()); CHECK(s.read(p));
		a.startListening(); a.writeAckPayload(1, "back", 4); CHECK(s.send(addr[1], "ping", 4) == S3NRF24::Ok); CHECK(s.read(p)); CHECK(p.isAckPayload && p.len == 4 && !memcmp(p.data, "back", 4)); a.read(b, 4);
		/* no ACK wanted, nobody there, wrong channel */
		a.enableDynamicAck(); a.stopListening(); CHECK(a.write("all", 3, true)); CHECK(s.read(p)); CHECK(p.noAck && p.len == 3);
		a.startListening(); CHECK(s.send(addr[1], "all", 3, false) == S3NRF24::Ok); CHECK(a.available()); a.read(b, 3);
		CHECK(s.setRetries(500, 3)); CHECK(s.send((const uint8_t *)"9Node", "x", 1) == S3NRF24::NoAck); CHECK(s.lastRetries() == 3); CHECK(!a.available());
		CHECK(s.setChannel(100)); CHECK(s.send(addr[1], "x", 1) == S3NRF24::OutsideBand); CHECK(s.setChannel(60));
		/* a full ring: no ACK for what does not fit, nothing lost silently */
		a.stopListening(); for (int i = 0; i < 16; i++) CHECK(a.write(&i, 4)); { int i = 16; CHECK(!a.write(&i, 4)); a.flush_tx(); }
		CHECK(s.available() == 16); CHECK(s.lost() > 0); for (int i = 0; i < 16; i++) { CHECK(s.read(p)); CHECK(!memcmp(p.data, &i, 4)); }
		/* a third of all frames lost: every packet once and in order, whichever side sends */
		s.setRetries(500, 15); a.setRetries(1, 15); loss = 0.3;
		int seen = 0, ok = 0;
		for (int i = 0; i < 60; i++) { ok += a.write(&i, 4); while (s.read(p)) { int g; memcpy(&g, p.data, 4); CHECK(g == seen); seen = g + 1; } }
		CHECK(ok == 60 && seen == 60);
		a.startListening(); seen = ok = 0;
		for (int i = 0; i < 60; i++) { ok += s.send(addr[1], &i, 4) == S3NRF24::Ok; while (a.available()) { int g; a.read(&g, 4); CHECK(g == seen); seen = g + 1; } }
		CHECK(ok == 60 && seen == 60); loss = 0;
		/* six pipes */
		uint8_t six[5] = {0xc1, 0xd2, 0xe3, 0xf4, 0x55}; a.stopListening();
		CHECK(s.openPipe(1, six)); for (int i = 2; i < 6; i++) { six[0]++; CHECK(s.openPipe(i, six)); } { uint8_t no[5] = {1, 2, 3, 4, 5}; CHECK(!s.openPipe(3, no)); CHECK(s.openPipe(0, no)); a.openWritingPipe(no); CHECK(a.write("0", 1)); CHECK(s.read(p) && p.pipe == 0); }
		six[0] = 0xc1; for (int i = 1; i < 6; i++, six[0]++) { a.openWritingPipe(six); CHECK(a.write("p", 1)); CHECK(s.read(p)); CHECK(p.pipe == i); }
		s.closePipe(5); six[0]--; a.openWritingPipe(six); CHECK(!a.write("p", 1)); a.flush_tx();
		/* the plain frame, short addresses, a one-byte CRC */
		CHECK(!s.setPlainFrame(true)); CHECK(!s.setCrc(0)); a.disableDynamicPayloads(); a.setAutoAck(false); a.setPayloadSize(7); a.setAddressWidth(3); a.setCRCLength(RF24_CRC_8);
		CHECK(s.setPayloadSize(7)); CHECK(s.setAutoAck(false)); CHECK(s.setAddressWidth(3)); CHECK(s.setCrc(1));
		for (int plain = 0; plain < 2; plain++) {   /* RF24 without answers, its retries on: still the long frame; retries off: the plain one */
		if (plain) { a.stopListening(); a.setRetries(0, 0); CHECK(s.setPlainFrame(true)); }
		CHECK(s.openPipe(1, addr[0])); a.openWritingPipe(addr[0]); a.openReadingPipe(1, addr[1]);
		CHECK(a.write("1234567", 7)); CHECK(s.read(p)); CHECK(p.len == 7 && !memcmp(p.data, "1234567", 7));
		a.startListening(); CHECK(s.send(addr[1], "7654321", 7) == S3NRF24::Ok); CHECK(a.available()); a.read(b, 7); CHECK(!memcmp(b, "7654321", 7));
		}
		printf("rate %d: %d checks, %d bad\n", rate, checks, bad);
	}
	printf(bad ? "FAILED\n" : "PASSED\n");
	return bad != 0;
}
