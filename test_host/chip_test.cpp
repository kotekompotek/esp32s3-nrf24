/* SPDX-License-Identifier: MIT */
/* The unmodified RF24 library (github.com/nRF24/RF24) drives two virtual chips; between them the real modulator, a noisy
 * made-up channel and the real demodulator. RF24=path/to/RF24 sh chip_test.sh */
#include <RF24.h>
#include <assert.h>
#include <vector>
#include "nrf_chip.h"

SPIClass SPI;
static uint64_t now_us;
static double snr_db = 40, loss = 0;
enum { CE_A = 1, CSN_A, CE_B, CSN_B };

struct side { nrf_chip chip; nrf_air air; nrf_cfg cfg; uint8_t ch; bool on, carrier; int irqs; side *peer; int (*direct)(const nrf_pkt *, uint8_t *); /* no chip: S3NRF24 */ } A, B;

static double gauss() { double u = (rand() + 1.0) / (RAND_MAX + 2.0), v = (rand() + 1.0) / (RAND_MAX + 2.0); return sqrt(-2 * log(u)) * cos(2 * M_PI * v); }
static int sx(uint32_t v) { return (int)(v & 0x3ff) - ((v & 0x200) ? 1024 : 0); }
static std::vector<nrf_pkt> heard;
static void on(void *, const nrf_pkt *p) { heard.push_back(*p); }

static void fly(const nrf_cfg &tx, const nrf_cfg &rx, const uint8_t *addr, uint8_t pid, bool no_ack, const uint8_t *d, uint8_t len)
{
	static nrf_mod m; static nrf_demod dem; static uint32_t w[NRF_BITS_MAX * 160], r[80000]; static int16_t iq[80000];
	uint8_t bits[NRF_BITS_MAX]; nrf_front f = {}; f.low_side = true; f.rate = rx.rate;
	const size_t nb = nrf_build(&tx, addr, pid, no_ack, d, len, bits);
	heard.clear();
	now_us += nb;
	if ((double)rand() / RAND_MAX < loss) return;
	nrf_mod_init(&m, tx.rate, tx.rate == NRF_2MBPS ? 320000 : 160000, 4, 300);
	const size_t n = nrf_modulate(&m, bits, nb, w, NRF_BITS_MAX * 160), nr = n * 2 / 5 + 800;
	const double s = 80 * sqrt(16 / pow(10, snr_db / 10) / 2);
	for (size_t i = 0; i < nr; i++) {
		const double t = (i - 400.0) * 2.5; double I = 5, Q = -8;
		if (t >= 0 && t < n) { I += sx(w[(size_t)t]) * 80 / 300.; Q += sx(w[(size_t)t] >> 10) * 80 / 300.; }
		r[i] = ((uint32_t)lrint(Q + s * gauss()) & 0x3ff) | ((uint32_t)lrint(I + s * gauss()) & 0x3ff) << 10;
	}
	nrf_demod_init(&dem, &rx);
	nrf_demod_run(&dem, iq, nrf_front_run(&f, r, nr, iq), on, nullptr);
}

static int air_send(void *ctx, const nrf_cfg *c, uint8_t ch, uint8_t, const uint8_t *addr, uint8_t pid, bool no_ack, const uint8_t *d, uint8_t len, bool want, nrf_pkt *ack)
{
	side *me = (side *)ctx, *to = me->peer;
	if (to->on && to->ch == ch) {
		uint8_t back[32]; int n = -1; nrf_pkt p;
		to->carrier = true;
		fly(*c, to->cfg, addr, pid, no_ack, d, len);
		if (!heard.empty()) { p = heard[0]; n = to->direct ? to->direct(&p, back) : nrf_chip_receive(&to->chip, &p, back); }
		if (n >= 0 && want) {
			nrf_cfg ac = to->cfg; ac.frame = NRF_FRAME_ESB;
			fly(ac, *c, to->cfg.addr[p.pipe], p.pid, false, back, n);
			if (!heard.empty()) { *ack = heard[0]; return 0; }
		}
	}
	return want ? 1 : 0;
}
static void air_listen(void *ctx, const nrf_cfg *c, uint8_t ch, uint8_t) { side *s = (side *)ctx; s->cfg = *c; s->ch = ch; s->on = true; s->carrier = false; }
static void air_stop(void *ctx) { ((side *)ctx)->on = false; }
static void air_sleep(void *, uint32_t us) { now_us += us; }
static bool air_carrier(void *ctx) { return ((side *)ctx)->carrier; }
static void none(void *, bool) {}
static void wake(void *) {}
static void irq(void *ctx, bool l) { if (!l) ((side *)ctx)->irqs++; }
static void setup(side &s, side &p) { s.peer = &p; s.air = {&s, air_send, air_listen, air_stop, air_sleep, air_carrier, none, wake, irq}; nrf_chip_init(&s.chip, &s.air); }

static void pump() { while (nrf_chip_run(&A.chip) | nrf_chip_run(&B.chip)) {} }
void digitalWrite(int pin, int v)
{
	switch (pin) { case CE_A: nrf_chip_ce(&A.chip, v); break; case CSN_A: nrf_chip_csn(&A.chip, v); break; case CE_B: nrf_chip_ce(&B.chip, v); break; case CSN_B: nrf_chip_csn(&B.chip, v); }
	if (v || pin == CE_A || pin == CE_B) pump();
}
uint8_t SPIClass::transfer(uint8_t b) { const uint8_t a = nrf_chip_spi(&A.chip, b), c = nrf_chip_spi(&B.chip, b); return A.chip.selected ? a : c; }
void pinMode(int, int) {}
void delay(uint32_t ms) { now_us += ms * 1000; }
void delayMicroseconds(uint32_t us) { now_us += us; }
uint32_t millis() { now_us += 5; return now_us / 1000; }
uint32_t micros() { return ++now_us; }

static int bad, checks;
#define CHECK(x) do { checks++; if (!(x)) { bad++; printf("line %d: %s\n", __LINE__, #x); } } while (0)

int main()
{
	const uint8_t addr[][6] = {"1Node", "2Node"};
	uint8_t b[33];
	for (int rate = 0; rate < 3; rate++) {
		setup(A, B); setup(B, A); snr_db = 40; loss = 0;
		RF24 a(CE_A, CSN_A), r(CE_B, CSN_B);
		CHECK(a.begin()); CHECK(r.begin()); CHECK(a.isChipConnected()); CHECK(a.isPVariant());
		for (RF24 *x : {&a, &r}) { CHECK(x->setDataRate((rf24_datarate_e)rate)); CHECK(x->getDataRate() == rate); x->setPALevel(RF24_PA_LOW); CHECK(x->getPALevel() == RF24_PA_LOW); x->setChannel(90); CHECK(x->getChannel() == 90); x->setRetries(5, 15); }
		/* GettingStarted: static payload */
		float v = 3.14f, w = 0;
		a.setPayloadSize(sizeof v); r.setPayloadSize(sizeof v);
		a.openWritingPipe(addr[0]); r.openReadingPipe(1, addr[0]); r.startListening(); a.stopListening();
		for (int i = 0; i < 20; i++) {
			uint8_t pipe = 9; v += i;
			CHECK(a.write(&v, sizeof v)); CHECK(r.available(&pipe)); CHECK(pipe == 1); r.read(&w, sizeof w); CHECK(v == w); CHECK(!r.available());
		}
		/* the other way round */
		r.stopListening(); r.openWritingPipe(addr[1]); a.openReadingPipe(1, addr[1]); a.startListening();
		CHECK(r.write(&v, sizeof v)); CHECK(a.available()); a.read(&w, sizeof w); CHECK(v == w); a.stopListening(); r.startListening();
		/* nobody there */
		r.powerDown(); CHECK(!a.write(&v, sizeof v)); CHECK(a.getARC() == 15); a.flush_tx(); r.powerUp(); r.startListening();
		/* dynamic payloads, every length */
		for (RF24 *x : {&a, &r}) { x->enableDynamicPayloads(); }
		for (int len = 1; len <= 32; len++) { uint8_t d[32]; for (auto &q : d) q = rand(); CHECK(a.write(d, len)); CHECK(r.available()); CHECK(r.getDynamicPayloadSize() == len); r.read(b, len); CHECK(!memcmp(b, d, len)); }
		/* acknowledgement payloads */
		a.enableAckPayload(); r.enableAckPayload();
		for (int i = 0; i < 10; i++) {
			char s[8]; sprintf(s, "ack%d", i);
			r.writeAckPayload(1, s, strlen(s)); CHECK(a.write("ping", 4)); CHECK(r.available()); r.read(b, 4);
			CHECK(a.available()); const int n = a.getDynamicPayloadSize(); memset(b, 0, sizeof b); a.read(b, n); CHECK(!strcmp((char *)b, s));
		}
		r.flush_tx();
		/* the receive FIFO holds three; the fourth is not acknowledged */
		for (int i = 0; i < 3; i++) CHECK(a.write(&i, 4));
		CHECK(r.rxFifoFull()); { int i = 3; CHECK(!a.write(&i, 4)); a.flush_tx(); }
		for (int i = 0; i < 3; i++) { int g = -1; CHECK(r.available()); r.read(&g, 4); CHECK(g == i); }
		/* multicast */
		a.enableDynamicAck(); r.enableDynamicAck(); CHECK(a.write("all", 3, true)); CHECK(r.available()); r.read(b, 3); CHECK(!memcmp(b, "all", 3));
		/* six senders' pipes */
		r.stopListening(); r.disableAckPayload(); uint8_t base[6] = "0Pipe";
		for (int p = 1; p < 6; p++) { base[0] = '0' + p; r.openReadingPipe(p, base); } r.startListening();
		for (int p = 1; p < 6; p++) { uint8_t pipe = 0; base[0] = '0' + p; a.openWritingPipe(base); a.stopListening(); CHECK(a.write(&p, 4)); CHECK(r.available(&pipe)); CHECK(pipe == p); r.read(b, 4); }
		/* streaming and a lossy link: nothing lost or doubled */
		loss = 0.3; int next = 0, fails = 0;
		for (int i = 0; i < 60; i++) { if (!a.write(&i, 4)) { fails++; a.flush_tx(); } while (r.available()) { int g; r.read(&g, 4); CHECK(g >= next); next = g + 1; } }
		CHECK(fails == 0); CHECK(next == 60); loss = 0;
		a.setStatusFlags(RF24_IRQ_ALL); A.irqs = 0; { int i = 1; CHECK(a.write(&i, 4)); r.read(b, 4); } CHECK(A.irqs == 1); a.setStatusFlags(); { int i = 1; CHECK(a.write(&i, 4)); r.read(b, 4); } CHECK(A.irqs == 1);
		for (int i = 0; i < 3; i++) CHECK(a.writeFast(&i, 4)); CHECK(a.txStandBy()); for (int i = 0; i < 3; i++) { CHECK(r.available()); r.read(b, 4); }
		/* no acknowledgement; and no retries either: the nRF2401's plain frames */
		for (int plain = 0; plain < 2; plain++) {
			for (RF24 *x : {&a, &r}) { x->stopListening(); x->setAutoAck(false); x->disableDynamicPayloads(); x->setPayloadSize(16); x->setRetries(5, plain ? 0 : 15); }
			r.startListening(); CHECK(a.write("sixteen bytes ..", 16)); CHECK(r.available()); r.read(b, 16); CHECK(!memcmp(b, "sixteen bytes ..", 16));
		}
		CHECK(r.testRPD());
		printf("%s done: %d checks, %d bad\n", rate == 0 ? "1 Mbit/s" : rate == 1 ? "2 Mbit/s" : "250 kbit/s", checks, bad);
		if (rate == 0) a.printPrettyDetails();
	}
	printf(bad ? "FAILED\n" : "PASSED\n");
	return bad != 0;
}
