/* SPDX-License-Identifier: MIT */
#include "S3NRF24.h"
#include <errno.h>
#ifdef ESP_PLATFORM
#include <Preferences.h>
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
#define LOCK() portENTER_CRITICAL(&mux)
#define UNLOCK() portEXIT_CRITICAL(&mux)
#else
#define LOCK() do { } while (0)
#define UNLOCK() do { } while (0)
#define NRF_FAST
#endif

/* ---- on the frame task, between a packet and its ACK ---- */

NRF_FAST bool S3NRF24::put(const nrf_pkt &p, bool isAck)
{
	if (count == Room) { dropped = dropped + 1; return false; }
	Packet &q = ring[(head + count) % Room];
	q.pipe = p.pipe;
	q.len = p.len;
	memcpy(q.data, p.data, 32);
	q.isAckPayload = isAck;
	q.noAck = p.no_ack;
	q.level = (uint16_t)p.amp;
	q.offsetHz = p.cfo_hz;
	count = count + 1;
	return true;
}

/* Returns the length of the payload that goes with the ACK, or -1 for no ACK. */
NRF_FAST int S3NRF24::packet(const nrf_pkt &p, uint8_t ack[32])
{
	const uint8_t i = p.pipe;
	uint32_t sum = p.len;
	int ret = -1;

	if (i >= NRF_PIPES) return -1;
	for (int k = 0; k < p.len; k++) sum = sum * 16777619u ^ p.data[k];
	LOCK();
	const bool esb = answers && cfg.frame == NRF_FRAME_ESB;
	/* the same again: our ACK got lost. It is answered once more, but not handed on. */
	if (!(esb && !p.no_ack && lastPid[i] == p.pid && lastSum[i] == sum)) {
		if (ackOut[i]) {   /* a new packet: so the last ACK arrived, and its payload with it */
			nAcks[i]--;
			memmove(&acks[i][0], &acks[i][1], nAcks[i] * sizeof(AckData));
			ackOut[i] = false;
		}
		if (!put(p, false)) { UNLOCK(); return -1; }   /* no room: no ACK, the sender will try again */
		lastPid[i] = (int8_t)p.pid;
		lastSum[i] = sum;
	}
	if (esb && !p.no_ack) {
		ret = 0;
		if (nAcks[i] && !fixed) {
			ret = acks[i][0].len;
			memcpy(ack, acks[i][0].data, 32);
			ackOut[i] = true;
		}
	}
	UNLOCK();
	return ret;
}

NRF_FAST int S3NRF24::onPacket(void *self, const nrf_pkt *p, uint8_t ack[32]) { return static_cast<S3NRF24 *>(self)->packet(*p, ack); }

/* What the ACK to the next new packet would carry: so that it can be modulated beforehand. */
NRF_FAST int S3NRF24::onPeek(void *self, uint8_t pipe, uint8_t ack[32])
{
	S3NRF24 *const r = static_cast<S3NRF24 *>(self);
	int ret = 0;

	if (!r->answers || r->cfg.frame != NRF_FRAME_ESB || pipe >= NRF_PIPES) return -1;
	LOCK();
	const uint8_t at = r->ackOut[pipe] ? 1 : 0;
	if (r->nAcks[pipe] > at && !r->fixed) {
		ret = r->acks[pipe][at].len;
		memcpy(ack, r->acks[pipe][at].data, 32);
	}
	UNLOCK();
	return ret;
}

/* ---- the user's side ---- */

bool S3NRF24::begin(uint8_t ch, Rate rate, int32_t xtalPpb)
{
	if (ch > 125) { rc = -EINVAL; return false; }
#ifdef ESP_PLATFORM
	if (xtalPpb == INT32_MIN) {
		Preferences nvs;
		xtalPpb = 0;
		if (nvs.begin("board", true)) { xtalPpb = nvs.getInt("xtal_ppb", 0); nvs.end(); }
	}
#endif
	if (!up) {
		cfg.frame = NRF_FRAME_ESB;
		cfg.aw = 5;
		cfg.crc = 2;
		cfg.dpl = 0x3f;
		for (int i = 0; i < NRF_PIPES; i++) lastPid[i] = -1;
	}
	rc = nrf_radio_init(xtalPpb);
	if (rc) return false;
	xppb = (xtalPpb == INT32_MIN) ? 0 : xtalPpb;
	up = true;
	cfg.rate = (nrf_rate)rate;
	nrf_radio_on_receive(onPacket, onPeek, this);
	nrf_radio_tx_power(7);
	return setChannel(ch);
}

/* The settings have changed: the listener starts over with them. */
void S3NRF24::again() { if (on) startListening(); }

bool S3NRF24::setChannel(uint8_t ch)
{
	if (!up || ch > 125) return false;
	channel = ch;
	rc = nrf_radio_channel(ch);
	again();
	return rc == 0;
}
bool S3NRF24::setRate(Rate r) { if (r < Rate1M || r > Rate250k) return false; nrf_radio_stop(); cfg.rate = (nrf_rate)r; again(); return true; }
bool S3NRF24::setPower(uint8_t step) { if (!up) return false; nrf_radio_stop(); const bool ok = nrf_radio_tx_power(step) == 0; again(); return ok; }
bool S3NRF24::setAddressWidth(uint8_t n) { if (n < 2 || n > 5) return false; nrf_radio_stop(); cfg.aw = n; again(); return true; }
bool S3NRF24::setCrc(uint8_t n) { if (n > 2 || (!n && answers && cfg.frame == NRF_FRAME_ESB)) return false; nrf_radio_stop(); cfg.crc = n; again(); return true; }
bool S3NRF24::setRetries(uint32_t us, uint8_t n) { pause = us; retries = n; return true; }

bool S3NRF24::setAutoAck(bool ack)
{
	if (ack && !cfg.crc) return false;
	nrf_radio_stop();
	answers = ack;
	again();
	return true;
}

bool S3NRF24::setPlainFrame(bool plain)
{
	if (plain ? !fixed : answers && !cfg.crc) return false;   /* a plain frame does not say how long it is: setPayloadSize() first */
	nrf_radio_stop();
	cfg.frame = plain ? NRF_FRAME_SB : NRF_FRAME_ESB;
	again();
	return true;
}

bool S3NRF24::setPayloadSize(uint8_t n)
{
	if (n > 32 || (!n && cfg.frame == NRF_FRAME_SB)) return false;
	nrf_radio_stop();
	fixed = n;
	cfg.dpl = n ? 0 : 0x3f;
	memset(cfg.plen, n, sizeof(cfg.plen));
	again();
	return true;
}

bool S3NRF24::openPipe(uint8_t pipe, const void *address)
{
	const uint8_t *const a = static_cast<const uint8_t *>(address);

	if (pipe >= NRF_PIPES || !a) return false;
	if (pipe >= 2 && (!(cfg.pipes & 2) || memcmp(a + 1, cfg.addr[1] + 1, cfg.aw - 1u))) return false;
	nrf_radio_stop();
	memcpy(cfg.addr[pipe], a, cfg.aw);
	cfg.pipes |= (uint8_t)(1u << pipe);
	lastPid[pipe] = -1;
	again();
	return true;
}

void S3NRF24::closePipe(uint8_t pipe)
{
	if (pipe >= NRF_PIPES) return;
	nrf_radio_stop();
	cfg.pipes &= (uint8_t)~(1u << pipe);
	again();
}

void S3NRF24::startListening()
{
	if (!up) return;
	on = true;
	if (cfg.pipes) nrf_radio_listen(&cfg);
}
void S3NRF24::stopListening() { on = false; nrf_radio_stop(); }

uint8_t S3NRF24::available() const { return count; }

bool S3NRF24::read(Packet &p)
{
	bool ok = false;

	LOCK();
	if (count) {
		p = ring[head];
		head = (uint8_t)((head + 1) % Room);
		count = count - 1;
		ok = true;
	}
	UNLOCK();
	return ok;
}

bool S3NRF24::queueAckPayload(uint8_t pipe, const void *data, uint8_t len)
{
	bool ok = false;

	if (pipe >= NRF_PIPES || !len || len > 32 || fixed || cfg.frame != NRF_FRAME_ESB) return false;
	LOCK();
	if (nAcks[pipe] < AckRoom) {
		acks[pipe][nAcks[pipe]].len = len;
		memcpy(acks[pipe][nAcks[pipe]++].data, data, len);
		ok = true;
	}
	UNLOCK();
	return ok;
}

void S3NRF24::clearAckPayloads()
{
	LOCK();
	memset(nAcks, 0, sizeof(nAcks));
	memset(ackOut, 0, sizeof(ackOut));
	UNLOCK();
}

S3NRF24::Result S3NRF24::send(const void *address, const void *data, uint8_t len, bool wantAck)
{
	const bool ack = wantAck && answers && cfg.frame == NRF_FRAME_ESB;
	const uint8_t size = fixed ? fixed : len;
	uint8_t body[32] = {0};
	nrf_cfg c = cfg;
	nrf_pkt answer;
	Result ret = NoAck;

	if (!address || len > size || size > 32 || (len && !data)) return BadArgument;
	if (!up) return RadioError;
	memcpy(body, data, len);
	c.pipes = 1;
	c.dpl = 1;                 /* an ACK says itself how long it is */
	memcpy(c.addr[0], address, cfg.aw);
	pid = (uint8_t)((pid + 1) & 3);
	for (tries = 0;; tries++) {
		const int r = nrf_radio_send(&c, c.addr[0], pid, !wantAck, body, size, ack, &answer);
		if (r == 0) { ret = Ok; break; }
		if (r < 0) { ret = r == -EPERM ? OutsideBand : r == -EBUSY ? Busy : RadioError; rc = r; break; }
		if (tries == retries) break;
		if (pause >= 2000) delay(pause / 1000); else delayMicroseconds(pause);
	}
	if (ret == Ok && ack && answer.len) {
		LOCK();
		(void)put(answer, true);
		UNLOCK();
	}
	again();
	return ret;
}

bool S3NRF24::spectrum(float db[126], int passes)
{
	if (!up) return false;
	rc = nrf_radio_spectrum(db, passes);
	const int r = nrf_radio_channel(channel);
	if (!rc) rc = r;
	again();
	return rc == 0;
}

bool S3NRF24::emitTestTone(uint8_t ch, uint16_t ms)
{
	if (!up) return false;
	const bool wasOn = on;
	if (wasOn) stopListening();
	rc = nrf_radio_test_tone(ch, ms);
	if (wasOn) startListening();
	return rc == 0;
}

bool S3NRF24::setCrystalPpb(int32_t ppb, bool persist)
{
	const bool wasOn = on;
	if (wasOn) stopListening();
	rc = nrf_radio_set_xtal_ppb(ppb);
	if (wasOn) startListening();
	if (rc) return false;
	xppb = ppb;
#ifdef ESP_PLATFORM
	if (persist) {
		Preferences nvs;
		if (nvs.begin("board", false)) { nvs.putInt("xtal_ppb", ppb); nvs.end(); }
	}
#endif
	return true;
}
