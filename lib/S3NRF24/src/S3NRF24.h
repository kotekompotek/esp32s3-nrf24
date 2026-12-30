/* SPDX-License-Identifier: MIT */
/* Talks to nRF24L01+ modules (Enhanced ShockBurst or the plain frame) with the ESP32-S3's own radio. No chip, no SPI, no pins.
 *
 *   S3NRF24 radio;
 *   const uint8_t node[5] = {'1', 'N', 'o', 'd', 'e'};     // as RF24 takes them: the first byte goes out last
 *   radio.begin(76, S3NRF24::Rate1M);
 *   radio.openPipe(1, node);
 *   radio.startListening();
 *   S3NRF24::Packet p;
 *   if (radio.read(p)) Serial.write(p.data, p.len);
 *   radio.send(node, "hello", 5);                          // S3NRF24::Ok once the other side has acknowledged it
 *
 * Listening costs a fifth to a third of core 1. Wi-Fi and Bluetooth come first: the radio is theirs whenever they want it, and this library has it
 * while they sleep. That is most of the time beside a Wi-Fi station with modem sleep (Arduino's default) or Bluetooth advertising or connected; it is
 * never beside an access point or a station with WiFi.setSleep(false). One object, called from one task. */
#pragma once
#include <Arduino.h>
#include <nrf_radio.h>


class S3NRF24 {
public:
	enum Rate { Rate1M = NRF_1MBPS, Rate2M = NRF_2MBPS, Rate250k = NRF_250KBPS };
	enum Result {
		Ok = 0,
		NoAck = 1,             /* every try went without an answer */
		BadArgument = -1,
		OutsideBand = -2,      /* only if built with -DNRF_TX_ISM_ONLY: sending is for channels 1..82 then, 2400-2483.5 MHz */
		RadioError = -3,       /* see error() */
		Busy = -4              /* Wi-Fi or Bluetooth did not let go of the radio for 0.3 s; nothing was sent */
	};
	struct Packet {
		uint8_t pipe, len;
		uint8_t data[32];
		bool isAckPayload;     /* came with the answer to our send() */
		bool noAck;            /* the sender did not ask for an answer */
		uint16_t level;        /* amplitude at the ADC, 512 is full scale; not calibrated in dBm */
		int32_t offsetHz;      /* the sender's carrier minus ours, rough */
	};

	/* Starts the radio. False: error() has a negative errno. xtalPpb: the crystal's error if known; else what
	 * Preferences has as "xtal_ppb" in "board", or 0. */
	bool begin(uint8_t channel = 76, Rate rate = Rate1M, int32_t xtalPpb = INT32_MIN);
	int error() const { return rc; }

	/* All of these may be changed at any time, while listening too. */
	bool setChannel(uint8_t channel);             /* 0..125: 2400 + channel MHz */
	bool setRate(Rate rate);
	bool setPower(uint8_t step);                  /* 0 (weakest) .. 10 (about 0 dBm by the vendor's table) */
	/* Shift every tuned frequency by the crystal's measured error, in parts per billion (see examples/Calibrate).
	 * persist also stores it in Preferences ("board"/"xtal_ppb"), so begin() uses it next boot. Listening is paused
	 * and resumed around the change. */
	bool setCrystalPpb(int32_t ppb, bool persist = false);
	int32_t crystalPpb() const { return xppb; }
	bool setAddressWidth(uint8_t bytes);          /* 2..5; 2 is receive-only promiscuous/sniffing, matches any sender with that 2-byte sync */
	bool setCrc(uint8_t bytes);                   /* 0..2; with acknowledgement at least 1 */
	bool setRetries(uint32_t pauseUs, uint8_t count);
	/* false: neither answers nor waits for answers. RF24's setAutoAck(false) on the other side, its retries left as they were. */
	bool setAutoAck(bool on);
	/* The old frame without a control field: fixed lengths, no answers. An nRF24 uses it with EN_AA = 0 and ARC = 0, in RF24 that is
	 * setAutoAck(false) and setRetries(0, 0). */
	bool setPlainFrame(bool on);
	/* 0: each packet carries its length (DPL). 1..32: fixed, as the other side has it set; shorter data is filled up with zeros. */
	bool setPayloadSize(uint8_t bytes);

	bool openPipe(uint8_t pipe, const void *address);   /* 0..5; 2..5 share all but the first byte with pipe 1 */
	void closePipe(uint8_t pipe);
	void startListening();
	void stopListening();
	bool listening() const { return on; }

	uint8_t available() const;                    /* packets waiting, at most 16 */
	bool read(Packet &p);
	/* Up to three per pipe. Each goes out with the ACK of a coming packet; needs setPayloadSize(0). */
	bool queueAckPayload(uint8_t pipe, const void *data, uint8_t len);
	void clearAckPayloads();

	/* Sends and waits for the answer, with retries. Interrupts listening, which then goes on. */
	Result send(const void *address, const void *data, uint8_t len, bool wantAck = true);
	uint8_t lastRetries() const { return tries; }

	uint32_t lost() const { return dropped; }     /* good packets that found no room */
	uint16_t peakLevel() const { return nrf_radio_peak(); }                          /* since listening began */
	bool spectrum(float db[126], int passes = 20);   /* dB below full scale for each channel */
	/* A bounded, in-band continuous carrier on channel ch (1..82) for ms (capped at 5000) at the current power, for bench measurement of transmit
	 * power/frequency or crystal calibration against an external reference. Stops by itself; receive resumes after. Not a jammer. */
	bool emitTestTone(uint8_t ch, uint16_t ms = 2000);

private:
	static constexpr uint8_t Room = 16, AckRoom = 3;
	struct AckData { uint8_t len, data[32]; };
	static int onPacket(void *self, const nrf_pkt *p, uint8_t ack[32]);
	static int onPeek(void *self, uint8_t pipe, uint8_t ack[32]);
	int packet(const nrf_pkt &p, uint8_t ack[32]);
	bool put(const nrf_pkt &p, bool isAck);
	void again();
	bool started() const { return up; }

	nrf_cfg cfg = {};
	uint8_t channel = 76, retries = 15, tries = 0, fixed = 0;
	uint32_t pause = 1500;
	bool up = false, on = false, answers = true;
	int rc = -11;
	int32_t xppb = 0;
	Packet ring[Room];
	volatile uint8_t head = 0, count = 0;
	volatile uint32_t dropped = 0;
	AckData acks[NRF_PIPES][AckRoom];
	uint8_t nAcks[NRF_PIPES] = {};
	bool ackOut[NRF_PIPES] = {};                  /* the first of them has been sent, its arrival is not yet known */
	int8_t lastPid[NRF_PIPES];
	uint32_t lastSum[NRF_PIPES];
	uint8_t pid = 0;
};
