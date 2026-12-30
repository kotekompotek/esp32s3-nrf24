# Testing against real hardware

Everything so far is tested on one ESP32-S3 through its own receive path (internal
loopback) and on the host. **Interop with a real nRF24L01+, and between two
ESP32-S3 boards, has not been done** — no second radio was available. If you have
the hardware, these are the tests that would close that gap. Reports (board,
Arduino-ESP32 version, what was on the other end, channel, rate, result) are very
welcome in Issues.

## A real nRF24L01+ on the other end

Wire a real nRF24L01+ to any MCU running stock RF24. On the ESP32-S3 run the
`direct` example (or `console`). Match on both sides: channel, data rate, address
width, CRC, and address.

1. **S3 receives from the chip.** Chip transmits with auto-ack off; S3 listens
   (`openPipe` + `startListening`). Expect the S3 to print the payloads.
2. **S3 transmits to the chip.** S3 `send(..., wantAck=false)`; chip prints them.
3. **Enhanced ShockBurst both ways.** Auto-ack on. Chip sends, expects the S3's ACK;
   then S3 `send(..., wantAck=true)` and check it reports `Ok` (ACK received).
   Watch the ARD: the S3's ACK is later than a chip's, so keep ARD ≥ 500 µs.
4. **ACK payloads.** `queueAckPayload()` on the S3; the chip should read the payload
   back after its transmit.
5. Repeat 1-3 at 1 Mbps, 2 Mbps, 250 kbps and a few channels across the band.

What to look for: lost frames, CRC failures, wrong lengths, ACK timeouts. The most
likely weak spots are the ACK turnaround at 2 Mbps and 250 kbps sensitivity.

## Two ESP32-S3 boards

Both run `direct` (or `console`), one `startListening()`, the other `send()`.
This checks the TX and RX paths against each other at real distance instead of
through the internal loopback. Try a long payload, dynamic length, and ACK payloads.

## Range and power

Not measured. With an SDR or a power meter, record the occupied bandwidth and the
radiated power per `setPower()` step and per data rate, and confirm nothing lands
outside 2400-2483.5 MHz when transmitting in that band. `setPower()`/`setPALevel()`
are not calibrated to dBm yet; measurements would let us map them.

## ACK timing (measured)

The ACK turnaround was measured on the board (frame end to ACK start, internal loopback):

| rate | ACK sent after | CRC verdict ready |
|---|---|---|
| 1 Mbps | 140-206 µs | ~141 µs |
| 2 Mbps | 140-238 µs | ~136 µs |
| 250 kbps | 235-287 µs | ~276 µs |

A real nRF24L01+ answers ~130 µs after the frame. We are ~10 µs behind at 1/2 Mbps
because the ACK only goes out once the CRC has been checked **in software**, and that
verdict lands at ~140 µs; the chip validates in hardware in parallel, so it can answer
sooner. Pushing our floor below ~140 µs would mean ACK-ing before the frame is known
good, which we do not do. The spread (up to ~206 µs) is the verdict landing right at
the scheduled ACK slot and slipping one interrupt cycle. Keep the sender's ARD ≥ 500 µs;
whether a real chip's ACK-wait window tolerates our 140-240 µs is the key thing to
confirm with hardware.

## Reporting

Please include: board and flash/PSRAM, Arduino-ESP32 version, the other radio and
its firmware, channel, data rate, address width, CRC, auto-ack on/off, and what
happened. A serial log from the `console` build helps.
