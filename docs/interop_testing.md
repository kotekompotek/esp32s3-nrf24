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

## Running Bruce's own code unchanged

`interop/bruce_dropin/` compiles Bruce's **unmodified** `nrf_common.cpp` and
`nrf_spectrum.cpp` (fetched from upstream, AGPL-3.0, not vendored here) against
VirtualNRF24, with tiny no-op stand-ins for his display/keyboard/config. On the
board Bruce's real `nrf_start()` brings the virtual chip up (`isChipConnected`
true) and his real `scanChannels()` sweeps all 80 channels via
`setChannel`/`startListening`/`stopListening`/`testRPD` -- the radio code runs
drop-in, only the chip beneath it is software. See that folder's README to run it.

## Sniffing one of your own 2.4 GHz devices

No nRF24 module needed: a 2.4 GHz mouse or a toy quadcopter remote is a real
over-the-air transmitter you can receive. This is the first test loopback cannot
do -- the receive chain against real hardware. Receive only, nothing is sent; use
it on your own devices. Flash `pio run -e console -t upload` and open the monitor.

1. Find the channel (works for any protocol):
   - Make the device transmit: move the mouse continuously, or switch on the quad's
     remote so it binds and sends without pause.
   - `occupancy 20` -- the bar that rises only while the device transmits is it. A
     quad remote is continuous and easy; a mouse is bursty, so keep moving it.
   - `band 20` shows the share of time each MHz is busy, which is steadier than
     `occupancy` when a router is near.
   - Wi-Fi and Bluetooth move the bars too. Alternate still and moving scans several
     times; a difference seen once proves nothing.

2. Record what is on the air, whatever its framing:
   - `burst all 1`, `burst all 2`, `burst all 250` print the raw bits of every steady
     transmission. Save the output twice, with the device still and with it sending, and
     run `python tools/bursts.py <file>` on each. It finds nRF24 frames with an unknown
     address by their CRC and lists the bits that repeat.
   - What is there only while the device sends is the device. Single hits with an 8-bit
     CRC are chance; look for repeats of one address.

3. XN297 chips (common in toy quads): `xn297 all 1`, then `xn297 all 250` and
   `xn297 all 2`. It looks for the start all XN297 frames share and prints only what
   passes the CRC. About 1 false start in 600 passes by chance.

4. Manchester-coded FSK (some toy remotes): `man CH SYNC` locks to a frame that begins
   with the hex sync word `SYNC` at 250 kbit/s and prints its bits as they arrive,
   flagging the ones it is unsure of. Find the channel and the first bytes from a
   `burst` capture first.

See [interop_findings.md](interop_findings.md) for two worked examples decoded this way
-- a BLE mouse and a toy quadcopter remote -- and what they do and do not prove.

`sniff`/`hunt` do not find ordinary nRF24 devices, not even with a known address: they
want two preamble bytes and a 2-byte address, a real chip sends one and 3-5. "No packets"
from them says nothing about the device.

This never transmits, so it cannot test our transmitter against real hardware -- that
still needs a real nRF24 we drive, or a second ESP32-S3.

## Two ESP32-S3 boards

Both run `direct` (or `console`), one `startListening()`, the other `send()`.
This checks the TX and RX paths against each other at real distance instead of
through the internal loopback. Try a long payload, dynamic length, and ACK payloads.

## Crystal calibration

The S3 tunes from its own crystal, a few ppm off nominal. That is invisible in
loopback and between two S3s calibrated to each other, but it offsets the carrier
against a real nRF24L01+. `examples/Calibrate` measures and fixes it:

1. Put a reference on the air -- a real nRF24L01+, or a second S3 running any
   transmitter -- on the same channel and address (defaults: ch 76, `1Node`).
2. Flash and run it: `pio run -e calibrate -t upload`, then open the monitor.
3. It averages the measured carrier offset, converts it to parts per billion,
   applies it live, re-measures the residual, and if that improved stores
   `xtal_ppb` in Preferences (`board`/`xtal_ppb`). Every later `begin()` reads it.

From a sketch, `radio.setCrystalPpb(ppb, true)` sets and stores it directly, and
`radio.crystalPpb()` reads the current value. A real nRF24 is the better reference
(a second S3 only aligns the pair). Re-run after a large temperature change.

Note: a correction only aligns the carrier to the reference; it is a relative
measurement, not an absolute one, unless the reference itself is trusted.

### Calibrating against an instrument (absolute)

With an external instrument you can calibrate absolutely rather than relatively.
`radio.emitTestTone(ch, ms)` (console: `tone CH [ms]`) emits a bounded, in-band,
unmodulated carrier on 2400 + ch MHz (ch 1..82, up to 5 s) that stops by itself:

1. `setCrystalPpb(0)`, emit a tone on a known channel, measure its real frequency
   with an SDR or a frequency counter.
2. `ppb = round(-(measured_Hz - nominal_Hz) * 1e9 / nominal_Hz)`; apply it with
   `setCrystalPpb(ppb, true)`.
3. Emit again and confirm the carrier now sits on the nominal frequency.

It is a measurement tool, not a jammer: a single in-band channel, self-stopping. It
is separate from the RF24 `startConstCarrier()` compatibility call, which stays
silent (see docs/RF24_compatibility.md).

## Range and power

Not measured yet. `emitTestTone()` / the console `tone` command give a steady
carrier to read with a power meter: record the radiated power per `setPower()` step
and per data rate, and the occupied bandwidth, and confirm nothing lands outside
2400-2483.5 MHz. `setPower()`/`setPALevel()` are not calibrated to dBm yet;
these measurements would let us map them.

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
