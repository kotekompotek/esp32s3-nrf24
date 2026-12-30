# RF24 compatibility

`VirtualNRF24` emulates the nRF24L01+ at the SPI level, so the
[RF24](https://github.com/nRF24/RF24) library (and others that speak the chip's
register/command set) runs unchanged. This lists how each common RF24 call behaves
on the virtual chip. Verified in loopback with RF24 v1.6.2 on the board
(`selftest_rf24`: channels 0-125, address widths 2-5, CRC 1/2, pipes 0-5, lengths
1-32, dynamic and ACK payloads, IRQ delivery) and on the host (`test_host/chip_test`).

## Fully supported

| RF24 call | Notes |
|---|---|
| `begin()`, `isChipConnected()`, `isPVariant()` | emulates a +(P) variant |
| `setChannel()` / `getChannel()` | 0-125 |
| `setDataRate()` | 1 Mbps, 2 Mbps, 250 kbps |
| `setAddressWidth()` | **2-5** — width 2 is passive catch-any receive |
| `setCRCLength()` / `disableCRC()` | none / 8 / 16 bit |
| `setAutoAck()`, `enableAckPayload()`, `enableDynamicPayloads()`, `setPayloadSize()` | Enhanced ShockBurst |
| `setRetries()` | ARD 250-4000 µs, ARC 0-15 |
| `openWritingPipe()`, `openReadingPipe()` (0-5), `closeReadingPipe()` | multiceiver |
| `startListening()`, `stopListening()` | |
| `write()`, `writeFast()`, `writeAckPayload()`, `startWrite()` | TX + auto-ack + retransmit |
| `available()`, `read()`, `getDynamicPayloadSize()` | |
| `flush_tx()`, `flush_rx()`, `reUseTX()` | |
| `powerUp()`, `powerDown()` | |
| `testRPD()` / `testCarrier()` | received-power / carrier detect (used by the spectrum scan) |
| register I/O (`read_register`, `write_register`), `get_status` | the full register map |
| IRQ pin, `maskIRQ()`, `whatHappened()` | the IRQ pin is driven like the real one. RF24 leaves all three sources masked after `begin()`, so IRQ-driven firmware unmasks with `maskIRQ(false, false, false)`; then RX_DR, TX_DS and MAX_RT fire the `attachInterrupt()` handler. Verified on the board: 10 frames raised the RX_DR handler 10 times, a retry-exhausted send raised the MAX_RT handler. |

## Accepted but no-op (on purpose)

| RF24 call | Why |
|---|---|
| `startConstCarrier()`, `stopConstCarrier()` | an unmodulated continuous carrier is a jammer primitive. The `CONT_WAVE` bit is stored and the calls return cleanly (firmware does not hang), but an explicit guard in the chip keeps the radio silent -- it emits nothing, even if a payload is queued in that mode. |
| `setPALevel()` | mapped to the software power step; the real PA levels/dBm are not calibrated |

## Not supported / differs

| Topic | Difference |
|---|---|
| ACK timing | the ACK leaves 140-290 µs after the frame (the chip: ~130 µs). Set the sender's ARD ≥ 500 µs; RF24's default 1500 µs is fine. |
| `ACTIVATE` (0x50) | not needed — the virtual chip always exposes the +(P) feature set |
| signal strength | `testRPD` is a threshold, not a dBm reading; `S3NRF24::spectrum()` gives a relative dB curve, not calibrated power |
| interop with a real nRF24L01+ | **not yet tested** — see [interop_testing.md](interop_testing.md) |

## Audited against Bruce's nRF24 modules

Every RF24 call Bruce's firmware makes in its nRF24 modules was checked against the
tables above (`src/modules/NRF24/` and the `nrf24_js` scripting binding):

- Passive -- `nrf_common` and `nrf_spectrum`: `begin`, `setChannel`, `setDataRate`,
  `setAutoAck`, `setAddressWidth`, `disableCRC`, `openReadingPipe`, `startListening`,
  `stopListening`, `powerDown`, `testRPD`.
- Scripting API -- `nrf24_js`: adds `isChipConnected`, `openWritingPipe`, `write`,
  `read`, `available`, `setPALevel`.

All of these are **fully supported**, so Bruce's spectrum, scanner and the generic
send/receive scripting API run on the virtual chip unchanged (the same calls the
`selftest_rf24` loopback exercises end to end).

The jammer and MouseJack modules add `setPayloadSize`, `setRetries`, `flush_tx`,
`flush_rx`, `startConstCarrier` and `stopConstCarrier`. Those are not provided as
features here: a continuous carrier (the jammer's core) and HID injection
(MouseJack) act against other people's radio and devices. `startConstCarrier` /
`stopConstCarrier` are accepted so firmware does not hang, but emit nothing -- see
"Accepted but no-op" above.

If a firmware calls something not listed here, it almost certainly still reaches the
chip as a register or command write; open an issue with what it does.
