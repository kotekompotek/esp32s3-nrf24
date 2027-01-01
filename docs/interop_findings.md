# Receiving real 2.4 GHz devices on a bare ESP32-S3

Loopback and the host tests show the modem is self-consistent, but they cannot show
it hears a real transmitter. These are the findings from pointing the receiver at
two of the author's own 2.4 GHz devices over the air. **Everything here is passive
receive.** Nothing is transmitted, nothing is injected or spoofed, and the devices
belong to the person doing the test. It is reverse engineering of your own hardware
to learn what it sends — not an attack on anyone else's.

The point for this project: the ESP32-S3's own radio, with no nRF24L01+ chip, picked
up and decoded two unrelated real signals — GFSK at 1 Mbit/s and Manchester-coded FSK
at 250 kbit/s. That exercises the front end, the soft-bit demodulator and the ring on
live signals, which is the one thing loopback cannot cover. It does **not** yet prove
nRF24 framing against a real nRF24L01+ chip: neither device uses nRF24 or XN297 framing,
so that gap (see [interop_testing.md](interop_testing.md)) is still open and needs a
real module or a second board.

The console commands used below — `burst`, `xn297`, `man`, `quad` — are in the
`console` build; `tools/bursts.py` reads a `burst` capture on the PC.

## Method: capture first, guess the protocol later

The receiver only matches a frame once it knows the sync word, and a real device's is
unknown. So the first tool is framing-agnostic: `burst CH|all RATE` records the raw
soft bits of every steady (constant-amplitude, i.e. FSK rather than Wi-Fi) transmission
it hears, and prints them as hex. Run it twice — once with the device silent, once with
it transmitting — and compare: whatever is on the air **only** while the device sends is
the device. `tools/bursts.py` then scans a capture for nRF24 frames with any address (by
CRC), for XN297 starts, and for bit patterns that repeat.

Two cautions learned the hard way:

- **Amplitude alone proves nothing.** Ambient Wi-Fi and Bluetooth push the occupancy and
  level readings up past 300 LSB on their own. Only a pattern that appears and disappears
  with the device is evidence. Alternate on/off captures several times.
- **Test a decoder on a known-good synthetic frame before trusting a zero.** Early
  "not found" results came from filters that could never match a real device
  (`sniff`/`hunt` want a 2-byte address; a real chip sends a longer one). Each capture
  mode here has a host test in `test_host/` that feeds it synthetic frames with noise.

## Device 1 — a dual-mode wireless mouse (dongle mode)

A no-name 2.4 GHz mouse that works both over Bluetooth and through its own USB dongle,
running in dongle mode.

- **It is not nRF24 and not XN297.** It is the **Bluetooth Low Energy link layer** at
  1 Mbit/s, hopping over the even channels 4..78. In dongle mode the maker reuses the BLE
  radio with their own payload — bare input reports, no L2CAP/ATT on top.
- Found with `burst all 1` (still vs moving), then decoding the BLE link layer offline:
  the same access address and CRC-init recovered across packets confirm it is one real
  link, not noise.
- **Reports are 4 bytes: buttons, dX, dY, wheel**, signed. Confirmed by a controlled
  test — moving only left/right made the dX byte dominate (|dX| ≈ 7× |dY| over 47
  reports), the left button set bit 0, the wheel byte went negative/positive with
  scroll direction.
- The reports are **unencrypted**, so any receiver nearby can read this mouse's motion
  while it is in dongle mode. This is the long-known weakness of cheap 2.4 GHz HID
  dongles; here it simply falls out of a passive capture.

Scope: this is reception only. Injecting crafted HID reports into the dongle
(MouseJack-style) is a different, offensive thing and is deliberately **not** done or
provided.

### Security finding: the dongle accepts unauthenticated HID (MouseJack class)

This is the defensive conclusion of the passive analysis above. It is stated so the
weakness is on record and can be mitigated; no working injector, address, key or
step-by-step recipe is given, and none is in this repository.

- **Finding.** The mouse↔dongle link carries bare HID input reports with **no
  encryption and no authentication** (confirmed by passive capture: the access
  address, CRC-init and 4-byte report layout were all recovered from the air alone).
  A receiver therefore cannot tell a genuine report from a forged one.
- **Class.** This is the well-known MouseJack family (Bastille, 2016), which affected
  many cheap 2.4 GHz mouse/keyboard dongles. This particular no-name dongle is in the
  same class.
- **Impact.** In principle a nearby transmitter could impersonate the mouse and, on a
  keyboard dongle of the same design, inject keystrokes — i.e. remote input into the
  host. The exposure is proximity-bounded (2.4 GHz, a few metres) and needs a radio
  that can emulate the link.
- **Why a serial/address filter does not contain it.** Restricting an injector "to
  one's own dongle" by a serial or address constant is cosmetic: the constant is a
  one-line edit and the injection engine itself works against any dongle of the class.
  The capability, not the chosen target, is what matters, so this project does not
  ship that engine.
- **Mitigations.**
  - Use the mouse in its **Bluetooth mode** (bonded, encrypted) rather than through
    the 2.4 GHz dongle where a choice exists.
  - Prefer input devices whose dongles use an **authenticated, encrypted** link
    (Enhanced ShockBurst + AES, or a vendor's signed/paired protocol), or Bluetooth
    with bonding.
  - Treat an unauthenticated 2.4 GHz dongle as carrying its input in the clear: do not
    rely on it where nearby RF injection is part of the threat model.

## Device 2 — a toy quadcopter remote

A no-name toy quadcopter's remote. Tested with the remote alone (quad powered off) so
nothing could fly; the signal was confirmed to vanish when the remote was switched off.

- **Not nRF24, not XN297.** It is **Manchester-coded FSK at ~250 kbit/s** (4 µs per bit,
  high-then-low = 1). It hops ch 43 → 54 → 65 → 75, about 15 ms per channel, a 60 ms
  cycle, with a short steady tone before some frames.
- The receiver for this is generic: `man CH [SYNC] [ms] [level]` locks to a Manchester
  frame that begins with a given sync word and prints its bits as they arrive, marking
  any bit it is unsure of. It reads bits **as they stream**, because the soft-bit ring
  holds only ~1 ms, and judges each bit on its own, because the level drifts within a
  frame. (`test_host/man_test.c` checks it on synthetic frames with noise and carrier
  offset, and that pure noise yields no frame.)
- **Frame:** it starts `30 4E`, followed by a payload protected by a running byte-wise
  XOR checksum (constant across every fully-readable copy — used to throw out
  noise-corrupted copies), and the payload is sent twice per frame.
- **Sticks decoded.** A controlled run (hold each stick at an end stop on a timer)
  identified the stick bytes against the XOR check:

  | Stick action        | Height byte | Right-stick byte |
  |---------------------|-------------|------------------|
  | centred             | `3E`        | `01`             |
  | height stick up     | `FF`        | `01`             |
  | height stick down   | `00`        | `01`             |
  | right stick up      | `3E`        | `7F`             |

  The XOR checksum held on every one of the fully-readable copies, and the bytes tracked
  the timed stick moves, so this is a real decode, not a coincidence. The remaining axis
  and flag bytes are **not fully mapped yet**.
- `quad [CH] [ms] [level]` is a convenience front end: it verifies the checksum and
  prints the decoded sticks whenever they change.

## What is proven, and what is not

- **Proven on real hardware:** the S3 receive chain demodulates and decodes live
  over-the-air signals at 1 Mbit/s GFSK (BLE) and 250 kbit/s Manchester FSK, from two
  unrelated devices, with nothing but the SoC's own radio.
- **Still open:** nRF24 / Enhanced ShockBurst framing against a real nRF24L01+, and the
  whole transmit path against real hardware. Neither device above speaks nRF24, so these
  need a real module or a second ESP32-S3 — see [interop_testing.md](interop_testing.md).
