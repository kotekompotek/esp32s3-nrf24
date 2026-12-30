# Bruce nRF24 drop-in proof

Compiles **Bruce's own, unmodified** nRF24 sources against `VirtualNRF24` and runs
them on a bare ESP32-S3, to show that firmware written for a real nRF24L01+ is
drop-in: no edits to the radio code, only the virtual chip underneath.

It builds Bruce's `src/modules/NRF24/nrf_common.{h,cpp}` and `nrf_spectrum.{h,cpp}`
as-is. Everything those two files need that is *not* the radio (display, keyboard,
pin config, the on-screen plot) is replaced by the tiny no-op stand-ins in
`bruce/globals.h` and `bruce/core/` so the files link. The RF24 calls themselves
are untouched and run through VirtualNRF24.

## Licensing

Bruce (BruceDevices/firmware) is **AGPL-3.0**. Its sources are **not** vendored into
this MIT repository. `fetch_bruce.sh` downloads them at a pinned commit into
`bruce/modules/NRF24/`, which is git-ignored. Our own files here (the stubs, the
harness, the fetch script) are MIT.

## Run

```sh
./fetch_bruce.sh                 # downloads Bruce's 4 files (AGPL, not committed)
pio run -e bruce_dropin          # compile only
pio run -e bruce_dropin -t upload && pio device monitor   # run on the board
```

## What it proves

On the board the harness prints:

```
nrf_start(NRF_MODE_SPI) -> true
isChipConnected -> yes
scanChannels pass 0: {0,0,...,0}   (80 values; all zero with no transmitter nearby)
...
OK: Bruce's unmodified scanner swept ch0..79 on the virtual chip.
```

`nrf_start()` (Bruce's real init) brings the virtual chip up and `isChipConnected`
confirms RF24 sees it; `scanChannels()` (Bruce's real sweep) walks all 80 channels
via `setChannel`/`startListening`/`stopListening`/`testRPD` and returns well-formed
output. The levels are zero only because nothing is transmitting on those channels
in the room -- point a 2.4 GHz device at it and the busy channels light up, since
this is literally Bruce's spectrum scanner.
