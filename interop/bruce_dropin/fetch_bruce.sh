#!/usr/bin/env sh
# Fetch Bruce's UNMODIFIED nRF24 sources (AGPL-3.0) from upstream for the
# drop-in build. They land under bruce/modules/NRF24/ (gitignored) and are
# never committed or redistributed from this MIT repository.
set -e
SHA=2b6ba4d490bfcf94ce2574c6154537dbd5838c3d
BASE="https://raw.githubusercontent.com/BruceDevices/firmware/$SHA/src/modules/NRF24"
DEST="$(CDPATH= cd "$(dirname "$0")" && pwd)/bruce/modules/NRF24"
mkdir -p "$DEST"
for f in nrf_common.h nrf_common.cpp nrf_spectrum.h nrf_spectrum.cpp; do
    curl -fsSL "$BASE/$f" -o "$DEST/$f"
    echo "fetched $f"
done
echo "Bruce nRF24 sources in place; now: pio run -e bruce_dropin"
