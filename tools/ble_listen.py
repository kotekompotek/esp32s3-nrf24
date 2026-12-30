# SPDX-License-Identifier: MIT
"""ble_listen.py [seconds]: counts the adverts of the board's `ble tx` that this PC's Bluetooth hears. Others are only counted."""
import asyncio, collections, statistics, sys
from bleak import BleakScanner
NAME, ADDR = "S3-nRF24", "C3:F0:24:01:4C:24"
async def main(s):
    rssi, names, other = [], collections.Counter(), 0
    def cb(d, a):
        nonlocal other
        if d.address.upper() == ADDR or (a.local_name or "").startswith("S3-"):
            rssi.append(a.rssi); names[a.local_name] += 1
        else:
            other += 1
    async with BleakScanner(cb): await asyncio.sleep(s)
    print(f"heard from the board: {len(rssi)} adverts, names {dict(names)}, RSSI median {statistics.median(rssi) if rssi else None} "
          f"range {(min(rssi), max(rssi)) if rssi else None}; other adverts: {other}")
asyncio.run(main(float(sys.argv[1]) if len(sys.argv) > 1 else 10))
