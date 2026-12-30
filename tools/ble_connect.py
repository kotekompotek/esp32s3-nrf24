# SPDX-License-Identifier: MIT
# Connects to the "gatt" server of test_board/coex and writes and reads back values: python tools/ble_connect.py [seconds]
import asyncio, sys, time
from bleak import BleakClient, BleakScanner

SERVICE, VALUE = "7b1d0001-5b1e-4f0a-9d3c-0123456789ab", "7b1d0002-5b1e-4f0a-9d3c-0123456789ab"

async def main(seconds):
    d = await BleakScanner.find_device_by_filter(lambda d, a: SERVICE in a.service_uuids, timeout=15)
    if not d:
        print("not found")
        return
    lost = []
    t = time.time()
    async with BleakClient(d, disconnected_callback=lambda c: lost.append(time.time()), winrt={"use_cached_services": False}) as c:
        if not c.services.get_characteristic(VALUE):
            print("services seen:", [(s.uuid, [x.uuid for x in s.characteristics]) for s in c.services])
            return
        took, n, bad, worst, start = time.time() - t, 0, 0, 0, time.time()
        while time.time() - start < seconds and not lost:
            t = time.time()
            v = b"%d" % n
            await c.write_gatt_char(VALUE, v, response=True)
            bad += bytes(await c.read_gatt_char(VALUE)) != v
            worst = max(worst, time.time() - t)
            n += 1
        s = time.time() - start
        print(f"connected in {took:.1f} s, {n} round trips (write + read) in {s:.1f} s, {1000 * s / max(n, 1):.0f} ms each, worst {1000 * worst:.0f} ms, {bad} wrong, dropped: {bool(lost)}")

try:
    asyncio.run(main(float(sys.argv[1]) if len(sys.argv) > 1 else 10))
except Exception as e:
    print("failed:", e)
