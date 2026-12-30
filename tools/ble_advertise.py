# SPDX-License-Identifier: MIT
"""ble_advertise.py [seconds]: this PC sends a BLE advert with manufacturer data ffff "PC-TEST 0123456789", for the board's `ble rx`."""
import asyncio, sys
from winrt.windows.devices.bluetooth.advertisement import BluetoothLEAdvertisementPublisher, BluetoothLEManufacturerData
from winrt.windows.storage.streams import DataWriter
async def main(s):
    w = DataWriter(); w.write_bytes(b"PC-TEST 0123456789")
    p = BluetoothLEAdvertisementPublisher()
    p.advertisement.manufacturer_data.append(BluetoothLEManufacturerData(0xFFFF, w.detach_buffer()))
    p.add_status_changed(lambda _, a: print("publisher:", a.status.name, a.error.name, flush=True))
    p.start(); await asyncio.sleep(s); p.stop(); await asyncio.sleep(0.5)
asyncio.run(main(float(sys.argv[1]) if len(sys.argv) > 1 else 10))
