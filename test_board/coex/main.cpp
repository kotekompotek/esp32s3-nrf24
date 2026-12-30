/* SPDX-License-Identifier: MIT */
/* S3NRF24 beside Wi-Fi and Bluetooth: what each of them has of the radio. Commands: see help. */
#include <Arduino.h>
#ifndef NO_WIFI
#include <WiFi.h>
#include <esp_wifi.h>
#endif
#ifndef NO_BLE
#include <BLEDevice.h>
#include <esp_bt.h>
#include <host/ble_gap.h>
#include <esp_mac.h>
#endif
#include <S3NRF24.h>
#include <nrf_share.h>

static S3NRF24 radio;
static bool begun;
static const uint8_t node[5] = {'1', 'N', 'o', 'd', 'e'};

static void listen(bool on)
{
	if (on) { radio.openPipe(1, node); radio.startListening(); }
	else radio.stopListening();
}
/* what the nRF24 side had in ms, while something else goes on; sends now and then */
static void report(const char *what, uint32_t ms, uint32_t every = 0)
{
	if (!begun) { delay(ms); Serial.printf("%s, no nRF24\n", what); return; }
	nrf_stats z; struct nrf_share_stats a, b;
	uint32_t sent = 0, failed = 0, worst = 0;
	nrf_radio_stats(&z, true);
	nrf_share_stats(&a);
	const uint32_t t = millis();
	for (uint32_t last = t; millis() - t < ms; delay(1)) {
		if (!every || millis() - last < every) continue;
		last = millis();
		const uint32_t u = micros();
		if (radio.send(node, "coexistence", 11, false) == S3NRF24::Ok) sent++; else failed++;
		if (micros() - u > worst) worst = micros() - u;
	}
	nrf_radio_stats(&z, true);
	nrf_share_stats(&b);
	Serial.printf("%s: nRF24 listened %.1f%% of the time, %lu hand-overs (the driver waited %lu us at most), %lu stream errors (last %lu)", what, z.samples / 160.0 / ms,
		(unsigned long)(b.handovers - a.handovers), (unsigned long)b.longest_us, (unsigned long)z.stream_errors, (unsigned long)z.last_error);
	if (every) Serial.printf("; sent %lu, failed %lu, longest %lu us", (unsigned long)sent, (unsigned long)failed, (unsigned long)worst);
	Serial.println();
}

#ifndef NO_WIFI
/* alternately without and with nRF24: networks found, and how loud the ten strongest are */
static void scans(int rounds)
{
	float found[2] = {0, 0}, rssi[2] = {0, 0};
	for (int i = 0; i < 2 * rounds; i++) {
		listen(i & 1);
		const int n = WiFi.scanNetworks();
		float r = 0;
		for (int k = 0; k < 10 && k < n; k++) r += WiFi.RSSI(k) / 10.0f;
		WiFi.scanDelete();
		found[i & 1] += n; rssi[i & 1] += r;
	}
	Serial.printf("%d scans each: nRF24 off: %.1f networks, the ten strongest %.1f dBm; nRF24 listening: %.1f, %.1f dBm\n", rounds, found[0] / rounds, rssi[0] / rounds, found[1] / rounds, rssi[1] / rounds);
}
#endif

#ifndef NO_BLE
struct Watch : BLEServerCallbacks, BLECharacteristicCallbacks {
	void onConnect(BLEServer *, ble_gap_conn_desc *d) override { Serial.printf("[%lu] %02x:%02x:%02x:.. (type %u) connected, interval %u, latency %u, timeout %u\n", millis(), d->peer_ota_addr.val[5], d->peer_ota_addr.val[4], d->peer_ota_addr.val[3], d->peer_ota_addr.type, d->conn_itvl, d->conn_latency, d->supervision_timeout); }
	void onDisconnect(BLEServer *, ble_gap_conn_desc *d) override { Serial.printf("[%lu] disconnected\n", millis()); }
	void onMtuChanged(BLEServer *, ble_gap_conn_desc *, uint16_t m) override { Serial.printf("[%lu] MTU %u\n", millis(), m); }
	void onRead(BLECharacteristic *) override { reads++; }
	uint32_t reads = 0;
};
static Watch watch;
#endif
static void run(const String &l)
{
	if (l == "nrf") { listen(true); report("alone", 2000, 20); }
#ifndef NO_WIFI
	else if (l == "sta") { WiFi.mode(WIFI_STA); delay(500); report("Wi-Fi station, idle, not connected", 5000, 20); }
	else if (l == "scan") {
		WiFi.mode(WIFI_STA);
		scans(5);
		report("after the scans", 2000, 20);
	} else if (l.startsWith("join ")) {            /* join SSID PASSWORD */
		const int k = l.indexOf(' ', 5);
		WiFi.mode(WIFI_STA); WiFi.begin(l.substring(5, k).c_str(), l.substring(k + 1).c_str());
		for (int i = 0; i < 100 && WiFi.status() != WL_CONNECTED; i++) delay(100);
		Serial.printf("connected %d, RSSI %d\n", WiFi.status() == WL_CONNECTED, WiFi.RSSI());
		report("Wi-Fi connected, idle", 5000, 20);
	} else if (l == "ap") { WiFi.mode(WIFI_AP); WiFi.softAP("S3-nRF24-test", nullptr, 6); delay(200); report("access point", 5000, 20); }
	else if (l == "off") { WiFi.mode(WIFI_OFF); delay(200); report("Wi-Fi off", 1000, 20); }
#endif
#ifndef NO_BLE
	else if (l == "ble") {
		BLEDevice::init("S3-BLE");
		BLEAdvertising *a = BLEDevice::getAdvertising();
		BLEAdvertisementData d; d.setName("S3-BLE"); a->setAdvertisementData(d);
		a->setAdvertisementType(BLE_GAP_CONN_MODE_NON);   /* or some neighbour connects, and the adverts end */
		a->setMinInterval(48); a->setMaxInterval(48);   /* 30 ms */
		a->start(); report("Bluetooth advertising", 3000, 20);
	}
	else if (l == "gatt") {                        /* for tools/ble_connect.py */
		const uint8_t mac[6] = {0x02, 0x24, 0x01, 0x4c, 0x00, (uint8_t)esp_random()};   /* a new one: the PC may have old keys for the board's own */
		esp_iface_mac_addr_set(mac, ESP_MAC_BT);
		BLEDevice::init("S3-GATT");
		BLEServer *v = BLEDevice::createServer();
		v->setCallbacks(&watch);
		v->advertiseOnDisconnect(true);
		BLEService *w = v->createService("7b1d0001-5b1e-4f0a-9d3c-0123456789ab");
		static BLECharacteristic *c = w->createCharacteristic("7b1d0002-5b1e-4f0a-9d3c-0123456789ab", BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE);
		c->setValue("0");
		c->setCallbacks(&watch);
		w->start();
		BLEDevice::getAdvertising()->addServiceUUID("7b1d0001-5b1e-4f0a-9d3c-0123456789ab");
		BLEDevice::startAdvertising();
		Serial.println("GATT server up");
	}
	else if (l == "blestat") Serial.printf("controller %d, advertising %d\n", esp_bt_controller_get_status(), ble_gap_adv_active());
	else if (l == "bleoff") { BLEDevice::deinit(false); report("Bluetooth off", 1000, 20); }
#endif
	else if (l == "wait") report("still", 10000, 20);
	else if (l == "heap") { heap_caps_print_heap_info(MALLOC_CAP_INTERNAL); Serial.printf("psram %lu\n", (unsigned long)ESP.getPsramSize()); }
	else if (l == "quiet") { listen(false); Serial.println("nRF24 off"); }
	else Serial.println("begin, then: nrf | sta | scan | join SSID PASSWORD | ap | off | ble | gatt | bleoff | wait | quiet | heap");
}

static void heap(const char *when)
{
	Serial.printf("%s: free %lu, largest block %lu, least so far %lu\n", when, (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
		(unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA), (unsigned long)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
}
void setup()
{
	Serial.begin(115200);
	delay(300);
	heap("start");
}
void loop()
{
	if (!Serial.available()) { delay(5); return; }
	String l = Serial.readStringUntil('\n');
	l.trim();
	if (l == "begin") {
		const bool ok = begun = radio.begin(76);
		Serial.printf("begin %d (%d)\n", ok, radio.error());
		radio.setPower(4);
	} else run(l);
	heap("now");
	Serial.println("wrong. end");
}
