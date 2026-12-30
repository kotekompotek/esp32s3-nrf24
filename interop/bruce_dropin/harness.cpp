// Drives Bruce's UNMODIFIED nrf_common.cpp + nrf_spectrum.cpp over VirtualNRF24,
// exercising the screen-free path. Our own work (MIT); it does not contain any
// of Bruce's code.
#include <Arduino.h>
#include <VirtualNRF24.h> // pulls in the virtual chip + SPI __wrap_ defs
#include "modules/NRF24/nrf_common.h"
#include "modules/NRF24/nrf_spectrum.h"

void setup() {
    Serial.begin(115200);
    delay(1500);
    Serial.println();
    Serial.println("=== Bruce nRF24 drop-in on VirtualNRF24 ===");

    bool ok = nrf_start(NRF_MODE_SPI); // Bruce's real init
    Serial.print("nrf_start(NRF_MODE_SPI) -> ");
    Serial.println(ok ? "true" : "false");
    Serial.print("isChipConnected -> ");
    Serial.println(NRFradio.isChipConnected() ? "yes" : "no");

    if (ok) {
        // The same promiscuous setup nrf_spectrum() applies before sweeping
        // (plain RF24 calls), so Bruce's screen-free scanChannels() runs as it
        // would on real hardware.
        NRFradio.setAutoAck(false);
        NRFradio.disableCRC();
        NRFradio.setAddressWidth(2);
        const uint8_t noiseAddress[][2] = {
            {0x55, 0x55}, {0xAA, 0xAA}, {0xA0, 0xAA}, {0xAB, 0xAA}, {0xAC, 0xAA}, {0xAD, 0xAA}
        };
        for (uint8_t i = 0; i < 6; ++i) NRFradio.openReadingPipe(i, noiseAddress[i]);
        NRFradio.setDataRate(RF24_1MBPS);

        for (int pass = 0; pass < 3; pass++) {
            String js = scanChannels(true); // Bruce's real sweep, screen-free
            Serial.print("scanChannels pass ");
            Serial.print(pass);
            Serial.print(": ");
            Serial.println(js);
        }
        Serial.println("OK: Bruce's unmodified scanner swept ch0..79 on the virtual chip.");
    } else {
        Serial.println("FAIL: nrf_start returned false");
    }
    Serial.println("=== done ===");
}

void loop() { delay(1000); }
