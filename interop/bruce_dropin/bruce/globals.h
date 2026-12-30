#pragma once
// Minimal stand-ins for Bruce's globals so Bruce's UNMODIFIED nRF24 sources
// (src/modules/NRF24/nrf_common.*, nrf_spectrum.*) compile against VirtualNRF24.
// Only the symbols those two files touch are provided; the display/keyboard
// parts are deliberate no-ops. This header is our own work (MIT). Bruce's
// AGPL-3.0 sources are fetched separately by fetch_bruce.sh and are not part
// of this repository.
#include <Arduino.h>
#include <SPI.h>

struct PinBus {
    int io0, cs, sck, miso, mosi, rx, tx;
    bool checkConflict(int pin) const {
        return io0 == pin || cs == pin || sck == pin || miso == pin || mosi == pin;
    }
};
struct BruceConfigPins { PinBus NRF24_bus; PinBus uart_bus; };
struct BruceConfig { uint16_t bgColor; uint16_t priColor; };
extern BruceConfigPins bruceConfigPins;
extern BruceConfig bruceConfig;

#define FM 2
#define FP 1
#define TFT_RED 0xF800
#define TFT_WHITE 0xFFFF
extern int tftWidth;
struct TFTStub {
    void fillScreen(uint32_t) {}
    void setTextSize(uint8_t) {}
    void setTextColor(uint32_t, uint32_t) {}
    void setCursor(int, int) {}
    void drawCentreString(const char *, int, int, uint8_t) {}
};
extern TFTStub tft;
void padprintln(const String &s);
void displayError(const String &s, bool crash = false);

struct USBSerialStub { HardwareSerial *getSerialOutput(); };
extern USBSerialStub USBserial;
