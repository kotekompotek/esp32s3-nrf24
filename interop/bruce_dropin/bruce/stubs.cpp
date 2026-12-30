// Definitions for the Bruce stand-in globals. Our own work (MIT).
#include <globals.h>
#include "core/bus_HAL.h"
#include "core/mykeyboard.h"

#ifndef VNRF24_CE
#define VNRF24_CE 4
#endif
#ifndef VNRF24_CSN
#define VNRF24_CSN 5
#endif

// Constant-initialised so it is ready before Bruce's file-scope
// RF24 NRFradio(bruceConfigPins...) runs, regardless of TU init order.
BruceConfigPins bruceConfigPins = {
    /* NRF24_bus */ {VNRF24_CE, VNRF24_CSN, 12, 13, 11, -1, -1},
    /* uart_bus  */ {-1, -1, -1, -1, -1, 44, 43},
};
BruceConfig bruceConfig = {0x0000, 0xFFFF};
int tftWidth = 240;
TFTStub tft;
USBSerialStub USBserial;

HardwareSerial *USBSerialStub::getSerialOutput() { return nullptr; }
void padprintln(const String &s) { Serial.println(s); }
void displayError(const String &s, bool) {
    Serial.print("(error) ");
    Serial.println(s);
}
SPIClass *acquireSPIBus(int, int, int) { return &SPI; }
bool check(BruceKey) { return true; }
