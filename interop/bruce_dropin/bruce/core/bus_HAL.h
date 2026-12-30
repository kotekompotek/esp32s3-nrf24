#pragma once
#include <SPI.h>
// Bruce's HAL hands back an SPI bus; here everything rides the one wrapped by
// VirtualNRF24, so we always return the default SPI instance.
SPIClass *acquireSPIBus(int sck, int miso, int mosi);
