/* SPDX-License-Identifier: MIT */
#pragma once
#include "Arduino.h"
#define SPI_HAS_TRANSACTION 1
#define SPI_MODE0 0
struct SPISettings { SPISettings(uint32_t, int, int) {} };
struct SPIClass { void begin() {} void beginTransaction(SPISettings) {} void endTransaction() {} uint8_t transfer(uint8_t); };
extern SPIClass SPI;
