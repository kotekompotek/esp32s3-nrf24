/* SPDX-License-Identifier: MIT */
/* A virtual nRF24L01+ on the ESP32-S3's own radio, seen through SPI, CE, CSN and IRQ like the real one: any Arduino library
 * for the chip works unchanged. Give the pins the firmware uses as build flags, nothing has to be connected to them:
 *   -DVNRF24_CE=4 -DVNRF24_CSN=5 [-DVNRF24_IRQ=6]
 * or call VirtualNRF24.attach(ce, csn, irq) before the library's begin(). */
#pragma once
#include <Arduino.h>
#include <nrf_radio.h>
#include "nrf_chip.h"

class VirtualNRF24Class {
public:
	void attach(int ce, int csn, int irq = -1);
	bool begin();                  /* starts the radio; done by itself at the first access */
	int error() const;
	void restore();                /* after direct use of nrf_radio_*: the chip takes the radio back */
	nrf_chip *chip();
};
extern VirtualNRF24Class VirtualNRF24;
