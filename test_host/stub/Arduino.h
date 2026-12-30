/* SPDX-License-Identifier: MIT */
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#define ARDUINO 10800
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT 0
#define MSBFIRST 1
#define F(x) x
#define PROGMEM
#define PSTR(x) x
#define pgm_read_byte(p) (*(const uint8_t *)(p))
#define pgm_read_word(p) (*(const uint16_t *)(p))
#define pgm_read_ptr(p) (*(void *const *)(p))
#define printf_P printf
#define sprintf_P sprintf
#define strlen_P strlen
#define PRIPSTR "%s"
void digitalWrite(int pin, int v);
void pinMode(int, int);
void delay(uint32_t);
void delayMicroseconds(uint32_t);
uint32_t millis();
uint32_t micros();
#define _BV(b) (1 << (b))
