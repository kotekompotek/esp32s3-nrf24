#!/bin/sh
# SPDX-License-Identifier: MIT
set -e
cd "$(dirname "$0")"
gcc -std=gnu11 -O2 -Wall -Wextra -I../lib/S3NRF24/src xn297_test.c ../lib/S3NRF24/src/nrf_phy.c ../lib/S3NRF24/src/xn297.c -lm -o xn297_test.exe
./xn297_test.exe
