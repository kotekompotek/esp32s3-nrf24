#!/bin/sh
# SPDX-License-Identifier: MIT
set -e
cd "$(dirname "$0")"
gcc -std=gnu11 -O2 -Wall -Wextra -I../lib/S3NRF24/src band_test.c ../lib/S3NRF24/src/nrf_band.c -lm -o band_test.exe
./band_test.exe
