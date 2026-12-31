#!/bin/sh
# SPDX-License-Identifier: MIT
set -e
cd "$(dirname "$0")"
gcc -std=gnu11 -O2 -Wall -Wextra -I../lib/S3NRF24/src man_test.c ../lib/S3NRF24/src/nrf_phy.c -lm -o man_test.exe
./man_test.exe
