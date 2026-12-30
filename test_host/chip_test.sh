#!/bin/sh
# SPDX-License-Identifier: MIT
# RF24=path/to/RF24 sh chip_test.sh
set -e
cd "$(dirname "$0")"
C=../lib/S3NRF24/src
S=../lib/VirtualNRF24/src
gcc -std=gnu11 -O2 -Wall -Wextra -I$C -I$S -c $C/nrf_phy.c -o nrf_phy.o
gcc -std=gnu11 -O2 -Wall -Wextra -I$C -I$S -c $S/nrf_chip.c -o nrf_chip.o
g++ -std=gnu++17 -O2 -w -Istub -I$C -I$S -I"$RF24" -include Arduino.h chip_test.cpp "$RF24/RF24.cpp" nrf_phy.o nrf_chip.o -lm -o chip_test.exe
./chip_test.exe
