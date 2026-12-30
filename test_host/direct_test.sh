#!/bin/sh
# SPDX-License-Identifier: MIT
# RF24=path/to/RF24 sh direct_test.sh
set -e
cd "$(dirname "$0")"
C=../lib/S3NRF24/src
S=../lib/VirtualNRF24/src
gcc -std=gnu11 -O2 -I$C -c $C/nrf_phy.c -o direct_phy.o
gcc -std=gnu11 -O2 -I$C -I$S -c $S/nrf_chip.c -o direct_chip.o
g++ -std=gnu++17 -g -O2 -w -Istub -I"$RF24" -include Arduino.h -c "$RF24/RF24.cpp" -o direct_rf24.o
g++ -std=gnu++17 -g -O2 -Wall -Wextra -Wno-unused-parameter -isystem stub -I$C -include Arduino.h -c $C/S3NRF24.cpp -o direct_s3.o
g++ -std=gnu++17 -g -O2 -w -Istub -I$C -I$S -I"$RF24" -include Arduino.h direct_test.cpp direct_s3.o direct_rf24.o direct_phy.o direct_chip.o -lm -o direct_test.exe
./direct_test.exe
