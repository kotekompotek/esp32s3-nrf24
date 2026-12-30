#!/bin/sh
# SPDX-License-Identifier: MIT
set -e
cd "$(dirname "$0")"
gcc -std=gnu11 -O2 -Wall -Wextra -I../lib/S3NRF24/src -I../lib/VirtualNRF24/src phy_test.c ../lib/S3NRF24/src/nrf_phy.c -lm -o phy_test.exe
for a in "" 0 1 2; do ./phy_test.exe $a > phy$a.txt 2>&1 & done
wait
cat phy.txt phy0.txt phy1.txt phy2.txt | grep -vE 'crc16|^PASSED' ; ! grep -l FAILED phy*.txt; rm -f phy.txt phy?.txt
