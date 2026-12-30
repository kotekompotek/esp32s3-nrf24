#!/bin/sh
# SPDX-License-Identifier: MIT
# The bursts of 100 nRF24 frames per rate go through the analyser, which must find the address it was not told.
set -e
cd "$(dirname "$0")"
gcc -std=gnu11 -O2 -Wall -Wextra -I../lib/S3NRF24/src burst_test.c ../lib/S3NRF24/src/nrf_phy.c -lm -o burst_test.exe
./burst_test.exe > burst_test.out
"${PYTHON:-python}" ../tools/bursts.py burst_test.out > burst_test.log
rm -f burst_test.out
cat burst_test.log
for r in 1 2 250; do
	n=$(sed -n "s/^ *\([0-9]*\) x ($r, 'ESB aw5 crc16', 'b4279c5a13').*/\1/p" burst_test.log)
	[ "${n:-0}" -ge 80 ] || { echo "rate $r: address found in ${n:-0} of 100, FAILED"; rm -f burst_test.log; exit 1; }
done
rm -f burst_test.log
echo PASSED
