#!/bin/sh
# SPDX-License-Identifier: MIT
# The receive stream of s3_radio.c against a simulated engine. Needs gcc only.
set -e
cd "$(dirname "$0")/stream"
gcc -std=gnu11 -O2 -Wall -Wextra -I. -I../../lib/S3NRF24/src -o stream_test.exe test.c
./stream_test.exe
