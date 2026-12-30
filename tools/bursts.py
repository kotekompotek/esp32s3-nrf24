#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Reads the console's `burst` output (file or stdin): which framing is it, which bits repeat."""
import re, sys
from collections import Counter, defaultdict

def crc(bits, width):
    poly, top, c = (0x1021, 0x8000, 0xffff) if width == 16 else (7, 0x80, 0xff)
    for b in bits: c = ((c << 1) & (2 * top - 1)) ^ (poly if bool(c & top) != bool(b) else 0)
    return c
val = lambda b: int("".join(map(str, b)) or "0", 2)
hexs = lambda b: "".join("%02x" % val(b[i:i + 8]) for i in range(0, len(b) - 7, 8))

def nrf24(b):
    """ESB with any address: preamble, address, 9-bit control field whose length fits, CRC. (address, payload, text)"""
    for s in range(6, min(len(b) - 50, 120)):
        if any(b[s - i] == b[s - i - 1] for i in range(1, 6)) or b[s - 1] == b[s]: continue
        for aw in (5, 4, 3):
            p = s + aw * 8; n = val(b[p:p + 6])
            if n > 32: continue
            for w in (16, 8):
                e = p + 9 + n * 8
                if e + w <= len(b) and crc(b[s:e], w) == val(b[e:e + w]): return hexs(b[s:p]), hexs(b[p + 9:e]), f"ESB aw{aw} crc{w} len{n}"
    return None

def load(text):
    out = []
    for m in re.finditer(r"^B (\d+) (\d+) (\d+) (\d+) (\d+) (\d+) ([0-9a-f]+)\s*$", text, re.M):
        n = int(m[6]); raw = bin(int("1" + m[7], 16))[3:]
        out.append((int(m[1]), int(m[2]), int(m[3]), int(m[5]), [int(x) for x in raw[:n]]))
    return out

def report(bursts):
    found, chans = Counter(), defaultdict(set)
    for ch, rate, us, lev, b in bursts:
        r = nrf24(b)
        if r: k = (rate, r[2].split(" len")[0], r[0]); found[k] += 1; chans[k].add(ch)
    print(f"{len(bursts)} bursts; nRF24 frames with a good CRC: {sum(found.values())}")
    for k, c in found.most_common(8): print("  ", c, "x", k, "ch", sorted(chans[k]))
    marks = {"XN297 start 710F55": f"{0x710f55:024b}", "BLE advert": f"{0x8e89bed6:032b}"[::-1]}
    for name, m in marks.items(): print(f"   {name}: {sum(m in ''.join(map(str, b)) for *_, b in bursts)}")
    seen, on, lev = Counter(), defaultdict(set), defaultdict(list)
    for ch, rate, us, l, b in bursts:
        s = "".join(map(str, b))
        for w in {s[i:i + 32] for i in range(len(s) - 31)}:
            if len({w[i:i + 4] for i in range(29)}) > 6: seen[(rate, w)] += 1; on[(rate, w)].add(ch); lev[(rate, w)].append(l)
    print("32-bit pieces that repeat:")
    shown = []
    for (rate, w), c in seen.most_common(400):
        if c < 3 or len(shown) >= 8: break
        if any(r == rate and any(w[i:i + 20] in o for i in range(13)) for r, o in shown): continue
        shown.append((rate, w)); print(f"   {c} x {int(w, 2):08x} rate {rate} level {max(lev[(rate, w)])} ch {sorted(on[(rate, w)])}")

if __name__ == "__main__":
    report(load(open(sys.argv[1], encoding="utf-8").read() if len(sys.argv) > 1 else sys.stdin.read()))
