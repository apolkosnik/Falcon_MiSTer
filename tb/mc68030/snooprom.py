#!/usr/bin/env python3
"""Data cache snooping on the full system: a ROM that reads 64 bytes into the
68030's data cache, has the blitter overwrite them and reads them again, for
several addresses and rounds.  snooprom.py gen ROM.bin | check DUMP.bin"""
import struct, sys
ROM, RES, DONE, SP = 0xE00000, 0x1000, 0x0F00, 0x8000
AD = [0x4000, 0x4040, 0x5010, 0x6104, 0x4080]
c = []
def w(*v): c.extend(x & 0xFFFF for x in v)
def l(v): w(v >> 16, v)
def reg(a, v): w(0x31FC, v, a)                                     # MOVE.W #v,$FFFFa.W
w(0x46FC, 0x2700, 0x4FF9); l(SP); w(0x45F9); l(RES)                # results at (A2)+
w(0x203C); l(0x0909); w(0x4E7B, 0x0002)                            # both caches on
for rnd in range(2):
    for a in AD:
        w(0x41F9); l(a); w(0x700F, 0x20FC); l(0x11110000 | a); w(0x51C8, 0xFFF8)   # 16 longs written
        for _ in range(2):                                         # read twice: into the cache, then from it
            w(0x41F9); l(a); w(0x700F, 0x2218, 0x51C8, 0xFFFC)
        w(0x24C1)                                                  # the last one, as a check of the fill
        for r, v in ((0x8A28, 0xFFFF), (0x8A2A, 0xFFFF), (0x8A2C, 0xFFFF), (0x8A2E, 2), (0x8A30, 2)): reg(r, v)
        w(0x21FC); l(a); w(0x8A32)                                 # destination
        reg(0x8A36, 32); reg(0x8A38, 1); reg(0x8A3A, 0x000F)       # 32 words, one line, all ones
        w(0x11FC, 0x00C0, 0x8A3C)                                  # busy + hog
        w(0x4A38, 0x8A3C, 0x6BFA)                                  # TST.B / BMI until done
        w(0x41F9); l(a); w(0x700F, 0x24D8, 0x51C8, 0xFFFC)         # what the processor sees now
w(0x23FC); l(0xD0E0600D); l(DONE); w(0x60FE)
if sys.argv[1] == "gen":
    b = struct.pack(">II", SP, ROM + 0x30).ljust(0x30, b"\0") + b"".join(struct.pack(">H", x) for x in c)
    open(sys.argv[2], "wb").write(b.ljust(0x80000, b"\xFF"))
else:
    d = open(sys.argv[2], "rb").read(); bad = n = p = 0
    for rnd in range(2):
        for a in AD:
            v = struct.unpack(">17L", d[p:p + 68]); p += 68
            if v[0] != 0x11110000 | a: bad += 1; print("  FAIL %06x: before the blit %08x" % (a, v[0]))
            for i, x in enumerate(v[1:]):
                n += 1
                if x != 0xFFFFFFFF: bad += 1; print("  FAIL %06x: stale %08x" % (a + 4 * i, x))
    print("%d longs, %d wrong" % (n, bad)); print("RESULT: %s" % ("FAIL" if bad else "PASS")); sys.exit(bad != 0)
