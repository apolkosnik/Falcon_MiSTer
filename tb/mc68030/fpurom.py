#!/usr/bin/env python3
"""68882 test for the full system (tb/system): a ROM of machine code that runs
the FPU through the Falcon's bus bridge, and the check of what it computed.
  fpurom.py gen ROM.hex            the ROM, for +rom=
  fpurom.py check DUMP.bin         the results (--dump 1000:2000:DUMP.bin)
Results are compared with Python's double arithmetic: exact for the basic
operations (the 68882's extended result rounded to double: one unit in the
last place), 2 units for the transcendentals."""
import math, struct, sys, random

random.seed(68882)
ROM, RES, DONE = 0xE00000, 0x1000, 0x0F00
SP, OUT = 0x8000, RES
V = [0.7, 1.25, -3.5, 1e10, 1.0 / 3, 144.0, -0.015625, 2.0 ** 40 + 1] + [random.uniform(-50, 50) for _ in range(8)]
P = [(a, b) for i, a in enumerate(V) for b in (V[(i + 1) % len(V)], V[(i + 5) % len(V)])]
DY = {"add": (0x22, lambda a, b: a + b), "sub": (0x28, lambda a, b: a - b),
      "mul": (0x23, lambda a, b: a * b), "div": (0x20, lambda a, b: a / b)}
MO = {"sqrt": (0x04, lambda x: math.sqrt(abs(x)), 1), "sin": (0x0E, math.sin, 2), "cos": (0x1D, math.cos, 2),
      "atan": (0x0A, math.atan, 2), "etox": (0x10, math.exp, 2), "logn": (0x14, lambda x: math.log(abs(x)), 2),
      "int": (0x01, lambda x: float(round(x)), 1)}
SMALL = [v for v in V if abs(v) < 100]

code, data, fix, want = [], [], [], []
def w(*v): code.extend(x & 0xFFFF for x in v)
def l(v): w(v >> 16, v)
def absd(ea, ext, val):                       # an F-line instruction with a double from the ROM
    w(0xF239, ext); fix.append((len(code), len(data))); l(0); data.append(struct.pack(">d", val))
def ld(fp, val): absd(0, 0x5400 | fp << 7, val)
def st(fp, name, val, ulp=1): w(0xF21A - 1, 0x7400 | fp << 7); want.append((name, val, ulp))   # FMOVE.D FPn,(A1)+
def rr(s, d, op): w(0xF200, s << 10 | d << 7 | op)
def stl(n): want.append((n, None, 0))

w(0x46FC, 0x2700)
w(0x4FF9); l(SP); w(0x43F9); l(OUT)           # LEA SP, results
w(0x203C); l(CACR := 0x0101 | 0x0808); w(0x4E7B, 0x0002)
for a, b in P:
    for n, (op, f) in DY.items():
        ld(0, a); ld(1, b); rr(1, 0, op); st(0, "%s %r %r" % (n, a, b), f(a, b))
for x in V:
    for n, (op, f, u) in MO.items():
        if n in ("etox", "sin", "cos", "atan") and x not in SMALL: continue
        ld(2, abs(x) if n in ("sqrt", "logn") else x); rr(2, 3, op); st(3, "%s %r" % (n, x), f(x), u)
# arguments from 2^20 up take the reduction by 2/pi in 228 bits (PH_REDUCE)
for x in (1048576.0, -1048577.5, 1e7, 1e10, -1e10, 123456789012.0, 2.0 ** 40 + 1, 1e15, -2.0 ** 62, 2.0 ** 63, 1e22):
    for n in ("sin", "cos"):
        op, f, u = MO[n]
        ld(2, x); rr(2, 3, op); st(3, "%s %r" % (n, x), f(x), u)
# small arguments: the short series and e^x - 1 without cancellation, exact to 1 unit
MO.update({"etoxm1": (0x08, math.expm1, 1), "sinh": (0x02, math.sinh, 1), "tanh": (0x09, math.tanh, 1), "cosh": (0x19, math.cosh, 1)})
for x in (-0.0018988754524761954, 0.0009469181822890224, 0.0005191246282304536, -0.0078, 0.00781251, 0.3, -1e-9):
    for n in ("etoxm1", "sinh", "tanh", "cosh", "sin", "cos"):
        op, f, u = MO[n]
        ld(2, x); rr(2, 3, op); st(3, "%s %r" % (n, x), f(x), u)
# integer conversion both ways
for i in (0, 1, -1, 123456, -987654321):
    w(0x203C); l(i & 0xFFFFFFFF); w(0xF200, 0x4000 | 4 << 7); st(4, "int->fp %d" % i, float(i))
# FSAVE, wipe, FRESTORE around all eight registers: a context switch
for i in range(8): ld(i, V[i] * 1.5)
w(0xF327); w(0xF227, 0xE0FF)                  # FSAVE -(SP); FMOVEM.X FP0-FP7,-(SP)
for i in range(8): ld(i, 99.0)
w(0xF21F, 0xD0FF); w(0xF35F)                  # FMOVEM.X (SP)+,FP0-FP7; FRESTORE (SP)+
for i in range(8): st(i, "context FP%d" % i, V[i] * 1.5)
# a null frame resets the FPU, then a dependent chain with the CPU running beside it
w(0x42A7, 0xF35F)
ld(0, 1.0); ld(1, 1.0009765625)
w(0x7E3F); top = len(code); rr(1, 0, 0x23); w(0x5286, 0x5286); w(0x51CF, (top - len(code) - 1) * 2)
v = 1.0
for _ in range(64): v *= 1.0009765625
st(0, "chain", v, 4)
# conditions: FCMP and FBGT taken / not taken, each answer a double
for a, b in ((2.0, 1.0), (1.0, 2.0)):
    ld(7, 1.0); ld(5, a); ld(6, b); rr(6, 5, 0x38); w(0xF292, 0x000A); ld(7, 0.0)
    st(7, "fbgt %r %r" % (a, b), 1.0 if a > b else 0.0)
w(0x23FC); l(0xD0E0600D); l(DONE); w(0x60FE)

def image():
    while (0x30 + 2 * len(code)) % 8: code.append(0x4E71)
    base = ROM + 0x30 + 2 * len(code)
    c = list(code)
    for at, i in fix: c[at], c[at + 1] = (base + 8 * i) >> 16, (base + 8 * i) & 0xFFFF
    b = struct.pack(">II", SP, ROM + 0x30).ljust(0x30, b"\0") + b"".join(struct.pack(">H", x) for x in c) + b"".join(data)
    return b.ljust(0x80000, b"\xFF")

def ulps(a, b):
    if math.isnan(a) or math.isnan(b): return 1 << 62
    k = lambda x: (lambda n: n if n >= 0 else -(n & 0x7FFFFFFFFFFFFFFF))(struct.unpack(">q", struct.pack(">d", x))[0])
    return abs(k(a) - k(b))

if sys.argv[1] == "gen":
    b = image()
    open(sys.argv[2] + ".bin", "wb").write(b)
else:
    d = open(sys.argv[2], "rb").read(); bad = 0
    for i, (n, v, u) in enumerate(want):
        g = struct.unpack(">d", d[8 * i:8 * i + 8])[0]
        if ulps(g, v) > u: bad += 1; print("  FAIL %s: got %r want %r (%d units)" % (n, g, v, ulps(g, v)))
    print("%d results, %d wrong" % (len(want), bad)); print("RESULT: %s" % ("FAIL" if bad else "PASS")); sys.exit(bad != 0)
