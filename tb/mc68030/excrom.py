#!/usr/bin/env python3
"""68882 exceptions on the MC68030 for the full system (tb/system): a ROM of
machine code whose handler records each exception's stack frame, the FSAVE
frame's BIU flags and the FPIAR, and the check against the MC68881/MC68882
User's Manual (6.1, 6.4.2.2, 7.5.4):
  arithmetic to a register   pending; the next arithmetic instruction or
                             conditional takes it, pre-instruction (format 0)
  FMOVE FPn,<ea>             the operand is stored as with the trap disabled,
                             then mid-instruction (format 9, the destination's
                             address at +$10)
  acknowledge                does not clear it on the 68882, FSAVE does
  FMOVEM, FMOVE control      do not report it
  excrom.py gen ROM.bin   |   excrom.py check DUMP.bin (--dump 1000:2000:DUMP.bin)"""
import struct, sys

ROM, REC, DONE, SP = 0xE00000, 0x1000, 0x0F00, 0x8000
BAD, DST = 0x2FC0, 0x3000
CNT, FRAME, BIU, PIAR, VAL = 0, 4, 24, 28, 32          # one 64-byte record a case
MARK = 0x12345678
code, cases = [], []
def w(*v): code.extend(x & 0xFFFF for x in v)
def l(v): w(v >> 16, v)
def pc(): return ROM + 0x30 + 2 * len(code)
def mvl(v, a): w(0x23FC); l(v); l(a)                   # MOVE.L #v,a
def fpcr(v): w(0xF23C, 0x9000); l(v)
def fpsr(v): w(0xF23C, 0x8800); l(v)
def ldd(fp, x): w(0xF23C, 0x5400 | fp << 7, *struct.unpack(">4H", struct.pack(">d", x)))
def rr(s, d, op): w(0xF200, s << 10 | d << 7 | op)
FMT = dict(L=0, S=1, X=2, W=4, D=5, B=6)

w(0x46FC, 0x2700); w(0x4FF9); l(SP)
w(0x60FF); at = len(code); l(0)                        # BRA.L over the handlers
def body():                                            # A4 = the record
    w(0x48E7, 0xC000)                                  # MOVEM.L D0-D1,-(SP)
    for i in range(5): w(0x296F, 8 + 4 * i, FRAME + 4 * i)     # the frame's ten words
    w(0xF327, 0x7000, 0x102F, 1)                       # FSAVE -(SP); D0 = the frame's size
    w(0x2977, 0x0000, BIU, 0x08F7, 3, 0x0000)          # BIU flags; BSET #3,(SP,D0.W)
    w(0xF35F, 0xF22C, 0xA400, PIAR, 0x4CDF, 0x0003, 0x4E73)    # FRESTORE; FPIAR; MOVEM; RTE
h_full = pc(); w(0x5294); body()
h_twice = pc(); w(0x5294, 0x0C94); l(3); w(0x6702, 0x4E73); body()     # RTE alone the first two times
h_ctrl = pc(); w(0x5294); w(0xF22C, 0xA800, VAL + 12, 0xF23C, 0x9000); l(0x400); w(0xF227, 0xE001, 0xF21F, 0xD080)
body()                                                 # reads the FPSR, writes the FPCR, FMOVEM before the FSAVE
h_bad = pc(); w(0x23D7); l(BAD + 4); w(0x23EF, 4); l(BAD + 8); mvl(0xD0E0600D, DONE); w(0x60FE)
n = 2 * (len(code) - at); code[at], code[at + 1] = n >> 16, n & 0xFFFF
w(0x41F8, REC, 0x303C, 0x7FF, 0x4298, 0x51C8, -4)         # clear the records
w(0x41F8, 8, 0x303C, 253); top = pc(); w(0x20FC); l(h_bad); w(0x51C8, top - pc() - 2)
def handler(h):
    for v in range(48, 55): mvl(h, 4 * v)
cur = None
def case(name, enable, h=None):
    global cur
    h = h or h_full
    if h != cur: handler(h); cur = h
    w(0x49F9); l(REC + 64 * len(cases))                # LEA record,A4
    fpcr(0); fpsr(0); fpcr(enable)
    cases.append(dict(name=name)); return cases[-1]
def end(**want): fpcr(0); cases[-1].update(want)
def store(fp, off=VAL): w(0xF22C, 0x7400 | fp << 7, off)   # FMOVE.D FPn,off(A4)

w(0x7000)
dbl = lambda x: struct.unpack(">2L", struct.pack(">d", x))
def pend(name, enable, vec, a, b, op, imm, nxt, res, h=None, cnt=1):
    """FP0 = a op b with the trap enabled, then the instruction that takes the exception."""
    c = case(name, 0, h); ldd(0, a); ldd(1, b); ldd(3, 2.0); fpcr(enable)
    at = pc()
    if imm is None: rr(1, 0, op)
    else: w(0xF23C, 0x4000 | op); l(imm)
    if nxt == "ctrl":                                  # these must not take it
        w(0xF22C, 0xA800, VAL + 8, 0xF227, 0xE001, 0xF21F, 0xD080, 0x2954, VAL + 12)
    t = pc()
    if nxt == "fbcc": w(0xF281, 0x0002)                # FBEQ to the next instruction
    else: rr(3, 3, 0x22)                               # FADD FP3,FP3
    w(0xF22C, 0xA400, VAL + 16)                        # FPIAR after it
    fpcr(0); store(0)
    end(cnt=cnt, pc=t, fmt=0, vec=vec, fpiar=at, res=dbl(res), last=None if nxt == "fbcc" else t, ctrl=nxt == "ctrl")
DZ, OPERR, OVFL, UNFL, SNAN, INEX = 0x400, 0x2000, 0x1000, 0x800, 0x4000, 0x200
pend("FDIV.L #0,FP0 then FADD", DZ, 50, 1.0, 0.0, 0x20, 0, "fadd", 1.0)
pend("FDIV FP1,FP0 then FADD", DZ, 50, 1.0, 0.0, 0x20, None, "fadd", 1.0)
pend("FDIV FP1,FP0 then FBEQ", DZ, 50, 1.0, 0.0, 0x20, None, "fbcc", 1.0)
pend("FSQRT(-4) then FADD", OPERR, 52, 1.0, -4.0, 0x04, None, "fadd", 1.0)
pend("FADD inexact then FADD", INEX, 49, 1.0, 1e-30, 0x22, None, "fadd", 1.0)

def out(name, enable, vec, fmt, val, ea, want, snan=False, h=None, cnt=1):
    """FMOVE FPn,<ea>: the operand stored, then the mid-instruction exception."""
    c = case(name, 0, h)
    if snan: mvl(0x7FFF0000, DST + 32); mvl(0x80000001, DST + 36); mvl(1, DST + 40); w(0xF239, 0xD020); l(DST + 32)
    else: ldd(2, val)
    for i in range(3): mvl(MARK, DST + 4 * i)
    size = dict(L=4, S=4, X=12, W=2, D=8, B=1)[fmt]; m, dst, a3 = 0, DST, DST
    if ea == "-(A3)": a3 += size
    w(0x47F9); l(a3); fpcr(enable); ext = 0x6000 | FMT[fmt] << 10 | 2 << 7
    w(0x203C); l(MARK)
    at = pc()
    if ea == "abs": w(0xF239, ext); l(DST)
    elif ea == "D0": w(0xF200, ext); dst = None
    else: w({"(A3)": 0xF213, "(A3)+": 0xF21B, "-(A3)": 0xF223, "4(A3)": 0xF22B}[ea], ext)
    if ea == "4(A3)": w(4); dst += 4
    t = pc()
    w(0x2940, VAL)                                     # D0
    for i in range(3): w(0x2979); l(DST + 4 * i); w(VAL + 4 + 4 * i)
    w(0x294B, VAL + 16)
    end(cnt=cnt, pc=t, fmt=9, vec=vec, fpiar=at, instr=at, ea=dst, store=want,
        a3={"(A3)+": DST + size, "-(A3)": DST}.get(ea, a3))
MX = 0x7FFFFFFF
out("FMOVE.L 1e20,abs", OPERR, 52, "L", 1e20, "abs", [MX, MARK, MARK])
out("FMOVE.L 1e20,(A3)", OPERR, 52, "L", 1e20, "(A3)", [MX, MARK, MARK])
out("FMOVE.L 1e20,(A3)+", OPERR, 52, "L", 1e20, "(A3)+", [MX, MARK, MARK])
out("FMOVE.L -1e20,-(A3)", OPERR, 52, "L", -1e20, "-(A3)", [0x80000000, MARK, MARK])
out("FMOVE.W 1e20,4(A3)", OPERR, 52, "W", 1e20, "4(A3)", [MARK, 0x7FFF5678, MARK])
out("FMOVE.B 1e20,D0", OPERR, 52, "B", 1e20, "D0", 0x1234567F)
out("FMOVE.S 1e300,abs", OVFL, 53, "S", 1e300, "abs", [0x7F800000, MARK, MARK])
out("FMOVE.S 1e-300,abs", UNFL, 51, "S", 1e-300, "abs", [0, MARK, MARK])
out("FMOVE.S 1/3,(A3)", INEX, 49, "S", 1 / 3, "(A3)", [0x3EAAAAAB, MARK, MARK])
out("FMOVE.L SNaN,abs", SNAN, 54, "L", 0, "abs", [0xC0000001, MARK, MARK], snan=True)
out("FMOVE.D SNaN,abs", SNAN, 54, "D", 0, "abs", [0x7FF80000, 0x00200000, MARK], snan=True)
out("FMOVE.D SNaN,-(A3)", SNAN, 54, "D", 0, "-(A3)", [0x7FF80000, 0x00200000, MARK], snan=True)
out("FMOVE.L 5,abs: no exception", OPERR, None, "L", 5.0, "abs", [5, MARK, MARK], cnt=0)
pend("FMOVE/FMOVEM do not take it", DZ, 50, 1.0, 0.0, 0x20, 0, "ctrl", 1.0)
pend("handler: FPSR, FMOVEM first", DZ, 50, 1.0, 0.0, 0x20, 0, "fadd", 1.0, h=h_ctrl)
pend("handler: RTE alone, twice", DZ, 50, 1.0, 0.0, 0x20, 0, "fadd", 1.0, h=h_twice, cnt=3)
out("handler: RTE alone, FMOVE.L", OPERR, 52, "L", 1e20, "abs", [MX, MARK, MARK], h=h_twice, cnt=3)
mvl(1, BAD); mvl(0xD0E0600D, DONE); w(0x60FE)

if sys.argv[1] == "gen":
    b = struct.pack(">II", SP, ROM + 0x30).ljust(0x30, b"\0") + b"".join(struct.pack(">H", x) for x in code)
    open(sys.argv[2], "wb").write(b.ljust(0x80000, b"\xFF"))
else:
    d = open(sys.argv[2], "rb").read(); bad = 0
    for i, c in enumerate(cases):
        r = d[64 * i:64 * i + 64]; g = lambda o: struct.unpack(">L", r[o:o + 4])[0]
        e = []
        def chk(n, got, want):
            if got != want: e.append("%s %X, want %X" % (n, got, want))
        chk("exceptions", g(CNT), c["cnt"])
        if c["cnt"] and g(CNT):
            p, fv = struct.unpack(">LH", r[FRAME + 2:FRAME + 8])
            chk("format", fv >> 12, c["fmt"]); chk("vector", (fv & 0xFFF) // 4, c["vec"]); chk("PC", p, c["pc"])
            chk("FPIAR", g(PIAR), c["fpiar"]); chk("BIU bit 27", g(BIU) >> 27 & 1, 0)
            if c["fmt"] == 9 and fv >> 12 == 9:
                chk("frame: instruction", g(FRAME + 8), c["instr"])
                if c["ea"]: chk("frame: address", g(FRAME + 16), c["ea"])
        if "res" in c:
            for k in (0, 1):
                chk("FP0.%d" % k, g(VAL + 4 * k), c["res"][k])
            if c["last"]: chk("FPIAR after", g(VAL + 16), c["last"])
            if c["ctrl"]: chk("taken by FMOVEM", g(VAL + 12), 0); chk("FPSR DZ", g(VAL + 8) >> 10 & 1, 1)
        elif isinstance(c["store"], list):
            for k, v in enumerate(c["store"]): chk("stored %d" % k, g(VAL + 4 + 4 * k), v)
            chk("A3", g(VAL + 16), c["a3"])
        else: chk("D0", g(VAL), c["store"])
        if e: bad += 1
        print("  %s %s%s" % ("FAIL" if e else "ok  ", c["name"], ": " + "; ".join(e) if e else ""))
    b, at, fv = struct.unpack(">3L", d[BAD - REC:BAD - REC + 12])
    if b != 1: bad += 1; print("  FAIL did not reach the end: vector %d, SR/PC %08X %08X" % ((fv & 0xFFF) // 4, at, fv))
    print("%d cases, %d wrong" % (len(cases), bad)); print("RESULT: %s" % ("FAIL" if bad else "PASS")); sys.exit(bad != 0)
