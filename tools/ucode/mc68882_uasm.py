#!/usr/bin/env python3
"""Clean-sheet Motorola MC68882 Horizontal Microassembler & Constant ROM Generator.

Reference: Motorola MC68881UM/AD, IEEE-754.
Generates deterministic Cyclone V M10K hex images:
  - rtl/fpu/mc68882/rom/mc68882_const.memh (128 x 80-bit)
  - rtl/fpu/mc68882/rom/mc68882_ucode.memh (1024 x 72-bit)
"""

from __future__ import annotations

import argparse
from decimal import Decimal, getcontext
from pathlib import Path
import re
import sys
from typing import Dict, List, Optional, Tuple

UROM_DEPTH = 2048
CONST_DEPTH = 256

SEQ_OPS: Dict[str, int] = {
    "NEXT": 0,
    "JMP": 1,
    "CALL": 2,
    "RET": 3,
    "BR": 4,
    "LOOP": 5,
    "DONE": 6,
    "DISPATCH": 7,
}

COND_SELS: Dict[str, int] = {
    "TRUE": 0,
    "AUX": 1,
    "NOT_AUX": 2,
    "A_SPEC": 3,
    "B_SPEC": 4,
    "AB_SPEC": 5,
    "A_NEG": 6,
    "B_NEG": 7,
    "A_ZERO": 8,
    "B_ZERO": 9,
    "IS_MEM": 10,
    "IS_R2M": 11,
    "IS_SINCOS": 12,
    "FMOD_MORE": 13,
    "EXP_NEG": 14,
    "A_GT_1": 15,
    "IS_SGL_DBL": 19,
    "POW10_BIT0": 26,
}

DYN_SELS: Dict[str, int] = {
    "FP0": 0, "FP1": 1, "FP2": 2, "FP3": 3,
    "FP4": 4, "FP5": 5, "FP6": 6, "FP7": 7,
    "T0": 8, "T1": 9, "T2": 10, "T3": 11,
    "T4": 12, "T5": 13, "T6": 14, "T7": 15,
    "T8": 16, "T9": 17, "T10": 18, "T11": 19,
    "T12": 20, "T13": 21, "T14": 22, "T15": 23,
    "DYN_SRC_FP": 24,
    "DYN_DST_FP": 25,
    "DYN_FMOVECR": 26,
    "DYN_CORDIC_CIRC": 27,
    "DYN_CORDIC_HYP": 28,
    "DYN_POW10_HI": 29,
    "DYN_POW10_LO": 30,
    "DYN_IMM_ADD": 31,
    # Fixed constants 88..100, 126..127
    "C_INV_KC": 88,
    "C_INV_KH": 89,
    "C_PI2_HI": 90,
    "C_PI2_MID": 91,
    "C_PI2_LO": 92,
    "C_TWO_PI_HI": 93,
    "C_TWO_PI_MID": 94,
    "C_TWO_PI_LO": 95,
    "C_LN10_HI": 96,
    "C_LN10_LO": 97,
    "C_LOG2_10": 98,
    "C_LOG10_E": 99,
    "C_LOG2_E": 100,
    "C_LN2_HI": 126,
    "C_LN2_LO": 127,
    "C_CW_PI2_0": 111,
    "C_CW_PI2_1": 112,
    "C_CW_PI2_2": 113,
    "C_CW_LN2_0": 114,
    "C_CW_LN2_1": 115,
    "C_CW_LN2_2": 116,
    "C_INV5040": 117,
}

APU_OPS: Dict[str, int] = {
    "NOP": 0,
    "LOAD_A_RA": 1,
    "LOAD_B_RB": 2,
    "LOAD_B_RA": 3,
    "LOAD_B_MEM": 4,
    "LOAD_A_FMOVECR": 5,
    "LOAD_IMM_A": 6,
    "LOAD_IMM_B": 7,
    "LOAD_C_76": 8,
    "LOAD_B_POW10_HI": 9,
    "LOAD_B_POW10_LO": 10,
    "MOV": 11,
    "SWAP_AB": 12,
    "ALIGN_AB": 13,
    "ADDSUB_MAN": 14,
    "NORM_A": 15,
    "MUL_INIT": 16,
    "MUL_STEP": 17,
    "MUL_FIN": 18,
    "DIV_INIT": 19,
    "DIV_STEP": 20,
    "DIV_FIN": 21,
    "SQRT_INIT": 22,
    "SQRT_STEP": 23,
    "SQRT_FIN": 24,
    "FMOD_INIT": 25,
    "FMOD_STEP": 26,
    "FREM_ADJ": 27,
    "CORDIC_INIT": 28,
    "CORDIC_X": 29,
    "CORDIC_Y": 30,
    "CORDIC_Z": 31,
    "CORDIC_FIN": 32,
    "ROUND_INT_FP": 33,
    "GETEXP": 34,
    "GETMAN": 35,
    "FSCALE": 36,
    "CMP_TEST": 37,
    "FCMP_SET_CC": 38,
    "FTST_SET_CC": 39,
    "CW_SPLIT_N": 40,
    "PH_REDUCE": 41,
    "TRIG_QUAD": 42,
    "BCD_UNPACK_INIT": 43,
    "BCD_UNPACK_STEP": 44,
    "BCD_UNPACK_FIN": 45,
    "BCD_PACK_INIT": 46,
    "BCD_PACK_CHECK": 47,
    "BCD_PACK_ROUND": 48,
    "BCD_PACK_DD_STEP": 49,
    "BCD_PACK_FIN": 50,
    "POW10_INIT": 51,
    "POW10_NEXT": 52,
    "SAVE_TRIG_SIGN": 53,
    "WRITE_T0": 54,
    "WRITE_T1": 55,
    "ROUND_TO_COS": 56,
    "LOG_SPLIT": 57,
    "SET_EXC": 58,
    "PACK_EXP_N": 59,
    "PACK_SD_1": 60,
    "CW_SUB_PI2": 61,
    "PACK_SD_2": 62,
    "BCD_UNPACK_ROUND": 63,
}

SHFT_OPS: Dict[str, int] = {
    "NONE": 0,
}

EXP_OPS: Dict[str, int] = {
    "NONE": 0,
    "A_ADD": 1,
    "B_ADD": 2,
    "A_SET": 3,
    "A_ABS": 4,
    "A_NEG": 5,
    "B_ABS": 6,
    "B_NEG": 7,
    "A_SIGN_FLIP": 8,
    "SET_AUX_NZ": 9,
    "CW_ADD": 10,
    "BCD_FIN_STEP": 11,
}

RND_OPS: Dict[str, int] = {
    "NONE": 0,
    "FP_OUT": 1,
    "FP_SGL": 2,
    "FP_EXT": 3,
    "MEM_FP": 4,
    "MEM_INT": 5,
}

FLAG_OPS: Dict[str, int] = {
    "NONE": 0,
    "CC_WE": 1,
    "QUOT_WE": 2,
    "CLR_EXC": 3,
    "FIN_AEXC": 4,
    "CC_AND_FIN": 5,
}

# Symbolic constants for LOAD_IMM_A / LOAD_IMM_B
IMM_CONSTS: Dict[str, int] = {
    "ZERO": 0,
    "ONE": 1,
    "TWO": 2,
    "HALF": 3,
    "M_ONE": 4,
    "THREE": 5,
    "SIX": 6,
    "QNAN": 7,
    "PINF": 8,
    "NINF": 9,
    "INV3": 10,
    "INV6": 11,
    "INV24": 12,
    "INV120": 13,
    "TEN": 14,
    "P_ZERO_SIGNED": 15,
    "INV5": 16,
    "INV4": 17,
    "OVFL_ONE": 18,
    "UNFL_ONE": 19,
    "ONE_M_EPS": 20,
    "INV7": 21,
    "INV9": 22,
    "NZERO": 24,
}

BR_PREDS: Dict[str, int] = {
    "A_SNAN": 0,
    "B_SNAN": 1,
    "A_QNAN": 2,
    "B_QNAN": 3,
    "A_INF": 4,
    "B_INF": 5,
    "SIGN_NEQ": 6,
    "B_EXP_ZERO": 7,
    "RND_MINF": 8,
    "B_NAN": 9,
    "AB_NAN": 10,
    "A_ZERO_OR_B_INF": 11,
}

# Symbolic register moves for APU_MOV: imm12 = (dst << 4) | src | flags
REG_IDS = {"A": 0, "B": 1, "C": 2, "Z": 3, "W": 4}

# Symbolic compare modes for APU_CMP_TEST
CMP_MODES: Dict[str, int] = {
    "ABS_A_GT_B": 0,
    "ABS_A_EQ_B": 1,
    "A_LT_B": 2,
    "A_NEG": 3,
    "ABS_A_GT_1": 4,
    "ABS_A_EQ_1": 5,
    "EXP_A_LT_M1": 6,
    "EXP_A_GE_20": 7,
    "EXP_A_GE_64": 32,
    "ABS_A_LT_2M22": 8,
    "ABS_A_LE_HALF": 9,
    "ABS_A_LE_035": 10,
    "M_GT_SQRT2": 11,
    "FLOGNP1_SMALL": 12,
    "A_LT_M1": 13,
    "A_EQ_M1": 14,
    "B_ZERO_OR_SPEC": 15,
    "EXP_B_LT_M22": 16,
    "ABS_B_GT_45": 17,
    "ABS_B_GT_11400": 18,
    "B_EQ_1": 19,
    "ABS_B_GT_1": 20,
    "ABS_B_EQ_1": 21,
    "B_EQ_ZERO": 22,
    "B_INF": 23,
    "B_NAN": 24,
    "A_NAN": 25,
    "A_INF": 26,
    "B_EXP_IS_0": 27,
    "F_EQ_0": 28,
    "B_LT_M1": 29,
    "B_EQ_M1": 30,
    "ABS_B_LE_HALF": 31,
    "ABS_A_LT_2M11": 33,
    "ABS_B_GT_16500": 34,
    "ABS_A_LT_2M9": 35,
    "B_LOG10_INEX": 36,
    "ABS_A_LT_2M7": 37,
}


def dec_pi() -> Decimal:
    """Chudnovsky-free Machin-like high-precision pi to 120 digits."""
    getcontext().prec = 130
    def arctan_inv(n: int) -> Decimal:
        x2 = Decimal(1) / Decimal(n * n)
        term = Decimal(1) / Decimal(n)
        s = term
        k = 1
        while True:
            term *= -x2
            delta = term / Decimal(2 * k + 1)
            if abs(delta) < Decimal("1e-125"):
                break
            s += delta
            k += 1
        return s
    return Decimal(4) * (Decimal(4) * arctan_inv(5) - arctan_inv(239))


def dec_atan(x: Decimal) -> Decimal:
    """High-precision arctan(x) for |x| <= 1."""
    getcontext().prec = 130
    if x == 1:
        return dec_pi() / Decimal(4)
    # Range-reduce if x > 0.25 using atan(x) = atan(c) + atan((x-c)/(1+cx))
    if abs(x) > Decimal("0.25"):
        c = Decimal("0.25") if x > 0 else Decimal("-0.25")
        return dec_atan(c) + dec_atan((x - c) / (Decimal(1) + c * x))
    x2 = x * x
    term = x
    s = term
    k = 1
    while True:
        term *= -x2
        delta = term / Decimal(2 * k + 1)
        if abs(delta) < Decimal("1e-125"):
            break
        s += delta
        k += 1
    return s


def dec_to_ext80_trunc(val: Decimal) -> Tuple[int, int, int, int]:
    """Return (exp15, mant64_trunc, guard, sticky) for positive Decimal."""
    if val == 0:
        return (0, 0, 0, 0)
    getcontext().prec = 130
    # Find binary exponent via rough log2
    v = val
    exp = 0
    two = Decimal(2)
    p2_64 = Decimal(1 << 64)
    while v >= p2_64:
        v /= p2_64
        exp += 64
    while v < Decimal(1) / p2_64:
        v *= p2_64
        exp -= 64
    while v >= two:
        v /= two
        exp += 1
    while v < 1:
        v *= two
        exp -= 1
    scaled = v * Decimal(1 << 65)
    iv = int(scaled)
    mant_trunc = iv >> 2
    g = (iv >> 1) & 1
    s = 1 if ((iv & 1) != 0 or scaled != Decimal(iv)) else 0
    return (exp + 16383, mant_trunc, g, s)


def dec_to_76b_norm(val: Decimal) -> Tuple[int, int, int]:
    """Return (exp_signed, mant76_round, frac73_2_73) for positive Decimal."""
    getcontext().prec = 130
    v = val
    exp = 0
    two = Decimal(2)
    while v >= two:
        v /= two
        exp += 1
    while v < 1:
        v *= two
        exp -= 1
    scaled76 = v * Decimal(1 << 75)
    m76 = int(scaled76 + Decimal("0.5"))
    if m76 >= (1 << 76):
        m76 >>= 1
        exp += 1
    return (exp, m76, 0)


def dec_to_3x76_chunks(val: Decimal) -> Tuple[int, int, int, int]:
    """Decompose positive val into (exp_top, w0_76b, w1_76b, w2_76b) = 228 bits."""
    getcontext().prec = 130
    v = val
    exp = 0
    two = Decimal(2)
    while v >= two:
        v /= two
        exp += 1
    while v < 1:
        v *= two
        exp -= 1
    p75 = Decimal(1 << 75)
    p76 = Decimal(1 << 76)
    s0 = v * p75
    w0 = int(s0)
    rem0 = s0 - Decimal(w0)
    s1 = rem0 * p76
    w1 = int(s1)
    rem1 = s1 - Decimal(w1)
    s2 = rem1 * p76
    w2 = int(s2 + Decimal("0.5"))
    if w2 >= (1 << 76):
        w2 -= (1 << 76)
        w1 += 1
        if w1 >= (1 << 76):
            w1 -= (1 << 76)
            w0 += 1
    return (exp, w0, w1, w2)


def build_const_rom() -> Tuple[List[int], List[Tuple[int, int, int]]]:
    """Build 128 x 80-bit constant ROM and 22-entry FMOVECR (g, s, idx) metadata."""
    getcontext().prec = 130
    rom = [0] * CONST_DEPTH

    # 0..7: FP0..FP7 Reset NaN
    for i in range(8):
        rom[i] = 0x7FFF_FFFF_FFFF_FFFF_FFFF

    # 8..9: T0..T1 zero; 10..27: 57-bit exact 10^0..10^17 integers for BCD pack; 28..31: spare zero
    for i in range(8, 32):
        rom[i] = 0
    for k in range(18):
        rom[10 + k] = 10 ** k

    pi = dec_pi()
    ln2 = Decimal(2).ln()
    ln10 = Decimal(10).ln()
    e_val = Decimal(1).exp()
    log10_2 = ln2 / ln10
    log2_e = Decimal(1) / ln2
    log10_e = Decimal(1) / ln10

    # 32..53: 22 FMOVECR constants
    fmovecr_specs = [
        (0x00, pi),
        (0x0B, log10_2),
        (0x0C, e_val),
        (0x0D, log2_e),
        (0x0E, log10_e),
        (0x0F, Decimal(0)),
        (0x30, ln2),
        (0x31, ln10),
        (0x32, Decimal(1)),
        (0x33, Decimal(10)),
        (0x34, Decimal(100)),
        (0x35, Decimal(10) ** 4),
        (0x36, Decimal(10) ** 8),
        (0x37, Decimal(10) ** 16),
        (0x38, Decimal(10) ** 32),
        (0x39, Decimal(10) ** 64),
        (0x3A, Decimal(10) ** 128),
        (0x3B, Decimal(10) ** 256),
        (0x3C, Decimal(10) ** 512),
        (0x3D, Decimal(10) ** 1024),
        (0x3E, Decimal(10) ** 2048),
        (0x3F, Decimal(10) ** 4096),
    ]
    # 154..160, 186..190: 12 pre-rounded RND_NEAR FMOVECR constants (g==1 -> m_trunc + 1)
    rn_slots = [154, 155, 156, 157, 158, 159, 160, 186, 187, 188, 189, 190]
    rn_idx = 0
    fmovecr_gs: List[Tuple[int, int, int]] = []
    for slot, (off, val) in enumerate(fmovecr_specs):
        exp15, m_trunc, g, s = dec_to_ext80_trunc(val)
        rom[32 + slot] = (exp15 << 64) | m_trunc
        if g == 1:
            assert rn_idx < len(rn_slots)
            m_rn = m_trunc + 1
            assert m_rn < (1 << 64)
            rom[rn_slots[rn_idx]] = (exp15 << 64) | m_rn
            rn_idx += 1
        fmovecr_gs.append((off, g, s))

    # 117: 1/5040 = C_INV5040 * 2^-13 (mantissa 1.625, the last term of the short sine series)
    rom[117] = ((1 << 88) + 2520) // 5040

    # Fixed-point 2.77 CORDIC tables (1.0 == 1 << 77)
    scale77 = Decimal(1 << 77)
    atan_vals: List[int] = []
    atanh_vals: List[int] = []
    for i in range(26):
        x = Decimal(1) / Decimal(1 << i)
        a = dec_atan(x)
        atan_vals.append(int(a * scale77 + Decimal("0.5")))
    for i in range(1, 26):
        x = Decimal(1) / Decimal(1 << i)
        ah = ((Decimal(1) + x) / (Decimal(1) - x)).ln() / Decimal(2)
        atanh_vals.append(int(ah * scale77 + Decimal("0.5")))

    # 54..66: atan(2^-i) for i = 0..12
    for i in range(13):
        rom[54 + i] = atan_vals[i]

    # 67..78: atanh(2^-i) for i = 1..12
    for i in range(12):
        rom[67 + i] = atanh_vals[i]

    # 79..85: i = 13..19 packed {2'b0, delta_h[38:0], delta_c[38:0]}
    # where delta_c = (1 << (77 - i)) - atan(2^-i), delta_h = atanh(2^-i) - (1 << (77 - i))
    for idx, i in enumerate(range(13, 20)):
        base = 1 << (77 - i)
        dc = base - atan_vals[i]
        dh = atanh_vals[i - 1] - base
        assert 0 <= dc < (1 << 39) and 0 <= dh < (1 << 39), f"delta overflow at i={i}"
        rom[79 + idx] = (dh << 39) | dc

    # 86: i = 20, 21 (each delta fits in 18 bits: 4 * 18 = 72 <= 80)
    w86 = 0
    for j, i in enumerate((20, 21)):
        base = 1 << (77 - i)
        dc = base - atan_vals[i]
        dh = atanh_vals[i - 1] - base
        assert 0 <= dc < (1 << 18) and 0 <= dh < (1 << 18)
        w86 |= ((dh << 18) | dc) << (j * 36)
    rom[86] = w86

    # 87: i = 22..25 (each delta fits in 10 bits: 8 * 10 = 80 bits!)
    w87 = 0
    for j, i in enumerate((22, 23, 24, 25)):
        base = 1 << (77 - i)
        dc = base - atan_vals[i]
        dh = atanh_vals[i - 1] - base
        assert 0 <= dc < (1 << 10) and 0 <= dh < (1 << 10)
        w87 |= ((dh << 10) | dc) << (j * 20)
    rom[87] = w87

    # 88: 1/Kc in 2.77 fixed-point
    kc = Decimal(1)
    for i in range(74):
        kc *= (Decimal(1) + Decimal(1) / Decimal(1 << (2 * i))).sqrt()
    inv_kc = Decimal(1) / kc
    rom[88] = int(inv_kc * scale77 + Decimal("0.5"))

    # 89: 1/Kh in 2.77 fixed-point (repeating i = 4, 13, 40)
    kh = Decimal(1)
    for i in range(1, 74):
        term = (Decimal(1) - Decimal(1) / Decimal(1 << (2 * i))).sqrt()
        kh *= term
        if i in (4, 13, 40):
            kh *= term
    inv_kh = Decimal(1) / kh
    rom[89] = int(inv_kh * scale77 + Decimal("0.5"))

    # 90..92: pi/2 in 228 bits (3 x 76b)
    _, p_w0, p_w1, p_w2 = dec_to_3x76_chunks(pi / Decimal(2))
    rom[90] = p_w0
    rom[91] = p_w1
    rom[92] = p_w2

    # 93..95: 2/pi in 228 bits (3 x 76b)
    _, tp_w0, tp_w1, tp_w2 = dec_to_3x76_chunks(Decimal(2) / pi)
    rom[93] = tp_w0
    rom[94] = tp_w1
    rom[95] = tp_w2

    # 96..97: ln(10) in 152 bits (2 x 76b)
    _, l10_w0, l10_w1, _ = dec_to_3x76_chunks(ln10)
    rom[96] = l10_w0
    rom[97] = l10_w1

    # 98..100: log2(10), log10(e), log2(e) in 76 bits
    _, rom[98], _, _ = dec_to_3x76_chunks(ln10 / ln2)
    _, rom[99], _, _ = dec_to_3x76_chunks(log10_e)
    _, rom[100], _, _ = dec_to_3x76_chunks(log2_e)

    # 101..108: 10^(2^k) for k=5..12 (64b hi in 80b float); extensions in 109..110, 124..125
    ext12_list: List[int] = []
    for idx, k in enumerate(range(5, 13)):
        val = Decimal(10) ** (1 << k)
        exp_s, m76, _ = dec_to_76b_norm(val)
        exp15 = exp_s + 16383
        m_hi = (m76 >> 12) & ((1 << 64) - 1)
        m_lo = m76 & 0xFFF
        rom[101 + idx] = (exp15 << 64) | m_hi
        ext12_list.append(m_lo)

    # 192..204: 10^-(2^k) for k=0..12 (idx = 192 | k, zero addr adder; frees 111..123)
    for k in range(13):
        val = Decimal(1) / (Decimal(10) ** (1 << k))
        exp_s, m76, _ = dec_to_76b_norm(val)
        exp15 = exp_s + 16383
        m_hi = (m76 >> 12) & ((1 << 64) - 1)
        m_lo = m76 & 0xFFF
        rom[192 + k] = (exp15 << 64) | m_hi
        ext12_list.append(m_lo)

    # Pack 21 x 12-bit extensions (6 per word) into 109, 110, 124, 125
    ext_addrs = [109, 110, 124, 125]
    for i, m_lo in enumerate(ext12_list):
        w_idx = i // 6
        lane = i % 6
        rom[ext_addrs[w_idx]] |= (m_lo << (lane * 12))

    # 126..127: ln(2) in 152 bits (2 x 76b)
    _, l2_w0, l2_w1, _ = dec_to_3x76_chunks(ln2)
    rom[126] = l2_w0
    rom[127] = l2_w1

    # 128..153: unpacked circular atan(2^-i) for i = 0..25 (idx = 128 | i, zero addr adder)
    for i in range(26):
        rom[128 + i] = atan_vals[i]

    # 161..185: unpacked hyperbolic atanh(2^-i) for i = 1..25 (idx = 160 | i, zero addr adder)
    for i in range(1, 26):
        rom[160 + i] = atanh_vals[i - 1]

    # 111..116: Pre-normalized 50-bit pi/2 & ln(2) Cody-Waite slices (eliminates runtime CW_SUB_PI2 lzc_sp2 mux)
    cw_specs = [
        (111, p_w0,  p_w1,  0,   0),
        (112, p_w0,  p_w1,  1, -48),
        (113, p_w1,  p_w2,  2, -96),
        (114, l2_w0, l2_w1, 0,  -1),
        (115, l2_w0, l2_w1, 1, -49),
        (116, l2_w1, 0,     2, -97),
    ]
    for dst_s, wa, wb, mode, e_base in cw_specs:
        if mode == 0:
            sl48 = (wa >> 28) & ((1 << 48) - 1)
        elif mode == 1:
            sl48 = (((wa & ((1 << 28) - 1)) << 20) | ((wb >> 56) & ((1 << 20) - 1)))
        else:
            sl48 = (wa >> 8) & ((1 << 48) - 1)
        m64 = sl48 << 16
        lz = 64 - m64.bit_length()
        m_norm = (m64 << lz) & ((1 << 64) - 1)
        rom[dst_s] = ((16383 + e_base - lz) << 64) | m_norm

    # 208..220: 10^(2^k) for k=0..12 (idx = 208 | k, zero addr adder)
    for k in range(5):
        rom[208 + k] = rom[41 + k]
    for k in range(5, 13):
        rom[208 + k] = rom[101 + (k - 5)]

    # 224..241: (10^0..10^17) << 19 for BCD rounding/check (aligned at [75:19])
    for k in range(18):
        rom[224 + k] = rom[10 + k] << 19

    # 242..249: 76-bit magnitude compare constants (cmp_m_const -> bank_apu_b ROM)
    rom[242] = 0x8000_0000_0000_0000_000
    rom[243] = 0xB504_F333_F9DE_6484_597
    rom[244] = 0xB333_3333_3333_3333_333
    rom[245] = 0x947A_E147_AE14_7AE1_47B
    rom[246] = 0xD1EB_851E_B851_EB85_1EC
    rom[247] = 0xB400_0000_0000_0000_000
    rom[248] = 0xB220_0000_0000_0000_000
    rom[249] = 0x80E8_0000_0000_0000_000

    # 250..255: LOAD_IMM periodic 76-bit mantissas (INV3/6/24, INV120, INV5, ONE_M_EPS, INV7, INV9)
    rom[250] = 0xAAAA_AAAA_AAAA_AAAA_AAB
    rom[251] = 0x8888_8888_8888_8888_889
    rom[252] = 0xCCCC_CCCC_CCCC_CCCC_CCD
    rom[253] = 0xFFFF_FFFF_FFFF_FFFF_FFF
    rom[254] = 0x9249_2492_4924_9249_249
    rom[255] = 0xE38E_38E3_8E38_E38E_38E

    return rom, fmovecr_gs


def parse_int(tok: str) -> int:
    tok = tok.strip()
    if tok.startswith("0x") or tok.startswith("0X") or tok.startswith("$"):
        return int(tok.replace("$", "0x"), 16)
    return int(tok, 0)


def eval_imm(tok: str, labels: Dict[str, int]) -> int:
    tok = tok.strip()
    if tok in labels:
        return labels[tok]
    if tok in IMM_CONSTS:
        return IMM_CONSTS[tok]
    if tok in CMP_MODES:
        return CMP_MODES[tok]
    if tok == "QNAN_A":
        return 0x400
    # Support REG->REG syntax like A->B, -B->A, |B|->A
    m = re.fullmatch(r"([\-|]?)([ABCZW])([|]?)->([ABCZW])", tok)
    if m:
        neg = 1 if m.group(1) == "-" else 0
        absv = 1 if (m.group(1) == "|" and m.group(3) == "|") else 0
        src = REG_IDS[m.group(2)]
        dst = REG_IDS[m.group(4)]
        return (absv << 9) | (neg << 8) | (dst << 4) | src
    # Support reg name alone (e.g. for LOAD_C_76 target)
    if tok in {"A", "B", "C", "Z"}:
        return {"A": 0, "B": 1, "C": 2, "Z": 3}[tok]
    return parse_int(tok) & 0xFFF


SUB_TBL_STEPS: Dict[int, List[int]] = {
    1: [1, 2, 3, 4, 5, 6, 7], 2: [1, 2], 3: [1], 4: [1], 5: [1, 2, 3], 6: [1], 7: [1],
    8: [1, 2, 3], 9: [1], 10: [1], 11: [1], 12: [1], 13: [1], 14: [1, 2, 3],
    15: [1], 16: [1, 2], 17: [1, 2], 18: [1, 2], 19: [1], 20: [1, 2],
    21: [1, 2, 3], 22: [1], 23: [1], 24: [1, 2], 25: [1, 2, 3, 4, 5],
    26: [1, 2], 27: [1, 2, 3], 28: [1, 2], 29: [1], 30: [1, 2], 31: [1, 2, 3],
    32: [1, 2, 3], 33: [1], 34: [1, 2, 3, 4, 5, 6, 7, 9, 10],
    35: [1, 2, 3, 4, 5, 6, 7], 36: [1, 2, 3, 4, 5, 6], 37: [1, 2, 3], 38: [1, 2],
    39: [1, 2, 3, 4, 5, 6, 7, 8, 9], 40: [1, 2], 41: [1, 2, 3, 4, 5, 6], 42: [1],
    43: [1], 44: [1], 45: [1], 46: [1], 47: [1, 2, 3, 4, 5, 6, 7],
    48: [1, 2], 49: [1, 2],
}


def assemble_uasm(uasm_path: Path) -> Tuple[List[int], List[int]]:
    lines = uasm_path.read_text().splitlines()
    labels: Dict[str, int] = {}
    parsed_entries: List[Tuple[int, Dict[str, str], int, List[int], int, int]] = []
    pc = 0

    # Pass 1: collect labels, .ORG directives, and allocate expanded PCs
    for lineno, raw in enumerate(lines, 1):
        line = raw.split("#", 1)[0].split("//", 1)[0].strip()
        if not line:
            continue
        if line.upper().startswith(".ORG "):
            new_pc = parse_int(line.split(None, 1)[1])
            if new_pc < pc:
                raise ValueError(f"Line {lineno}: .ORG 0x{new_pc:X} overlaps previous code at pc=0x{pc:X}")
            pc = new_pc
            continue
        if ":" in line:
            lbl, rest = line.split(":", 1)
            lbl = lbl.strip()
            if lbl in labels:
                raise ValueError(f"Line {lineno}: duplicate label {lbl}")
            labels[lbl] = pc
            line = rest.strip()
            if not line:
                continue
        fields: Dict[str, str] = {}
        for part in line.split(";"):
            part = part.strip()
            if not part:
                continue
            if "=" not in part:
                raise ValueError(f"Line {lineno}: expected key=val in '{part}'")
            k, v = part.split("=", 1)
            fields[k.strip().lower()] = v.strip()

        apu_name = fields.get("apu", "NOP").upper()
        rnd_op = RND_OPS[fields.get("rnd", "NONE").upper()]
        raw_imm = eval_imm(fields.get("imm", "0"), {})
        imm12 = raw_imm & 0xFFF
        is_rnd_fp = 1 if rnd_op in {RND_OPS["FP_OUT"], RND_OPS["FP_SGL"], RND_OPS["FP_EXT"]} else 0
        is_rnd_mem_fp = 1 if rnd_op == RND_OPS["MEM_FP"] else 0
        is_rnd_mem_int = 1 if rnd_op == RND_OPS["MEM_INT"] else 0
        is_bcd_unp_rnd = 1 if apu_name == "BCD_UNPACK_ROUND" else 0
        has_substeps = 1 if (
            is_rnd_fp or is_rnd_mem_fp or is_rnd_mem_int or is_bcd_unp_rnd or apu_name in {
                "LOAD_A_RA", "LOAD_B_RA", "LOAD_B_RB", "LOAD_B_MEM", "SWAP_AB", "ALIGN_AB", "FSCALE",
                "ADDSUB_MAN", "NORM_A", "BCD_UNPACK_FIN", "CW_SUB_PI2", "MUL_INIT", "MUL_STEP",
                "MUL_FIN", "DIV_INIT", "DIV_STEP", "DIV_FIN", "SQRT_INIT", "SQRT_STEP", "PACK_EXP_N",
                "GETEXP", "FMOD_STEP", "FREM_ADJ", "CORDIC_INIT", "CORDIC_X", "CORDIC_Y",
                "CORDIC_FIN", "ROUND_INT_FP", "CW_SPLIT_N", "PH_REDUCE", "TRIG_QUAD", "BCD_UNPACK_INIT",
                "BCD_UNPACK_STEP", "BCD_PACK_INIT", "BCD_PACK_CHECK", "BCD_PACK_ROUND",
                "BCD_PACK_DD_STEP", "BCD_PACK_FIN", "LOG_SPLIT", "CMP_TEST",
                "LOAD_IMM_A", "LOAD_IMM_B"
            }
        ) else 0
        tid = 0
        if is_rnd_fp or is_rnd_mem_fp: tid = 1
        elif is_rnd_mem_int: tid = 2
        elif apu_name == "LOAD_A_RA": tid = 3
        elif apu_name in {"LOAD_B_RA", "LOAD_B_RB"}: tid = 4
        elif apu_name == "LOAD_B_MEM": tid = 5
        elif apu_name == "LOAD_IMM_A": tid = 6
        elif apu_name == "LOAD_IMM_B": tid = 7
        elif apu_name == "ALIGN_AB": tid = 8
        elif apu_name == "FSCALE": tid = 9
        elif apu_name == "ADDSUB_MAN": tid = 10
        elif apu_name == "NORM_A": tid = 11
        elif apu_name == "BCD_UNPACK_FIN": tid = 12
        elif apu_name == "CW_SUB_PI2": tid = 13
        elif apu_name == "MUL_INIT": tid = 14
        elif apu_name == "MUL_STEP": tid = 15
        elif apu_name == "MUL_FIN": tid = 16
        elif apu_name == "DIV_INIT": tid = 17
        elif apu_name == "DIV_STEP": tid = 18
        elif apu_name == "DIV_FIN": tid = 19
        elif apu_name == "SQRT_INIT": tid = 20
        elif apu_name == "SQRT_STEP": tid = 21
        elif apu_name == "PACK_EXP_N": tid = 22
        elif apu_name == "GETEXP": tid = 23
        elif apu_name == "FMOD_STEP": tid = 24
        elif apu_name == "FREM_ADJ": tid = 25
        elif apu_name == "CORDIC_INIT": tid = 27 if (imm12 & 1) else 26
        elif apu_name == "CORDIC_X": tid = 28
        elif apu_name == "CORDIC_Y": tid = 29
        elif apu_name == "CORDIC_FIN": tid = 30
        elif apu_name == "ROUND_INT_FP": tid = 31
        elif apu_name == "CW_SPLIT_N": tid = 32
        elif apu_name == "PH_REDUCE": tid = 33 + (imm12 & 3)
        elif apu_name == "BCD_UNPACK_INIT": tid = 37
        elif apu_name == "BCD_UNPACK_STEP": tid = 38
        elif apu_name == "BCD_PACK_INIT": tid = 39
        elif apu_name == "SWAP_AB": tid = 48
        elif apu_name == "TRIG_QUAD": tid = 49
        elif apu_name == "BCD_PACK_CHECK": tid = 40
        elif apu_name == "BCD_PACK_ROUND": tid = 41
        elif apu_name == "BCD_PACK_DD_STEP": tid = 42
        elif apu_name == "BCD_PACK_FIN": tid = 43
        elif is_bcd_unp_rnd: tid = 47
        elif apu_name == "CMP_TEST":
            c_idx = imm12 & 0x3F
            tid = 45 if c_idx in {17, 18, 20, 21, 29, 30, 31, 34} else 44
        elif apu_name == "LOG_SPLIT": tid = 46

        if not has_substeps:
            slots = [0]
        elif tid in (6, 7) and (imm12 & 0x1F) not in {10, 11, 12, 13, 16, 20, 21, 22}:
            slots = [0]
        elif tid in (8, 9, 10) and (imm12 & 3) != 0:
            slots = [0]
        elif tid == 14 and (imm12 & 1) == 0:
            slots = [0, 3]
        elif tid == 26:
            slots = [0, 1, 2]
        elif tid == 5:
            slots = [0]
        else:
            slots = [0] + list(SUB_TBL_STEPS[tid])

        if pc + len(slots) > UROM_DEPTH:
            raise ValueError(f"Line {lineno}: microprogram exceeded {UROM_DEPTH} words (pc={pc})")
        parsed_entries.append((pc, fields, lineno, slots, has_substeps, tid))
        pc += len(slots)

    tail_pc_alloc = pc

    # Pass 2: encode 72-bit microwords + 229-bit pre-decoded control ROM
    urom = [0] * UROM_DEPTH
    ctrl = [0] * UROM_DEPTH
    emit_queue: List[dict] = []
    for addr, fields, lineno, slots, _p1_sub, _p1_tid in parsed_entries:
        seq_op = SEQ_OPS[fields.get("seq", "NEXT").upper()]
        cond_tok = fields.get("cond", "TRUE").upper()
        apu_name = fields.get("apu", "NOP").upper()
        if seq_op == SEQ_OPS["BR"] and cond_tok in BR_PREDS:
            assert apu_name == "NOP" and "imm" not in fields, f"Line {lineno}: BR pred {cond_tok} requires apu=NOP and no imm"
            cond_sel = 17
            raw_imm = BR_PREDS[cond_tok]
        else:
            cond_sel = COND_SELS[cond_tok]
            raw_imm = eval_imm(fields.get("imm", "0"), labels)
        target_tok = fields.get("target", "0")
        next_upc = (labels[target_tok] if target_tok in labels else parse_int(target_tok)) & 0x7FF

        def enc_sel(tok: str) -> int:
            if tok in DYN_SELS:
                return DYN_SELS[tok]
            return parse_int(tok) & 0x7F

        a_sel = enc_sel(fields.get("asel", "FP0"))
        b_sel = enc_sel(fields.get("bsel", "FP0"))
        apu_op = APU_OPS[apu_name]
        exp_op = EXP_OPS[fields.get("exp", "NONE").upper()]
        rnd_op = RND_OPS[fields.get("rnd", "NONE").upper()]
        flag_op = FLAG_OPS[fields.get("flg", "NONE").upper()]
        if exp_op in (EXP_OPS["A_ADD"], EXP_OPS["B_ADD"], EXP_OPS["A_SET"], EXP_OPS["CW_ADD"]):
            imm_tok = fields.get("imm", "0").strip()
            if imm_tok not in labels and imm_tok not in IMM_CONSTS and imm_tok not in CMP_MODES:
                sval = parse_int(imm_tok)
                if sval < -2048 or sval > 2047:
                    raise ValueError(f"Line {lineno}: exp immediate {sval} out of signed 12-bit range [-2048..2047]")
        imm12 = raw_imm & 0xFFF
        apu_name = fields.get("apu", "NOP").upper()
        p_sel_base = 0
        if apu_name in {"LOAD_B_RA", "LOAD_B_RB", "LOAD_B_MEM", "ALIGN_AB", "FSCALE", "CMP_TEST", "CW_SUB_PI2"}:
            p_sel_base = 1
        elif apu_name in {"MUL_STEP", "CORDIC_X", "BCD_UNPACK_STEP", "BCD_UNPACK_FIN", "BCD_PACK_DD_STEP"}:
            p_sel_base = 2
        elif apu_name in {"MUL_FIN", "CORDIC_Z"}:
            p_sel_base = 3
        elif apu_name in {"DIV_STEP", "DIV_FIN", "SQRT_STEP", "CORDIC_Y", "BCD_PACK_CHECK", "BCD_PACK_ROUND", "BCD_PACK_FIN"}:
            p_sel_base = 4
        elif apu_name == "CORDIC_FIN":
            m2 = imm12 & 0x3
            p_sel_base = 2 if m2 == 2 else (3 if m2 == 3 else 0)

        q_sel_base = 1
        if apu_name in {"MUL_STEP", "FREM_ADJ", "SQRT_INIT", "ROUND_INT_FP"}:
            q_sel_base = 0
        elif apu_name in {"MUL_FIN", "SQRT_STEP", "SQRT_FIN", "BCD_UNPACK_STEP", "BCD_UNPACK_FIN"}:
            q_sel_base = 2
        elif apu_name == "TRIG_QUAD":
            q_sel_base = 3
        elif apu_name in {"BCD_PACK_INIT", "BCD_PACK_ROUND", "BCD_PACK_DD_STEP", "BCD_PACK_FIN"}:
            q_sel_base = 4
        elif apu_name == "CORDIC_INIT":
            q_sel_base = 2 if (imm12 & 1) else 3
        elif apu_name == "CORDIC_FIN":
            q_sel_base = p_sel_base
        elif apu_name == "MOV":
            q_sel_base = imm12 & 0x7

        sh_diff_sel = 0
        if apu_name == "FREM_ADJ":
            sh_diff_sel = 1
        elif apu_name == "CORDIC_INIT":
            sh_diff_sel = 2
        elif apu_name == "ROUND_INT_FP":
            sh_diff_sel = 3
        elif apu_name in {"FSCALE", "CMP_TEST"}:
            sh_diff_sel = 4
        elif apu_name == "CW_SPLIT_N":
            sh_diff_sel = 5
        elif apu_name == "PH_REDUCE":
            sh_diff_sel = 6
        elif apu_name in {"BCD_PACK_CHECK", "BCD_PACK_ROUND"}:
            sh_diff_sel = 7

        sh_right_base = 1 if apu_name in {
            "ALIGN_AB", "CORDIC_INIT", "CORDIC_X", "CORDIC_Y", "FSCALE", "CMP_TEST",
            "BCD_PACK_CHECK", "BCD_PACK_ROUND", "ROUND_INT_FP", "CW_SPLIT_N"
        } else 0
        lzc_s0_en = 1 if apu_name in {
            "NORM_A", "FREM_ADJ", "GETEXP", "CW_SUB_PI2", "BCD_UNPACK_FIN"
        } else 0

        # Build 171-bit fpu_subctrl_t helper (base [79:0] + upper direct/nano fields [170:80])
        def encode_subctrl_189(
            base80: int,
            eom: int,
            we1: int,
            we2: int,
            sub_nxt_def: int,
            sub_nxt_cond: int,
            exp_mlab_act: int,
            loop_act: int,
            sc_czw_act: int,
            sc_ab_act: int,
            res_act: int,
            flg_act: int,
            iter_act: int,
            misc_act: int,
            sh_msb_ov_sel: int,
            exp_abs_use_mlab: int,
            cov: int,
            exp_imm18_ov: int | None = None,
        ) -> int:
            # 1) Unify exp_op_mode (eom) into (we1, we2, exp_sub_mode, exp_spec_op)
            # We store exp_spec_op? Actually we encode exp_sub_mode[1:0] + we1[3:0] + we2[3:0]:
            # Map eom into we1, we2, exp_sub_mode (0:auto, 1:force_add, 2:dyn_cw_bcd, 3:dyn_fscale)
            # Use E1_SPEC=15 & E2_SPEC=15 with sub_nxt/misc/cov or direct E1/E2!
            # Wait: check exact mapping:
            # eom=12: normal (we1, we2), exp_sub_mode=0
            # eom=13: CMP (we1=14, we2=14), exp_sub_mode=0
            # eom=1: cw_n + sticky (we1=4, we2=15 [sticky]), exp_sub_mode=1
            # eom=3: cw_n +/- 1 (we1=4, we2=4 [P1]), exp_sub_mode=2
            # eom=4: RND s2 (we1=13 [RND_EXPA], we2=12 [EBIAS]), exp_sub_mode=1
            # eom=5: RND s5 (we1=0 [EXPA], we2=12 [EBIAS]), exp_sub_mode=1
            # eom=8: exp_a - 66 (we1=0, we2=13 [66]), exp_sub_mode=0
            # eom=0: BCD_UNP_TZ (we1=15, we2=15, exp_sub_mode=2) -> use urom_ctrl.is_bcd_unp_init!
            # eom=7: FMOD (we1=15, we2=15, exp_sub_mode=0) -> use grp == GRP_FMOD_STEP!
            # eom=9: FSCALE (we1=0, we2=15, exp_sub_mode=3) -> use wb_exp_sel == 13!
            # eom=10: BCD_PACK_CHK (we1=15, we2=15, exp_sub_mode=1) -> use urom_ctrl.is_bcd_pack_chk!
            # eom=11: BCD_PACK_INIT (we1=15, we2=15, exp_sub_mode=0) -> use urom_ctrl.is_bcd_pack_init!
            exp_sub_mode = 0
            if eom == 12:
                exp_sub_mode = 0
            elif eom == 13:
                we1 = 14; we2 = 14; exp_sub_mode = 0
            elif eom == 1:
                we1 = 4; we2 = 15; exp_sub_mode = 1
            elif eom == 3:
                we1 = 4; we2 = 4; exp_sub_mode = 2
            elif eom == 4:
                we1 = 13; we2 = 12; exp_sub_mode = 1
            elif eom == 5:
                we1 = 0; we2 = 12; exp_sub_mode = 1
            elif eom == 8:
                we1 = 0; we2 = 13; exp_sub_mode = 0
            elif eom == 0:
                we1 = 15; we2 = 15; exp_sub_mode = 2
            elif eom == 7:
                we1 = 15; we2 = 15; exp_sub_mode = 0
            elif eom == 9:
                we1 = 0; we2 = 15; exp_sub_mode = 3
            elif eom == 10:
                we1 = 15; we2 = 15; exp_sub_mode = 1
            elif eom == 11:
                we1 = 15; we2 = 15; exp_sub_mode = 0

            # Patch mapped E1[37:34] (4b) and E2[32:30] (3b) into base80
            e1_map = {0: 0, 1: 1, 2: 2, 3: 3, 4: 4, 5: 5, 6: 5, 7: 5, 8: 5, 9: 5, 10: 6, 11: 5, 12: 7, 13: 0, 14: 8, 15: 8}
            e2_map = {0: 0, 1: 1, 2: 2, 3: 3, 4: 4, 5: 0, 6: 0, 7: 0, 8: 0, 10: 0, 11: 5, 12: 6, 13: 0, 14: 0, 15: 7}
            we1_orig = we1
            we2_orig = we2
            if we1 == 3:
                we2_mapped = 0
            else:
                we2_mapped = e2_map[we2]
            base80_eff = (base80 & ~((0xF << 34) | (0xF << 30))) | ((e1_map[we1] & 0xF) << 34) | ((we2_mapped & 0x7) << 30)

            # 2) Decompose sub_nxt_cond -> (sub_nxt_mode, cond_chk)
            # sub_nxt_mode: 0:always, 1:step_cond, 2..15:multi/special
            snc_to_cond = {
                0: 0, 1: 1, 4: 2, 5: 3, 7: 4, 11: 5, 13: 6, 38: 7, 14: 8,
                17: 9, 19: 10, 20: 11, 21: 12, 22: 13, 23: 14, 24: 15, 25: 16,
                26: 17, 27: 18, 28: 19, 30: 20, 31: 21, 32: 22, 33: 23, 34: 24,
                35: 25, 36: 26, 37: 27,
            }
            snc_special = {
                2: 3, 3: 4, 6: 5, 8: 6, 9: 7, 10: 8, 12: 9, 15: 10, 18: 11,
                29: 12, 16: 13,
            }
            if sub_nxt_cond in snc_special:
                sub_nxt_mode = snc_special[sub_nxt_cond]
                cond_chk = 0
            elif sub_nxt_cond == 0:
                sub_nxt_mode = 0
                cond_chk = 0
            else:
                sub_nxt_mode = 1
                cond_chk = snc_to_cond[sub_nxt_cond]

            # 3) Decompose cov -> ov_mode (5b: 0=none, 1..15=small/ph1, 16=ph1_ov, 17..18=rnd_int_fp), cond_gate (3b), cond_force (3b)
            cov_orig = cov
            ov_mode = 0; cond_gate = 0; cond_force = 0
            # Note: cov is expanded statically into BR_COND in Pass 3 (only cov==18 stays as 1-bit ov_div_ge)

            # 4) Decompose sc_ab_act -> sign_a_op, cls_a_op, sign_b_op, cls_b_op, log_exp_we
            sign_a_op = 0; cls_a_op = 0; sign_b_op = 0; cls_b_op = 0; log_exp_we = 0
            if sc_ab_act == 1: sign_a_op = 1; cls_a_op = 1
            elif sc_ab_act == 2: sign_b_op = 1; cls_b_op = 1
            elif sc_ab_act == 3: sign_b_op = 2; cls_b_op = 2
            elif sc_ab_act == 4: cls_b_op = 6
            elif sc_ab_act == 5: sign_a_op = 15; cls_a_op = 12
            elif sc_ab_act == 6: sign_a_op = 2; cls_a_op = 2
            elif sc_ab_act == 7: sign_b_op = 3; cls_b_op = 3
            elif sc_ab_act == 8: sign_a_op = 15; cls_a_op = 7; sign_b_op = 6; cls_b_op = 7 # gated by imm12[1:0] in apu
            elif sc_ab_act == 9: sign_b_op = 6; cls_b_op = 7 # unconditional B = +NORM
            elif sc_ab_act == 10: sign_a_op = 3; cls_a_op = 3; sign_b_op = 4; cls_b_op = 4
            elif sc_ab_act == 11: sign_a_op = 4; cls_a_op = 4; sign_b_op = 5; cls_b_op = 5
            elif sc_ab_act == 12: sign_a_op = 5
            elif sc_ab_act == 13: sign_a_op = 6; cls_a_op = 5
            elif sc_ab_act == 14: cls_a_op = 6
            elif sc_ab_act == 15: sign_a_op = 7
            elif sc_ab_act == 16: sign_a_op = 8
            elif sc_ab_act == 17: cls_a_op = 13
            elif sc_ab_act == 18: cls_a_op = 5
            elif sc_ab_act == 19: sign_a_op = 15; cls_a_op = 8 # SA_CWSPLIT handled with CA_CWSPLIT (sign=0, cls=ZERO/NORM)
            elif sc_ab_act == 20: cls_a_op = 9
            elif sc_ab_act == 21: sign_a_op = 9; cls_a_op = 14
            elif sc_ab_act == 22: sign_b_op = 6
            elif sc_ab_act == 23: cls_b_op = 6 # Wait: sc_ab 23 sets cls_b = (lzc>=76)?ZERO:NORM! Use cls_b_op=6? No, 6 is only if >=76, make 23 use cls_b_op=6 vs 7! Wait: check 4 vs 23!
            elif sc_ab_act == 24: sign_a_op = 10
            elif sc_ab_act == 25: cls_a_op = 15
            elif sc_ab_act == 26: cls_a_op = 7
            elif sc_ab_act == 27: sign_a_op = 11; sign_b_op = 6 # gated by imm12[1:0]
            elif sc_ab_act == 28: sign_a_op = 12; cls_a_op = 10
            elif sc_ab_act == 29: log_exp_we = 1
            elif sc_ab_act == 30: sign_b_op = 7; cls_b_op = 7 # BCD_UNP_INIT_S0 (distinguished via urom_ctrl.is_bcd_unp_init or use separate!)
            elif sc_ab_act == 31: sign_a_op = 13; cls_a_op = 7
            elif sc_ab_act == 32: cls_a_op = 11
            elif sc_ab_act == 33: cls_a_op = 7
            elif sc_ab_act == 34: sign_a_op = 15
            elif sc_ab_act == 35: sign_a_op = 14
            elif sc_ab_act == 36: sign_a_op = 15; cls_a_op = 7
            elif sc_ab_act == 37: sign_a_op = 4; cls_a_op = 7

            # Distinguish sc_ab_act=4 (if lzc>=76 cls_b<=ZERO), 9 (cls_b<=NORM), 8 (imm12==1 -> cls_b<=NORM), 23 (cls_b<=lzc>=76?ZERO:NORM), 30 (BCD_UNP):
            # Look at cls_b_op[2:0] (0..7): 0:hold, 1:ld_cls, 2:mem_unpack, 3:imm_c, 4:mov_c, 5:swap, 6:lzc76_zero_only, 7:NORM/C76/BCD!
            # Better: make cls_b_op 3 bits with 6=lzc76_to_zero_or_norm (for 4, if lzc<76 cls_b is already NORM!), wait: in 4 (LOAD_B_MEM_S2) is cls_b already NORM when substep 2 runs? YES (snc=14 checks mem_unpack_cls==NORM)!
            # So 4 and 23 are IDENTICAL! And 8, 9, 30 are cleanly distinguished by urom_ctrl.is_load_c_76 / urom_ctrl.is_bcd_unp_init!

            # 5) Decompose flg_act -> aux_op[3:0], sticky_op[3:0], rem_hi_op[2:0], q_acc_op[2:0], div_ge_we, trig_sign_op[1:0], inex_set_op, frem_init_en, rnd_tiny_clr
            aux_op = 0; sticky_op = 0; rem_hi_op = 0; q_acc_op = 0
            div_ge_we = 0; trig_sign_op = 0; inex_set_op = 0; frem_init_en = 0; rnd_tiny_clr = 0
            if flg_act == 1: aux_op = 1
            elif flg_act == 2: aux_op = 1
            elif flg_act == 3: sticky_op = 1
            elif flg_act == 4: sticky_op = 2
            elif flg_act == 5: aux_op = 2
            elif flg_act == 6: aux_op = 3
            elif flg_act == 7: sticky_op = 3
            elif flg_act == 8: sticky_op = 4; rem_hi_op = 2
            elif flg_act == 9: sticky_op = 5; rem_hi_op = 1
            elif flg_act == 10: sticky_op = 6
            elif flg_act == 11: rem_hi_op = 1; sticky_op = 15
            elif flg_act == 12: sticky_op = 7
            elif flg_act == 13: div_ge_we = 1
            elif flg_act == 14: div_ge_we = 1; sticky_op = 8
            elif flg_act == 15: sticky_op = 9
            elif flg_act == 16: frem_init_en = 1; rem_hi_op = 1; q_acc_op = 1; aux_op = 5
            elif flg_act == 17: rem_hi_op = 3; aux_op = 4; q_acc_op = 2
            elif flg_act == 18: aux_op = 5; q_acc_op = 3
            elif flg_act == 19: rem_hi_op = 1; aux_op = 4; q_acc_op = 4
            elif flg_act == 20: q_acc_op = 0
            elif flg_act == 41: q_acc_op = 4
            elif flg_act == 21: sticky_op = 10
            elif flg_act == 22: aux_op = 6
            elif flg_act == 23: sticky_op = 11
            elif flg_act == 24: sticky_op = 12
            elif flg_act == 25: rem_hi_op = 4; sticky_op = 13
            elif flg_act == 26: trig_sign_op = 1; aux_op = 7
            elif flg_act == 27: aux_op = 8
            elif flg_act == 28: aux_op = 9; sticky_op = 15 # sticky=0 if !bcd_unp_spec
            elif flg_act == 29: sticky_op = 14
            elif flg_act == 30: rnd_tiny_clr = 1 # if !rnd_need_renorm & !rnd_carry_fix
            elif flg_act == 31: rnd_tiny_clr = 2 # unconditional clr tiny + sticky
            elif flg_act == 32: aux_op = 10
            elif flg_act == 33: aux_op = 11
            elif flg_act == 34: aux_op = 12
            elif flg_act == 35: aux_op = 13
            elif flg_act == 36: aux_op = 14
            elif flg_act == 37: rem_hi_op = 5
            elif flg_act == 38: rem_hi_op = 1
            elif flg_act == 39: aux_op = 15
            elif flg_act == 40: inex_set_op = 1

            # Pre-resolve 18-bit ExpALU / CMP constant
            e1_consts = {5: 23, 6: 75, 7: 16, 8: 2, 9: -16383, 11: -77}
            e2_consts = {4: 1, 5: -1, 6: -2, 7: -3, 8: -76, 13: -66}
            exp_imm18 = 0
            if we1_orig == 3:
                assert we2_orig == 0 and exp_imm18_ov is None
                exp_imm18 = -16383
            elif exp_imm18_ov is not None:
                exp_imm18 = exp_imm18_ov
                assert we1_orig not in e1_consts and we2_orig not in e2_consts, (we1_orig, we2_orig, exp_imm18_ov)
            elif we1_orig in e1_consts:
                exp_imm18 = e1_consts[we1_orig]
                assert we2_orig not in e2_consts, (we1_orig, we2_orig)
            elif we2_orig in e2_consts:
                exp_imm18 = e2_consts[we2_orig]

            rnd_tiny_clr_bit = 1 if flg_act in (30, 31) else 0
            bits175 = (
                ((exp_imm18 & 0x3FFFF) << 157)
                | ((rnd_tiny_clr_bit & 0x1) << 156)
                | ((frem_init_en & 0x1) << 155)
                | ((inex_set_op & 0x1) << 154)
                | ((log_exp_we & 0x1) << 153)
                | ((trig_sign_op & 0x3) << 151)
                | ((div_ge_we & 0x1) << 150)
                | ((q_acc_op & 0x7) << 147)
                | ((rem_hi_op & 0x7) << 144)
                | ((sticky_op & 0xF) << 140)
                | ((aux_op & 0xF) << 136)
                | ((cls_b_op & 0x7) << 133)
                | ((sign_b_op & 0x7) << 130)
                | ((cls_a_op & 0xF) << 126)
                | ((sign_a_op & 0xF) << 122)
                | ((cond_force & 0x7) << 119)
                | ((cond_gate & 0x7) << 116)
                | ((ov_mode & 0x1F) << 111)
                | ((cond_chk & 0x1F) << 106)
                | ((res_act & 0xF) << 102)
                | ((sc_czw_act & 0x7) << 99)
                | ((loop_act & 0x7) << 96)
                | ((iter_act & 0xF) << 92)
                | ((misc_act & 0x3) << 90)
                | ((sh_msb_ov_sel & 0x7) << 87)
                | ((exp_abs_use_mlab & 0x1) << 86)
                | ((exp_mlab_act & 0xF) << 82)
                | ((exp_sub_mode & 0x3) << 80)
                | (base80_eff & ((1 << 80) - 1))
            )
            return bits175, cond_chk, sub_nxt_mode, sub_nxt_def, sub_nxt_cond

        def pack_subctrl(
            reg_p_sel=0, reg_q_sel=1,
            alu_a_sel=0, alu_b_sel=0, alu_c_sel=0, alu_sub=0,
            alu_wb_sel=0, alu_wb_mode=0,
            wb_m_sel=0, wb_a_we=0, wb_rf_we=0, wb_rf_waddr=1,
            wb_exp_a_we=0, wb_exp_b_we=0,
            wb_exp_sel=0, wb_exp_op1_sel=0, wb_exp_op2_sel=0,
            sh_right=0, sh_amt_sel=0, sh_diff_sel=0, lzc_we=0, keep_lo10=0,
            sh_rd_en=0, wb_exp_b_use_a=0, wb_mov_use_p=0,
            wb_mul_fin_use_p=0, wb_mul_fin_lsb0=0, wb_rdata_use_b=0,
            wb_sh_keep_hi8=0, bcd_sp_sel=0,
            cw_n_op=0, quad_op=0, bcd_exp_op=0, mul_lo_op=0,
            wb_sh_or_q=0, wb_mov_mode=0,
            wb_m_mask=0, cond_ov_id=0,
            sh_msb_ov_sel=0, exp_abs_use_mlab=0,
            exp_op_mode=13, sub_nxt_def=0, sub_nxt_cond=0,
            exp_mlab_act=0, loop_act=0, sc_czw_act=0, sc_ab_act=0,
            res_act=0, flg_act=0, iter_act=0, misc_act=0,
            exp_imm18_ov=None,
        ) -> int:
            base80 = (
                ((wb_m_mask & 0x3) << 78)
                | ((wb_sh_or_q & 0x1) << 77)
                | ((wb_mov_mode & 0x3) << 75)
                | ((reg_p_sel & 0x7) << 72)
                | ((reg_q_sel & 0x7) << 69)
                | ((alu_a_sel & 0xF) << 65)
                | ((alu_b_sel & 0xF) << 61)
                | ((alu_c_sel & 0x7) << 58)
                | ((alu_sub & 0x1) << 57)
                | ((alu_wb_sel & 0x3) << 55)
                | ((alu_wb_mode & 0x3) << 53)
                | ((wb_m_sel & 0xF) << 49)
                | ((wb_a_we & 0x1) << 48)
                | ((wb_rf_we & 0x1) << 47)
                | ((wb_rf_waddr & 0x7) << 44)
                | ((wb_exp_a_we & 0x1) << 43)
                | ((wb_exp_b_we & 0x1) << 42)
                | ((wb_exp_sel & 0xF) << 38)
                | ((wb_exp_op1_sel & 0xF) << 34)
                | ((wb_exp_op2_sel & 0xF) << 30)
                | ((sh_right & 0x1) << 29)
                | ((sh_amt_sel & 0xF) << 25)
                | ((sh_diff_sel & 0x7) << 22)
                | ((lzc_we & 0x1) << 21)
                | ((keep_lo10 & 0x1) << 20)
                | ((sh_rd_en & 0x1) << 19)
                | ((wb_exp_b_use_a & 0x1) << 18)
                | ((wb_mov_use_p & 0x1) << 17)
                | ((wb_mul_fin_use_p & 0x1) << 16)
                | ((wb_mul_fin_lsb0 & 0x1) << 15)
                | ((wb_rdata_use_b & 0x1) << 14)
                | ((wb_sh_keep_hi8 & 0x1) << 13)
                | ((bcd_sp_sel & 0x3) << 11)
                | ((cw_n_op & 0x7) << 8)
                | ((quad_op & 0x3) << 6)
                | ((bcd_exp_op & 0x7) << 3)
                | (mul_lo_op & 0x7)
            )
            return encode_subctrl_189(
                base80, exp_op_mode, wb_exp_op1_sel, wb_exp_op2_sel,
                sub_nxt_def, sub_nxt_cond,
                exp_mlab_act, loop_act, sc_czw_act, sc_ab_act,
                res_act, flg_act, iter_act, misc_act,
                sh_msb_ov_sel, exp_abs_use_mlab, cond_ov_id,
                exp_imm18_ov=exp_imm18_ov,
            )

        # Compute substep-0 static control fields
        is_rnd_fp = 1 if rnd_op in {RND_OPS["FP_OUT"], RND_OPS["FP_SGL"], RND_OPS["FP_EXT"]} else 0
        is_rnd_mem_fp = 1 if rnd_op == RND_OPS["MEM_FP"] else 0
        is_rnd_mem_int = 1 if rnd_op == RND_OPS["MEM_INT"] else 0
        is_bcd_unp_rnd = 1 if apu_name == "BCD_UNPACK_ROUND" else 0
        has_substeps = 1 if (
            is_rnd_fp or is_rnd_mem_fp or is_rnd_mem_int or is_bcd_unp_rnd or apu_name in {
                "LOAD_A_RA", "LOAD_B_RA", "LOAD_B_RB", "LOAD_B_MEM", "SWAP_AB", "ALIGN_AB", "FSCALE",
                "ADDSUB_MAN", "NORM_A", "BCD_UNPACK_FIN", "CW_SUB_PI2", "MUL_INIT", "MUL_STEP",
                "MUL_FIN", "DIV_INIT", "DIV_STEP", "DIV_FIN", "SQRT_INIT", "SQRT_STEP", "PACK_EXP_N",
                "GETEXP", "FMOD_STEP", "FREM_ADJ", "CORDIC_INIT", "CORDIC_X", "CORDIC_Y",
                "CORDIC_FIN", "ROUND_INT_FP", "CW_SPLIT_N", "PH_REDUCE", "TRIG_QUAD", "BCD_UNPACK_INIT",
                "BCD_UNPACK_STEP", "BCD_PACK_INIT", "BCD_PACK_CHECK", "BCD_PACK_ROUND",
                "BCD_PACK_DD_STEP", "BCD_PACK_FIN", "LOG_SPLIT", "CMP_TEST",
                "LOAD_IMM_A", "LOAD_IMM_B"
            }
        ) else 0

        # Mutually exclusive group ID (4 bits)
        grp_map = {
            "LOAD_A_RA": 1, "LOAD_B_RA": 1, "LOAD_B_RB": 1,
            "NORM_A": 2, "BCD_UNPACK_FIN": 2, "CW_SUB_PI2": 2,
            "MUL_STEP": 3,
            "DIV_STEP": 4,
            "SQRT_STEP": 5,
            "PH_REDUCE": 6,
            "BCD_PACK_ROUND": 7,
            "FMOD_STEP": 8,
            "CORDIC_X": 9,
            "CORDIC_Y": 10,
            "CORDIC_Z": 11,
            "CMP_TEST": 12,
            "SET_EXC": 13,
        }
        apu_grp = grp_map.get(apu_name, 0)

        # B-ROM constant override selector for s0 (0=none, 1=CMP_12, 2..15 = 8'd240+sel)
        b_rom_ov_sel = 0
        if apu_name == "LOG_SPLIT":
            b_rom_ov_sel = 3  # 243
        elif apu_name == "CMP_TEST":
            c_idx = imm12 & 0x3F
            if c_idx in {4, 20, 21, 29, 30, 31}:
                b_rom_ov_sel = 2  # 242
            elif c_idx == 10:
                b_rom_ov_sel = 4  # 244
            elif c_idx == 12:
                b_rom_ov_sel = 1  # sign_a ? 245 : 246
            elif c_idx == 17:
                b_rom_ov_sel = 7  # 247
            elif c_idx == 18:
                b_rom_ov_sel = 8  # 248
            elif c_idx == 34:
                b_rom_ov_sel = 9  # 249
        elif apu_name in {"LOAD_IMM_A", "LOAD_IMM_B"}:
            i_idx = imm12 & 0x1F
            if i_idx in {10, 11, 12}:
                b_rom_ov_sel = 10  # 250
            elif i_idx == 13:
                b_rom_ov_sel = 11  # 251
            elif i_idx == 16:
                b_rom_ov_sel = 12  # 252
            elif i_idx == 20:
                b_rom_ov_sel = 13  # 253
            elif i_idx == 21:
                b_rom_ov_sel = 14  # 254
            elif i_idx == 22:
                b_rom_ov_sel = 15  # 255

        # Build s0 defaults for this uPC
        rp = p_sel_base
        rq = q_sel_base
        aa = 0; ab = 0; ac = 0; asub = 0; awb = 0; awm = 0
        wm = 0; wa = 0; wrf = 0; wra = 1
        wea = 0; web = 0; wes = 0; we1 = 0; we2 = 0
        shr = sh_right_base; sas = 0; sds = sh_diff_sel; lwe = lzc_s0_en
        klo = 1 if apu_name in {"CORDIC_INIT", "CORDIC_X", "CORDIC_Y", "CORDIC_Z", "CORDIC_FIN"} else 0
        wrm = 0; wba = 0; wmp = 0; wmfp = 0; wmf0 = 0; wrb = 0; wsk = 0; bsp = 0
        cno = 0; qdo = 0; beo = 0; mlo = 0; wso = 0; wmm = 0

        if exp_op == EXP_OPS["A_ADD"]:
            wea = 1; wes = 14; we1 = 0; we2 = 10
        elif exp_op == EXP_OPS["B_ADD"]:
            web = 1; wes = 14; we1 = 1; we2 = 10
        elif exp_op == EXP_OPS["A_SET"]:
            wea = 1; wes = 14; we1 = 15; we2 = 10
        elif exp_op == EXP_OPS["CW_ADD"]:
            cno = 2; wes = 14; we1 = 4; we2 = 10
        elif exp_op == EXP_OPS["BCD_FIN_STEP"]:
            if (imm12 & 7) != 0:
                we1 = 4; we2 = 10; wes = 14

        wmask = 0; cov = 0
        if rnd_op in {RND_OPS["FP_OUT"], RND_OPS["FP_SGL"], RND_OPS["FP_EXT"]}:
            rp = 0; rq = 4; aa = 6; ab = 0; ac = 6; asub = 0
            shr = 1; sas = 10
            # NOTE: s0 branches between denorm shift (wa/wea) and round add (wrf/wra=4/WBM_ALU_WB), handled by tiny rnd predicate
        elif rnd_op == RND_OPS["MEM_FP"]:
            rp = 0; rq = 2; aa = 6; ab = 0; ac = 6; asub = 0; shr = 1; sas = 10
        elif is_bcd_unp_rnd:
            rp = 0; rq = 4; aa = 6; ab = 0; ac = 6; asub = 0; shr = 1; sas = 10
        elif rnd_op == RND_OPS["MEM_INT"]:
            rp = 0; rq = 4; shr = 1; sas = 1; sds = 3; wrf = 1; wra = 4; wm = 3
        elif apu_name == "LOAD_A_RA":
            lwe = 1; wrf = 1; wra = 2; wea = 1; wm = 2; wes = 14; we1 = 3; we2 = 0; cov = 1
        elif apu_name in {"LOAD_B_RA", "LOAD_B_RB"}:
            lwe = 1; wrf = 1; wra = 1; web = 1; wm = 2; wrb = (1 if apu_name == "LOAD_B_RB" else 0); wes = 14; we1 = 3; we2 = 0; cov = 1
        elif apu_name == "LOAD_B_MEM":
            wrf = 1; wra = 1; wm = 1; web = 1; wes = 14; we1 = 2; we2 = 0; cov = 2
        elif apu_name == "LOAD_A_FMOVECR":
            wa = 1; wea = 1; wm = 2; wes = 14; we1 = 3; we2 = 0; cov = 5
        elif apu_name == "LOAD_IMM_A":
            if (imm12 & 0x1F) not in {10, 11, 12, 13, 16, 20, 21, 22}:
                wa = 1; wea = 1; wm = 0; wes = 10
        elif apu_name == "LOAD_IMM_B":
            if (imm12 & 0x1F) not in {10, 11, 12, 13, 16, 20, 21, 22}:
                wrf = 1; wra = 1; wm = 0; web = 1; wes = 10
        elif apu_name == "LOAD_C_76":
            wm = 2
            m2 = imm12 & 3
            if m2 == 0: wa = 1; wea = 1; wes = 0
            elif m2 == 1: wrf = 1; wra = 1; web = 1; wes = 0
            else: wrf = 1; wra = m2
        elif apu_name == "LOAD_B_POW10_HI":
            wrf = 1; wra = 1; wm = 2; web = 1; wes = 14; we1 = 3; we2 = 0
        elif apu_name == "LOAD_B_POW10_LO":
            rp = 1; wm = 5; wmp = 1; wrf = 1; wra = 1; cov = 8
        elif apu_name == "MOV":
            wes = 11; wm = 5
            dst = (imm12 >> 4) & 0xF
            if imm12 & 0x400: wa = 1
            elif dst == 0: wa = 1; wea = 1
            elif dst == 1: wrf = 1; wra = 1; web = 1
            elif dst in {2, 3, 4}: wrf = 1; wra = dst
        elif apu_name == "SWAP_AB":
            wm = 5; wmp = 1; wrf = 1; wra = 6; wea = 1; wes = 8; web = 1; wba = 1
        elif apu_name == "ALIGN_AB":
            aa = 1; ab = 1; asub = 1
            rp = 0; rq = 1; wm = 5; wmp = 1; wes = 8; wba = 1; wea = 1; wrf = 1; wra = 6; web = 1; cov = 10
        elif apu_name == "ADDSUB_MAN":
            aa = 1; ab = 1; wm = 4; wa = 1
        elif apu_name == "NORM_A":
            lwe = 1
        elif apu_name == "MUL_INIT":
            wes = 14; we1 = 0; we2 = 2
            if (imm12 & 1):
                rp = 1; rq = 0; wa = 1; wea = 1; wm = 5; wmask = 3
            else:
                wa = 0; wea = 1; wrf = 1; wra = 2; wm = 0
        elif apu_name == "MUL_STEP":
            rp = 2; rq = 0; aa = 1; ab = 1; awb = 0; awm = 3; wm = 4; wrf = 1; wra = 2; mlo = 2
        elif apu_name == "MUL_FIN":
            rp = 2; rq = 6; wa = 1; wea = 1; wes = 14; we1 = 0; we2 = 4; lwe = (1 if (imm12 & 1) else 0); wmp = 1; cov = 15
        elif apu_name == "DIV_INIT":
            shr = 1; sas = 3; wea = 1; wes = 14; we1 = 0; we2 = 3; wrf = 1; wra = 4; wm = 3
        elif apu_name == "DIV_STEP":
            aa = 1; ab = 1; asub = 1; awm = 1; wm = 4; wa = 1
        elif apu_name == "DIV_FIN":
            aa = 1; ab = 1; asub = 1; wa = 1; wm = 5; cov = 19
        elif apu_name == "SQRT_INIT":
            shr = 1; sas = 3; wea = 1; wes = 12; wrf = 1; wra = 1; wm = 3
        elif apu_name == "SQRT_STEP":
            aa = 9; ab = 4; asub = 1; awb = 0; wm = 4; wa = 1
        elif apu_name == "SQRT_FIN":
            rp = 4; wa = 1; wm = 5
        elif apu_name == "FMOD_INIT":
            we1 = 0; we2 = 3
        elif apu_name == "FMOD_STEP":
            rp = 0; rq = 1
        elif apu_name == "FREM_ADJ":
            lwe = 1
        elif apu_name == "CORDIC_INIT":
            ab = 1; asub = 1; shr = 1; sas = 2; sds = 2
            wrf = 1; wm = 3; wra = 2 if (imm12 & 1) else 3
        elif apu_name == "CORDIC_X":
            aa = 1; ab = 1; shr = 1; sas = 6; wrf = 1; wra = 1; wm = 3
        elif apu_name == "CORDIC_Y":
            aa = 1; ab = 1; shr = 1; sas = 6; wrf = 1; wra = 1; wm = 3
        elif apu_name == "CORDIC_Z":
            aa = 1; ab = 3; awm = 2; wrf = 1; wra = 3; wm = 4
        elif apu_name == "CORDIC_FIN":
            aa = 0; ab = 1; awm = 2; wm = 4; wa = 1
        elif apu_name == "ROUND_INT_FP":
            aa = 1; ab = 0; shr = 1; sas = 1; sds = 3; wa = 1; wm = 3; cov = 0
        elif apu_name == "GETEXP":
            lwe = 1; wa = 1; wm = 8
        elif apu_name == "GETMAN":
            wa = 1; wm = 5; wea = 1; wes = 0
        elif apu_name == "FSCALE":
            if (imm12 & 3) == 0:
                shr = 1; sas = 1; sds = 4; wm = 3; beo = 6
            else:
                wea = 1; wes = 13; cov = 32
        elif apu_name == "CMP_TEST":
            rq = 1; aa = 1; ab = 1; asub = 1
            c_idx = imm12 & 0x3F
            rp = 1 if c_idx in {17, 18, 20, 21, 29, 30, 31, 34} else 0
        elif apu_name == "FCMP_SET_CC":
            rp = 0; rq = 1; aa = 1; ab = 1; asub = 1
        elif apu_name == "CW_SPLIT_N":
            shr = 1; sas = 1; sds = 5; wm = 3; cno = 1; qdo = 1
            if (imm12 & 3) == 0: cov = 33
        elif apu_name == "PACK_EXP_N":
            lwe = 1; wa = 1; wm = 8; cov = 34
        elif apu_name == "CW_SUB_PI2":
            lwe = 1; wrf = 1; wra = 1; wm = 8
        elif apu_name == "PH_REDUCE":
            m2 = imm12 & 3
            if m2 == 0:
                wrf = 1; wra = 1; wm = 2
            elif m2 == 1:
                rp = 2; rq = 1; aa = 0; ab = 7; asub = 1; wrf = 1; mlo = 4; cov = 35
            elif m2 == 2:
                rp = 3; rq = 2; aa = 0; ab = 5; asub = 0
                wrf = 1; wra = 7; wm = 4
            else:
                rp = 4; rq = 6; aa = 0; ab = 7; asub = 1; qdo = 3; wra = 6; wm = 4; mlo = 7; cov = 53
        elif apu_name == "TRIG_QUAD":
            rp = 0; wm = 5; wmp = 1; wrf = 1; wra = 4; wea = 1; wes = 9; klo = 1; qdo = 0; cov = 43
        elif apu_name == "LOG_SPLIT":
            rp = 0; aa = 1; ab = 3; asub = 1; we1 = 0; we2 = 4
        elif apu_name == "BCD_UNPACK_INIT":
            wrf = 1; wra = 4; wm = 1; cov = 44
        elif apu_name == "BCD_UNPACK_STEP":
            aa = 2; ab = 1; ac = 0; asub = 0; wrf = 1; wra = 2; wm = 4
        elif apu_name == "BCD_UNPACK_FIN":
            lwe = 1; wa = 1; wm = 5
        elif apu_name == "BCD_PACK_INIT":
            aa = 0; ab = 10; asub = 0; wrf = 1; wra = 4; wm = 4
        elif apu_name == "BCD_PACK_CHECK":
            rp = 0; aa = 3; ab = 3; asub = 1; shr = 1; sas = 1; sds = 7
            wrf = 1; wra = 4; wm = 3; cno = 6; beo = 3; cov = 47
        elif apu_name == "BCD_PACK_ROUND":
            rp = 0; aa = 1; ab = 0; ac = 2; asub = 0
            wa = 1; wm = 4; wmask = 1
        elif apu_name == "BCD_PACK_DD_STEP":
            wrf = 1; wra = 2; wm = 11; bsp = 0
        elif apu_name == "BCD_PACK_FIN":
            rq = 2; shr = 0; sas = 9; wrf = 1; wra = 2; wm = 3; wsk = 1
        elif apu_name == "WRITE_T1":
            wm = 1; wrf = 1; wra = 5
        elif apu_name == "PACK_SD_1":
            rp = 4; shr = 1; wa = 1; wm = 3
        elif apu_name == "PACK_SD_2":
            rp = 0

        # Substep Table ID map (0 = none/unused, 1..44 = distinct substep sequences)
        sub_tbl_id = 0
        if is_rnd_fp or is_rnd_mem_fp:
            sub_tbl_id = 1
        elif is_rnd_mem_int:
            sub_tbl_id = 2
        elif apu_name == "LOAD_A_RA":
            sub_tbl_id = 3
        elif apu_name in {"LOAD_B_RA", "LOAD_B_RB"}:
            sub_tbl_id = 4
        elif apu_name == "LOAD_B_MEM":
            sub_tbl_id = 5
        elif apu_name == "LOAD_IMM_A":
            sub_tbl_id = 6
        elif apu_name == "LOAD_IMM_B":
            sub_tbl_id = 7
        elif apu_name == "ALIGN_AB":
            sub_tbl_id = 8
        elif apu_name == "FSCALE":
            sub_tbl_id = 9
        elif apu_name == "ADDSUB_MAN":
            sub_tbl_id = 10
        elif apu_name == "NORM_A":
            sub_tbl_id = 11
        elif apu_name == "BCD_UNPACK_FIN":
            sub_tbl_id = 12
        elif apu_name == "CW_SUB_PI2":
            sub_tbl_id = 13
        elif apu_name == "MUL_INIT":
            sub_tbl_id = 14
        elif apu_name == "MUL_STEP":
            sub_tbl_id = 15
        elif apu_name == "MUL_FIN":
            sub_tbl_id = 16
        elif apu_name == "DIV_INIT":
            sub_tbl_id = 17
        elif apu_name == "DIV_STEP":
            sub_tbl_id = 18
        elif apu_name == "DIV_FIN":
            sub_tbl_id = 19
        elif apu_name == "SQRT_INIT":
            sub_tbl_id = 20
        elif apu_name == "SQRT_STEP":
            sub_tbl_id = 21
        elif apu_name == "PACK_EXP_N":
            sub_tbl_id = 22
        elif apu_name == "GETEXP":
            sub_tbl_id = 23
        elif apu_name == "FMOD_STEP":
            sub_tbl_id = 24
        elif apu_name == "FREM_ADJ":
            sub_tbl_id = 25
        elif apu_name == "CORDIC_INIT":
            sub_tbl_id = 27 if (imm12 & 1) else 26
        elif apu_name == "CORDIC_X":
            sub_tbl_id = 28
        elif apu_name == "CORDIC_Y":
            sub_tbl_id = 29
        elif apu_name == "CORDIC_FIN":
            sub_tbl_id = 30
        elif apu_name == "ROUND_INT_FP":
            sub_tbl_id = 31
        elif apu_name == "CW_SPLIT_N":
            sub_tbl_id = 32
        elif apu_name == "PH_REDUCE":
            sub_tbl_id = 33 + (imm12 & 3)  # 33, 34, 35, 36
        elif apu_name == "BCD_UNPACK_INIT":
            sub_tbl_id = 37
        elif apu_name == "BCD_UNPACK_STEP":
            sub_tbl_id = 38
        elif apu_name == "BCD_PACK_INIT":
            sub_tbl_id = 39
        elif apu_name == "SWAP_AB":
            sub_tbl_id = 48
        elif apu_name == "TRIG_QUAD":
            sub_tbl_id = 49
        elif apu_name == "BCD_PACK_CHECK":
            sub_tbl_id = 40
        elif apu_name == "BCD_PACK_ROUND":
            sub_tbl_id = 41
        elif apu_name == "BCD_PACK_DD_STEP":
            sub_tbl_id = 42
        elif apu_name == "BCD_PACK_FIN":
            sub_tbl_id = 43
        elif is_bcd_unp_rnd:
            sub_tbl_id = 47
        elif apu_name == "CMP_TEST":
            c_idx = imm12 & 0x3F
            sub_tbl_id = 45 if c_idx in {17, 18, 20, 21, 29, 30, 31, 34} else 44
        elif apu_name == "LOG_SPLIT":
            sub_tbl_id = 46

        pos_s0_map = {
            "LOAD_A_RA": 1,
            "LOAD_B_RB": 2, "LOAD_B_RA": 2,
            "LOAD_B_MEM": 3,
            "LOAD_A_FMOVECR": 5,
            "LOAD_IMM_A": 6,
            "LOAD_IMM_B": 7,
            "MOV": 8,
            "SWAP_AB": 9,
            "ALIGN_AB": 10,
            "ADDSUB_MAN": 12,
            "MUL_INIT": 15,
            "DIV_INIT": 74,
            "SQRT_INIT": 75,
            "GETEXP": 76,
            "GETMAN": 77,
            "MUL_FIN": 16,
            "DIV_STEP": 18, "SQRT_STEP": 18,
            "DIV_FIN": 19,
            "SQRT_FIN": 20,
            "FMOD_INIT": 21,
            "CORDIC_INIT": 27,
            "CORDIC_Z": 29,
            "CORDIC_FIN": 30,
            "CW_SPLIT_N": 33,
            "PACK_EXP_N": 35,
            "CW_SUB_PI2": 36,
            "SAVE_TRIG_SIGN": 43,
            "TRIG_QUAD": 44,
            "POW10_INIT": 46,
            "POW10_NEXT": 47,
            "BCD_UNPACK_INIT": 48,
            "BCD_UNPACK_FIN": 49,
            "BCD_UNPACK_ROUND": 50,
            "BCD_PACK_INIT": 53,
            "BCD_PACK_CHECK": 55,
            "BCD_PACK_ROUND": 58,
            "SET_EXC": 64,
            "WRITE_T0": 65,
            "WRITE_T1": 66,
            "CMP_TEST": 67,
            "FCMP_SET_CC": 68,
            "FTST_SET_CC": 69,
            "LOAD_C_76": 70,
            "LOAD_B_POW10_HI": 71,
        }
        pos_s0 = pos_s0_map.get(apu_name, 0)
        if apu_name == "PH_REDUCE" and ((imm12 & 3) == 3):
            pos_s0 = 40
        if apu_name in {"LOAD_IMM_A", "LOAD_IMM_B"} and (imm12 & 0x1F) in {10, 11, 12, 13, 16, 20, 21, 22}:
            pos_s0 = 0

        # Decode pos_op into orthogonal per-block nanocode actions + compute exp_op_mode & sub_nxt
        def pos_to_nano(pid: int) -> dict:
            d = {}
            exp_mlab_map = {1: 1, 70: 2, 8: 3, 17: 4, 44: 5, 21: 6, 22: 7, 24: 8}
            loop_map = {27: 1, 38: 2, 48: 3, 61: 4, 62: 5, 15: 6, 74: 6, 75: 6}
            sc_czw_map = {1: 1, 70: 2, 8: 3, 16: 4, 17: 5, 44: 6}
            sc_ab_map = {
                1: 1, 2: 2, 3: 3, 4: 4, 5: 5, 6: 6, 7: 7, 70: 8, 71: 9, 8: 10, 9: 11,
                10: 12, 14: 13, 23: 14, 26: 14, 73: 15, 30: 16, 31: 17, 32: 18, 33: 19,
                34: 20, 35: 21, 36: 22, 37: 23, 40: 24, 41: 25, 42: 26, 43: 27, 44: 28,
                45: 29, 48: 30, 49: 31, 51: 32, 52: 33, 54: 34, 15: 35, 74: 35, 75: 34,
                76: 36, 77: 37,
            }
            res_map = {68: 1, 69: 2, 42: 3, 51: 4, 53: 5, 54: 6, 61: 7, 63: 8, 64: 9}
            flg_map = {
                1: 1, 3: 2, 5: 3, 6: 4, 7: 4, 71: 5, 10: 6, 11: 7, 12: 8, 13: 9, 14: 10,
                15: 11, 16: 12, 18: 13, 19: 14, 20: 15, 21: 16, 22: 17, 23: 18, 24: 19,
                25: 20, 31: 21, 67: 22, 33: 23, 39: 24, 40: 25, 43: 26, 46: 27, 47: 27, 48: 28,
                50: 29, 51: 30, 52: 31, 53: 32, 54: 33, 55: 34, 56: 35, 57: 36, 58: 37,
                59: 38, 60: 38, 61: 39, 64: 40, 73: 41,
            }
            iter_map = {27: 1, 28: 2, 29: 3, 46: 4, 47: 5, 48: 6, 54: 7, 60: 8, 61: 9}
            misc_map = {10: 1, 72: 2}
            d["exp_mlab_act"] = exp_mlab_map.get(pid, 0)
            d["loop_act"] = loop_map.get(pid, 0)
            d["sc_czw_act"] = sc_czw_map.get(pid, 0)
            d["sc_ab_act"] = sc_ab_map.get(pid, 0)
            d["res_act"] = res_map.get(pid, 0)
            d["flg_act"] = flg_map.get(pid, 0)
            d["iter_act"] = iter_map.get(pid, 0)
            d["misc_act"] = misc_map.get(pid, 0)
            d["exp_abs_use_mlab"] = 1 if pid == 46 else 0
            return d

        s0_nano = pos_to_nano(pos_s0)
        s0_sh_rd_en = 1 if (wm == 3 or bsp == 1 or pos_s0 in {13, 59}) else 0

        # Pre-decode s0 exp_op_mode (0..13)
        s0_exp_mode = 13
        if apu_name == "BCD_UNPACK_INIT":
            s0_exp_mode = 0
        elif apu_name == "LOG_SPLIT":
            s0_exp_mode = 12
        elif apu_name == "BCD_PACK_CHECK":
            s0_exp_mode = 3
        elif apu_name == "FMOD_INIT":
            s0_exp_mode = 12
        elif apu_name == "FMOD_STEP":
            s0_exp_mode = 0
        elif apu_name == "PH_REDUCE" and ((imm12 & 3) == 1):
            s0_exp_mode = 8
        elif wes == 13:
            s0_exp_mode = 9
        elif wes == 14:
            s0_exp_mode = 12

        # Pre-decode s0 (sub_nxt_cond, sub_nxt_def)
        s0_nxt_def, s0_nxt_cond = 0, 0
        if has_substeps:
            if is_rnd_fp or is_rnd_mem_fp or is_bcd_unp_rnd:
                s0_nxt_cond, s0_nxt_def = 2, 0
            elif is_rnd_mem_int:
                s0_nxt_cond, s0_nxt_def = 4, 1
            elif apu_name == "LOAD_A_RA":
                s0_nxt_cond, s0_nxt_def = 0, 1
            elif apu_name in {"LOAD_B_RA", "LOAD_B_RB"}:
                s0_nxt_cond, s0_nxt_def = 5, 1
            elif apu_name == "LOAD_B_MEM":
                s0_nxt_cond, s0_nxt_def = 14, 1
            elif apu_name in {"LOAD_IMM_A", "LOAD_IMM_B"}:
                s0_nxt_cond, s0_nxt_def = 0, 1
            elif apu_name == "ALIGN_AB":
                s0_nxt_cond, s0_nxt_def = 15, 0
            elif apu_name == "FSCALE":
                s0_nxt_cond, s0_nxt_def = 16, 1
            elif apu_name == "ADDSUB_MAN":
                s0_nxt_cond, s0_nxt_def = 17, 1
            elif apu_name == "MUL_INIT":
                s0_nxt_cond, s0_nxt_def = 18, 0
            elif apu_name == "MUL_FIN":
                s0_nxt_cond, s0_nxt_def = 19, 1
            elif apu_name == "DIV_INIT":
                s0_nxt_cond, s0_nxt_def = 20, 1
            elif apu_name == "DIV_FIN":
                s0_nxt_cond, s0_nxt_def = 21, 1
            elif apu_name == "SQRT_INIT":
                s0_nxt_cond, s0_nxt_def = 22, 1
            elif apu_name == "PACK_EXP_N":
                s0_nxt_cond, s0_nxt_def = 23, 1
            elif apu_name == "GETEXP":
                s0_nxt_cond, s0_nxt_def = 24, 1
            elif apu_name == "FMOD_STEP":
                s0_nxt_cond, s0_nxt_def = 0, 1
            elif apu_name == "FREM_ADJ":
                s0_nxt_cond, s0_nxt_def = 25, 1
            elif apu_name == "ROUND_INT_FP":
                s0_nxt_cond, s0_nxt_def = 30, 1
            elif apu_name == "CW_SPLIT_N":
                s0_nxt_cond, s0_nxt_def = 31, 1
            elif apu_name == "PH_REDUCE" and ((imm12 & 3) == 1):
                s0_nxt_cond, s0_nxt_def = 8, 0
            elif apu_name == "CMP_TEST":
                s0_nxt_cond, s0_nxt_def = 11, 1
            elif apu_name == "BCD_UNPACK_INIT":
                s0_nxt_cond, s0_nxt_def = 32, 1
            elif apu_name == "BCD_PACK_INIT":
                s0_nxt_cond, s0_nxt_def = 33, 1
            elif apu_name == "BCD_PACK_CHECK":
                s0_nxt_cond, s0_nxt_def = 34, 1
            elif apu_name == "TRIG_QUAD":
                s0_nxt_cond, s0_nxt_def = 37, 1
            else:
                s0_nxt_cond, s0_nxt_def = 0, 1

        s0_exp_imm18_ov = None
        if exp_op == EXP_OPS["BCD_FIN_STEP"]:
            if (imm12 & 7) != 0:
                s0_exp_imm18_ov = {1: -5000, 2: -1000, 3: -100, 4: -10}.get(imm12 & 7, 0)
        elif we2 == 10:
            s0_exp_imm18_ov = (imm12 - 4096) if (imm12 & 0x800) else imm12
        elif (apu_name == "CW_SUB_PI2") or ((apu_name == "PH_REDUCE") and ((imm12 & 3) == 3)):
            s0_exp_imm18_ov = {0: 0, 1: -48, 2: -96, 3: -1, 4: -49}.get(imm12 & 7, -97)
        elif apu_name in {"LOAD_IMM_A", "LOAD_IMM_B"}:
            imm_e_map = {
                0: 0, 1: 0, 2: 1, 3: -1, 4: 0, 5: 1, 6: 2, 7: 0, 8: 0, 9: 0,
                10: -2, 11: -3, 12: -5, 13: -7, 14: 3, 16: -3, 18: 20000, 19: -20000,
                20: -1, 21: -3, 22: -4, 23: 0, 24: 0,
            }
            s0_exp_imm18_ov = imm_e_map.get(imm12 & 0x1F, 0)
        cmp_use_const = 0; cmp_lhs_is_b = 0; cmp_pred = 15
        if apu_name == "CMP_TEST":
            c_idx = imm12 & 0x3F
            cmp_rhs_map = {
                4: 0, 6: -1, 7: 20, 32: 64, 33: -11, 8: -22, 10: -2, 12: -2,
                17: 5, 18: 13, 20: 0, 21: 0, 29: 0, 30: 0, 31: -1, 34: 14,
                35: -9, 36: 63, 37: -7,
            }
            if c_idx in cmp_rhs_map:
                cmp_use_const = 1
                s0_exp_imm18_ov = cmp_rhs_map[c_idx]
            cmp_lhs_is_b = 1 if c_idx in {17, 18, 20, 21, 29, 30, 31, 34, 36} else 0
            cmp_pred_map = {
                0: 0, 4: 1,
                6: 2, 33: 2, 8: 2, 35: 2, 37: 2,
                7: 3, 32: 3,
                10: 4, 12: 5, 15: 6,
                17: 7, 18: 7, 20: 7, 34: 7,
                21: 8, 23: 9, 24: 10, 29: 11, 30: 12, 31: 13, 36: 14,
            }
            cmp_pred = cmp_pred_map.get(c_idx, 15)

        s0_bits175, s0_cond_chk, s0_nxt_mode, s0_nxt_def, s0_nxt_cond_out = pack_subctrl(
            reg_p_sel=rp, reg_q_sel=rq,
            alu_a_sel=aa, alu_b_sel=ab, alu_c_sel=ac, alu_sub=asub,
            alu_wb_sel=awb, alu_wb_mode=awm,
            wb_m_sel=wm, wb_a_we=wa, wb_rf_we=wrf, wb_rf_waddr=wra,
            wb_exp_a_we=wea, wb_exp_b_we=web,
            wb_exp_sel=wes, wb_exp_op1_sel=we1, wb_exp_op2_sel=we2,
            sh_right=shr, sh_amt_sel=sas, sh_diff_sel=sds, lzc_we=lwe, keep_lo10=klo,
            sh_rd_en=s0_sh_rd_en, wb_exp_b_use_a=wba, wb_mov_use_p=wmp,
            wb_mul_fin_use_p=wmfp, wb_mul_fin_lsb0=wmf0, wb_rdata_use_b=wrb,
            wb_sh_keep_hi8=wsk, bcd_sp_sel=bsp,
            cw_n_op=cno, quad_op=qdo, bcd_exp_op=beo, mul_lo_op=mlo,
            wb_sh_or_q=wso, wb_mov_mode=wmm,
            wb_m_mask=wmask, cond_ov_id=cov,
            exp_op_mode=s0_exp_mode, sub_nxt_def=s0_nxt_def, sub_nxt_cond=s0_nxt_cond,
            exp_imm18_ov=s0_exp_imm18_ov,
            **s0_nano,
        )

        lzc_sel = 0
        if apu_name in {"LOAD_A_RA", "LOAD_B_RA", "LOAD_B_RB"}:
            lzc_sel = 1
        elif apu_name in {"MUL_FIN", "PACK_EXP_N", "CW_SUB_PI2", "GETEXP"}:
            lzc_sel = 2
        is_cc_and_fin = 1 if flag_op == FLAG_OPS["CC_AND_FIN"] else 0

        is_nan_force_q = 3 if apu_name == "DIV_FIN" else 0

        flags44_base = (
            ((b_rom_ov_sel & 0xF) << 40)
            | ((apu_grp & 0xF) << 36)
            | (is_rnd_fp << 35)
            | (is_rnd_mem_fp << 34)
            | (is_rnd_mem_int << 33)
            | (is_bcd_unp_rnd << 32)
            | (0 << 31)
            | ((lzc_sel & 0x3) << 29)
            | (is_cc_and_fin << 28)
            | ((1 if apu_name == "ALIGN_AB" else 0) << 27)
            | ((1 if apu_name == "BCD_PACK_INIT" else 0) << 26)
            | ((is_nan_force_q & 0x3) << 24)
            | ((1 if apu_name == "FMOD_INIT" else 0) << 23)
            | ((1 if apu_name == "FREM_ADJ" else 0) << 22)
            | ((1 if apu_name == "LOAD_B_RB" else 0) << 21)
            | ((1 if apu_name == "MUL_FIN" else 0) << 20)
            | ((1 if apu_name == "CW_SUB_PI2" else 0) << 19)
            | ((1 if apu_name == "GETEXP" else 0) << 18)
            | ((1 if apu_name == "CORDIC_INIT" else 0) << 17)
            | ((1 if apu_name == "BCD_PACK_FIN" else 0) << 16)
            | ((1 if apu_name == "ADDSUB_MAN" else 0) << 15)
            | ((1 if apu_name == "CORDIC_FIN" else 0) << 14)
            | ((1 if apu_name == "ROUND_INT_FP" else 0) << 13)
            | ((1 if apu_name == "BCD_UNPACK_INIT" else 0) << 12)
            | ((1 if apu_name in {"LOAD_IMM_A", "LOAD_IMM_B"} else 0) << 11)
            | ((1 if apu_name in {"LOAD_A_RA", "LOAD_B_RA", "LOAD_B_RB", "LOAD_A_FMOVECR", "LOAD_B_POW10_HI"} else 0) << 10)
            | ((1 if apu_name == "LOAD_A_FMOVECR" else 0) << 9)
            | ((1 if apu_name in {"DIV_FIN", "DIV_STEP", "SQRT_STEP"} else 0) << 8)
            | (0 << 7)
            | ((1 if apu_name == "CW_SPLIT_N" else 0) << 6)
            | ((1 if apu_name == "LOAD_C_76" else 0) << 5)
            | ((1 if apu_name == "WRITE_T0" else 0) << 4)
            | ((1 if apu_name == "WRITE_T1" else 0) << 3)
            | ((1 if apu_name == "BCD_PACK_CHECK" else 0) << 2)
            | ((1 if apu_name == "LOG_SPLIT" else 0) << 1)
            | (1 if apu_name == "LOAD_B_MEM" else 0)
        )
        cmp_hdr = ((cmp_pred & 0xF) << 225) | ((cmp_lhs_is_b & 0x1) << 224) | ((cmp_use_const & 0x1) << 223)
        emit_queue.append({
            "base_pc": addr, "slots": slots, "has_substeps": has_substeps, "tid": sub_tbl_id,
            "seq_op": seq_op, "cond_sel": cond_sel, "next_upc": next_upc,
            "a_sel": a_sel, "b_sel": b_sel, "apu_op": apu_op, "exp_op": exp_op,
            "rnd_op": rnd_op, "flag_op": flag_op, "imm12": imm12, "apu_name": apu_name,
            "s0_bits175": s0_bits175, "s0_cond_chk": s0_cond_chk,
            "s0_nxt_mode": s0_nxt_mode, "s0_nxt_def": s0_nxt_def, "s0_nxt_cond": s0_nxt_cond_out,
            "flags44_base": flags44_base, "cmp_hdr": cmp_hdr, "s0_cov": cov,
            "has_asel": ("asel" in fields), "has_bsel": ("bsel" in fields),
            "is_rnd_mem_fp": is_rnd_mem_fp, "is_rnd_mem_int": is_rnd_mem_int,
        })

    # Build 1024-entry subctrl_rom (indexed by {sub_tbl_id[5:0], substep[3:0]})
    subctrl = [0] * UROM_DEPTH
    sub_meta = {}

    def sc(tbl_id: int, step: int, **kw):
        wes = kw.get("wes", 0)
        wm = kw.get("wm", 0)
        bsp = kw.get("bsp", 0)
        # Pre-compute exp_op_mode for subctrl
        eom = 13
        if tbl_id == 32 and step == 1:
            eom = 1
        elif tbl_id == 46:
            eom = 12
        elif tbl_id == 40:
            eom = 3
        elif tbl_id in (1, 47) and step == 2:
            eom = 4
        elif tbl_id in (1, 47) and step == 5:
            eom = 5
        elif tbl_id == 24:
            eom = 7
        elif wes == 13:
            eom = 9
        elif tbl_id == 41 and step >= 4:
            eom = 10
        elif tbl_id == 39 and step == 4:
            eom = 11
        elif wes == 14:
            eom = 12

        sh_rd = 1 if (wm == 3 or bsp == 1) else 0
        we1 = kw.get("we1", 0)
        we2 = kw.get("we2", 0)
        base80 = (
            ((kw.get("wmask", 0) & 0x3) << 78)
            | ((kw.get("wso", 0) & 0x1) << 77)
            | ((kw.get("wmm", 0) & 0x3) << 75)
            | ((kw.get("rp", 0) & 0x7) << 72)
            | ((kw.get("rq", 1) & 0x7) << 69)
            | ((kw.get("aa", 0) & 0xF) << 65)
            | ((kw.get("ab", 0) & 0xF) << 61)
            | ((kw.get("ac", 0) & 0x7) << 58)
            | ((kw.get("asub", 0) & 0x1) << 57)
            | ((kw.get("awb", 0) & 0x3) << 55)
            | ((kw.get("awm", 0) & 0x3) << 53)
            | ((wm & 0xF) << 49)
            | ((kw.get("wa", 0) & 0x1) << 48)
            | ((kw.get("wrf", 0) & 0x1) << 47)
            | ((kw.get("wra", 1) & 0x7) << 44)
            | ((kw.get("wea", 0) & 0x1) << 43)
            | ((kw.get("web", 0) & 0x1) << 42)
            | ((wes & 0xF) << 38)
            | ((we1 & 0xF) << 34)
            | ((we2 & 0xF) << 30)
            | ((kw.get("shr", 0) & 0x1) << 29)
            | ((kw.get("sas", 0) & 0xF) << 25)
            | ((kw.get("sds", 0) & 0x7) << 22)
            | ((kw.get("lwe", 0) & 0x1) << 21)
            | ((kw.get("klo", 0) & 0x1) << 20)
            | ((sh_rd & 0x1) << 19)
            | ((kw.get("wba", 0) & 0x1) << 18)
            | ((kw.get("wmp", 0) & 0x1) << 17)
            | ((kw.get("wmfp", 0) & 0x1) << 16)
            | ((kw.get("wmf0", 0) & 0x1) << 15)
            | ((kw.get("wrb", 0) & 0x1) << 14)
            | ((kw.get("wsk", 0) & 0x1) << 13)
            | ((bsp & 0x3) << 11)
            | ((kw.get("cno", 0) & 0x7) << 8)
            | ((kw.get("qdo", 0) & 0x3) << 6)
            | ((kw.get("beo", 0) & 0x7) << 3)
            | (kw.get("mlo", 0) & 0x7)
        )
        sub_meta[(tbl_id << 4) | step] = {
            "base80": base80, "eom": eom, "we1": we1, "we2": we2,
            "sub_nxt_def": 0, "sub_nxt_cond": 0,
            "exp_mlab_act": 0, "loop_act": 0, "sc_czw_act": 0, "sc_ab_act": 0,
            "res_act": 0, "flg_act": 0, "iter_act": 0, "misc_act": 0,
            "sh_msb_ov_sel": 0, "exp_abs_use_mlab": 0, "cov": kw.get("cov", 0),
        }

    # 1: RND_FP / RND_BCD
    sc(1, 1, rp=0, rq=4, aa=6, ab=0, ac=6, wrf=1, wra=4, wm=4)
    sc(1, 2, rp=0, rq=4, aa=6, ab=0, ac=6, wm=1)  # conditional wa / wea / wes in apu
    sc(1, 3, rp=0, rq=4, aa=6, ab=0, ac=6, lwe=1)
    sc(1, 4, rp=0, rq=4, aa=6, ab=0, ac=6, wa=1, wm=3, wea=1, wes=14, we1=12, we2=1)  # we1 overridden to MIN_EXT (9) when rnd_bcd_active
    sc(1, 5, rp=0, rq=4, aa=6, ab=0, ac=6)
    sc(1, 6, cno=2)
    sc(1, 7, rp=4, rq=4, wrf=1, wra=4, wm=3, shr=1, sas=3, wea=1, wes=14, we1=0, we2=4)

    # 2: RND_INT
    sc(2, 1, rp=4, rq=4, aa=4, ab=0, ac=1, wrf=1, wra=4, wm=4)  # ac=RND_INT_INC handled in apu
    sc(2, 2, rp=0, rq=4)

    # 3: LOAD_A_RA
    sc(3, 1, rp=2, wa=1, wm=3, wea=1, wes=14, we1=0, we2=1)

    # 4: LOAD_B_RA / LOAD_B_RB
    sc(4, 1, rp=1, wrf=1, wra=1, wm=3, web=1, wes=14, we1=1, we2=1)

    # 5: LOAD_B_MEM
    sc(5, 1, rp=1, lwe=1)
    sc(5, 2, rp=1, wrf=1, wra=1, wm=3, web=1, wes=14, we1=1, we2=1)
    sc(5, 3, rp=0, rq=1, aa=0, ab=1, asub=1, wm=4, wrf=1, wra=1)

    # 6: LOAD_IMM_A
    sc(6, 1, wa=1, wea=1, wes=10, wm=2, wrb=1)

    # 7: LOAD_IMM_B
    sc(7, 1, wrf=1, wra=1, web=1, wes=10, wm=2, wrb=1)

    # 8: ALIGN_AB
    sc(8, 1, rp=1, wm=5, wmp=1, wa=1)
    sc(8, 2, rp=6, wm=5, wmp=1, wrf=1, wra=1)
    sc(8, 3, rp=1, rq=1, wrf=1, wra=1, wm=3, shr=1, sas=0)

    # 9: FSCALE
    sc(9, 1, rp=1, rq=1, cno=5)

    # 10: ADDSUB_MAN
    sc(10, 1, rp=0, rq=1, aa=1, ab=1, shr=1, sas=3, wa=1, wm=0, wea=1, wes=14, we1=0, we2=4)  # conditional on rem_hi_q / mant_a==0

    # 11: NORM_A
    sc(11, 1, rp=0, wa=1, wea=1, wm=3, wes=14, we1=0, we2=1)

    # 12: BCD_UNPACK_FIN
    sc(12, 1, rp=0, wa=1, wea=1, wm=3, wes=14, we1=6, we2=1)

    # 13: CW_SUB_PI2
    sc(13, 1, rp=1, wrf=1, wra=1, web=1, wm=3, wes=14, we1=10, we2=1)

    # 14: MUL_INIT
    sc(14, 1, rp=0, rq=1, wrf=1, wra=1, wm=5)  # mask52 via apu
    sc(14, 2, wrf=1, wra=2, wm=0)
    sc(14, 3, wrf=1, wra=6, wm=0)

    # 15: MUL_STEP (s0 writes (C+(b0?A:0))>>1 into C; s1 shifts reg6 right & advances b0_q)
    sc(15, 1, rp=6, rq=0, wrf=1, wra=6, wm=3, shr=1, sas=3)

    # 16: MUL_FIN
    sc(16, 1, rp=3, rq=6, wrf=1, wra=3, wm=5, wmm=2)
    sc(16, 2, rp=3, rq=6, wrf=1, wra=3, wm=3, wes=14, we1=0, we2=11)

    # 17: DIV_INIT
    sc(17, 1, rp=1, shr=1, sas=3, wrf=1, wra=1, wm=3)
    sc(17, 2, wrf=1, wra=2, wm=0)

    # 18: DIV_STEP
    sc(18, 1, rp=4, rq=1, sas=3, shr=0, wrf=1, wra=4, wm=3)  # wrm=div_ge_q in apu
    sc(18, 2, rp=2, rq=1, wrf=1, wra=2, wm=5, wmm=1, wmfp=1)

    # 19: DIV_FIN
    sc(19, 1, rp=4, rq=2, wa=1, wm=5, wmm=1, wea=1, wes=14, we1=0, we2=5)

    # 20: SQRT_INIT
    sc(20, 1, rp=0, rq=0, wrf=1, wra=4, wm=0)
    sc(20, 2, rp=0, rq=0, wrf=1, wra=2, wm=0)

    # 21: SQRT_STEP
    sc(21, 1, rp=4, rq=2, shr=0, sas=4, wrf=1, wra=4, wm=3)  # wrm=div_ge_q in apu
    sc(21, 2, rp=2, rq=2, wrf=1, wra=2, wm=5, wmm=1, wmfp=1)
    sc(21, 3, rp=1, rq=2, shr=0, sas=4, wrf=1, wra=1, wm=3)

    # 22: PACK_EXP_N
    sc(22, 1, rp=0, wa=1, wea=1, wm=3, wes=14, we1=5, we2=1)

    # 23: GETEXP
    sc(23, 1, rp=0, wa=1, wea=1, wm=3, wes=14, we1=7, we2=1)

    # 24: FMOD_STEP (s0: load fmod_a/b; s1: fast 2b/clk engine; s2: writeback A)
    sc(24, 1, rp=0, rq=1)
    sc(24, 2, rp=0, wa=1, wm=3)

    # 25: FREM_ADJ
    sc(25, 1, rp=0, rq=0, wa=1, wm=3, wea=1, wes=14, we1=0, we2=1)
    sc(25, 2, rp=0, rq=1, aa=1, ab=1, asub=1, shr=1, sas=2, sds=1, wrf=1, wra=4, wm=3)
    sc(25, 3, rp=1, rq=4, aa=1, ab=1, asub=1, wa=1, wm=4)
    sc(25, 4, rp=0, rq=0, lwe=1, wea=1, wes=8)  # wes=(mant_a==0)?0:8 in apu
    sc(25, 5, rp=0, rq=0, wa=1, wm=3, wea=1, wes=14, we1=0, we2=1)

    # 26: CORDIC_INIT_0 (imm12[0]==0 -> C gets scaled, Z=0)
    sc(26, 1, rq=3, wrf=1, wra=2, wm=0, klo=1)
    sc(26, 2, rq=3, aa=0, ab=1, asub=1, awm=2, wrf=1, wra=3, wm=4, klo=1)

    # 27: CORDIC_INIT_1 (imm12[0]==1 -> Z gets scaled, C=0, A=imm(23))
    sc(27, 1, rq=2, wrf=1, wra=3, wm=0, klo=1)
    sc(27, 2, rq=2, aa=0, ab=1, asub=1, awm=2, wrf=1, wra=2, wm=4, klo=1)
    sc(27, 3, rq=2, wa=1, wm=0, klo=1)

    # 28: CORDIC_X
    sc(28, 1, rp=0, wm=5, wmp=1, wrf=1, wra=4, klo=1)
    sc(28, 2, rp=0, rq=1, aa=1, ab=1, awm=2, wa=1, wm=4, klo=1)

    # 29: CORDIC_Y
    sc(29, 1, rp=2, rq=1, aa=1, ab=1, awm=2, wrf=1, wra=2, wm=4, klo=1)

    # 30: CORDIC_FIN
    sc(30, 1, rp=0, lwe=1, klo=1)
    sc(30, 2, rp=0, wa=1, wea=1, wm=3, wes=14, we1=8, we2=1, klo=1)

    # 31: ROUND_INT_FP
    sc(31, 1, rp=0, rq=0, aa=1, ab=0, wa=1, wm=4)
    sc(31, 2, rp=0, rq=0, lwe=1)
    sc(31, 3, rp=0, rq=0, wa=1, wea=1, wm=3, wes=14, we1=6, we2=1)

    # 32: CW_SPLIT_N
    sc(32, 1, rp=0, rq=0, aa=0, ab=0, ac=0, cno=2, wa=1, wm=8)
    sc(32, 2, rp=0, rq=0, aa=0, ab=0, asub=0, lwe=1, wm=0, cno=3, qdo=2)
    sc(32, 3, rp=0, rq=0, wa=1, wea=1, wm=3, wes=14, we1=5, we2=1)

    # 33: PH_REDUCE_0
    sc(33, 1, wrf=1, wra=2, wm=2, wrb=1)

    # 34: PH_REDUCE_1 (stores !ph_aux_q[7] direction; apu swaps 1<->3 when ph_aux_q[7])
    sc(34, 1, rp=1, rq=1, shr=0, sas=8, wrf=1, wra=1, wm=3)
    sc(34, 2, rp=2, rq=1, shr=1, sas=1, sds=6, wrf=1, wra=1, wm=3, wso=1)
    sc(34, 3, rp=2, rq=1, shr=0, sas=8, wrf=1, wra=2, wm=3)
    sc(34, 4, rp=3, rq=2, shr=1, sas=1, sds=6, wrf=1, wra=2, wm=3, wso=1)
    sc(34, 5, rp=3, rq=1, shr=0, sas=8, wrf=1, wra=3, wm=3)
    sc(34, 6, wrf=1, wra=4, wm=0, mlo=1)
    sc(34, 7, wrf=1, wra=6, wm=0)
    sc(34, 9, rp=1, rq=1, wrf=1, wra=2)
    sc(34, 10, rp=1, rq=1, wrf=1, wra=1)

    # 35: PH_REDUCE_2
    sc(35, 1, rp=7, rq=6, aa=4, ab=7, asub=0, wrf=1, wra=6, wm=4)
    sc(35, 2, rp=3, rq=2, shr=1, sas=3, wrf=1, wra=3, wm=3)
    sc(35, 3, rp=1, rq=2, shr=1, sas=3, wrf=1, wra=1, wm=3, mlo=6)
    sc(35, 4, rp=4, rq=2, aa=1, ab=6, asub=0, awm=0, wrf=1, wra=4, wm=4)
    sc(35, 5, rp=4, shr=1, sas=3, wrf=0, wra=4, wm=3)
    sc(35, 6, rp=2, rq=1, shr=1, sas=3, wrf=1, wra=2, wm=3)
    sc(35, 7, rp=0, aa=8, ab=0, asub=0, awm=0, wa=1, wm=4)

    # 36: PH_REDUCE_3
    sc(36, 1, rp=4, rq=4, aa=0, ab=1, awb=3, wa=1, wm=4)
    sc(36, 2, rp=0, rq=6, aa=0, ab=1, lwe=1, wrf=1, wra=1, wm=5, wmm=3)
    sc(36, 3, rp=0, rq=0, aa=0, ab=1, wa=1, wea=1, wm=3, wes=14, we1=10, we2=1, mlo=7)
    sc(36, 4, rp=1, rq=0, aa=0, ab=1, shr=1, sas=1, sds=6, wa=1, wm=3, wso=1)
    sc(36, 5, rp=0, rq=0, aa=0, ab=1, lwe=1)
    sc(36, 6, rp=0, rq=0, aa=0, ab=1, wa=1, wea=1, wm=3, wes=14, we1=11, we2=1)

    # 37: BCD_UNPACK_INIT
    sc(37, 1, rq=2, wrf=1, wra=2, wm=0)
    sc(37, 2, rp=4, rq=4, eom=0)
    sc(37, 3, rp=4, rq=4, eom=0, beo=1)

    # 38: BCD_UNPACK_STEP
    sc(38, 1, rp=2, rq=4, aa=8, ab=0, ac=3, wrf=1, wra=2, wm=4)
    sc(38, 2, rp=4, rq=2, shr=0, sas=5, wrf=1, wra=4, wm=3)

    # 39: BCD_PACK_INIT (Horner 1233*(e<<4): 1 -> <<1 -> <<2+K -> <<1+K -> <<2+K -> <<2 -> <<2+K)
    sc(39, 1, rp=4, rq=4, aa=8, ab=0, wrf=1, wra=4, wm=4)
    sc(39, 2, rp=4, rq=4, aa=2, ab=10, wrf=1, wra=4, wm=4)
    sc(39, 3, rp=4, rq=4, aa=8, ab=10, wrf=1, wra=4, wm=4)
    sc(39, 4, rp=4, rq=4, aa=2, ab=10, wrf=1, wra=4, wm=4)
    sc(39, 5, rp=4, rq=4, aa=2, ab=0, wrf=1, wra=4, wm=4)
    sc(39, 6, rp=4, rq=4, aa=2, ab=10, wrf=0, wra=4, wm=4, cno=2)
    sc(39, 7, rp=4, rq=4, web=1, wes=14, we1=4, we2=4)
    sc(39, 8, rp=4, rq=4, beo=2)
    sc(39, 9, rp=4, rq=4, cno=5)

    # 40: BCD_PACK_CHECK
    sc(40, 1, rp=4, rq=4, aa=3, ab=3, asub=1, cno=6, beo=4)
    sc(40, 2, rp=4, rq=4, aa=3, ab=3, asub=1, cno=6, beo=5)

    # 41: BCD_PACK_ROUND
    sc(41, 1, rp=0, rq=4, aa=3, ab=3, asub=1, shr=1, sas=3, wea=1, wes=14, we1=0, we2=4)  # conditional on rem_hi_q
    sc(41, 2, rp=0, rq=4, aa=3, ab=3, asub=1, shr=1, sas=1, sds=7, wrf=1, wra=4, wm=11, bsp=1)
    sc(41, 3, rp=4, rq=4, aa=13, ab=0, ac=4, asub=0, wrf=1, wra=4, wm=4)
    sc(41, 4, rp=4, rq=4, aa=3, ab=3, asub=1, wrf=0, wra=4, wm=5, wmp=1, wmask=2, cno=7)
    sc(41, 5, rp=4, rq=4, aa=3, ab=3, asub=1, wrf=1, wra=4, wm=2, wrb=1)
    sc(41, 6, rp=4, rq=4, aa=3, ab=3, asub=1, wrf=1, wra=2, wm=0)

    # 42: BCD_PACK_DD_STEP
    sc(42, 1, rp=4, rq=4, wrf=1, wra=4, wm=5, wmm=1, wmfp=1, wmf0=1)

    # 43: BCD_PACK_FIN
    sc(43, 1, rq=2)

    # 44: CMP_TEST (p=0)
    sc(44, 1, rp=0, rq=1, aa=1, ab=3, asub=1, shr=1, sas=1, sds=4)

    # 45: CMP_TEST (p=1)
    sc(45, 1, rp=1, rq=1, aa=1, ab=3, asub=1, shr=1, sas=1, sds=4)

    # 46: LOG_SPLIT (s1)
    sc(46, 1, rp=0, rq=1, aa=1, ab=3, asub=1, cno=4, we1=0, we2=4)

    # 47: BCD_UNPACK_ROUND (clone of sub_tbl 1; s2/s5 pos_op + eom set below, s4 we1=E1_MIN_EXT)
    for step in range(1, 8):
        sub_meta[(47 << 4) | step] = dict(sub_meta[(1 << 4) | step])
        sub_meta[(47 << 4) | step]["eom"] = 4 if step == 2 else (5 if step == 5 else (12 if step in (4, 7) else 13))
    sub_meta[(47 << 4) | 4]["we1"] = 9
    sub_meta[(47 << 4) | 4]["base80"] = (sub_meta[(47 << 4) | 4]["base80"] & ~(0xF << 34)) | (9 << 34)

    # 48: SWAP_AB
    sc(48, 1, rp=1, wm=5, wmp=1, wa=1)
    sc(48, 2, rp=6, wm=5, wmp=1, wrf=1, wra=1)

    # 49: TRIG_QUAD (swap A <-> Z via W when quad in {1,3})
    sc(49, 1, rp=3, wm=5, wmp=1, wa=1, klo=1)
    sc(49, 2, rp=4, wm=5, wmp=1, wrf=1, wra=3, klo=1)

    print(f"Assembled {len(parsed_entries)} microinstructions (highest uPC = {max((p[0] for p in parsed_entries), default=0)} / {UROM_DEPTH - 1})")
    # Attach runtime conditional override IDs, sh_msb_ov_sel, sub_nxt, and nano-actions into subctrl_rom
    sub_cov = {
        (3, 1): 54,
        (5, 1): 3, (5, 2): 4,
        (10, 1): 12,
        (11, 1): 4,
        (13, 1): 4,
        (16, 2): 16,
        (18, 1): 18,
        (21, 1): 18,
        (25, 4): 25,
        (30, 2): 26,
        (31, 3): 4,
        (32, 3): 4,
        (34, 1): 36, (34, 2): 36, (34, 3): 36, (34, 4): 36, (34, 5): 36,
        (34, 9): 37, (34, 10): 38,
        (36, 3): 41, (36, 6): 42,
        (41, 1): 49,
    }
    for (tid, st), cid in sub_cov.items():
        sub_meta[(tid << 4) | st]["cov"] = cid
    sub_sh_msb = {
        (35, 2): 1,
        (35, 6): 2,
        (15, 1): 3,
    }
    for (tid, st), msb_sel in sub_sh_msb.items():
        sub_meta[(tid << 4) | st]["sh_msb_ov_sel"] = msb_sel
    sub_pos = {
        (5, 2): 4,
        (6, 1): 6,
        (7, 1): 7,
        (8, 3): 11,
        (10, 1): 13,
        (11, 1): 14,
        (13, 1): 37,
        (16, 2): 17,
        (25, 2): 25, (25, 3): 73, (25, 4): 26,
        (28, 1): 28,
        (30, 2): 31,
        (31, 3): 32,
        (32, 3): 34,
        (34, 6): 38,
        (35, 1): 39, (35, 4): 72,
        (36, 3): 41, (36, 6): 42,
        (39, 7): 54,
        (40, 1): 56, (40, 2): 57,
        (41, 1): 59, (41, 3): 60, (41, 4): 61, (41, 5): 62,
        (43, 1): 63,
        (44, 1): 67, (45, 1): 67,
        (46, 1): 45,
        (47, 2): 51, (47, 5): 52,
    }
    for (tid, st), pid in sub_pos.items():
        sub_meta[(tid << 4) | st].update(pos_to_nano(pid))
        if pid in {13, 59}:
            sub_meta[(tid << 4) | st]["base80"] |= (1 << 19)
    sub_meta[(37 << 4) | 3]["loop_act"] = 3

    sub_nxt_map = {
        (1, 1): (1, 2), (1, 2): (3, 3), (1, 3): (1, 4), (1, 4): (1, 5),
        (47, 1): (1, 2), (47, 2): (3, 3), (47, 3): (1, 4), (47, 4): (1, 5),
        (2, 1): (0, 2),
        (5, 1): (38, 2),
        (8, 1): (0, 2), (8, 2): (0, 3),
        (14, 1): (0, 2), (14, 2): (0, 3),
        (16, 1): (0, 2),
        (17, 1): (0, 2),
        (18, 1): (0, 2),
        (20, 1): (0, 2),
        (21, 1): (0, 2), (21, 2): (0, 3),
        (24, 1): (6, 0),
        (25, 1): (26, 2), (25, 2): (27, 3), (25, 3): (0, 4), (25, 4): (28, 5),
        (26, 1): (29, 0), (26, 2): (19, 3),
        (27, 1): (29, 0), (27, 2): (19, 3),
        (28, 1): (0, 2),
        (30, 1): (0, 2),
        (31, 1): (0, 2), (31, 2): (0, 3),
        (32, 1): (0, 2), (32, 2): (0, 3),
        (34, 9): (0, 10), (34, 10): (9, 0), (34, 1): (0, 2), (34, 2): (0, 3),
        (34, 3): (0, 4), (34, 4): (0, 5), (34, 5): (0, 6), (34, 6): (0, 7),
        (35, 1): (0, 2), (35, 2): (0, 3), (35, 3): (0, 4), (35, 4): (0, 5),
        (35, 5): (0, 6), (35, 6): (0, 7),
        (36, 1): (0, 2), (36, 2): (0, 3), (36, 3): (10, 0), (36, 5): (0, 6),
        (38, 1): (0, 2),
        (39, 1): (33, 2), (39, 2): (33, 3), (39, 3): (33, 4), (39, 4): (33, 5),
        (39, 5): (33, 6), (39, 6): (33, 7), (39, 7): (33, 8), (39, 8): (0, 9),
        (40, 1): (35, 2),
        (41, 1): (0, 2), (41, 2): (0, 3), (41, 3): (0, 4), (41, 4): (12, 0), (41, 5): (0, 6),
        (48, 1): (0, 2),
        (49, 1): (0, 2),
    }
    for (tid, st), (cond_id, def_st) in sub_nxt_map.items():
        sub_meta[(tid << 4) | st]["sub_nxt_def"] = def_st
        sub_meta[(tid << 4) | st]["sub_nxt_cond"] = cond_id

    # Static wb_m_mask52 on MUL_INIT s1 (tid=14, st=1) and awb=3 on PH_REDUCE 2'd3 s1 (tid=36, st=1)
    sub_meta[(14 << 4) | 1]["base80"] |= (3 << 78)
    sub_meta[(36 << 4) | 1]["base80"] = (sub_meta[(36 << 4) | 1]["base80"] & ~(3 << 55)) | (3 << 55)

    for tid_chk, st_list in SUB_TBL_STEPS.items():
        actual = sorted(idx & 0xF for idx in sub_meta if (idx >> 4) == tid_chk)
        assert actual == st_list, f"SUB_TBL_STEPS mismatch tid={tid_chk}: {st_list} vs {actual}"

    sub_decoded = {}
    for idx, m in sub_meta.items():
        bits175, cchk, smode, sdef, _scond = encode_subctrl_189(
            m["base80"], m["eom"], m["we1"], m["we2"],
            m["sub_nxt_def"], m["sub_nxt_cond"],
            m["exp_mlab_act"], m["loop_act"], m["sc_czw_act"], m["sc_ab_act"],
            m["res_act"], m["flg_act"], m["iter_act"], m["misc_act"],
            m["sh_msb_ov_sel"], m["exp_abs_use_mlab"], m["cov"],
        )
        sub_decoded[idx] = (bits175, cchk, smode, sdef)

    # Pass 3: flatten every instruction and its substeps into flat 2048-word urom + ctrl
    tail_pc = tail_pc_alloc
    nop_bits175, _, _, _, _ = encode_subctrl_189(0, 13, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    for ent in emit_queue:
        base_pc = ent["base_pc"]
        slots = ent["slots"]
        tid = ent["tid"]
        pc_after = base_pc + len(slots)
        step_to_pc = {st: (base_pc + i) for i, st in enumerate(slots)}
        c_seq = ent["seq_op"]
        c_cond = ent["cond_sel"]
        c_upc = ent["next_upc"]
        c_flg = ent["flag_op"]
        a_sel = ent["a_sel"]
        b_sel = ent["b_sel"]
        apu_op = ent["apu_op"]
        exp_op = ent["exp_op"]
        rnd_op = ent["rnd_op"]
        imm12 = ent["imm12"]
        flags44_base = ent["flags44_base"]
        cmp_hdr = ent["cmp_hdr"]

        def mk_uword(seq_op, cond_sel, next_upc, eop, fop, aop=apu_op, rop=rnd_op, imm=imm12):
            return (
                ((seq_op & 0x7) << 69)
                | ((cond_sel & 0x3F) << 63)
                | ((next_upc & 0x7FF) << 52)
                | ((a_sel & 0x7F) << 45)
                | ((b_sel & 0x7F) << 38)
                | ((aop & 0x3F) << 32)
                | ((eop & 0xF) << 28)
                | ((rop & 0x7) << 25)
                | ((fop & 0xF) << 21)
                | ((imm & 0xFFF) << 9)
            )

        def patch175(b175, **kw):
            fields_b = {
                "wa": (48, 1), "wrf": (47, 1), "wra": (44, 3), "wm": (49, 4),
                "wmask": (78, 2), "wea": (43, 1), "web": (42, 1), "wes": (38, 4),
                "we1": (34, 4), "we2": (30, 3), "wmp": (17, 1), "wmfp": (16, 1),
                "wmf0": (15, 1), "wmm": (75, 2), "rp": (72, 3), "rq": (69, 3),
                "shr": (29, 1), "sas": (25, 4), "sds": (22, 3), "cno": (8, 3), "sh_msb_ov_sel": (87, 3), "rem_hi_op": (144, 3),
                "chk": (106, 5), "exp_imm18": (157, 18), "beo": (3, 3), "mlo": (0, 3), "sc_ab": (0, 0),
            }
            for k, v in kw.items():
                if k == "sc_ab":
                    # sign_a[125:122], cls_a[129:126], sign_b[132:130], cls_b[135:133], log[153]
                    b175 &= ~((0x3FFF << 122) | (1 << 153))
                    continue
                sh, w = fields_b[k]
                mask = (1 << w) - 1
                b175 = (b175 & ~(mask << sh)) | ((v & mask) << sh)
            if "we2" in kw:
                e2_c = {4: 1, 5: -1, 6: -2, 7: -3, 8: -76, 13: -66}
                if kw["we2"] in e2_c:
                    b175 = (b175 & ~(0x3FFFF << 157)) | ((e2_c[kw["we2"]] & 0x3FFFF) << 157)
            return b175

        def mk_ctrl(bits175, step_id, f44=flags44_base, chdr=cmp_hdr, is_exit=False, aop=apu_op, imm_ov=0, hold_ra=False, hold_rb=False, mirror_rb=None):
            f44_eff = f44 & ~((1 << 28) | (1 << 4) | (1 << 3) | (1 << 7))
            if is_exit and c_flg == FLAG_OPS["CC_AND_FIN"]:
                f44_eff |= (1 << 28)
            if step_id == 0:
                f44_eff |= (f44 & ((1 << 4) | (1 << 3)))
            e1 = (bits175 >> 34) & 0xF
            e2 = (bits175 >> 30) & 0x7
            old_sub = (bits175 >> 80) & 0x3
            sh_amt_sel_v = (bits175 >> 25) & 0xF
            sh_diff_sel_v = (bits175 >> 22) & 0x7
            apu_grp_v = (f44_eff >> 36) & 0xF
            cmp_use_c = (chdr >> 223) & 0x1
            cmp_lhs_b = (chdr >> 224) & 0x1
            cmp_pred_v = (chdr >> 225) & 0xF
            is_bcd_unp = (f44_eff >> 12) & 0x1
            is_bcd_pak = (f44_eff >> 26) & 0x1
            exp_cmp_c = (apu_grp_v == 12) and (cmp_use_c == 1)
            exp_cmp_ab = ((apu_grp_v == 12) and (cmp_use_c == 0)) or (aop == APU_OPS["FCMP_SET_CC"])
            is_align_diff = ((tid == 8) and (step_id == 0)) or ((sh_amt_sel_v == 2) and (sh_diff_sel_v == 1))
            if tid == 23 and step_id == 0:  # GETEXP -> |exp_b|
                exp_a_flat = 12
                exp_b_flat = 3
                exp_sub_new = 4
            elif (((aop == APU_OPS["PACK_EXP_N"]) or (tid == 13)) and step_id == 0):  # PACK_EXP_N / CW_SUB_PI2 -> |cw_n_q|
                exp_a_flat = 12
                exp_b_flat = 8
                exp_sub_new = 5
            elif (exp_op == EXP_OPS["BCD_FIN_STEP"]) and ((imm12 & 7) == 0):
                exp_a_flat = 12
                exp_b_flat = 8
                exp_sub_new = 5
            elif (exp_op == EXP_OPS["BCD_FIN_STEP"]):
                exp_a_flat = 4
                exp_b_flat = 6
                exp_sub_new = 0
            elif tid == 32 and step_id == 2:  # CW_SPLIT_N step 2 -> -cw_n_q when sign_a
                exp_a_flat = 12
                exp_b_flat = 8
                exp_sub_new = 6
            elif tid == 9 and step_id == 1:  # FSCALE step 1 -> +/- fscale_sc_u17_w
                exp_a_flat = 12
                exp_b_flat = 10
                exp_sub_new = 7
            elif tid == 46 and step_id == 1:  # LOG_SPLIT s1 -> exp_a + cmp_m_gt_w
                exp_a_flat = 0
                exp_b_flat = 15
                exp_sub_new = 0
            elif (bits175 >> 86) & 0x1:  # POW10_INIT -> exp_alu = exp_mlab_rdata
                exp_a_flat = 11
                exp_b_flat = 15
                exp_sub_new = 0
            elif exp_cmp_c:
                exp_a_flat = 1 if cmp_lhs_b else 0
                exp_b_flat = 7
                exp_sub_new = 1
            elif exp_cmp_ab or is_align_diff:
                exp_a_flat = 0
                exp_b_flat = 3
                exp_sub_new = 1
            else:
                if e1 in (0, 1, 2, 3, 4):
                    exp_a_flat = e1
                elif e1 in (5, 6):
                    exp_a_flat = 5
                elif e1 == 7:
                    exp_a_flat = 6
                elif is_bcd_unp:
                    exp_a_flat = 7
                elif is_bcd_pak and step_id == 6:
                    exp_a_flat = 8
                elif e2 == 7:
                    exp_a_flat = 9
                else:
                    exp_a_flat = 12

                if e1 == 2:
                    exp_b_flat = 0
                    exp_sub_new = 1
                else:
                    if e2 == 1:
                        exp_b_flat = 2
                    elif e2 in (2, 3):
                        exp_b_flat = 3
                    elif e2 == 5:
                        exp_b_flat = 4
                    elif e2 == 6:
                        exp_b_flat = 5
                    elif e2 == 7:
                        exp_b_flat = 6
                    else: # E2_IMM or E2_P1 (exp_imm18 already holds 1!)
                        exp_b_flat = 7

                    if old_sub == 0:
                        exp_sub_new = 1 if e2 in (1, 3, 5) else 0
                    elif old_sub == 1:
                        exp_sub_new = 0
                    elif old_sub == 2:
                        if is_bcd_unp:
                            exp_sub_new = 2
                        elif step_id == 0:
                            exp_sub_new = 3
                        elif step_id == 1:
                            exp_sub_new = 1
                        else:
                            exp_sub_new = 0
                    else:
                        exp_sub_new = 4

            # Clear wb_m_mask statically when is_write_t1
            is_wt1_v = (f44_eff >> 3) & 0x1
            wmask_eff = 0 if is_wt1_v else ((bits175 >> 78) & 0x3)
            wm_v = (bits175 >> 49) & 0xF
            wmm_v = (bits175 >> 75) & 0x3
            cls_a_op_v = (bits175 >> 126) & 0xF
            sticky_op_v = (bits175 >> 140) & 0xF
            awb_v = (bits175 >> 55) & 0x3
            awm_v = (bits175 >> 53) & 0x3
            is_bcd_pack_chk_v = (f44_eff >> 2) & 0x1
            is_cw_sub_pi2_v = (f44_eff >> 19) & 0x1
            is_getexp_v = (f44_eff >> 18) & 0x1
            is_pow10_lo_v = 1 if (ent["s0_cov"] == 8) else 0
            is_load_c76_v = (f44_eff >> 5) & 0x1

            ov_div_ge_v = 1 if (tid in (18, 21) and step_id == 1) else 0
            lzc_hi_mode_v = 1 if is_cw_sub_pi2_v else (2 if is_getexp_v else 3)
            imm3 = imm12 & 0x7
            lzc_sp2_sel_v = 0 if imm3 in (0, 3) else (1 if imm3 in (1, 4) else 2)
            wb_m_set_qnan_v = 1 if (not is_wt1_v and cls_a_op_v == 3 and (imm12 & 0x400)) else 0
            is_mov_reg_base_v = 1 if (wm_v == 5 and not is_wt1_v) else 0
            sh_need_chk_stk_v = 1 if ((apu_grp_v == 12 and cmp_pred_v == 14) or (sticky_op_v in (3, 11, 14))) else 0
            sh_not_bcd_chk_v = 1 if not (is_bcd_pack_chk_v and step_id != 0) else 0
            alu_shr1_v = 1 if (wm_v == 4 and awm_v == 3) else 0
            alu_wb_sel_hi_v = 1 if (awb_v == 3) else 0

            s0_121_111 = (
                ((ov_div_ge_v & 0x1) << 10)
                | ((lzc_hi_mode_v & 0x3) << 8)
                | ((lzc_sp2_sel_v & 0x3) << 6)
                | ((wb_m_set_qnan_v & 0x1) << 5)
                | ((is_mov_reg_base_v & 0x1) << 4)
                | ((sh_need_chk_stk_v & 0x1) << 3)
                | ((sh_not_bcd_chk_v & 0x1) << 2)
                | ((alu_shr1_v & 0x1) << 1)
                | (alu_wb_sel_hi_v & 0x1)
            )

            if sh_amt_sel_v == 10 or sh_diff_sel_v == 2:
                sh_c7 = 2; sh_b7_sel = 0
            elif sh_diff_sel_v == 3:
                sh_c7 = 75; sh_b7_sel = 0
            elif sh_diff_sel_v == 4:
                sh_c7 = 85; sh_b7_sel = 1
            elif sh_diff_sel_v == 5:
                sh_c7 = 23; sh_b7_sel = 3
            elif sh_diff_sel_v == 6:
                sh_c7 = 76; sh_b7_sel = 2
            else:
                sh_c7 = 56; sh_b7_sel = 0

            bits175_eff = (
                (bits175 & ~((0xFF << 30) | (0x3 << 78) | (0x3 << 80) | (0x7FF << 111)))
                | ((s0_121_111 & 0x7FF) << 111)
                | ((wmask_eff & 0x3) << 78)
                | ((exp_a_flat & 0xF) << 34)
                | ((exp_b_flat & 0x7) << 30)
                | ((exp_sub_new & 0x3) << 80)
            )
            f44_eff = (f44_eff & ~(1 << 31)) | (((exp_sub_new >> 2) & 0x1) << 31)
            wb_keep_lo10_v = 1 if (((bits175 >> 20) & 0x1) or is_load_c76_v or is_wt1_v) else 0
            wb_sh_mov_ph2_v = 1 if (is_mov_reg_base_v and wmm_v == 2 and apu_grp_v == 6 and step_id == 2) else 0
            wb_sh_pow10_lo_v = 1 if (is_mov_reg_base_v and wmm_v == 0 and is_pow10_lo_v) else 0
            is_bcd_pak_init_v = (f44_eff >> 26) & 0x1
            is_bcd_pak_i_s0_v = 1 if (is_bcd_pak_init_v and step_id == 0) else 0
            top13 = (
                ((sh_c7 & 0x7F) << 235)
                | ((sh_b7_sel & 0x3) << 233)
                | ((wb_keep_lo10_v & 0x1) << 232)
                | ((wb_sh_mov_ph2_v & 0x1) << 231)
                | ((wb_sh_pow10_lo_v & 0x1) << 230)
                | ((is_bcd_pak_i_s0_v & 0x1) << 229)
            )
            # Pre-decoded [287:242] static flags eliminating runtime step_id/apu_grp/ov_mode decoders
            exp_sub_msb_v = (exp_sub_new >> 2) & 0x1
            exp_sub_lo2_v = exp_sub_new & 0x3
            exp_sub_full = (exp_sub_msb_v << 2) | exp_sub_lo2_v
            is_bcd_pak_init = (f44_eff >> 26) & 0x1
            is_cw_split_n_v = (f44_eff >> 6) & 0x1
            is_div_fin_v = (f44_eff >> 8) & 0x1
            is_bcd_pack_fin_v = (f44_eff >> 16) & 0x1
            is_addsub_man_v = (f44_eff >> 15) & 0x1
            is_cordic_fin_v = (f44_eff >> 14) & 0x1
            is_rnd_int_fp_v = (f44_eff >> 13) & 0x1
            is_cordic_init_v = (f44_eff >> 17) & 0x1
            is_load_b_mem_v = f44_eff & 0x1
            is_mul_fin_v = (f44_eff >> 20) & 0x1

            if exp_b_flat != 6:
                exp_b_pre = exp_b_flat
                exp_b_kneg_ov = 0
            elif exp_a_flat == 4:
                exp_b_pre = 6
                exp_b_kneg_ov = 0
            elif exp_sub_full == 4 or (exp_sub_lo2_v == 3 and exp_sub_msb_v == 1):
                exp_b_pre = 6
                exp_b_kneg_ov = 0
            elif is_bcd_unp:
                exp_b_pre = 9
                exp_b_kneg_ov = 0
            elif is_bcd_pak_init:
                exp_b_pre = 10
                exp_b_kneg_ov = 0
            else:
                exp_b_pre = 11
                exp_b_kneg_ov = 1

            is_fast_exp_v = 1 if (tid in (1, 47) and step_id == 6 and f44 != 0) else 0
            is_rnd_cfix_v = 1 if (tid in (1, 47) and step_id == 7 and f44 != 0) else 0
            if tid in (1, 47) and step_id == 0 and f44 != 0:
                exp_a_flat = 6
                exp_b_pre = 15
                exp_sub_full = 0
                exp_b_kneg_ov = 0
                bits175_eff = (bits175_eff & ~((0xF << 34) | (0x3 << 80))) | (exp_a_flat << 34)
                f44_eff &= ~(1 << 31)
            elif is_rnd_int_fp_v and step_id == 0 and f44 != 0:
                exp_a_flat = 12
                exp_b_pre = 15
                exp_sub_full = 0
                exp_b_kneg_ov = 0
                bits175_eff = (bits175_eff & ~((0xF << 34) | (0x3 << 80))) | (exp_a_flat << 34)
                f44_eff &= ~(1 << 31)
            elif is_fast_exp_v:
                exp_a_flat = 6
                exp_b_pre = 1
                exp_sub_full = 1
                exp_b_kneg_ov = 0
                bits175_eff = (bits175_eff & ~((0xF << 34) | (0x3 << 80))) | (exp_a_flat << 34) | (exp_sub_full << 80)
                f44_eff &= ~(1 << 31)
            elif tid == 9 and ((imm12 & 3) != 0 or imm_ov != 0) and step_id == 0:
                exp_a_flat = 4
                exp_b_pre = 1
                exp_sub_full = 0
                exp_b_kneg_ov = 0
                bits175_eff = (bits175_eff & ~((0xF << 34) | (0x3 << 80))) | (exp_a_flat << 34)
                f44_eff &= ~(1 << 31)
            elif tid == 39 and step_id == 6:
                exp_b_pre = 11
                exp_sub_full = 1
                exp_b_kneg_ov = 0
                bits175_eff = (bits175_eff & ~(0x3 << 80)) | (1 << 80)
                f44_eff &= ~(1 << 31)
            elif tid == 37 and step_id == 0:
                exp_a_flat = 12
                exp_b_pre = 15
                exp_sub_full = 0
                exp_b_kneg_ov = 0
                bits175_eff = (bits175_eff & ~((0xF << 34) | (0x3 << 80) | (0x7 << 96))) | (12 << 34)
                f44_eff &= ~(1 << 31)
            elif tid == 37 and step_id == 3:
                exp_a_flat = 7
                exp_b_pre = 9
                exp_sub_full = 2
                exp_b_kneg_ov = 0
                bits175_eff = (bits175_eff & ~((0xF << 34) | (0x3 << 80))) | (7 << 34) | (2 << 80)
                f44_eff &= ~(1 << 31)
            elif tid == 39 and step_id == 8:
                exp_a_flat = 12
                exp_b_pre = 12
                exp_sub_full = 1
                exp_b_kneg_ov = 0
                bits175_eff = (bits175_eff & ~((0xF << 34) | (0x3 << 80))) | (12 << 34) | (1 << 80)
                f44_eff &= ~(1 << 31)
            elif tid == 39 and step_id == 9:
                exp_a_flat = 8
                exp_b_pre = 15
                exp_sub_full = 0
                exp_b_kneg_ov = 0
                bits175_eff = (bits175_eff & ~((0xF << 34) | (0x3 << 80))) | (8 << 34)
                f44_eff &= ~(1 << 31)

            wbe_v = (bits175_eff >> 38) & 0xF
            ea_we_v = (bits175_eff >> 43) & 0x1
            eb_we_v = (bits175_eff >> 42) & 0x1
            exp_imm18_v = (bits175_eff >> 157) & 0x3FFFF
            exp_cin_sticky_v = 1 if (exp_b_pre == 6 and exp_imm18_v == 0 and exp_sub_full == 0) else 0
            if exp_b_pre == 7:
                exp_b_pre = 6
            if exp_b_pre == 6 and exp_sub_full == 1:
                assert exp_a_flat != 5 and (wbe_v != 10 or (ea_we_v == 0 and eb_we_v == 0))
                exp_imm18_v = (-exp_imm18_v) & 0x3FFFF
                bits175_eff = (bits175_eff & ~((0x3FFFF << 157) | (0x3 << 80))) | (exp_imm18_v << 157)
                f44_eff = f44_eff & ~(1 << 31)
                exp_sub_full = 0
            cno_v = (bits175_eff >> 8) & 0x7
            beo_v = (bits175_eff >> 3) & 0x7
            ema_v = (bits175_eff >> 82) & 0xF
            if (ea_we_v or eb_we_v) and wbe_v == 9:
                assert exp_a_flat == 12 and exp_b_pre == 6 and exp_imm18_v == 0 and exp_sub_full == 0
                bits175_eff = (bits175_eff & ~((0xF << 34) | (0xF << 38))) | (11 << 34) | (14 << 38)
            elif wbe_v in (2, 3, 4) and cno_v == 0 and beo_v == 0 and ema_v != 6 and sh_diff_sel_v == 0:
                wbe_c = {2: -16383, 3: -64, 4: -77}[wbe_v]
                exp_imm18_v = wbe_c & 0x3FFFF
                bits175_eff = (bits175_eff & ~((0x3FFFF << 157) | (0xF << 34) | (0xF << 38) | (0x3 << 80))) | (exp_imm18_v << 157) | (12 << 34) | (14 << 38)
                f44_eff = f44_eff & ~(1 << 31)
                exp_b_pre = 6
                exp_b_kneg_ov = 0
                exp_sub_full = 0
            elif wbe_v == 10:
                assert cno_v == 0 and beo_v == 0 and ema_v == 0 and sh_diff_sel_v == 0
                bits175_eff = (bits175_eff & ~((0xF << 34) | (0xF << 38) | (0x3 << 80))) | (12 << 34) | (14 << 38)
                f44_eff = f44_eff & ~(1 << 31)
                exp_b_pre = 6
                exp_b_kneg_ov = 0
                exp_sub_full = 0
            elif wbe_v == 11:
                assert cno_v == 0 and beo_v == 0 and sh_diff_sel_v == 0
                mov_eaf = {0: 0, 1: 1, 2: 11, 3: 11, 4: 11}.get(imm12 & 7, 12)
                bits175_eff = (bits175_eff & ~((0x3FFFF << 157) | (0xF << 34) | (0xF << 38) | (0x3 << 80))) | (mov_eaf << 34) | (14 << 38)
                f44_eff = f44_eff & ~(1 << 31)
                exp_b_pre = 6
                exp_b_kneg_ov = 0
                exp_sub_full = 0
            elif wbe_v == 0 and (ea_we_v or eb_we_v or ema_v in (3, 4)) and cno_v in (0, 1) and beo_v == 0 and sh_diff_sel_v == 0:
                exp_a_flat = 12
                exp_b_pre = 15
                exp_b_kneg_ov = 0
                exp_sub_full = 0
                bits175_eff = (bits175_eff & ~((0xF << 34) | (0xF << 38) | (0x3 << 80))) | (12 << 34) | (14 << 38)
                f44_eff = f44_eff & ~(1 << 31)
            elif wbe_v == 8 and not (tid == 8 and step_id == 0):
                assert cno_v == 0 and beo_v == 0 and sh_diff_sel_v == 0
                exp_a_flat = 1
                exp_b_pre = 15
                exp_b_kneg_ov = 0
                exp_sub_full = 0
                bits175_eff = (bits175_eff & ~((0xF << 34) | (0xF << 38) | (0x3 << 80))) | (1 << 34) | (14 << 38)
                f44_eff = f44_eff & ~(1 << 31)

            if sh_amt_sel_v in (1, 2) and sh_diff_sel_v >= 2:
                assert ea_we_v == 0 and eb_we_v == 0 and ema_v == 0, (tid, step_id, sh_diff_sel_v)
                if sh_diff_sel_v == 2:
                    imm_sh, b_sh = 2, 1
                elif sh_diff_sel_v == 3:
                    imm_sh, b_sh = 75, 1
                elif sh_diff_sel_v == 4:
                    imm_sh, b_sh = 85, 3
                elif sh_diff_sel_v == 5:
                    imm_sh, b_sh = 23, 1
                elif sh_diff_sel_v == 6:
                    imm_sh, b_sh = 76, 7
                elif sh_diff_sel_v == 7:
                    imm_sh, b_sh = 56, 1
                else:
                    raise ValueError(f"Unexpected sh_diff_sel={sh_diff_sel_v}")
                exp_a_flat = 5
                exp_b_pre = b_sh
                exp_b_kneg_ov = 0
                exp_sub_full = 1
                exp_cin_sticky_v = 0
                bits175_eff = (bits175_eff & ~((0x3FFFF << 157) | (0xF << 34) | (0x3 << 80))) | ((imm_sh & 0x3FFFF) << 157) | (5 << 34) | (1 << 80)
                f44_eff &= ~(1 << 31)

            # alu_dyn_mode: 0=none, 1=addsub, 2=cordic_fin, 3=rnd_int_fp, 4=mul_step, 5=cordic_x, 6=cordic_y, 7=cordic_z
            if is_addsub_man_v:
                alu_dyn_mode = 1
            elif is_cordic_fin_v:
                alu_dyn_mode = 2
            elif is_rnd_int_fp_v:
                alu_dyn_mode = 3
            elif apu_grp_v == 3:   # GRP_MUL_STEP
                alu_dyn_mode = 4
            elif apu_grp_v == 9:   # GRP_CORDIC_X
                alu_dyn_mode = 5
            elif apu_grp_v == 10:  # GRP_CORDIC_Y
                alu_dyn_mode = 6
            elif apu_grp_v == 11:  # GRP_CORDIC_Z
                alu_dyn_mode = 7
            else:
                alu_dyn_mode = 0

            # Exact apu_grp_e encodings from mc68882_pkg.sv:
            # MUL_STEP=3, PH_REDUCE=6, BCD_PACK_RND=7, FMOD_STEP=8, CORDIC_X=9, CORDIC_Y=10, CORDIC_Z=11, CMP_TEST=12
            imm2 = imm12 & 0x3
            pre46 = (
                ((exp_b_pre & 0xF) << 0)
                | ((exp_b_kneg_ov & 0x1) << 4)
                | ((alu_dyn_mode & 0x7) << 5)
                | (((1 if (tid == 8 and step_id == 0 and imm2 == 0) else 0) & 0x1) << 8)
                | (((1 if (apu_grp_v == 7 and step_id == 4) else 0) & 0x1) << 9)
                | ((exp_cin_sticky_v & 0x1) << 10)
                | (((1 if step_id == 0 else 0) & 0x1) << 11)
                | (((1 if step_id == 2 else 0) & 0x1) << 12)
                | (((1 if step_id == 5 else 0) & 0x1) << 13)
                | (((1 if step_id >= 2 else 0) & 0x1) << 14)
                | (((1 if (apu_grp_v == 8 and step_id == 1) else 0) & 0x1) << 15)
                | (((1 if (apu_grp_v == 8 and step_id == 2) else 0) & 0x1) << 16)
                | (((1 if (apu_grp_v == 8 and step_id == 0) else 0) & 0x1) << 17)
                | (((1 if (apu_grp_v == 3 and step_id == 0) else 0) & 0x1) << 18)
                | (((1 if (apu_grp_v == 3 and step_id == 1) else 0) & 0x1) << 19)
                | (((1 if (is_cw_split_n_v and step_id == 1) else 0) & 0x1) << 20)
                | (((1 if (apu_grp_v == 7 and step_id == 2) else 0) & 0x1) << 21)
                | (((1 if (apu_grp_v == 7 and step_id == 3) else 0) & 0x1) << 22)
                | (((1 if (apu_grp_v == 7 and step_id == 4) else 0) & 0x1) << 23)
                | (((1 if (apu_grp_v == 10 and step_id == 1) else 0) & 0x1) << 24)
                | (0 << 25)
                | (0 << 26)
                | (((1 if ((step_id & 1) == 0) else 0) & 0x1) << 27)
                | (((1 if (apu_grp_v == 6 and imm2 == 3 and step_id == 2) else 0) & 0x1) << 28)
                | (((1 if (apu_grp_v == 6 and imm2 == 2 and step_id == 4) else 0) & 0x1) << 29)
                | (((1 if (apu_grp_v == 6 and imm2 == 3 and step_id == 1) else 0) & 0x1) << 30)
                | (((1 if apu_grp_v == 6 else 0) & 0x1) << 31)
                | (((1 if ((apu_grp_v == 6 and imm2 == 0 and step_id == 1) or hold_rb) else 0) & 0x1) << 32)
                | (((1 if ((apu_grp_v == 6 and imm2 == 1) or hold_ra) else 0) & 0x1) << 33)
                | (((1 if apu_grp_v in (9, 10) else 0) & 0x1) << 34)
                | (((1 if (apu_grp_v == 12 and step_id == 0) else 0) & 0x1) << 35)
                | (((1 if (is_bcd_pack_fin_v and step_id == 0) else 0) & 0x1) << 36)
                | (((1 if (is_cordic_init_v and step_id == 3) else 0) & 0x1) << 37)
                | (((1 if (is_load_b_mem_v and step_id == 1) else 0) & 0x1) << 38)
                | (0 << 39)
                | (((1 if apu_grp_v == 7 else 0) & 0x1) << 40)
                | (((1 if apu_grp_v == 11 else 0) & 0x1) << 41)
                | (is_fast_exp_v << 42)
                | (is_rnd_cfix_v << 43)
                | (((1 if (is_bcd_pack_fin_v and step_id == 1) else 0) & 0x1) << 44)
                | (((1 if (is_rnd_int_fp_v and ((imm12 & 1) == 1) and step_id == 0) else 0) & 0x1) << 45)
            )
            # Pre-decoded [319:288] static flags eliminating imm/sh_amt/ov_mode decoders in APU
            if mirror_rb is None:
                is_ph_m0_v = (apu_grp_v == 6 and imm2 == 0 and step_id == 1) or hold_rb
                mirror_rb_v = (
                    (not is_ph_m0_v)
                    and (b_sel == 0)
                        and (((f44_eff >> 40) & 0xF) == 0)
                        and (((f44_eff >> 21) & 0x1) == 0)
                        and (((bits175_eff >> 14) & 0x1) == 0)
                        and (((bits175_eff >> 61) & 0xF) != 3)
                        and (((bits175_eff >> 117) & 0x3) != 1)
                        and ((f44_eff & ((1 << 2) | (1 << 11))) == 0)
                        and (not (apu_grp_v == 7 and step_id in (3, 4)))
                        and (not (apu_grp_v == 10 and step_id == 1))
                )
            else:
                mirror_rb_v = bool(mirror_rb)
            if mirror_rb_v:
                f44_eff |= (1 << 7)
            is_cordic_init_v2 = (f44_eff >> 17) & 0x1
            is_cordic_init_s3_v = 1 if (is_cordic_init_v2 and step_id == 3) else 0
            is_load_imm_v = (f44_eff >> 11) & 0x1
            if is_cordic_init_v2:
                imm_idx_v = 23 if is_cordic_init_s3_v else 0
            elif is_load_imm_v or (step_id == 0):
                imm_idx_v = imm12 & 0x1F
            else:
                imm_idx_v = 0
            imm_s_base_v = 1 if imm_idx_v in (4, 9, 24) else 0
            if imm_idx_v in (0, 15, 17):
                imm_c_base_v = 1  # CLS_ZERO
            elif imm_idx_v == 7:
                imm_c_base_v = 3  # CLS_QNAN
            elif imm_idx_v in (8, 9):
                imm_c_base_v = 2  # CLS_INF
            elif imm_idx_v <= 23:
                imm_c_base_v = 0  # CLS_NORM
            else:
                imm_c_base_v = 1  # CLS_ZERO
            hi4_map = {1: 8, 2: 8, 3: 8, 4: 8, 8: 8, 9: 8, 18: 8, 19: 8, 5: 12, 6: 12, 7: 15, 14: 10, 23: 2}
            imm_m_base_v = ((1 if imm_idx_v == 7 else 0) << 4) | hi4_map.get(imm_idx_v, 0)
            if imm_ov == 1:
                imm_s_base_v = 0; imm_c_base_v = 1; imm_m_base_v = 0
            elif imm_ov == 2:
                imm_s_base_v = 0; imm_c_base_v = 0; imm_m_base_v = 8

            sh_amt_k3_v = 0
            if sh_amt_sel_v == 0:
                sh_amt_mode_v = 1
            elif sh_amt_sel_v in (1, 2):
                sh_amt_mode_v = 2 if sh_diff_sel_v in (0, 1) else 3
            elif sh_amt_sel_v == 3:
                sh_amt_mode_v = 0; sh_amt_k3_v = 1
            elif sh_amt_sel_v == 4:
                sh_amt_mode_v = 0; sh_amt_k3_v = 2
            elif sh_amt_sel_v == 5:
                sh_amt_mode_v = 0; sh_amt_k3_v = 4
            elif sh_amt_sel_v == 6:
                sh_amt_mode_v = 4
            elif sh_amt_sel_v == 8:
                sh_amt_mode_v = 5
            elif sh_amt_sel_v == 10:
                sh_amt_mode_v = 6
            else:
                sh_amt_mode_v = 7

            ext32 = (
                (0 << 6)
                | ((1 if (is_rnd_int_fp_v and step_id == 0) else 0) << 7)
                | ((imm_s_base_v & 0x1) << 8)
                | ((imm_c_base_v & 0x7) << 9)
                | ((imm_m_base_v & 0x1F) << 12)
                | ((sh_amt_k3_v & 0x7) << 17)
                | ((sh_amt_mode_v & 0x7) << 20)
                | ((1 if (aop == APU_OPS["PACK_SD_1"]) else 0) << 23)
                | ((1 if (aop == APU_OPS["PACK_SD_2"]) else 0) << 24)
                | ((1 if (exp_op == EXP_OPS["BCD_FIN_STEP"]) else 0) << 25)
                | ((1 if (aop == APU_OPS["SQRT_INIT"] and step_id == 0) else 0) << 26)
            )
            return (ext32 << 288) | (pre46 << 242) | top13 | chdr | ((bits175_eff & ((1 << 175) - 1)) << 48) | ((step_id & 0xF) << 44) | f44_eff

        if len(slots) == 1 and ent["s0_cov"] != 8 and tid != 5:
            urom[base_pc] = mk_uword(c_seq, c_cond, c_upc, exp_op, c_flg)
            ctrl[base_pc] = mk_ctrl(ent["s0_bits175"], 0, is_exit=True)
            continue

        cur_tail_pc: Optional[int] = None

        def get_tail_pc() -> int:
            nonlocal cur_tail_pc, tail_pc
            if cur_tail_pc is None:
                cur_tail_pc = tail_pc
                if c_seq == SEQ_OPS["BR"]:
                    assert tail_pc + 2 <= UROM_DEPTH
                    urom[tail_pc] = mk_uword(SEQ_OPS["BR"], c_cond, c_upc, 0, c_flg, aop=0, rop=0)
                    ctrl[tail_pc] = mk_ctrl(nop_bits175, 0, f44=0, chdr=0, is_exit=True, aop=0)
                    urom[tail_pc + 1] = mk_uword(SEQ_OPS["JMP"], 0, pc_after, 0, 0, aop=0, rop=0)
                    ctrl[tail_pc + 1] = mk_ctrl(nop_bits175, 0, f44=0, chdr=0, is_exit=False, aop=0)
                    tail_pc += 2
                else:
                    assert tail_pc + 1 <= UROM_DEPTH
                    t_seq = SEQ_OPS["JMP"] if c_seq == SEQ_OPS["NEXT"] else c_seq
                    t_upc = pc_after if c_seq == SEQ_OPS["NEXT"] else c_upc
                    assert c_seq not in (SEQ_OPS["CALL"], SEQ_OPS["LOOP"])
                    urom[tail_pc] = mk_uword(t_seq, c_cond, t_upc, 0, c_flg, aop=0, rop=0)
                    ctrl[tail_pc] = mk_ctrl(nop_bits175, 0, f44=0, chdr=0, is_exit=True, aop=0)
                    tail_pc += 1
            return cur_tail_pc

        def step_info(st_v):
            if st_v == 0:
                return ent["s0_bits175"], ent["s0_cond_chk"], ent["s0_nxt_mode"], ent["s0_nxt_def"], exp_op
            b175, cchk_v, sm_v, sd_v = sub_decoded[(tid << 4) | st_v]
            if tid in (6, 7, 13, 44, 45) or (tid == 36 and st_v == 3):
                b175 = (b175 & ((1 << 157) - 1)) | (ent["s0_bits175"] & (((1 << 18) - 1) << 157))
            if tid == 25 and st_v == 1:
                b175 = (b175 & ~(0x7 << 22)) | (ent["s0_bits175"] & (0x7 << 22))
            return b175, cchk_v, sm_v, sd_v, 0

        def exit_tgt():
            if c_seq == SEQ_OPS["NEXT"] and c_flg == 0:
                return pc_after
            return get_tail_pc()

        def alloc_t(n):
            nonlocal tail_pc
            p = tail_pc
            tail_pc += n
            assert tail_pc <= UROM_DEPTH, f"uROM overflow: {tail_pc} > {UROM_DEPTH}"
            return p

        def emit_br(p, csel, tgt, imm_v=0, chk_v=0, keep_f44=False, mirror_rb=None):
            b = patch175(nop_bits175, chk=chk_v)
            f44b = (flags44_base & ((0xF << 40) | (1 << 21) | (1 << 9))) if keep_f44 else 0
            hra = keep_f44 and (not ent["has_asel"])
            hrb = keep_f44 and (not ent["has_bsel"]) and (((flags44_base >> 40) & 0xF) == 0) and (not bool(mirror_rb))
            urom[p] = mk_uword(SEQ_OPS["BR"], csel, tgt, 0, 0, aop=0, rop=0, imm=imm_v)
            ctrl[p] = mk_ctrl(b, 0, f44=f44b, chdr=0, is_exit=False, aop=0, hold_ra=hra, hold_rb=hrb, mirror_rb=mirror_rb)

        def emit_jmp(p, tgt, keep_f44=False, b_ov=None, mirror_rb=None):
            f44b = (flags44_base & ((0xF << 40) | (1 << 21) | (1 << 9))) if keep_f44 else 0
            hra = keep_f44 and (not ent["has_asel"])
            hrb = keep_f44 and (not ent["has_bsel"]) and (((flags44_base >> 40) & 0xF) == 0) and (not bool(mirror_rb))
            urom[p] = mk_uword(SEQ_OPS["JMP"], 0, tgt, 0, 0, aop=0, rop=0, imm=0)
            ctrl[p] = mk_ctrl(b_ov if b_ov is not None else nop_bits175, 0, f44=f44b, chdr=0, is_exit=False, aop=0, hold_ra=hra, hold_rb=hrb, mirror_rb=mirror_rb)

        def emit_op(p, st_v, b175, eop_v, seq_v, csel_v=0, tgt_v=0, imm_ov_v=0, keep_f44=False, mirror_rb=None, imm_v=None):
            hra = keep_f44 and (not ent["has_asel"])
            hrb = keep_f44 and (not ent["has_bsel"]) and (((flags44_base >> 40) & 0xF) == 0) and (not bool(mirror_rb))
            urom[p] = mk_uword(seq_v, csel_v, tgt_v, eop_v, 0, imm=(imm12 if imm_v is None else imm_v))
            ctrl[p] = mk_ctrl(b175, st_v, is_exit=False, imm_ov=imm_ov_v, hold_ra=hra, hold_rb=hrb, mirror_rb=mirror_rb)

        s0_cov = ent["s0_cov"]

        if tid == 9:  # FSCALE
            b0, _, _, _, e0 = step_info(0)
            b1, _, _, _, e1 = step_info(1)
            if (imm12 & 3) != 0:
                p = alloc_t(2)
                emit_jmp(base_pc, p)
                emit_br(p, 3, exit_tgt())
                emit_op(p + 1, 0, b0, e0, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            else:
                p = alloc_t(1)
                emit_op(base_pc, 0, patch175(b0, wea=0, wes=0), e0, SEQ_OPS["BR"], csel_v=25, tgt_v=exit_tgt())
                emit_op(base_pc + 1, 1, b1, e1, SEQ_OPS["JMP"], tgt_v=p)
                emit_op(p, 0, patch175(b0, wea=1, wes=13, wm=0, shr=0, sas=0, sds=0, beo=0), e0, SEQ_OPS["JMP"], tgt_v=exit_tgt(), imm_ov_v=1)
            continue

        if s0_cov in (32, 34, 5, 8) and len(slots) == 1:
            b0, _, _, _, e0 = step_info(0)
            if s0_cov == 32:  # FSCALE imm!=0
                p = alloc_t(2)
                emit_jmp(base_pc, p)
                emit_br(p, 3, exit_tgt())
                emit_op(p + 1, 0, b0, e0, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            elif s0_cov == 34:  # PACK_EXP_N
                p = alloc_t(3)
                emit_jmp(base_pc, p)
                emit_br(p, 32 + 14, p + 2, chk_v=14)
                emit_op(p + 1, 0, b0, e0, SEQ_OPS["JMP"], tgt_v=exit_tgt())
                b0_z = patch175(b0, wm=0, wea=1, wes=0)
                emit_op(p + 2, 0, b0_z, e0, SEQ_OPS["JMP"], tgt_v=exit_tgt(), imm_ov_v=1)
            elif s0_cov == 5:  # LOAD_A_FMOVECR
                p = alloc_t(3)
                emit_jmp(base_pc, p, keep_f44=True, mirror_rb=True)
                emit_br(p, 29, p + 2, chk_v=30, keep_f44=True, mirror_rb=True)
                emit_op(p + 1, 0, b0, e0, SEQ_OPS["JMP"], tgt_v=exit_tgt())
                b0_z = patch175(b0, wm=0, wes=0)
                emit_op(p + 2, 0, b0_z, e0, SEQ_OPS["JMP"], tgt_v=exit_tgt(), imm_ov_v=1)
            else:  # s0_cov == 8: LOAD_B_POW10_LO
                p = alloc_t(2)
                emit_jmp(base_pc, p, keep_f44=True)
                emit_br(p, 32 + 31, exit_tgt(), chk_v=31, keep_f44=True)
                emit_op(p + 1, 0, b0, e0, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            continue

        if s0_cov == 43:  # TRIG_QUAD
            b0, _, _, _, e0 = step_info(0)
            b1, _, _, _, e1 = step_info(1)
            b2, _, _, _, e2 = step_info(2)
            p = alloc_t(3)
            emit_jmp(base_pc, p)
            emit_br(p, 32 + 27, p + 2, chk_v=27)                      # !(quad==1||3) -> s0_noswap
            emit_op(p + 1, 0, b0, e0, SEQ_OPS["JMP"], tgt_v=base_pc + 1)
            emit_op(p + 2, 0, patch175(b0, wrf=0, wea=0, wm=0, wmp=0), e0, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            emit_op(base_pc + 1, 1, b1, e1, SEQ_OPS["NEXT"])
            emit_op(base_pc + 2, 2, b2, e2, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            continue

        if tid in (3, 4):  # LOAD_A_RA / LOAD_B_RA / LOAD_B_RB
            b0, _, _, _, e0 = step_info(0)
            b1, _, _, _, e1 = step_info(1)
            mir_a = (tid == 3) or ((flags44_base & (1 << 21)) == 0)
            p = alloc_t(8 if tid == 3 else 6)
            emit_jmp(base_pc, p, keep_f44=True, mirror_rb=mir_a)
            emit_br(p, 17, p + 3, imm_v=12, keep_f44=True, mirror_rb=mir_a)        # ld_e15 == 7FFF -> inf
            emit_br(p + 1, 32 + 3, p + 4, chk_v=3, keep_f44=True, mirror_rb=mir_a) # !ld_m64_nz -> zero
            emit_op(p + 2, 0, b0, e0, SEQ_OPS["JMP"], tgt_v=p + 5, keep_f44=True, mirror_rb=mir_a)
            if tid == 3:
                emit_op(p + 3, 0, patch175(b0, wes=2, wm=2), e0, SEQ_OPS["JMP"], tgt_v=p + 6, keep_f44=True, mirror_rb=True)
                emit_op(p + 4, 0, patch175(b0, wes=0, wm=0), e0, SEQ_OPS["JMP"], tgt_v=p + 7, imm_ov_v=1, keep_f44=True, mirror_rb=True)
                emit_op(p + 5, 1, b1, e1, SEQ_OPS["JMP"], tgt_v=exit_tgt())
                emit_op(p + 6, 0, patch175(b0, wa=1, wrf=0, wes=2, wm=2), e0, SEQ_OPS["JMP"], tgt_v=exit_tgt(), keep_f44=True, mirror_rb=False)
                emit_op(p + 7, 0, patch175(b0, wa=1, wrf=0, wes=0, wm=0), e0, SEQ_OPS["JMP"], tgt_v=exit_tgt(), imm_ov_v=1, keep_f44=True, mirror_rb=False)
            else:
                emit_op(p + 3, 0, patch175(b0, wes=2, wm=2), e0, SEQ_OPS["JMP"], tgt_v=exit_tgt(), keep_f44=True, mirror_rb=False)
                emit_op(p + 4, 0, patch175(b0, wes=0, wm=0), e0, SEQ_OPS["JMP"], tgt_v=exit_tgt(), imm_ov_v=1, keep_f44=True, mirror_rb=False)
                emit_op(p + 5, 1, b1, e1, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            continue

        if tid == 5:  # LOAD_B_MEM
            b0, c0, _, _, e0 = step_info(0)
            b1, c1, _, _, e1 = step_info(1)
            b2, _, _, _, e2 = step_info(2)
            b3, _, _, _, e3 = step_info(3)
            p = alloc_t(12)
            emit_jmp(base_pc, p)
            emit_br(p, 32 + 7, p + 11, chk_v=7)                       # PACKED/PACKDY -> p+11 (set aux_flag, no reg/exp wb)
            emit_br(p + 1, 17, p + 9, imm_v=13)                      # != NORM -> p+9 (s0_spec)
            emit_op(p + 2, 0, b0, e0, SEQ_OPS["BR"], csel_v=32 + c0, tgt_v=exit_tgt())  # s0_norm -> fall to p+3
            emit_br(p + 3, 17, p + 5, imm_v=31)                      # !neg_int -> p+5 (b1)
            emit_op(p + 4, 3, b3, e3, SEQ_OPS["JMP"], tgt_v=p + 5)   # 0 - B -> B -> p+5 (b1)
            emit_op(p + 5, 1, b1, e1, SEQ_OPS["BR"], csel_v=32 + c1, tgt_v=exit_tgt())  # s1 -> fall to p+6
            emit_br(p + 6, 29, p + 8, chk_v=28)                      # lzc >= 76 -> s2_z
            emit_op(p + 7, 2, b2, e2, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            emit_op(p + 8, 2, patch175(b2, wm=0), e2, SEQ_OPS["JMP"], tgt_v=exit_tgt(), imm_ov_v=1)
            emit_op(p + 9, 0, patch175(b0, wes=0), e0, SEQ_OPS["BR"], csel_v=20, tgt_v=p + 5)
            emit_jmp(p + 10, exit_tgt(), keep_f44=True)
            emit_op(p + 11, 0, patch175(b0, wrf=0, web=0), e0, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            continue

        if tid == 8 and s0_cov == 10:  # ALIGN_AB imm=0
            b0, _, _, _, e0 = step_info(0)
            b1, _, _, _, e1 = step_info(1)
            b2, _, _, _, e2 = step_info(2)
            b3, _, _, _, e3 = step_info(3)
            emit_op(base_pc + 0, 0, b0, e0, SEQ_OPS["BR"], csel_v=24, tgt_v=base_pc + 3)
            emit_op(base_pc + 1, 1, b1, e1, SEQ_OPS["NEXT"])
            emit_op(base_pc + 2, 2, b2, e2, SEQ_OPS["NEXT"])
            emit_op(base_pc + 3, 3, b3, e3, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            continue

        if tid == 10 and (imm12 & 3) == 0:  # ADDSUB_MAN imm=0
            b0, c0, _, _, e0 = step_info(0)
            b1, _, _, _, e1 = step_info(1)
            p = alloc_t(5)
            emit_op(base_pc, 0, b0, e0, SEQ_OPS["BR"], csel_v=32 + c0, tgt_v=exit_tgt())
            emit_jmp(base_pc + 1, p)
            emit_br(p, 17, p + 3, imm_v=14)                         # rem_hi_q -> s1_remhi
            emit_br(p + 1, 29, p + 4, chk_v=19)                     # !manta_zero_w -> s1_else
            emit_op(p + 2, 1, patch175(b1, wa=1, wea=1, wes=14, we1=0, we2=8, wm=0), e1, SEQ_OPS["JMP"], tgt_v=exit_tgt(), imm_ov_v=2)
            emit_op(p + 3, 1, patch175(b1, wa=1, wea=1, wes=14, we1=0, we2=4, wm=3, sh_msb_ov_sel=5), e1, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            emit_op(p + 4, 1, patch175(b1, wa=0, wea=0, wes=0, wm=0), e1, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            continue

        if tid == 19:  # DIV_FIN
            b0, _, _, _, e0 = step_info(0)
            b1, _, _, _, e1 = step_info(1)
            p = alloc_t(7)
            emit_jmp(base_pc, p)
            emit_br(p, 29, p + 2, chk_v=12)                         # !c75_q -> s0 (W-B) + s1
            emit_op(p + 1, 0, patch175(b0, wa=0, wrf=0, wm=0, wea=0), e0, SEQ_OPS["JMP"], tgt_v=p + 6)
            emit_op(p + 2, 0, patch175(b0, wa=0), e0, SEQ_OPS["NEXT"])
            emit_br(p + 3, 17, p + 5, imm_v=27)                     # div_ge_q -> s1_ge1
            emit_op(p + 4, 1, patch175(b1, rp=2, wmf0=1, wmfp=1), e1, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            emit_op(p + 5, 1, patch175(b1, rp=2, wmf0=0, wmfp=1), e1, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            emit_op(p + 6, 1, patch175(b1, rp=2, wmp=1, wmm=0, wmfp=0, wea=0, wa=1, wm=5), e1, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            continue

        if tid == 16:  # MUL_FIN
            b0, _, _, _, e0 = step_info(0)
            b1, _, _, _, e1 = step_info(1)
            b2, _, _, _, e2 = step_info(2)
            exact = (imm12 & 1) != 0
            p = alloc_t(8 if exact else 3)
            emit_jmp(base_pc, p)
            emit_br(p, 29, p + (3 if exact else 2), chk_v=12)      # !c75_q -> s0_c0
            if not exact:
                emit_op(p + 1, 0, patch175(b0, wmm=0, wea=1, wes=14, we1=0, we2=4, wm=5, wmp=1), e0, SEQ_OPS["JMP"], tgt_v=exit_tgt())
                emit_op(p + 2, 0, patch175(b0, wmm=1, wea=0, wm=5, wmp=1, wmfp=1), e0, SEQ_OPS["JMP"], tgt_v=exit_tgt())
                continue
            emit_op(p + 1, 0, patch175(b0, wmm=0, wea=1, wes=14, we1=0, we2=4, wm=5, wmp=1), e0, SEQ_OPS["NEXT"])
            emit_op(p + 2, 1, patch175(b1, wmm=0, wmp=0, wmfp=0), e1, SEQ_OPS["JMP"], tgt_v=p + 5)
            emit_op(p + 3, 0, patch175(b0, wmm=1, wea=0, wm=5, wmp=1, wmfp=1), e0, SEQ_OPS["NEXT"])
            emit_op(p + 4, 1, patch175(b1, wmm=2, wmp=0, wmfp=0), e1, SEQ_OPS["NEXT"])
            emit_br(p + 5, 29, p + 7, chk_v=28)                     # lzc >= 76 -> s2_z
            emit_op(p + 6, 2, b2, e2, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            emit_op(p + 7, 2, patch175(b2, wm=0), e2, SEQ_OPS["JMP"], tgt_v=exit_tgt(), imm_ov_v=1)
            continue

        if tid == 32:  # CW_SPLIT_N (imm=0 and imm!=0)
            b0, c0, _, _, e0 = step_info(0)
            b1, _, _, _, e1 = step_info(1)
            b2, _, _, _, e2 = step_info(2)
            b3, _, _, _, e3 = step_info(3)
            if s0_cov == 33:  # imm=0
                p = alloc_t(10)
                emit_jmp(base_pc, p)
                emit_br(p, 17, p + 8, imm_v=26)                     # ZERO || lt_m1 -> s0_z0
                emit_br(p + 1, 30, p + 6)                           # eq_m1 -> eqm1_chk
                emit_op(p + 2, 0, b0, e0, SEQ_OPS["NEXT"])          # s0_norm
                emit_op(p + 3, 1, b1, e1, SEQ_OPS["NEXT"])
                emit_op(p + 4, 2, b2, e2, SEQ_OPS["JMP"], tgt_v=p + 9)
                # p+5 is s3_chk (need 3 slots: chk, s3_n, s3_z), wait allocate 12!
                # Let's cleanly put p+5..p+11: reallocate cleanly
                tail_pc = p  # rewind and alloc_t(12)
                p = alloc_t(12)
                emit_br(p, 17, p + 8, imm_v=26)
                emit_br(p + 1, 30, p + 6)
                emit_op(p + 2, 0, b0, e0, SEQ_OPS["NEXT"])
                emit_op(p + 3, 1, b1, e1, SEQ_OPS["NEXT"])
                emit_op(p + 4, 2, b2, e2, SEQ_OPS["JMP"], tgt_v=p + 9)
                # skip p+5 unused? No, put eqm1 at p+5!
                emit_br(p + 1, 30, p + 5)
                emit_br(p + 5, 31, p + 7)                           # manta_nz_lo75 -> s0_one
                emit_op(p + 6, 0, patch175(b0, wa=1, wm=0, shr=0, sas=0, sds=0, wea=1, wes=0), e0, SEQ_OPS["JMP"], tgt_v=exit_tgt(), imm_ov_v=1)
                emit_op(p + 7, 0, patch175(b0, wa=1, wm=0, shr=0, sas=0, sds=0, wea=1, wes=0), e0, SEQ_OPS["JMP"], tgt_v=exit_tgt(), imm_ov_v=2)
                emit_br(p + 8, 29, p + 10, chk_v=28)                # lzc >= 76 -> s3_z
                # fix targets: p->p+6, p+4->p+8, p+5->p+7/p+6
                emit_br(p, 17, p + 6, imm_v=26)
                emit_op(p + 4, 2, b2, e2, SEQ_OPS["JMP"], tgt_v=p + 8)
                emit_op(p + 9, 3, b3, e3, SEQ_OPS["JMP"], tgt_v=exit_tgt())
                emit_op(p + 10, 3, patch175(b3, wm=0, wes=0), e3, SEQ_OPS["JMP"], tgt_v=exit_tgt(), imm_ov_v=1)
                tail_pc = p + 11
            else:
                p = alloc_t(3)
                emit_op(base_pc, 0, b0, e0, SEQ_OPS["BR"], csel_v=32 + c0, tgt_v=exit_tgt())
                emit_op(base_pc + 1, 1, b1, e1, SEQ_OPS["NEXT"])
                emit_op(base_pc + 2, 2, b2, e2, SEQ_OPS["NEXT"])
                emit_jmp(base_pc + 3, p)
                emit_br(p, 29, p + 2, chk_v=28)
                emit_op(p + 1, 3, b3, e3, SEQ_OPS["JMP"], tgt_v=exit_tgt())
                emit_op(p + 2, 3, patch175(b3, wm=0, wes=0), e3, SEQ_OPS["JMP"], tgt_v=exit_tgt(), imm_ov_v=1)
            continue

        if tid in (11, 12, 13, 30, 31):  # single tail cov=4 or cov=26
            chk_id = 29 if tid == 30 else 28
            last_i = len(slots) - 1
            for i, st in enumerate(slots):
                my_pc = base_pc + i
                b_i, c_i, sm_i, sd_i, e_i = step_info(st)
                if i < last_i:
                    if sm_i == 0:
                        tgt = step_to_pc[sd_i]
                        emit_op(my_pc, st, b_i, e_i, SEQ_OPS["NEXT"] if tgt == my_pc + 1 else SEQ_OPS["JMP"], tgt_v=tgt)
                    elif sm_i == 1:
                        emit_op(my_pc, st, b_i, e_i, SEQ_OPS["BR"], csel_v=32 + c_i, tgt_v=exit_tgt())
                    elif sm_i == 11:
                        emit_op(my_pc, st, b_i, e_i, SEQ_OPS["BR"], csel_v=25, tgt_v=exit_tgt())
                    elif sm_i == 12:
                        tgt_e = exit_tgt() if (tid == 26) else step_to_pc[3]
                        emit_op(my_pc, st, b_i, e_i, SEQ_OPS["BR"], csel_v=27, tgt_v=tgt_e)
                    else:
                        raise ValueError(f"Unhandled sm={sm_i} in tid={tid}")
                else:
                    p = alloc_t(3)
                    emit_jmp(my_pc, p)
                    emit_br(p, 29, p + 2, chk_v=chk_id)
                    emit_op(p + 1, st, b_i, e_i, SEQ_OPS["JMP"], tgt_v=exit_tgt())
                    emit_op(p + 2, st, patch175(b_i, wm=0, wes=0), e_i, SEQ_OPS["JMP"], tgt_v=exit_tgt(), imm_ov_v=1)
            continue

        if tid == 25:  # FREM_ADJ
            # s0..s3 normal; s4 branches on manta_zero_w; s5 normal
            b4, c4, _, _, e4 = step_info(4)
            p = alloc_t(3)
            for i in range(4):
                st = slots[i]
                my_pc = base_pc + i
                b_i, c_i, sm_i, sd_i, e_i = step_info(st)
                if sm_i == 0:
                    emit_op(my_pc, st, b_i, e_i, SEQ_OPS["NEXT"] if i < 3 else SEQ_OPS["JMP"], tgt_v=(0 if i < 3 else p))
                elif sm_i == 1:
                    emit_op(my_pc, st, b_i, e_i, SEQ_OPS["BR"], csel_v=32 + c_i, tgt_v=exit_tgt())
                elif sm_i == 12:
                    emit_op(my_pc, st, b_i, e_i, SEQ_OPS["BR"], csel_v=27, tgt_v=step_to_pc[3])
            emit_jmp(base_pc + 4, p)  # unused slot 4 points to p just in case
            emit_br(p, 29, p + 2, chk_v=19)                         # !manta_zero -> s4_nz
            emit_op(p + 1, 4, patch175(b4, wes=0), e4, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            emit_op(p + 2, 4, patch175(b4, wes=8), e4, SEQ_OPS["JMP"], tgt_v=step_to_pc[5])
            b5, _, _, _, e5 = step_info(5)
            emit_op(base_pc + 5, 5, b5, e5, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            continue

        if tid == 37:  # BCD_UNPACK_INIT
            b0, _, _, _, e0 = step_info(0)
            b1, _, _, _, e1 = step_info(1)
            b2, _, _, _, e2 = step_info(2)
            b3, _, _, _, e3 = step_info(3)
            p = alloc_t(7)
            emit_jmp(base_pc, p)
            emit_br(p, 17, p + 4, imm_v=23)                         # bcd_unp_nan -> nan_chk
            emit_br(p + 1, 17, p + 3, imm_v=24)                     # bcd_unp_zero -> s0_zero
            emit_op(p + 2, 0, b0, e0, SEQ_OPS["JMP"], tgt_v=base_pc + 1)
            emit_op(p + 3, 0, patch175(b0, wra=1, wm=0, web=1, wes=0, beo=0), e0, SEQ_OPS["JMP"], tgt_v=base_pc + 1, imm_ov_v=1)
            emit_br(p + 4, 17, p + 6, imm_v=24)                     # nan && zero -> s0_nan_inf
            emit_op(p + 5, 0, patch175(b0, wra=1), e0, SEQ_OPS["JMP"], tgt_v=base_pc + 1)
            emit_op(p + 6, 0, patch175(b0, wra=1, wm=0), e0, SEQ_OPS["JMP"], tgt_v=base_pc + 1, imm_ov_v=2)
            emit_op(base_pc + 1, 1, b1, e1, SEQ_OPS["NEXT"])
            emit_op(base_pc + 2, 2, b2, e2, SEQ_OPS["NEXT"])
            emit_op(base_pc + 3, 3, b3, e3, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            continue

        if tid == 40:  # BCD_PACK_CHECK
            b0, _, _, _, e0 = step_info(0)
            b1, c1, _, _, e1 = step_info(1)
            b2, _, _, _, e2 = step_info(2)
            p = alloc_t(3)
            emit_jmp(base_pc, p)
            emit_br(p, 32 + 24, p + 2, chk_v=24)                    # !cond24 -> s0_nowr + exit!
            emit_op(p + 1, 0, patch175(b0, cno=0), e0, SEQ_OPS["JMP"], tgt_v=base_pc + 1)
            emit_op(p + 2, 0, patch175(b0, wrf=0, wm=0, shr=0, sas=0, sds=0), e0, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            emit_op(base_pc + 1, 1, b1, e1, SEQ_OPS["BR"], csel_v=32 + c1, tgt_v=exit_tgt())
            emit_op(base_pc + 2, 2, b2, e2, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            continue

        if tid == 41:  # BCD_PACK_ROUND
            b0, _, _, _, e0 = step_info(0)
            b1, _, _, _, e1 = step_info(1)
            p = alloc_t(3)
            emit_op(base_pc, 0, b0, e0, SEQ_OPS["NEXT"])
            emit_jmp(base_pc + 1, p)
            emit_br(p, 17, p + 2, imm_v=14)                         # rem_hi_q -> s1_hi
            emit_op(p + 1, 1, patch175(b1, wa=0, wea=0, wes=0), e1, SEQ_OPS["JMP"], tgt_v=base_pc + 2)
            emit_op(p + 2, 1, patch175(b1, wa=1, wea=1, wes=14, we1=0, we2=4, wm=3, sh_msb_ov_sel=5, wmask=1), e1, SEQ_OPS["JMP"], tgt_v=base_pc + 2)
            for i in range(2, len(slots)):
                st = slots[i]
                my_pc = base_pc + i
                b_i, c_i, sm_i, sd_i, e_i = step_info(st)
                if sm_i == 0:
                    if sd_i == 0:
                        emit_op(my_pc, st, b_i, e_i, SEQ_OPS["JMP"], tgt_v=exit_tgt())
                    else:
                        emit_op(my_pc, st, b_i, e_i, SEQ_OPS["NEXT"])
                elif sm_i == 7:
                    emit_op(my_pc, st, b_i, e_i, SEQ_OPS["BR"], csel_v=23, tgt_v=step_to_pc[6])
                elif sm_i == 9:
                    emit_op(my_pc, st, b_i, e_i, SEQ_OPS["BR"], csel_v=22, tgt_v=step_to_pc[6])
                else:
                    raise ValueError(f"Unhandled sm_i={sm_i} in tid=41 st={st}")
            continue

        if tid in (1, 47):  # ROUND_FP / ROUND_MEM_FP / BCD_UNPACK_ROUND
            b0, _, _, _, e0 = step_info(0)
            b1, _, _, _, e1 = step_info(1)
            b2, _, _, _, e2 = step_info(2)
            b3, _, _, _, e3 = step_info(3)
            b4, _, _, _, e4 = step_info(4)
            b5, _, _, _, e5 = step_info(5)
            b6, _, _, _, e6 = step_info(6)
            b7, _, _, _, e7 = step_info(7)
            p = alloc_t(3)
            emit_op(base_pc + 0, 6, b6, e6, SEQ_OPS["BR"], csel_v=17, tgt_v=p + 0, imm_v=16)
            emit_br(base_pc + 1, 2, base_pc + 3)
            emit_op(base_pc + 2, 0, b0, e0, SEQ_OPS["NEXT"])
            emit_op(base_pc + 3, 1, b1, e1, SEQ_OPS["JMP"], tgt_v=p + 1)
            emit_op(base_pc + 4, 2, b2, e2, SEQ_OPS["BR"], csel_v=17, tgt_v=exit_tgt(), imm_v=18)
            emit_op(base_pc + 5, 3, b3, e3, SEQ_OPS["NEXT"])
            emit_op(base_pc + 6, 4, b4, e4, SEQ_OPS["NEXT"])
            emit_op(base_pc + 7, 5, b5, e5, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            emit_op(p + 0, 0, b0, e0, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            emit_br(p + 1, 17, base_pc + 4, imm_v=17)
            emit_op(p + 2, 7, b7, e7, SEQ_OPS["JMP"], tgt_v=base_pc + 4)
            continue

        if tid == 34:  # PH_REDUCE_1
            b0, _, _, _, e0 = step_info(0)
            b6, _, _, _, e6 = step_info(6)
            b7, _, _, _, e7 = step_info(7)
            b9, _, _, _, e9 = step_info(9)
            b10, _, _, _, e10 = step_info(10)
            p = alloc_t(47)
            rem_chk = p + 15
            st1_disp = p + 17
            st6_pc = p + 28
            st9_p = p + 30
            st10_p = p + 38
            # the constants are read on port B only: C_TWO_PI_LO, port A's address, goes there now
            emit_jmp(base_pc, p, keep_f44=True, mirror_rb=True, b_ov=patch175(b0, wa=0, wrf=0, wm=0, wea=0, web=0, rp=0, rq=0, mlo=4))
            emit_br(p + 0, 17, p + 8, imm_v=20, keep_f44=True)                     # ph_aux[9:8]==3 (oob) -> s0_oob
            emit_br(p + 1, 17, p + 5, imm_v=15, keep_f44=True)                     # ph_aux[7] (neg) -> neg_chk
            emit_br(p + 2, 17, p + 9, imm_v=21, keep_f44=True)                     # !neg, z2 -> s0_z2
            emit_br(p + 3, 17, p + 10, imm_v=19, keep_f44=True)                    # !neg, z1 -> s0_z1
            emit_jmp(p + 4, p + 11, keep_f44=True)                                 # !neg, z0 -> s0_z0
            emit_br(p + 5, 17, p + 12, imm_v=21, keep_f44=True)                    # neg, z2 -> s0_nz2
            emit_br(p + 6, 17, p + 13, imm_v=19, keep_f44=True)                    # neg, z1 -> s0_nz1
            emit_jmp(p + 7, p + 11, keep_f44=True)                                 # neg, z0 -> s0_z0
            emit_op(p + 8, 0, patch175(b0, wra=1, wm=0, mlo=0), e0, SEQ_OPS["JMP"], tgt_v=p + 14, imm_ov_v=1)
            emit_op(p + 9, 0, patch175(b0, wra=3, wm=0, mlo=0), e0, SEQ_OPS["JMP"], tgt_v=p + 14, imm_ov_v=1)
            emit_op(p + 10, 0, patch175(b0, wra=1, wm=5, wmp=1, mlo=0), e0, SEQ_OPS["JMP"], tgt_v=p + 14)
            emit_op(p + 11, 0, patch175(b0, wra=3, wm=2, mlo=0), e0, SEQ_OPS["JMP"], tgt_v=p + 14)
            emit_op(p + 12, 0, patch175(b0, wra=3, wm=5, wmp=0, mlo=0), e0, SEQ_OPS["JMP"], tgt_v=p + 14)
            emit_op(p + 13, 0, patch175(b0, wra=3, wm=5, wmp=1, mlo=0), e0, SEQ_OPS["JMP"], tgt_v=p + 14)
            emit_br(p + 14, 17, st9_p, imm_v=28, keep_f44=True)                    # ph_aux[9:8]!=0 (zone!=0) -> st9_p
            emit_br(rem_chk, 17, st1_disp, imm_v=30, keep_f44=True)                # ph_aux[6:0] != 0 -> st1_disp
            emit_jmp(p + 16, st6_pc, keep_f44=True)
            emit_br(st1_disp, 17, p + 23, imm_v=15, keep_f44=True)                 # ph_aux[7] -> swap
            for idx_s, st_s in enumerate((1, 2, 3, 4, 5)):
                bs, _, _, _, es = step_info(st_s)
                emit_op(p + 18 + idx_s, st_s, bs, es, SEQ_OPS["JMP"] if idx_s == 4 else SEQ_OPS["NEXT"], tgt_v=st6_pc)
                rp_s = (bs >> 72) & 7; rq_s = (bs >> 69) & 7; wra_s = (bs >> 44) & 7; shr_s = (bs >> 29) & 1
                sw = lambda r: (3 if r == 1 else (1 if r == 3 else r))
                bs_sw = patch175(bs, rp=sw(rp_s), rq=sw(rq_s), wra=sw(wra_s), shr=1 - shr_s)
                emit_op(p + 23 + idx_s, st_s, bs_sw, es, SEQ_OPS["NEXT"])
            emit_op(st6_pc, 6, b6, e6, SEQ_OPS["NEXT"])
            emit_op(st6_pc + 1, 7, b7, e7, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            emit_br(st9_p + 0, 17, st9_p + 5, imm_v=20, keep_f44=True)             # z==3 -> C=0
            emit_br(st9_p + 1, 17, st9_p + 4, imm_v=21, keep_f44=True)             # z==2 -> z2_sw
            emit_br(st9_p + 2, 17, st9_p + 6, imm_v=15, keep_f44=True)             # sw -> C=B
            emit_op(st9_p + 3, 9, patch175(b9, wra=2, wm=2), e9, SEQ_OPS["JMP"], tgt_v=st10_p)
            emit_br(st9_p + 4, 17, st9_p + 7, imm_v=15, keep_f44=True)             # z2 && sw -> B=0, else -> C=0
            emit_op(st9_p + 5, 9, patch175(b9, wra=2, wm=0), e9, SEQ_OPS["JMP"], tgt_v=st10_p, imm_ov_v=1)
            emit_op(st9_p + 6, 9, patch175(b9, wra=2, wm=5, wmp=0), e9, SEQ_OPS["JMP"], tgt_v=st10_p)
            emit_op(st9_p + 7, 9, patch175(b9, wra=1, wm=0), e9, SEQ_OPS["JMP"], tgt_v=st10_p, imm_ov_v=1)
            emit_br(st10_p + 0, 17, st10_p + 6, imm_v=20, keep_f44=True)           # z==3 -> Z=0
            emit_br(st10_p + 1, 17, st10_p + 4, imm_v=21, keep_f44=True)           # z==2 -> z2_sw
            emit_br(st10_p + 2, 17, st10_p + 7, imm_v=15, keep_f44=True)           # sw -> B=0
            emit_jmp(st10_p + 3, st10_p + 6, keep_f44=True)                        # !sw -> Z=0
            emit_br(st10_p + 4, 17, st10_p + 8, imm_v=15, keep_f44=True)           # z2 && sw -> C=0, else -> B=C_LO
            emit_op(st10_p + 5, 10, patch175(b10, wra=1, wm=2), e10, SEQ_OPS["JMP"], tgt_v=rem_chk)
            emit_op(st10_p + 6, 10, patch175(b10, wra=3, wm=0), e10, SEQ_OPS["JMP"], tgt_v=rem_chk, imm_ov_v=1)
            emit_op(st10_p + 7, 10, patch175(b10, wra=1, wm=0), e10, SEQ_OPS["JMP"], tgt_v=rem_chk, imm_ov_v=1)
            emit_op(st10_p + 8, 10, patch175(b10, wra=2, wm=0), e10, SEQ_OPS["JMP"], tgt_v=rem_chk, imm_ov_v=1)
            continue

        if tid == 36:  # PH_REDUCE_3
            b0, _, _, _, e0 = step_info(0)
            b1, _, _, _, e1 = step_info(1)
            b2, _, _, _, e2 = step_info(2)
            b3, _, _, _, e3 = step_info(3)
            b4, _, _, _, e4 = step_info(4)
            b5, _, _, _, e5 = step_info(5)
            b6, _, _, _, e6 = step_info(6)
            p = alloc_t(11)
            # p+0..2: s0_disp; p+3..7: s3_chk; p+8..10: s6_chk
            emit_jmp(base_pc, p)
            emit_br(p + 0, 17, p + 2, imm_v=22)                     # w72_q -> s0_we
            emit_op(p + 1, 0, patch175(b0, wrf=0), e0, SEQ_OPS["JMP"], tgt_v=base_pc + 1)
            emit_op(p + 2, 0, patch175(b0, wrf=1), e0, SEQ_OPS["JMP"], tgt_v=base_pc + 1)
            emit_op(base_pc + 1, 1, b1, e1, SEQ_OPS["NEXT"])
            emit_op(base_pc + 2, 2, b2, e2, SEQ_OPS["NEXT"])
            emit_jmp(base_pc + 3, p + 3)
            emit_br(p + 3, 29, p + 6, chk_v=28)                     # lzc >= 76 -> s3_z
            emit_op(p + 4, 3, b3, e3, SEQ_OPS["JMP"], tgt_v=base_pc + 4)
            emit_jmp(p + 5, base_pc + 4)
            emit_op(p + 6, 3, patch175(b3, wm=5, wes=4), e3, SEQ_OPS["JMP"], tgt_v=base_pc + 5)
            emit_jmp(p + 7, base_pc + 5)
            emit_op(base_pc + 4, 4, b4, e4, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            emit_op(base_pc + 5, 5, b5, e5, SEQ_OPS["NEXT"])
            emit_jmp(base_pc + 6, p + 8)
            emit_br(p + 8, 29, p + 10, chk_v=28)                    # lzc >= 76 -> s6_z
            emit_op(p + 9, 6, b6, e6, SEQ_OPS["JMP"], tgt_v=exit_tgt())
            emit_op(p + 10, 6, patch175(b6, wm=0, wes=3), e6, SEQ_OPS["JMP"], tgt_v=exit_tgt(), imm_ov_v=2)
            continue

        for i, st in enumerate(slots):
            my_pc = base_pc + i
            is_phys_last = (i == len(slots) - 1)
            if st == 0:
                bits175 = ent["s0_bits175"]
                cchk = ent["s0_cond_chk"]
                smode = ent["s0_nxt_mode"]
                sdef = ent["s0_nxt_def"]
                eop_i = exp_op
            else:
                bits175, cchk, smode, sdef = sub_decoded[(tid << 4) | st]
                if tid in (6, 7, 13, 44, 45) or (tid == 36 and st == 3):
                    bits175 = (bits175 & ((1 << 157) - 1)) | (ent["s0_bits175"] & (((1 << 18) - 1) << 157))
                if tid == 25 and st == 1:
                    bits175 = (bits175 & ~(0x7 << 22)) | (ent["s0_bits175"] & (0x7 << 22))
                eop_i = 0

            def emit_exit():
                if is_phys_last:
                    urom[my_pc] = mk_uword(c_seq, c_cond, c_upc, eop_i, c_flg)
                    ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=True)
                elif c_seq == SEQ_OPS["NEXT"] and c_flg == 0:
                    urom[my_pc] = mk_uword(SEQ_OPS["JMP"], 0, pc_after, eop_i, 0)
                    ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=False)
                else:
                    urom[my_pc] = mk_uword(SEQ_OPS["JMP"], 0, get_tail_pc(), eop_i, 0)
                    ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=False)

            hrb_st = (tid in (6, 7, 44, 45)) and (st == 1)
            if smode == 0:
                if sdef == 0:
                    if is_phys_last:
                        urom[my_pc] = mk_uword(c_seq, c_cond, c_upc, eop_i, c_flg)
                        ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=True, hold_rb=hrb_st)
                    elif c_seq == SEQ_OPS["NEXT"] and c_flg == 0:
                        urom[my_pc] = mk_uword(SEQ_OPS["JMP"], 0, pc_after, eop_i, 0)
                        ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=False, hold_rb=hrb_st)
                    else:
                        urom[my_pc] = mk_uword(SEQ_OPS["JMP"], 0, get_tail_pc(), eop_i, 0)
                        ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=False, hold_rb=hrb_st)
                else:
                    tgt = step_to_pc[sdef]
                    if tgt == my_pc + 1:
                        urom[my_pc] = mk_uword(SEQ_OPS["NEXT"], 0, 0, eop_i, 0)
                    else:
                        urom[my_pc] = mk_uword(SEQ_OPS["JMP"], 0, tgt, eop_i, 0)
                    ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=False, hold_rb=hrb_st)
            elif smode == 1:
                if tid == 26 and st == 2:
                    emit_exit()
                elif sdef == 0:
                    emit_exit()
                elif st == 0 and ent["is_rnd_mem_int"]:
                    urom[my_pc] = mk_uword(SEQ_OPS["BR"], 28, get_tail_pc(), eop_i, 0)
                    ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=False)
                else:
                    tgt = step_to_pc[sdef]
                    assert tgt == my_pc + 1, f"Unexpected non-adjacent mode=1 target tid={tid} st={st} sdef={sdef}"
                    urom[my_pc] = mk_uword(SEQ_OPS["BR"], 32 + cchk, get_tail_pc(), eop_i, 0)
                    ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=False)
            elif smode == 3:
                urom[my_pc] = mk_uword(SEQ_OPS["BR"], 18, get_tail_pc(), eop_i, 0)
                ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=False)
            elif smode == 4:
                urom[my_pc] = mk_uword(SEQ_OPS["BR"], 19, get_tail_pc(), eop_i, 0)
                ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=False)
            elif smode == 5:
                urom[my_pc] = mk_uword(SEQ_OPS["NEXT"], 0, 0, eop_i, 0)
                ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=False)
            elif smode == 6:
                urom[my_pc] = mk_uword(SEQ_OPS["BR"], 20, step_to_pc[9], eop_i, 0)
                ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=False)
            elif smode == 7:
                urom[my_pc] = mk_uword(SEQ_OPS["BR"], 23, step_to_pc[6], eop_i, 0)
                ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=False)
            elif smode == 8:
                urom[my_pc] = mk_uword(SEQ_OPS["BR"], 21, get_tail_pc(), eop_i, 0)
                ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=False)
            elif smode == 9:
                urom[my_pc] = mk_uword(SEQ_OPS["BR"], 22, step_to_pc[6], eop_i, 0)
                ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=False)
            elif smode == 10:
                urom[my_pc] = mk_uword(SEQ_OPS["BR"], 24, step_to_pc[3], eop_i, 0)
                ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=False)
            elif smode == 11:
                urom[my_pc] = mk_uword(SEQ_OPS["BR"], 25, get_tail_pc(), eop_i, 0)
                ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=False)
            elif smode == 12:
                tgt_else = get_tail_pc() if (tid == 26) else step_to_pc[3]
                urom[my_pc] = mk_uword(SEQ_OPS["BR"], 27, tgt_else, eop_i, 0)
                ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=False)
            elif smode == 13:
                urom[my_pc] = mk_uword(SEQ_OPS["BR"], 25, get_tail_pc(), eop_i, 0)
                ctrl[my_pc] = mk_ctrl(bits175, st, is_exit=False)
            else:
                raise ValueError(f"Unhandled smode={smode} tid={tid} st={st}")

    # Post-pass: unify branch conditions (cond_sel / step_cond_chk / imm12[4:0]) into
    # 7-bit cond_id ({ctrl[316], urom[68:63]}) + 1-bit cond_inv (ctrl[315]), reserving
    # cond_id = 18, 19, 22 for FSEQ_BR_COND multi-way handlers.
    chk_to_base = {
        0: (0, 0), 1: (1, 0), 2: (2, 0), 3: (3, 0), 4: (0, 1), 5: (4, 0), 6: (0, 1),
        7: (5, 0), 8: (6, 0), 9: (7, 0), 10: (8, 0), 11: (9, 0), 12: (10, 1),
        13: (11, 0), 14: (12, 0), 15: (13, 0), 16: (14, 0), 17: (15, 0), 18: (16, 0),
        19: (17, 1), 20: (20, 0), 21: (21, 0), 22: (23, 1), 23: (24, 1), 24: (25, 0),
        25: (26, 0), 26: (27, 1), 27: (28, 0), 28: (29, 0), 29: (30, 0), 30: (31, 0),
        31: (32, 0),
    }
    imm_to_base = {
        0: (33, 0), 1: (34, 0), 2: (35, 0), 3: (36, 0), 4: (37, 0), 5: (38, 0),
        6: (39, 0), 7: (40, 0), 8: (41, 0), 9: (42, 0), 10: (43, 0), 11: (44, 0),
        12: (45, 0), 13: (46, 0), 14: (47, 0), 15: (48, 0),
        16: (70, 1), 17: (79, 1), 18: (80, 1), 19: (49, 0), 20: (50, 0),
        21: (51, 0), 22: (52, 0), 23: (53, 0), 24: (54, 0), 25: (27, 0), 26: (55, 0),
        27: (56, 0), 28: (57, 0), 30: (58, 1), 31: (81, 1),
    }
    csel_to_base = {
        0: (0, 0), 1: (59, 0), 2: (59, 1), 3: (1, 1), 4: (60, 1), 5: (9, 1),
        6: (61, 0), 7: (62, 0), 8: (63, 0), 9: (64, 0), 10: (65, 0), 11: (66, 0),
        12: (67, 0), 13: (0, 1), 14: (68, 0), 15: (69, 0), 16: (70, 1), 19: (82, 0),
        20: (83, 0), 21: (51, 0), 23: (58, 0), 24: (71, 0), 25: (9, 1),
        26: (8, 0), 27: (72, 1), 28: (73, 0), 30: (74, 0), 31: (75, 0),
    }
    for pc in range(UROM_DEPTH):
        uw = urom[pc]
        if uw == 0:
            continue
        cw = ctrl[pc]
        imm12_v = (uw >> 9) & 0xFFF
        apu_op_v = (uw >> 32) & 0x3F
        b_sel_v = (uw >> 38) & 0x7F
        step_id_v = (cw >> 44) & 0xF
        b_rom_ov_v = (cw >> 40) & 0xF
        is_step0_v = (cw >> 253) & 0x1
        is_ph_m0_v = (cw >> 274) & 0x1
        is_cordic_y_s1_v = (cw >> 266) & 0x1
        mirror_rb_v = (cw >> 7) & 0x1
        is_load_imm_v = (cw >> 11) & 0x1
        is_bcd_pack_chk_v = (cw >> 2) & 0x1
        is_bcd_pack_s3_v = (cw >> 264) & 0x1
        is_bcd_pack_s4_v = (cw >> 265) & 0x1
        is_getexp_v = (cw >> 18) & 0x1
        is_load_c_76_v = (cw >> 5) & 0x1
        is_cw_split_n_v = (cw >> 6) & 0x1
        is_bcd_unp_init_v = (cw >> 12) & 0x1

        # Pre-decode b_addr_mode[3:0] -> ctrl[292:289]
        if is_ph_m0_v:
            b_mode = 3
        elif is_cordic_y_s1_v or mirror_rb_v:
            b_mode = 4
        elif (b_rom_ov_v != 0) and is_step0_v and (not is_load_imm_v):
            b_mode = 5 if (b_rom_ov_v == 1) else 6
        elif is_load_imm_v and (b_rom_ov_v != 0) and is_step0_v:
            b_mode = 6
        elif is_bcd_pack_chk_v:
            b_mode = 7 if is_step0_v else 8
        elif is_bcd_pack_s3_v:
            b_mode = 9
        elif is_bcd_pack_s4_v:
            b_mode = 10
        elif b_sel_v == 24:
            b_mode = 1
        elif b_sel_v == 30:
            b_mode = 2
        else:
            b_mode = 0
        cw = (cw & ~(0xF << 289)) | ((b_mode & 0xF) << 289)

        # Pre-resolve imm12 / urom_ctrl static gating in ctrl[pc]
        sign_a_op_v = (cw >> 170) & 0xF
        cls_a_op_v = (cw >> 174) & 0xF
        sign_b_op_v = (cw >> 178) & 0x7
        cls_b_op_v = (cw >> 181) & 0x7
        aux_op_v = (cw >> 184) & 0xF
        sticky_op_v = (cw >> 188) & 0xF
        trig_sign_op_v = (cw >> 199) & 0x3
        inex_set_op_v = (cw >> 202) & 0x1
        exp_mlab_act_v = (cw >> 130) & 0xF
        bcd_exp_op_v = (cw >> 51) & 0x7

        if (sign_a_op_v == 3) and (((imm12_v >> 4) & 0xF) != 0):
            sign_a_op_v = 0
        elif (sign_a_op_v == 5) and ((imm12_v & 3) != 0):
            sign_a_op_v = 0
        elif (sign_a_op_v == 11) and ((imm12_v & 3) != 1):
            sign_a_op_v = 0
        elif (sign_a_op_v == 15) and (not is_getexp_v) and (is_load_c_76_v or is_cw_split_n_v) and ((imm12_v & 3) != 0):
            sign_a_op_v = 0

        if (cls_a_op_v == 3) and (((imm12_v >> 4) & 0xF) != 0):
            cls_a_op_v = 0
        elif (cls_a_op_v == 7) and is_load_c_76_v and ((imm12_v & 3) != 0):
            cls_a_op_v = 0
        elif (cls_a_op_v == 8) and ((imm12_v & 3) != 0):
            cls_a_op_v = 0

        if (sign_b_op_v == 4) and (((imm12_v >> 4) & 0xF) != 1):
            sign_b_op_v = 0
        elif (sign_b_op_v == 6) and ((is_load_c_76_v and ((imm12_v & 3) != 1)) or ((not is_load_c_76_v) and (trig_sign_op_v == 1) and ((imm12_v & 3) != 0))):
            sign_b_op_v = 0

        if (cls_b_op_v == 4) and (((imm12_v >> 4) & 0xF) != 1):
            cls_b_op_v = 0
        elif (cls_b_op_v == 7) and (not is_bcd_unp_init_v) and is_load_c_76_v and ((imm12_v & 3) != 1):
            cls_b_op_v = 0

        if (aux_op_v == 3) and ((imm12_v & 3) != 0):
            aux_op_v = 0
        elif (aux_op_v == 6) and (b_rom_ov_v != 0) and (step_id_v == 0):
            aux_op_v = 0
        elif (aux_op_v == 7) and ((imm12_v & 3) in (0, 1)):
            aux_op_v = 0
        if (aux_op_v == 8) and (apu_op_v == 52):
            cw |= (1 << 270)
        else:
            cw &= ~(1 << 270)

        if (sticky_op_v == 2) and ((imm12_v & 0x1F) != 20):
            sticky_op_v = 0
        elif (sticky_op_v == 11) and ((imm12_v & 3) != 0):
            sticky_op_v = 0
        if (sticky_op_v == 7) and (imm12_v & 1):
            cw |= (1 << 268)
        else:
            cw &= ~(1 << 268)

        if (trig_sign_op_v == 1) and ((imm12_v & 3) != 0):
            trig_sign_op_v = 0
        if inex_set_op_v and (((imm12_v >> 8) & 1) == 0):
            inex_set_op_v = 0
        if (exp_mlab_act_v == 2) and (((imm12_v >> 1) & 1) == 0):
            exp_mlab_act_v = 0
        elif (exp_mlab_act_v == 3) and not (2 <= ((imm12_v >> 4) & 0xF) <= 4):
            exp_mlab_act_v = 7
        if (bcd_exp_op_v == 6) and ((imm12_v & 3) != 0):
            bcd_exp_op_v = 0

        cw = (cw & ~(0xF << 170) & ~(0xF << 174) & ~(0x7 << 178) & ~(0x7 << 181)
              & ~(0xF << 184) & ~(0xF << 188) & ~(0x3 << 199) & ~(0x1 << 202)
              & ~(0xF << 130) & ~(0x7 << 51))
        cw |= ((sign_a_op_v << 170) | (cls_a_op_v << 174) | (sign_b_op_v << 178)
               | (cls_b_op_v << 181) | (aux_op_v << 184) | (sticky_op_v << 188)
               | (trig_sign_op_v << 199) | (inex_set_op_v << 202)
               | (exp_mlab_act_v << 130) | (bcd_exp_op_v << 51))
        ctrl[pc] = cw

        seq_op = (uw >> 69) & 0x7
        if seq_op != SEQ_OPS["BR"]:
            continue
        cs = (uw >> 63) & 0x3F
        if cs in (18, 22):
            continue
        chk_v = ((ctrl[pc] >> 48) >> 106) & 0x1F
        if cs & 32:
            cid, cinv = chk_to_base[chk_v]
            cinv ^= 1
            if cid == 8:  # urom_word.imm12[0] static
                cid, cinv = 0, (cinv ^ (imm12_v & 1) ^ 1)
        elif cs == 29:
            cid, cinv = chk_to_base[chk_v]
            if cid == 8:  # urom_word.imm12[0] static
                cid, cinv = 0, (cinv ^ (imm12_v & 1) ^ 1)
        elif cs == 17:
            cid, cinv = imm_to_base[imm12_v & 0x1F]
        else:
            cid, cinv = csel_to_base[cs]
        # Remap IDs >= 18 over reserved 18, 19, 22 -> shift 18..75 up cleanly without colliding
        # Simple bijection avoiding {18, 19, 22}: map 18->76, 19->77, 22->78 (all <= 78 < 128!)
        if cid == 18: cid = 76
        elif cid == 19: cid = 77
        elif cid == 22: cid = 78
        urom[pc] = (uw & ~(0x3F << 63)) | ((cid & 0x3F) << 63)
        ctrl[pc] = (ctrl[pc] & ~(0x3 << 315)) | (((cid >> 6) & 0x1) << 316) | ((cinv & 0x1) << 315)

    # Final pass: populate pre-decoded s0.[118:117,110:106] & ctrl[267] (after cond_chk read above)
    for pc in range(UROM_DEPTH):
        uw = urom[pc]
        if uw == 0:
            continue
        cw = ctrl[pc]
        aop_v = (uw >> 32) & 0x3F
        eop_v = (uw >> 28) & 0xF
        rop_v = (uw >> 25) & 0x7
        is_fast_v = (cw >> 284) & 0x1
        step_id_v = (cw >> 44) & 0xF
        is_short_v = 1 if (
            (aop_v == 0 and eop_v == 0 and rop_v == 0)
            or is_fast_v
            or (eop_v == EXP_OPS["BCD_FIN_STEP"])
            or (((cw >> 12) & 0x1) and step_id_v == 3)
            or (((cw >> 26) & 0x1) and step_id_v == 9)
        ) else 0
        is_wt1_v = (cw >> 3) & 0x1
        wm_v = (cw >> (48 + 49)) & 0xF
        bsp_v = (cw >> (48 + 11)) & 0x3
        wmask_v = (cw >> (48 + 78)) & 0x3
        wb_keep_lo10_v = (cw >> 232) & 0x1
        is_mov_reg_b = (cw >> (48 + 115)) & 0x1
        wmm_v = (cw >> (48 + 75)) & 0x3
        sh_msb_ov_sel_v = (cw >> (48 + 87)) & 0x7
        apu_grp_v = (cw >> 36) & 0xF
        step_id_v = (cw >> 44) & 0xF

        is_bcd_sp1_b = (not is_wt1_v) and (not is_mov_reg_b) and (wm_v == 11) and (bsp_v == 1)
        is_bcd_sp0_b = (wm_v == 11) and (bsp_v == 0)
        rdata_use_a_ex_b = (wm_v == 2) and (not ((cw >> (48 + 14)) & 0x1))
        wmask_eff_v = 2 if (is_bcd_sp1_b and wmask_v == 0) else wmask_v
        wb_mask_mode_b = 4 if (wmask_eff_v == 0 and wb_keep_lo10_v) else wmask_eff_v

        if (not is_mov_reg_b) and apu_grp_v == 5 and step_id_v == 1:
            sh_c1_b2_mode_v = 1
        elif is_mov_reg_b and wmm_v == 1:
            sh_c1_b2_mode_v = 2
        elif is_mov_reg_b and wmm_v == 2:
            sh_c1_b2_mode_v = 3
        else:
            sh_c1_b2_mode_v = 0
        wb_sh_c1_b3_b = 1 if ((not is_mov_reg_b) and apu_grp_v == 5 and step_id_v == 1) else 0
        wb_sh_msb_ov_b = 1 if ((not is_mov_reg_b) and (sh_msb_ov_sel_v != 0)) else 0

        # Pre-mask static wb_sh_keep_hi8 [48+13] & wb_sh_or_q [48+77] with !is_mov_reg_b
        assert not (((cw >> 295) & 1) or ((cw >> (48 + 121)) & 1)) or not (((cw >> (48 + 13)) & 1) or ((cw >> (48 + 77)) & 1))
        assert not ((cw >> 32) & 0xF) or not (((cw >> 247) & 7) in (1, 2, 4, 5, 6, 7) or ((cw >> 271) & 1) or ((cw >> 272) & 1))
        if is_mov_reg_b:
            cw &= ~((1 << (48 + 13)) | (1 << (48 + 77)))

        # Pre-decoded datapath flags packed into spare ctrl[281:279,277,274:273,241:232]
        rnd_do_fp_v = (cw >> 35) & 0x1
        rnd_do_mem_fp_v = (cw >> 34) & 0x1
        rnd_do_mem_int_v = (cw >> 33) & 0x1
        is_bcd_unp_rnd_v = (cw >> 32) & 0x1
        is_step0_v = (cw >> 253) & 0x1
        is_step2_v = (cw >> 254) & 0x1
        is_step5_v = (cw >> 255) & 0x1
        is_pack_sd2_v = (cw >> 312) & 0x1
        is_bcd_pak_i_s0_v = (cw >> 229) & 0x1
        is_bcd_fin_s2p_v = (cw >> 286) & 0x1
        is_fmod_fast_v = (cw >> 257) & 0x1
        is_fmod_wb_v = (cw >> 258) & 0x1
        ov_is_s26_27_v = (cw >> 295) & 0x1
        ov_div_ge_v = (cw >> (48 + 121)) & 0x1
        lzc_sel_v = (cw >> 29) & 0x3
        is_mul_fin_v = (cw >> 20) & 0x1
        alu_wb_mode_v = (cw >> (48 + 53)) & 0x3
        alu_b_sel_v = (cw >> (48 + 61)) & 0xF
        alu_a_sel_v = (cw >> (48 + 65)) & 0xF
        wrf_v = (cw >> (48 + 47)) & 0x1
        is_bcd_pack_init_v = (cw >> 26) & 0x1
        is_bcd_unp_init_v = (cw >> 12) & 0x1
        bcd_exp_op_v = (cw >> (48 + 3)) & 0x7
        cw_n_op_v = (cw >> (48 + 8)) & 0x7

        mraw_hits = []
        if rnd_do_fp_v and is_step0_v: mraw_hits.append(1)
        if rnd_do_fp_v and is_step2_v: mraw_hits.append(2)
        if rnd_do_fp_v and is_step5_v: mraw_hits.append(3)
        if rnd_do_mem_fp_v and is_step0_v: mraw_hits.append(4)
        if is_pack_sd2_v: mraw_hits.append(5)
        if rnd_do_mem_int_v and is_step0_v: mraw_hits.append(6)
        if is_bcd_pak_i_s0_v or is_bcd_fin_s2p_v: mraw_hits.append(7)
        assert len(mraw_hits) <= 1, f"pc={pc} mraw_hits={mraw_hits}"
        assert not (mraw_hits and (is_fmod_fast_v or is_fmod_wb_v)), f"pc={pc} mraw/fmod overlap"
        if 7 in mraw_hits:
            assert not (is_bcd_pak_i_s0_v and is_bcd_fin_s2p_v)
            assert not (rnd_do_fp_v or rnd_do_mem_fp_v or rnd_do_mem_int_v or is_bcd_unp_rnd_v)
        wb_mraw_mode_v = mraw_hits[0] if mraw_hits else 0

        ov_hits = []
        if (rnd_do_fp_v or rnd_do_mem_fp_v) and is_step0_v: ov_hits.append(1)
        if is_bcd_unp_rnd_v and is_step0_v: ov_hits.append(2)
        if (rnd_do_fp_v or rnd_do_mem_fp_v) and is_step2_v: ov_hits.append(3)
        if is_bcd_unp_rnd_v and is_step2_v: ov_hits.append(4)
        if rnd_do_mem_int_v and is_step0_v: ov_hits.append(5)
        if ov_is_s26_27_v: ov_hits.append(6)
        if ov_div_ge_v: ov_hits.append(7)
        assert len(ov_hits) <= 1, f"pc={pc} ov_hits={ov_hits}"
        assert not (ov_hits and (is_fmod_fast_v or is_fmod_wb_v)), f"pc={pc} ov/fmod overlap"
        # Ensure rnd_do_mem_fp step>2 or rnd_do_mem_int step>=1 doesn't miss anything
        if rnd_do_fp_v or rnd_do_mem_fp_v or is_bcd_unp_rnd_v:
            assert step_id_v in (0, 1, 2, 3, 4, 5, 6, 7), f"pc={pc} unexpected rnd step_id={step_id_v}"
            assert not (step_id_v not in (0, 2) and (ov_is_s26_27_v or ov_div_ge_v)), f"pc={pc} rnd vs ov"
        if rnd_do_mem_int_v:
            assert step_id_v in (0, 1, 2), f"pc={pc} rnd_int step_id={step_id_v}"
            assert not (ov_is_s26_27_v or ov_div_ge_v), f"pc={pc} rnd_int vs ov"
        wb_ov_mode_v = ov_hits[0] if ov_hits else 0

        if rop_v == 2:
            rnd_prec_mode_v = 1
        elif rop_v == 3:
            rnd_prec_mode_v = 2
        elif rnd_do_mem_fp_v:
            rnd_prec_mode_v = 3
        else:
            rnd_prec_mode_v = 0

        scap_hits = []
        if is_bcd_pack_init_v and step_id_v <= 6: scap_hits.append(1)
        if is_bcd_unp_init_v or (bcd_exp_op_v == 6): scap_hits.append(2)
        if cw_n_op_v == 1: scap_hits.append(3)
        assert len(scap_hits) <= 1, f"pc={pc} scap_hits={scap_hits}"
        scratch_cap_mode_v = scap_hits[0] if scap_hits else 0

        is_rnd_int_s2_v = 1 if (rnd_do_mem_int_v and step_id_v == 2) else 0
        is_mul_fin_lzc2_v = 1 if (lzc_sel_v == 2 and is_mul_fin_v) else 0
        alu_wb_ch1_v = 1 if ((not is_mov_reg_b) and (not is_bcd_sp1_b) and wb_ov_mode_v == 0 and wm_v == 4 and alu_wb_mode_v == 3) else 0
        bcd_sp0_m_v = 1 if (wm_v == 11 and bsp_v == 0) else 0
        is_alu_b_pi2_s1_v = 1 if (wm_v == 4 and alu_b_sel_v == 6) else 0
        is_alu_a_rnd_m_v = 1 if (wrf_v and wm_v == 4 and alu_a_sel_v == 6 and not is_rnd_int_s2_v) else 0
        # Sanity asserts verifying no dynamic override can violate static ch1/bcd_sp0_m/pi2/rnd_m
        if wm_v == 4 and alu_wb_mode_v == 3:
            assert not is_mov_reg_b and not is_bcd_sp1_b and not ov_is_s26_27_v and not ov_div_ge_v and wb_ov_mode_v == 0
        if bcd_sp0_m_v:
            assert not is_mov_reg_b and not is_bcd_sp1_b and wb_ov_mode_v == 0
        if is_alu_b_pi2_s1_v:
            assert not is_mov_reg_b and not is_bcd_sp1_b and wb_ov_mode_v == 0
        if wrf_v and wm_v == 4 and alu_a_sel_v == 6:
            assert not is_mov_reg_b and not is_bcd_sp1_b and wb_ov_mode_v == 0 and not is_rnd_int_s2_v

        cw = (cw & ~(0x1F << (48 + 106)) & ~(0x3 << (48 + 117)) & ~(0x1 << 267) & ~(0x7 << 317)
              & ~(0x3FF << 232) & ~(0x3 << 273) & ~(0x1 << 277) & ~(0x7 << 279))
        cw |= ((wb_mask_mode_b & 0x7) << (48 + 106)) | ((sh_c1_b2_mode_v & 0x3) << (48 + 109))
        cw |= ((wb_sh_c1_b3_b & 0x1) << (48 + 117)) | ((wb_sh_msb_ov_b & 0x1) << (48 + 118))
        cw |= ((is_short_v & 0x1) << 267)
        cw |= ((rdata_use_a_ex_b & 0x1) << 317) | ((is_bcd_sp0_b & 0x1) << 318) | ((is_bcd_sp1_b & 0x1) << 319)
        cw |= ((scratch_cap_mode_v & 0x3) << 232) | ((rnd_prec_mode_v & 0x3) << 234)
        cw |= ((wb_ov_mode_v & 0x7) << 236) | ((wb_mraw_mode_v & 0x7) << 239)
        cw |= ((is_mul_fin_lzc2_v & 0x1) << 273) | ((alu_wb_ch1_v & 0x1) << 274)
        cw |= ((is_rnd_int_s2_v & 0x1) << 277)
        cw |= ((is_alu_a_rnd_m_v & 0x1) << 279) | ((is_alu_b_pi2_s1_v & 0x1) << 280) | ((bcd_sp0_m_v & 0x1) << 281)
        ctrl[pc] = cw

    print(f"Flattened uROM usage: main_pc={tail_pc_alloc}, total_with_tails={tail_pc} / {UROM_DEPTH}")
    return urom, ctrl


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--uasm", default="tools/ucode/mc68882.uasm")
    parser.add_argument("--out-urom", default="rtl/fpu/mc68882/rom/mc68882_ucode.memh")
    parser.add_argument("--out-ctrl", default="rtl/fpu/mc68882/rom/mc68882_ctrl.memh")
    parser.add_argument("--out-const", default="rtl/fpu/mc68882/rom/mc68882_const.memh")
    parser.add_argument("--print-gs", action="store_true")
    args = parser.parse_args()

    const_rom, fmovecr_gs = build_const_rom()
    if args.print_gs:
        for off, g, s in fmovecr_gs:
            print(f"FMOVECR 0x{off:02X}: g={g} s={s}")

    out_const = Path(args.out_const)
    out_const.parent.mkdir(parents=True, exist_ok=True)
    out_const.write_text("".join(f"{w:020X}\n" for w in const_rom))

    uasm_path = Path(args.uasm)
    if uasm_path.exists():
        urom, ctrl = assemble_uasm(uasm_path)
    else:
        urom = [0] * UROM_DEPTH
        ctrl = [0] * UROM_DEPTH

    out_urom = Path(args.out_urom)
    out_urom.parent.mkdir(parents=True, exist_ok=True)
    out_urom.write_text("".join(f"{w:018X}\n" for w in urom))

    out_ctrl = Path(args.out_ctrl)
    out_ctrl.parent.mkdir(parents=True, exist_ok=True)
    out_ctrl.write_text("".join(f"{w:080X}\n" for w in ctrl))
    return 0


if __name__ == "__main__":
    sys.exit(main())
