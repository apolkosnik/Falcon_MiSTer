#!/usr/bin/env python3
"""Motorola MC68030 Horizontal Microassembler & 2048x36b Decode Table Generator.

Reference: Motorola MC68030UM/AD and M68000PM/AD.
Generates deterministic hex images for Cyclone V M10K initialization:
  - rtl/cpu/mc68030/rom/mc68030_decode.memh (2048 x 36-bit)
  - rtl/cpu/mc68030/rom/mc68030_ucode.memh  (2048 x 80-bit)
and runs an exhaustive 3 x 65,536 (196,608-case) collision & legality self-test
across MC68020 (CPU_MODEL=0), MC68EC030 (CPU_MODEL=1), and MC68030 (CPU_MODEL=2).
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import sys
from typing import Dict, List, Optional, Tuple

MODEL_MC68020 = 0
MODEL_MC68EC030 = 1
MODEL_MC68030 = 2

UCODE_DEPTH = 2048
DEC_DEPTH = 2048

FIXED_VECTORS: Dict[str, int] = {
    "u_reset_entry": 0x000,
    "u_illegal_trap": 0x010,
    "u_linea_trap": 0x018,
    "u_linef_trap": 0x020,
    "u_priv_trap": 0x028,
    "u_trace_trap": 0x030,
    "u_irq_entry": 0x038,
    "u_addr_err_entry": 0x048,
    "u_bus_err_short": 0x058,
    "u_bus_err_long": 0x070,
    "u_pmmu_walk_entry": 0x0A0,
    "u_mmu_cfg_trap": 0x0E0,
}

REG_SEL: Dict[str, int] = {
    "SEL_D0": 0,
    "SEL_D1": 1,
    "SEL_D2": 2,
    "SEL_D3": 3,
    "SEL_D4": 4,
    "SEL_D5": 5,
    "SEL_D6": 6,
    "SEL_D7": 7,
    "SEL_A0": 8,
    "SEL_A1": 9,
    "SEL_A2": 10,
    "SEL_A3": 11,
    "SEL_A4": 12,
    "SEL_A5": 13,
    "SEL_A6": 14,
    "SEL_A7_ACT": 15,
    "SEL_ISP_SLOT": 16,
    "SEL_MSP_SLOT": 17,
    "SEL_TMP0": 18,
    "SEL_TMP1": 19,
    "SEL_TMP2": 20,
    "SEL_TMP3": 21,
    "SEL_TMP4": 22,
    "SEL_TMP5": 23,
    "SEL_TMP6": 24,
    "SEL_TMP7": 25,
    "SEL_EA_PC": 26,
    "SEL_VEC_VA": 27,
    "SEL_MMU0": 28,
    "SEL_MMU1": 29,
    "SEL_MMU2": 30,
    "SEL_MMU3": 31,
    "SEL_NONE": 32,
    "SEL_IR_DN_2_0": 33,
    "SEL_IR_AN_2_0": 34,
    "SEL_IR_RN_3_0": 35,
    "SEL_IR_DN_11_9": 36,
    "SEL_IR_AN_11_9": 37,
    "SEL_EXT_RN_15_12": 38,
    "SEL_EXT_DN_14_12": 39,
    "SEL_EXT_DN_2_0": 40,
    "SEL_EXT_DN_8_6": 41,
    "SEL_MOVEM_RN": 42,
    "SEL_USP_RAW": 43,
    "SEL_ISP_RAW": 44,
    "SEL_MSP_RAW": 45,
    "SEL_PC": 46,
    "SEL_SR": 47,
    "SEL_CCR": 48,
    "SEL_VBR": 49,
    "SEL_CACR": 50,
    "SEL_CAAR": 51,
    "SEL_SFC": 52,
    "SEL_DFC": 53,
    "SEL_MDR": 54,
    "SEL_MDR_HI": 55,
    "SEL_MAR": 56,
    "SEL_AU_OUT": 57,
    "SEL_PMMU_DOUT": 58,
    "SEL_UIMM16_ZX": 59,
    "SEL_UIMM16_SX": 60,
    "SEL_PIPE_EXT_SX": 61,
    "SEL_IR_QUICK": 62,
    "SEL_FAULT_INFO": 63,
}

OP_SIZE: Dict[str, int] = {
    "SZ_BYTE": 0,
    "SZ_WORD": 1,
    "SZ_LONG": 2,
    "SZ_DEC": 3,
}

EU_OP: Dict[str, int] = {
    "EU_PASS_A": 0,
    "EU_PASS_B": 1,
    "EU_ADD": 2,
    "EU_ADDX": 3,
    "EU_SUB": 4,
    "EU_SUB_REV": 5,
    "EU_SUBX": 6,
    "EU_CMP": 7,
    "EU_NEG": 8,
    "EU_NEGX": 9,
    "EU_AND": 10,
    "EU_OR": 11,
    "EU_EOR": 12,
    "EU_NOT": 13,
    "EU_CLR": 14,
    "EU_TST": 15,
    "EU_EXT_W": 16,
    "EU_EXT_L": 17,
    "EU_EXTB_L": 18,
    "EU_SWAP": 19,
    "EU_ABCD": 20,
    "EU_SBCD": 21,
    "EU_NBCD": 22,
    "EU_PACK": 23,
    "EU_UNPK": 24,
    "EU_TAS": 25,
    "EU_BSET": 26,
    "EU_BCLR": 27,
    "EU_BCHG": 28,
    "EU_BTST": 29,
    "EU_CHK": 30,
    "EU_CHK2_LO": 31,
    "EU_CHK2_HI": 32,
    "EU_ASL": 33,
    "EU_ASR": 34,
    "EU_LSL": 35,
    "EU_LSR": 36,
    "EU_ROL": 37,
    "EU_ROR": 38,
    "EU_ROXL": 39,
    "EU_ROXR": 40,
    "EU_BFTST": 41,
    "EU_BFEXTU": 42,
    "EU_BFEXTS": 43,
    "EU_BFCHG": 44,
    "EU_BFCLR": 45,
    "EU_BFSET": 46,
    "EU_BFINS": 47,
    "EU_BFFFO": 48,
    "EU_PMMU_FIELD": 49,
    "EU_MUL_START": 50,
    "EU_MUL_DONE": 51,
    "EU_DIV_START": 52,
    "EU_DIV_DONE": 53,
    "EU_RES_HI": 54,
    "EU_MASK_CLR_BIT": 55,
}

CC_MODE: Dict[str, int] = {
    "CC_KEEP": 0,
    "CC_LOGIC": 1,
    "CC_ADD": 2,
    "CC_SUB": 3,
    "CC_CMP": 4,
    "CC_ADDX": 5,
    "CC_SUBX": 6,
    "CC_BCD": 7,
    "CC_SHIFT": 8,
    "CC_BIT": 9,
    "CC_BF": 10,
    "CC_MUL": 11,
    "CC_DIV": 12,
    "CC_CHK": 13,
    "CC_CHK2": 14,
}

AU_OP: Dict[str, int] = {
    "AU_NOP": 0,
    "AU_ADVANCE_IR": 1,
    "AU_CONSUME_EXT16": 2,
    "AU_CONSUME_EXT32": 3,
    "AU_POSTINC": 4,
    "AU_PREDEC": 5,
    "AU_DISP16": 6,
    "AU_PC_DISP16": 7,
    "AU_BRIEF_IDX": 8,
    "AU_ADD_DISP": 9,
    "AU_ADD_INDEX": 10,
    "AU_LOAD_MAR_A": 11,
    "AU_INC_MAR": 12,
    "AU_DEC_MAR": 13,
    "AU_LOAD_PC_A": 14,
}

MEM_OP: Dict[str, int] = {
    "MEM_NOP": 0,
    "MEM_RD_DATA": 1,
    "MEM_WR_DATA": 2,
    "MEM_RD_PROG": 3,
    "MEM_RD_SUPV_DATA": 4,
    "MEM_WR_SUPV_DATA": 5,
    "MEM_RD_SFC": 6,
    "MEM_WR_DFC": 7,
    "MEM_RMW_RD": 8,
    "MEM_RMW_WR": 9,
    "MEM_RMW_REL": 10,
    "MEM_CIR_RD": 11,
    "MEM_CIR_WR": 12,
    "MEM_IACK": 13,
    "MEM_PMMU_RD": 14,
    "MEM_PMMU_RMW_WR": 15,
}

PMMU_OP: Dict[str, int] = {
    "PMMU_NOP": 0,
    "PMMU_REG_RD": 1,
    "PMMU_REG_WR": 2,
    "PMMU_PFLUSHA": 3,
    "PMMU_PFLUSH_FC": 4,
    "PMMU_PFLUSH_FCEA": 5,
    "PMMU_PTEST0": 6,
    "PMMU_WALK_INIT": 7,
    "PMMU_WALK_STEP": 8,
    "PMMU_ATC_LOAD": 9,
    "PMMU_PTEST_FIN": 10,
    "PMMU_PLOAD_INIT": 11,
}

SEQ_OP: Dict[str, int] = {
    "SEQ_NEXT": 0,
    "SEQ_CALL": 1,
    "SEQ_RET": 2,
    "SEQ_DISPATCH_EXEC": 3,
    "SEQ_END_INST": 4,
    "SEQ_TRAP": 5,
    "SEQ_FAULT_FRAME": 6,
    "SEQ_SPECIAL": 7,
}

COND_SEL: Dict[str, int] = {
    "COND_ALWAYS": 0,
    "COND_NEVER": 1,
    "COND_IR_CC": 2,
    "COND_IR_CC_INV": 3,
    "COND_EU_Z": 4,
    "COND_EU_NZ": 5,
    "COND_EU_N": 6,
    "COND_EU_PL": 7,
    "COND_EU_C": 8,
    "COND_EU_NC": 9,
    "COND_EU_V": 10,
    "COND_SR_S": 11,
    "COND_SR_M": 12,
    "COND_MOVEM_MORE": 13,
    "COND_LOOP_NZ": 14,
    "COND_EXT_FULL": 15,
    "COND_EA_IS_REG": 16,
    "COND_DIV_ZERO": 17,
    "COND_CHK_TRAP": 18,
    "COND_MEM_AVEC": 19,
    "COND_CIR_BUSY": 20,
    "COND_CIR_EXC": 21,
    "COND_PMMU_DONE": 22,
    "COND_PMMU_FAULT": 23,
    "COND_PMMU_NEED_UM": 24,
    "COND_PMMU_LONG_DESC": 25,
    "COND_BF_MEM_5B": 26,
    "COND_RTE_FMT_SHORT": 27,
    "COND_RTE_FMT_LONG": 28,
    "COND_CIR_BIT": 29,
    "COND_CP_MORE": 30,
    "COND_CIR_AGAIN": 31,
}

# Direct non-EA decode index constants (1956..2036; 163*12 = 1956 EA slots 0..1955)
DIRECT_BASE = 163 * 12  # 1956
IDX_ILLEGAL = DIRECT_BASE + 0       # 1956
IDX_LINEA = DIRECT_BASE + 1         # 1957
IDX_LINEF = DIRECT_BASE + 2         # 1958
IDX_PMMU_BAD_EA = DIRECT_BASE + 3   # 1959
IDX_CPGEN_BAD_EA = DIRECT_BASE + 4  # 1960
IDX_EXTB_L = DIRECT_BASE + 5        # 1961
IDX_MOVEQ = DIRECT_BASE + 6         # 1962
IDX_CPBCC_W = DIRECT_BASE + 7       # 1963
IDX_CPBCC_L = DIRECT_BASE + 8       # 1964
IDX_BCC_BASE = DIRECT_BASE + 9      # 1965..1973 (9 slots: 3 cond x 3 disp)
IDX_4E_BASE = DIRECT_BASE + 18      # 1974..1988 (15 slots: TRAP/LINK.W/UNLK/USP/4E70..4E77/MOVEC)
IDX_RSHIFT_BASE = DIRECT_BASE + 33  # 1989..2036 (48 slots: 3 sz x 16 {dir,src,type})
IDX_DBF = DIRECT_BASE + 81          # 2037 ($51C8..$51CF DBF/DBRA Dn,disp16 fast entry)


@dataclass(frozen=True)
class DecEntry:
    ea_uaddr: int = 0
    exec_uaddr: int = 0
    op_size: int = OP_SIZE["SZ_LONG"]
    use_ea_sub: int = 0
    ea_read_val: int = 0
    ea_is_rmw: int = 0
    priv_inst: int = 0
    chg_of_flow: int = 0
    is_illegal: int = 0
    is_linea: int = 0
    is_linef: int = 0
    sub_mode: int = 0

    def pack36(self) -> int:
        val = (
            ((self.ea_uaddr & 0x7FF) << 25)
            | ((self.exec_uaddr & 0x7FF) << 14)
            | ((self.op_size & 0x3) << 12)
            | ((self.use_ea_sub & 0x1) << 11)
            | ((self.ea_read_val & 0x1) << 10)
            | ((self.ea_is_rmw & 0x1) << 9)
            | ((self.priv_inst & 0x1) << 8)
            | ((self.chg_of_flow & 0x1) << 7)
            | ((self.is_illegal & 0x1) << 6)
            | ((self.is_linea & 0x1) << 5)
            | ((self.is_linef & 0x1) << 4)
            | (self.sub_mode & 0xF)
        )
        return val


def pack_uword(
    a_sel: int,
    b_sel: int,
    d_dst: int,
    op_size: int,
    eu_op: int,
    cc_mode: int,
    au_op: int,
    mem_op: int,
    pmmu_op: int,
    seq_op: int,
    cond_sel: int,
    target_upc: int,
    imm16: int,
    wait_mem_eu: int,
    latch_mdr: int,
    priv_req: int,
) -> int:
    return (
        ((a_sel & 0x3F) << 74)
        | ((b_sel & 0x3F) << 68)
        | ((d_dst & 0x3F) << 62)
        | ((op_size & 0x3) << 60)
        | ((eu_op & 0x3F) << 54)
        | ((cc_mode & 0xF) << 50)
        | ((au_op & 0xF) << 46)
        | ((mem_op & 0xF) << 42)
        | ((pmmu_op & 0xF) << 38)
        | ((seq_op & 0x7) << 35)
        | ((cond_sel & 0x1F) << 30)
        | ((target_upc & 0x7FF) << 19)
        | ((imm16 & 0xFFFF) << 3)
        | ((wait_mem_eu & 0x1) << 2)
        | ((latch_mdr & 0x1) << 1)
        | (priv_req & 0x1)
    )


def assemble_uasm(uasm_path: Path) -> Tuple[List[int], Dict[str, int], int]:
    """Assemble .uasm source into 2048 x 80-bit MicroROM array and label map."""
    raw_lines = uasm_path.read_text(encoding="utf-8").splitlines()
    labels: Dict[str, int] = {}
    inst_records: List[Tuple[int, int, str]] = []
    occupied: Dict[int, int] = {}
    pc = 0

    for lineno, raw in enumerate(raw_lines, start=1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        if line.startswith(".org"):
            parts = line.split()
            if len(parts) != 2:
                raise ValueError(f"{uasm_path}:{lineno}: malformed .org directive")
            new_pc = int(parts[1], 0)
            if not (0 <= new_pc < UCODE_DEPTH):
                raise ValueError(f"{uasm_path}:{lineno}: .org {new_pc:#x} out of range")
            if new_pc < pc:
                raise ValueError(
                    f"{uasm_path}:{lineno}: .org {new_pc:#x} overlaps prior PC {pc:#x}"
                )
            pc = new_pc
            continue
        if line.endswith(":"):
            lbl = line[:-1].strip()
            if not lbl or lbl in labels:
                raise ValueError(f"{uasm_path}:{lineno}: invalid or duplicate label '{lbl}'")
            labels[lbl] = pc
            continue
        if ":" in line:
            lbl_part, rest = line.split(":", 1)
            if "=" not in lbl_part:
                lbl = lbl_part.strip()
                if lbl in labels:
                    raise ValueError(f"{uasm_path}:{lineno}: duplicate label '{lbl}'")
                labels[lbl] = pc
                line = rest.strip()
                if not line:
                    continue
        if pc >= UCODE_DEPTH:
            raise ValueError(f"{uasm_path}:{lineno}: MicroROM overflow at {pc:#x}")
        if pc in occupied:
            raise ValueError(
                f"{uasm_path}:{lineno}: address {pc:#x} already used at line {occupied[pc]}"
            )
        occupied[pc] = lineno
        inst_records.append((lineno, pc, line))
        pc += 1

    for name, expected_upc in FIXED_VECTORS.items():
        if name not in labels:
            raise ValueError(f"Missing mandatory fixed entry label '{name}'")
        if labels[name] != expected_upc:
            raise ValueError(
                f"Fixed entry label '{name}' at {labels[name]:#x}, expected {expected_upc:#x}"
            )

    if "u_cp_disp_tbl" in labels:
        base8 = labels["u_cp_disp_tbl"]
        if labels.get("u_cp_done") != base8 + 3 or labels.get("u_cp_disp_ea") != base8 + 6 or labels.get("u_cp_wr_pc") != base8 + 8:
            raise ValueError("u_cp_disp_tbl 8-entry hardware dispatch table layout mismatch")
    if "u_cp_ea_tbl" in labels:
        base16 = labels["u_cp_ea_tbl"]
        if labels.get("u_cp_imm_chk") != base16 + 16 or labels.get("u_cp_ea_reg_in") != base16 + 20:
            raise ValueError("u_cp_ea_tbl 16-entry hardware <ea> dispatch table layout mismatch")
    if "u_ea_full_tbl" in labels:
        base_ef = labels["u_ea_full_tbl"]
        if labels.get("u_ea_full_slow") != base_ef + 7:
            raise ValueError("u_ea_full_tbl 8-entry hardware full-extension dispatch table layout mismatch")

    default_word = pack_uword(
        REG_SEL["SEL_NONE"],
        REG_SEL["SEL_NONE"],
        REG_SEL["SEL_NONE"],
        OP_SIZE["SZ_LONG"],
        EU_OP["EU_PASS_A"],
        CC_MODE["CC_KEEP"],
        AU_OP["AU_NOP"],
        MEM_OP["MEM_NOP"],
        PMMU_OP["PMMU_NOP"],
        SEQ_OP["SEQ_NEXT"],
        COND_SEL["COND_NEVER"],
        0,
        0,
        0,
        0,
        0,
    )
    rom: List[int] = [default_word] * UCODE_DEPTH

    for lineno, addr, spec in inst_records:
        fields: Dict[str, str] = {}
        for tok in spec.split(","):
            tok = tok.strip()
            if not tok:
                continue
            if "=" not in tok:
                raise ValueError(f"{uasm_path}:{lineno}: malformed token '{tok}'")
            k, v = [x.strip() for x in tok.split("=", 1)]
            if k in fields:
                raise ValueError(f"{uasm_path}:{lineno}: duplicate field '{k}'")
            fields[k] = v

        allowed_keys = {
            "a",
            "b",
            "d",
            "sz",
            "eu",
            "cc",
            "au",
            "mem",
            "pmmu",
            "seq",
            "cond",
            "goto",
            "imm",
            "wait",
            "mdr",
            "priv",
        }
        unknown = set(fields.keys()) - allowed_keys
        if unknown:
            raise ValueError(f"{uasm_path}:{lineno}: unknown field(s) {sorted(unknown)}")

        try:
            a_sel = REG_SEL[fields.get("a", "SEL_NONE")]
            b_sel = REG_SEL[fields.get("b", "SEL_NONE")]
            d_dst = REG_SEL[fields.get("d", "SEL_NONE")]
            op_size = OP_SIZE[fields.get("sz", "SZ_LONG")]
            eu_op = EU_OP[fields.get("eu", "EU_PASS_A")]
            cc_mode = CC_MODE[fields.get("cc", "CC_KEEP")]
            au_op = AU_OP[fields.get("au", "AU_NOP")]
            mem_op = MEM_OP[fields.get("mem", "MEM_NOP")]
            pmmu_op = PMMU_OP[fields.get("pmmu", "PMMU_NOP")]
            seq_op = SEQ_OP[fields.get("seq", "SEQ_NEXT")]
            cond_sel = COND_SEL[fields.get("cond", "COND_NEVER")]
        except KeyError as exc:
            raise ValueError(f"{uasm_path}:{lineno}: invalid enum constant {exc}") from exc

        if "goto" in fields:
            tgt_sym = fields["goto"]
            if tgt_sym in labels:
                target_upc = labels[tgt_sym]
            else:
                target_upc = int(tgt_sym, 0)
            if "cond" not in fields:
                raise ValueError(
                    f"{uasm_path}:{lineno}: 'goto={tgt_sym}' requires explicit 'cond=...'"
                )
        else:
            target_upc = 0

        imm16 = int(fields.get("imm", "0"), 0) & 0xFFFF
        wait_mem_eu = int(fields.get("wait", "0"), 0) & 0x1
        latch_mdr = int(fields.get("mdr", "0"), 0) & 0x1
        priv_req = int(fields.get("priv", "0"), 0) & 0x1

        rom[addr] = pack_uword(
            a_sel,
            b_sel,
            d_dst,
            op_size,
            eu_op,
            cc_mode,
            au_op,
            mem_op,
            pmmu_op,
            seq_op,
            cond_sel,
            target_upc,
            imm16,
            wait_mem_eu,
            latch_mdr,
            priv_req,
        )

    return rom, labels, len(inst_records)


def ir_to_dec_idx(ir: int, cpu_model: int) -> int:
    """Deterministic 16-bit IR -> 11-bit (0..2047) equivalence-class compressor.

    Matches rtl/cpu/mc68030/mc68030_ucode_rom.sv bit-for-bit.
    """
    line = (ir >> 12) & 0xF
    r11_9 = (ir >> 9) & 0x7
    b8 = (ir >> 8) & 0x1
    b7_6 = (ir >> 6) & 0x3
    m5_3 = (ir >> 3) & 0x7
    r2_0 = ir & 0x7

    ea_bad = (m5_3 == 7) and (r2_0 > 4)
    ea12 = m5_3 if (m5_3 != 7) else (7 + r2_0)

    if line == 0x0:
        if ea_bad:
            return IDX_ILLEGAL
        if b8 == 0:
            if (cpu_model != MODEL_MC68020) and (r11_9 == 3) and (b7_6 == 3):
                return IDX_ILLEGAL
            grp = (r11_9 << 2) | b7_6  # 0..31
        else:
            grp = 32 + b7_6  # 32..35
        return grp * 12 + ea12

    if line in (0x1, 0x2, 0x3):
        if ea_bad:
            return IDX_ILLEGAL
        dm = (ir >> 6) & 0x7
        if dm != 7:
            dst = dm
        elif r11_9 == 0:
            dst = 7
        elif r11_9 == 1:
            dst = 8
        else:
            return IDX_ILLEGAL

        if line == 0x1:  # MOVE.B (MOVEA.B dst==1 is always illegal)
            if dst == 1:
                return IDX_ILLEGAL
            move_off = 0 if (dst == 0) else (dst - 1)  # 0..7
        elif line == 0x2:  # MOVE.L / MOVEA.L
            move_off = 8 + dst  # 8..16
        else:  # 0x3 MOVE.W / MOVEA.W
            move_off = 17 + dst  # 17..25
        grp = 36 + move_off  # 36..61
        return grp * 12 + ea12

    if line == 0x4:
        if b8 == 0:
            if r11_9 <= 6:
                if ea_bad:
                    return IDX_ILLEGAL
                grp = 62 + ((r11_9 << 2) | b7_6)  # 62..89
                return grp * 12 + ea12
            # r11_9 == 7 ($4E00..$4EFF)
            if b7_6 == 0:
                return IDX_ILLEGAL
            if b7_6 == 1:  # $4E40..$4E7F
                op5_0 = ir & 0x3F
                if (op5_0 >> 4) == 0:  # $4E40..$4E4F TRAP #0..15
                    return IDX_4E_BASE + 0
                if m5_3 == 2:  # $4E50..$4E57 LINK.W
                    return IDX_4E_BASE + 1
                if m5_3 == 3:  # $4E58..$4E5F UNLK
                    return IDX_4E_BASE + 2
                if m5_3 == 4:  # $4E60..$4E67 MOVE An,USP
                    return IDX_4E_BASE + 3
                if m5_3 == 5:  # $4E68..$4E6F MOVE USP,An
                    return IDX_4E_BASE + 4
                if m5_3 == 6:  # $4E70..$4E77 RESET..RTR
                    return IDX_4E_BASE + 5 + r2_0
                # m5_3 == 7: $4E7A/$4E7B MOVEC
                if r2_0 == 2:
                    return IDX_4E_BASE + 13
                if r2_0 == 3:
                    return IDX_4E_BASE + 14
                return IDX_ILLEGAL
            if ea_bad:
                return IDX_ILLEGAL
            grp = 90 if (b7_6 == 2) else 91  # JSR (90), JMP (91)
            return grp * 12 + ea12
        # b8 == 1
        if b7_6 == 1:
            return IDX_ILLEGAL
        if b7_6 == 3 and r11_9 == 4 and m5_3 == 0:
            return IDX_EXTB_L  # $49C0..$49C7 EXTB.L Dn
        if ea_bad:
            return IDX_ILLEGAL
        if b7_6 == 0:
            grp = 92  # CHK.L
        elif b7_6 == 2:
            grp = 93  # CHK.W
        else:
            grp = 94  # LEA
        return grp * 12 + ea12

    if line == 0x5:
        if ea_bad:
            return IDX_ILLEGAL
        if ((ir >> 8) & 0xF) == 1 and ((ir >> 3) & 0x1F) == 0b11_001:
            return IDX_DBF
        if b7_6 != 3:
            sub = (3 if b8 else 0) + b7_6  # 0..5
            grp = 95 + sub  # 95..100
        else:
            grp = 101  # Scc / DBcc / TRAPcc
        return grp * 12 + ea12

    if line == 0x6:
        cc = (ir >> 8) & 0xF
        disp8 = ir & 0xFF
        c_cls = 0 if (cc == 0) else (1 if (cc == 1) else 2)
        d_cls = 0 if (disp8 == 0x00) else (1 if (disp8 == 0xFF) else 2)
        return IDX_BCC_BASE + c_cls * 3 + d_cls

    if line == 0x7:
        return IDX_MOVEQ if (b8 == 0) else IDX_ILLEGAL

    if line == 0x8:
        if ea_bad:
            return IDX_ILLEGAL
        grp = 102 + ((ir >> 6) & 0x7)  # 102..109
        return grp * 12 + ea12

    if line == 0x9:
        if ea_bad:
            return IDX_ILLEGAL
        grp = 110 + ((ir >> 6) & 0x7)  # 110..117
        return grp * 12 + ea12

    if line == 0xA:
        return IDX_LINEA

    if line == 0xB:
        if ea_bad:
            return IDX_ILLEGAL
        grp = 118 + ((ir >> 6) & 0x7)  # 118..125
        return grp * 12 + ea12

    if line == 0xC:
        if ea_bad:
            return IDX_ILLEGAL
        grp = 126 + ((ir >> 6) & 0x7)  # 126..133
        return grp * 12 + ea12

    if line == 0xD:
        if ea_bad:
            return IDX_ILLEGAL
        grp = 134 + ((ir >> 6) & 0x7)  # 134..141
        return grp * 12 + ea12

    if line == 0xE:
        if b7_6 != 3:
            # Register shift/rotate: b7_6 in 0..2, {b8, ir[5:3]} in 0..15 -> 48 slots
            sh4 = (b8 << 3) | m5_3
            return IDX_RSHIFT_BASE + b7_6 * 16 + sh4
        if ea_bad:
            return IDX_ILLEGAL
        grp = 142 + ((ir >> 8) & 0xF)  # 142..157 (8 mem shifts + 8 BF* ops)
        return grp * 12 + ea12

    # line == 0xF (PMMU CpID=0 / FPU CpID=1 / Line-F)
    if r11_9 == 0:  # CpID == 0 ($F000..$F1FF)
        if (cpu_model == MODEL_MC68030) and ((ir >> 6) & 0x7) == 0:
            if ea_bad:
                return IDX_PMMU_BAD_EA
            return 158 * 12 + ea12
        return IDX_LINEF

    if r11_9 == 1:  # CpID == 1 ($F200..$F3FF)
        cp_type = (ir >> 6) & 0x7
        if cp_type == 2:
            return IDX_CPBCC_W
        if cp_type == 3:
            return IDX_CPBCC_L
        if cp_type == 0:
            if ea_bad:
                return IDX_CPGEN_BAD_EA
            return 159 * 12 + ea12
        if cp_type == 1:
            if ea_bad:
                return IDX_LINEF
            return 160 * 12 + ea12
        if cp_type == 4:
            if ea_bad:
                return IDX_LINEF
            return 161 * 12 + ea12
        if cp_type == 5:
            if ea_bad:
                return IDX_LINEF
            return 162 * 12 + ea12
        return IDX_LINEF

    return IDX_LINEF


def decode_ir_exact(ir: int, cpu_model: int, L: Dict[str, int]) -> DecEntry:
    """Reference M68000/68020/68030 primary opcode decoder on raw 16-bit IR."""
    ill = DecEntry(exec_uaddr=L["u_illegal_trap"], is_illegal=1)
    linea = DecEntry(exec_uaddr=L["u_linea_trap"], is_linea=1)
    linef = DecEntry(exec_uaddr=L["u_linef_trap"], is_linef=1)

    line = (ir >> 12) & 0xF
    r11_9 = (ir >> 9) & 0x7
    b8 = (ir >> 8) & 0x1
    b7_6 = (ir >> 6) & 0x3
    m5_3 = (ir >> 3) & 0x7
    r2_0 = ir & 0x7

    ea_dn = m5_3 == 0
    ea_an = m5_3 == 1
    ea_ind = m5_3 == 2
    ea_pi = m5_3 == 3
    ea_pd = m5_3 == 4
    ea_d16 = m5_3 == 5
    ea_idx = m5_3 == 6
    ea_absw = (m5_3 == 7) and (r2_0 == 0)
    ea_absl = (m5_3 == 7) and (r2_0 == 1)
    ea_pcd = (m5_3 == 7) and (r2_0 == 2)
    ea_pci = (m5_3 == 7) and (r2_0 == 3)
    ea_imm = (m5_3 == 7) and (r2_0 == 4)
    ea_bad = (m5_3 == 7) and (r2_0 > 4)
    ea_any = not ea_bad

    ea_mem = (
        ea_ind
        or ea_pi
        or ea_pd
        or ea_d16
        or ea_idx
        or ea_absw
        or ea_absl
        or ea_pcd
        or ea_pci
    )
    ea_memalt = ea_ind or ea_pi or ea_pd or ea_d16 or ea_idx or ea_absw or ea_absl
    ea_ctrl = ea_ind or ea_d16 or ea_idx or ea_absw or ea_absl or ea_pcd or ea_pci
    ea_ctrlalt = ea_ind or ea_d16 or ea_idx or ea_absw or ea_absl
    ea_data = ea_dn or ea_mem or ea_imm
    ea_dataalt = ea_dn or ea_memalt

    def ea_val_sub(sz: int) -> int:
        if ea_ind:
            return L["ea_val_ind"]
        if ea_pi:
            return L["ea_val_pi"]
        if ea_pd:
            return L["ea_val_pd"]
        if ea_d16:
            return L["ea_val_d16"]
        if ea_idx:
            return L["ea_val_idx"]
        if ea_absw:
            return L["ea_val_absw"]
        if ea_absl:
            return L["ea_val_absl"]
        if ea_pcd:
            return L["ea_val_pcd16"]
        if ea_pci:
            return L["ea_val_pcidx"]
        if ea_imm:
            return L["ea_val_imm32"] if (sz == OP_SIZE["SZ_LONG"]) else L["ea_val_imm16"]
        raise AssertionError("ea_val_sub called on register/invalid EA")

    def ea_addr_sub() -> int:
        if ea_ind:
            return L["ea_addr_ind"]
        if ea_pi:
            return L["ea_addr_pi"]
        if ea_pd:
            return L["ea_addr_pd"]
        if ea_d16:
            return L["ea_addr_d16"]
        if ea_idx:
            return L["ea_addr_idx"]
        if ea_absw:
            return L["ea_addr_absw"]
        if ea_absl:
            return L["ea_addr_absl"]
        if ea_pcd:
            return L["ea_addr_pcd16"]
        if ea_pci:
            return L["ea_addr_pcidx"]
        raise AssertionError("ea_addr_sub called on register/imm/invalid EA")

    def ea_imm_then_val_sub(imm_is_32: bool) -> int:
        p = "ea_imm32_then_" if imm_is_32 else "ea_imm16_then_"
        if ea_ind:
            return L[p + "ind"]
        if ea_pi:
            return L[p + "pi"]
        if ea_pd:
            return L[p + "pd"]
        if ea_d16:
            return L[p + "d16"]
        if ea_idx:
            return L[p + "idx"]
        if ea_absw:
            return L[p + "absw"]
        if ea_absl:
            return L[p + "absl"]
        if ea_pcd:
            return L[p + "pcd16"]
        if ea_pci:
            return L[p + "pcidx"]
        if ea_imm:
            return L["ea_imm16_then_imm32"] if imm_is_32 else L["ea_imm16_then_imm16"]
        raise AssertionError("ea_imm_then_val_sub invalid EA")

    def ea_ctrlword_then_addr_sub() -> int:
        if ea_ind:
            return L["ea_bf_then_ind"]
        if ea_pi:
            return L["ea_bf_then_pi"]
        if ea_pd:
            return L["ea_bf_then_pd"]
        if ea_d16:
            return L["ea_bf_then_d16"]
        if ea_idx:
            return L["ea_bf_then_idx"]
        if ea_absw:
            return L["ea_bf_then_absw"]
        if ea_absl:
            return L["ea_bf_then_absl"]
        if ea_pcd:
            return L["ea_bf_then_pcd16"]
        if ea_pci:
            return L["ea_bf_then_pcidx"]
        raise AssertionError("ea_ctrlword_then_addr_sub invalid EA")

    # ------------------------------------------------------------------ Line $0
    if line == 0x0:
        if b8 == 1:
            if ea_an:
                # MOVEP.{W,L}
                sz = OP_SIZE["SZ_LONG"] if (b7_6 & 1) else OP_SIZE["SZ_WORD"]
                if b7_6 == 0:
                    ex = L["u_movep_mem_to_dn_w"]
                elif b7_6 == 1:
                    ex = L["u_movep_mem_to_dn_l"]
                elif b7_6 == 2:
                    ex = L["u_movep_dn_to_mem_w"]
                else:
                    ex = L["u_movep_dn_to_mem_l"]
                return DecEntry(exec_uaddr=ex, op_size=sz)
            # Dynamic BTST / BCHG / BCLR / BSET Dn,<ea>
            dyn_names = ["btst", "bchg", "bclr", "bset"]
            op_name = dyn_names[b7_6]
            is_btst = b7_6 == 0
            if ea_dn:
                return DecEntry(
                    exec_uaddr=L[f"u_{op_name}_dyn_dn"],
                    op_size=OP_SIZE["SZ_LONG"],
                )
            if is_btst and (ea_mem or ea_imm):
                return DecEntry(
                    ea_uaddr=ea_val_sub(OP_SIZE["SZ_BYTE"]),
                    exec_uaddr=L["u_btst_dyn_ea"],
                    op_size=OP_SIZE["SZ_BYTE"],
                    use_ea_sub=1,
                    ea_read_val=1,
                )
            if (not is_btst) and ea_memalt:
                return DecEntry(
                    ea_uaddr=ea_val_sub(OP_SIZE["SZ_BYTE"]),
                    exec_uaddr=L[f"u_{op_name}_dyn_ea"],
                    op_size=OP_SIZE["SZ_BYTE"],
                    use_ea_sub=1,
                    ea_read_val=1,
                    ea_is_rmw=1,
                )
            return ill

        if r11_9 == 4:
            # Static BTST / BCHG / BCLR / BSET #imm,<ea>
            st_names = ["btst", "bchg", "bclr", "bset"]
            op_name = st_names[b7_6]
            is_btst = b7_6 == 0
            if ea_dn:
                return DecEntry(
                    exec_uaddr=L[f"u_{op_name}_imm_dn"],
                    op_size=OP_SIZE["SZ_LONG"],
                )
            if (ea_mem if is_btst else ea_memalt):
                return DecEntry(
                    ea_uaddr=ea_imm_then_val_sub(False),
                    exec_uaddr=L[f"u_{op_name}_imm_ea"],
                    op_size=OP_SIZE["SZ_BYTE"],
                    use_ea_sub=1,
                    ea_read_val=1,
                    ea_is_rmw=(0 if is_btst else 1),
                )
            return ill

        if b7_6 == 3:
            # CHK2/CMP2 (r11_9 in 0,1,2), CALLM/RTM (r11_9==3 on 68020), CAS/CAS2 (r11_9 in 5,6,7)
            if r11_9 in (0, 1, 2):
                if not ea_ctrl:
                    return ill
                return DecEntry(
                    ea_uaddr=ea_ctrlword_then_addr_sub(),
                    exec_uaddr=L["u_chk2_cmp2"],
                    op_size=r11_9,
                    use_ea_sub=1,
                    chg_of_flow=1,
                )
            if r11_9 == 3:
                if cpu_model != MODEL_MC68020:
                    return ill
                if ea_dn or ea_an:
                    return DecEntry(
                        exec_uaddr=L["u_rtm"],
                        op_size=OP_SIZE["SZ_LONG"],
                        chg_of_flow=1,
                    )
                if ea_ctrl:
                    return DecEntry(
                        ea_uaddr=ea_addr_sub(),
                        exec_uaddr=L["u_callm"],
                        op_size=OP_SIZE["SZ_LONG"],
                        use_ea_sub=1,
                        chg_of_flow=1,
                    )
                return ill
            if r11_9 in (5, 6, 7):
                cas_sz = r11_9 - 5  # 0=.B, 1=.W, 2=.L
                if ea_imm and r11_9 in (6, 7):
                    return DecEntry(
                        exec_uaddr=L["u_cas2"],
                        op_size=cas_sz,
                        ea_is_rmw=1,
                    )
                if ea_memalt:
                    return DecEntry(
                        ea_uaddr=ea_ctrlword_then_addr_sub(),
                        exec_uaddr=L["u_cas"],
                        op_size=cas_sz,
                        use_ea_sub=1,
                        ea_is_rmw=1,
                    )
                return ill
            return ill

        if r11_9 == 7:
            # MOVES.{B,W,L}
            if not ea_memalt:
                return ill
            return DecEntry(
                ea_uaddr=ea_ctrlword_then_addr_sub(),
                exec_uaddr=L["u_moves"],
                op_size=b7_6,
                use_ea_sub=1,
                priv_inst=1,
            )

        # ORI (0), ANDI (1), SUBI (2), ADDI (3), EORI (5), CMPI (6)
        imm_ops = {0: "ori", 1: "andi", 2: "subi", 3: "addi", 5: "eori", 6: "cmpi"}
        op_name = imm_ops[r11_9]
        if ea_imm and r11_9 in (0, 1, 5) and b7_6 in (0, 1):
            if b7_6 == 0:
                return DecEntry(
                    exec_uaddr=L[f"u_{op_name}_ccr"],
                    op_size=OP_SIZE["SZ_BYTE"],
                    chg_of_flow=1,
                )
            return DecEntry(
                exec_uaddr=L[f"u_{op_name}_sr"],
                op_size=OP_SIZE["SZ_WORD"],
                priv_inst=1,
                chg_of_flow=1,
            )
        if ea_dn:
            suf = "32" if (b7_6 == OP_SIZE["SZ_LONG"]) else "16"
            return DecEntry(
                exec_uaddr=L[f"u_{op_name}_dn_{suf}"],
                op_size=b7_6,
            )
        is_cmpi = r11_9 == 6
        if (ea_mem if is_cmpi else ea_memalt):
            return DecEntry(
                ea_uaddr=ea_imm_then_val_sub(b7_6 == OP_SIZE["SZ_LONG"]),
                exec_uaddr=L[f"u_{op_name}_ea"],
                op_size=b7_6,
                use_ea_sub=1,
                ea_read_val=1,
                ea_is_rmw=(0 if is_cmpi else 1),
            )
        return ill

    # -------------------------------------------------------- Lines $1, $2, $3
    if line in (0x1, 0x2, 0x3):
        sz = (
            OP_SIZE["SZ_BYTE"]
            if (line == 0x1)
            else (OP_SIZE["SZ_LONG"] if (line == 0x2) else OP_SIZE["SZ_WORD"])
        )
        if (not ea_any) or (ea_an and sz == OP_SIZE["SZ_BYTE"]):
            return ill
        dm = (ir >> 6) & 0x7
        dst_names = {
            0: "dn",
            1: "an",
            2: "ind",
            3: "pi",
            4: "pd",
            5: "d16",
            6: "idx",
        }
        if dm == 7:
            if r11_9 == 0:
                dst_tag = "absw"
            elif r11_9 == 1:
                dst_tag = "absl"
            else:
                return ill
        else:
            dst_tag = dst_names[dm]

        if dst_tag == "an":
            if sz == OP_SIZE["SZ_BYTE"]:
                return ill
            w_l = "w" if (sz == OP_SIZE["SZ_WORD"]) else "l"
            if ea_dn:
                return DecEntry(exec_uaddr=L[f"u_movea_dn_{w_l}"], op_size=sz)
            if ea_an:
                return DecEntry(exec_uaddr=L[f"u_movea_an_{w_l}"], op_size=sz)
            return DecEntry(
                ea_uaddr=ea_val_sub(sz),
                exec_uaddr=L[f"u_movea_ea_{w_l}"],
                op_size=sz,
                use_ea_sub=1,
                ea_read_val=1,
            )

        if ea_dn:
            return DecEntry(exec_uaddr=L[f"u_move_dn_to_{dst_tag}"], op_size=sz)
        if ea_an:
            return DecEntry(exec_uaddr=L[f"u_move_an_to_{dst_tag}"], op_size=sz)
        return DecEntry(
            ea_uaddr=ea_val_sub(sz),
            exec_uaddr=L[f"u_move_ea_to_{dst_tag}"],
            op_size=sz,
            use_ea_sub=1,
            ea_read_val=1,
        )

    # ------------------------------------------------------------------ Line $4
    if line == 0x4:
        if b8 == 1:
            if b7_6 == 3:
                if r11_9 == 4 and ea_dn:
                    return DecEntry(
                        exec_uaddr=L["u_extb_l"],
                        op_size=OP_SIZE["SZ_LONG"],
                    )
                if not ea_ctrl:
                    return ill
                return DecEntry(
                    ea_uaddr=ea_addr_sub(),
                    exec_uaddr=L["u_lea"],
                    op_size=OP_SIZE["SZ_LONG"],
                    use_ea_sub=1,
                )
            if b7_6 in (0, 2):
                chk_sz = OP_SIZE["SZ_WORD"] if (b7_6 == 2) else OP_SIZE["SZ_LONG"]
                if not ea_data:
                    return ill
                if ea_dn:
                    return DecEntry(
                        exec_uaddr=L["u_chk_dn"],
                        op_size=chk_sz,
                        chg_of_flow=1,
                    )
                return DecEntry(
                    ea_uaddr=ea_val_sub(chk_sz),
                    exec_uaddr=L["u_chk_ea"],
                    op_size=chk_sz,
                    use_ea_sub=1,
                    ea_read_val=1,
                    chg_of_flow=1,
                )
            return ill

        if r11_9 == 0:  # NEGX / MOVE from SR
            if b7_6 == 3:
                if not ea_dataalt:
                    return ill
                if ea_dn:
                    return DecEntry(
                        exec_uaddr=L["u_move_from_sr_dn"],
                        op_size=OP_SIZE["SZ_WORD"],
                        priv_inst=1,
                    )
                return DecEntry(
                    ea_uaddr=ea_addr_sub(),
                    exec_uaddr=L["u_move_from_sr_ea"],
                    op_size=OP_SIZE["SZ_WORD"],
                    use_ea_sub=1,
                    priv_inst=1,
                )
            if ea_dn:
                return DecEntry(exec_uaddr=L["u_negx_dn"], op_size=b7_6)
            if ea_memalt:
                return DecEntry(
                    ea_uaddr=ea_val_sub(b7_6),
                    exec_uaddr=L["u_negx_ea"],
                    op_size=b7_6,
                    use_ea_sub=1,
                    ea_read_val=1,
                    ea_is_rmw=1,
                )
            return ill

        if r11_9 == 1:  # CLR / MOVE from CCR
            if b7_6 == 3:
                if not ea_dataalt:
                    return ill
                if ea_dn:
                    return DecEntry(
                        exec_uaddr=L["u_move_from_ccr_dn"],
                        op_size=OP_SIZE["SZ_WORD"],
                    )
                return DecEntry(
                    ea_uaddr=ea_addr_sub(),
                    exec_uaddr=L["u_move_from_ccr_ea"],
                    op_size=OP_SIZE["SZ_WORD"],
                    use_ea_sub=1,
                )
            if ea_dn:
                return DecEntry(exec_uaddr=L["u_clr_dn"], op_size=b7_6)
            if ea_memalt:
                return DecEntry(
                    ea_uaddr=ea_addr_sub(),
                    exec_uaddr=L["u_clr_ea"],
                    op_size=b7_6,
                    use_ea_sub=1,
                )
            return ill

        if r11_9 == 2:  # NEG / MOVE to CCR
            if b7_6 == 3:
                if not ea_data:
                    return ill
                if ea_dn:
                    return DecEntry(
                        exec_uaddr=L["u_move_to_ccr_dn"],
                        op_size=OP_SIZE["SZ_WORD"],
                    )
                return DecEntry(
                    ea_uaddr=ea_val_sub(OP_SIZE["SZ_WORD"]),
                    exec_uaddr=L["u_move_to_ccr_ea"],
                    op_size=OP_SIZE["SZ_WORD"],
                    use_ea_sub=1,
                    ea_read_val=1,
                )
            if ea_dn:
                return DecEntry(exec_uaddr=L["u_neg_dn"], op_size=b7_6)
            if ea_memalt:
                return DecEntry(
                    ea_uaddr=ea_val_sub(b7_6),
                    exec_uaddr=L["u_neg_ea"],
                    op_size=b7_6,
                    use_ea_sub=1,
                    ea_read_val=1,
                    ea_is_rmw=1,
                )
            return ill

        if r11_9 == 3:  # NOT / MOVE to SR
            if b7_6 == 3:
                if not ea_data:
                    return ill
                if ea_dn:
                    return DecEntry(
                        exec_uaddr=L["u_move_to_sr_dn"],
                        op_size=OP_SIZE["SZ_WORD"],
                        priv_inst=1,
                        chg_of_flow=1,
                    )
                return DecEntry(
                    ea_uaddr=ea_val_sub(OP_SIZE["SZ_WORD"]),
                    exec_uaddr=L["u_move_to_sr_ea"],
                    op_size=OP_SIZE["SZ_WORD"],
                    use_ea_sub=1,
                    ea_read_val=1,
                    priv_inst=1,
                    chg_of_flow=1,
                )
            if ea_dn:
                return DecEntry(exec_uaddr=L["u_not_dn"], op_size=b7_6)
            if ea_memalt:
                return DecEntry(
                    ea_uaddr=ea_val_sub(b7_6),
                    exec_uaddr=L["u_not_ea"],
                    op_size=b7_6,
                    use_ea_sub=1,
                    ea_read_val=1,
                    ea_is_rmw=1,
                )
            return ill

        if r11_9 == 4:  # NBCD / LINK.L / SWAP / BKPT / PEA / EXT / MOVEM reg->mem
            if b7_6 == 0:
                if ea_an:
                    return DecEntry(
                        exec_uaddr=L["u_link_l"],
                        op_size=OP_SIZE["SZ_LONG"],
                    )
                if ea_dn:
                    return DecEntry(
                        exec_uaddr=L["u_nbcd_dn"],
                        op_size=OP_SIZE["SZ_BYTE"],
                    )
                if ea_memalt:
                    return DecEntry(
                        ea_uaddr=ea_val_sub(OP_SIZE["SZ_BYTE"]),
                        exec_uaddr=L["u_nbcd_ea"],
                        op_size=OP_SIZE["SZ_BYTE"],
                        use_ea_sub=1,
                        ea_read_val=1,
                        ea_is_rmw=1,
                    )
                return ill
            if b7_6 == 1:
                if ea_dn:
                    return DecEntry(
                        exec_uaddr=L["u_swap"],
                        op_size=OP_SIZE["SZ_LONG"],
                    )
                if ea_an:
                    return DecEntry(
                        exec_uaddr=L["u_bkpt"],
                        op_size=OP_SIZE["SZ_WORD"],
                        chg_of_flow=1,
                    )
                if ea_ctrl:
                    return DecEntry(
                        ea_uaddr=ea_addr_sub(),
                        exec_uaddr=L["u_pea"],
                        op_size=OP_SIZE["SZ_LONG"],
                        use_ea_sub=1,
                    )
                return ill
            # b7_6 in (2, 3): EXT.W / EXT.L / MOVEM reg->mem
            mm_sz = OP_SIZE["SZ_LONG"] if (b7_6 == 3) else OP_SIZE["SZ_WORD"]
            if ea_dn:
                return DecEntry(
                    exec_uaddr=L["u_ext_l"] if (b7_6 == 3) else L["u_ext_w"],
                    op_size=mm_sz,
                )
            if ea_pd:
                return DecEntry(
                    exec_uaddr=L["u_movem_to_mem_pd"],
                    op_size=mm_sz,
                )
            if ea_ctrlalt:
                return DecEntry(
                    ea_uaddr=ea_ctrlword_then_addr_sub(),
                    exec_uaddr=L["u_movem_to_mem_ea"],
                    op_size=mm_sz,
                    use_ea_sub=1,
                )
            return ill

        if r11_9 == 5:  # TST / TAS / ILLEGAL ($4AFC)
            if b7_6 == 3:
                if ea_imm:
                    return ill
                if ea_dn:
                    return DecEntry(
                        exec_uaddr=L["u_tas_dn"],
                        op_size=OP_SIZE["SZ_BYTE"],
                    )
                if ea_memalt:
                    return DecEntry(
                        ea_uaddr=ea_addr_sub(),
                        exec_uaddr=L["u_tas_ea"],
                        op_size=OP_SIZE["SZ_BYTE"],
                        use_ea_sub=1,
                        ea_is_rmw=1,
                    )
                return ill
            if (not ea_any) or (ea_an and b7_6 == OP_SIZE["SZ_BYTE"]):
                return ill
            if ea_dn:
                return DecEntry(exec_uaddr=L["u_tst_dn"], op_size=b7_6)
            if ea_an:
                return DecEntry(exec_uaddr=L["u_tst_an"], op_size=b7_6)
            return DecEntry(
                ea_uaddr=ea_val_sub(b7_6),
                exec_uaddr=L["u_tst_ea"],
                op_size=b7_6,
                use_ea_sub=1,
                ea_read_val=1,
            )

        if r11_9 == 6:  # MUL.L / DIV.L / MOVEM mem->reg
            if b7_6 in (0, 1):
                if not ea_data:
                    return ill
                op_l = "mul_l" if (b7_6 == 0) else "div_l"
                if ea_dn:
                    return DecEntry(
                        exec_uaddr=L[f"u_{op_l}_dn"],
                        op_size=OP_SIZE["SZ_LONG"],
                    )
                return DecEntry(
                    ea_uaddr=ea_imm_then_val_sub(ea_imm),
                    exec_uaddr=L[f"u_{op_l}_ea"],
                    op_size=OP_SIZE["SZ_LONG"],
                    use_ea_sub=1,
                    ea_read_val=1,
                )
            mm_sz = OP_SIZE["SZ_LONG"] if (b7_6 == 3) else OP_SIZE["SZ_WORD"]
            if ea_pi:
                return DecEntry(
                    exec_uaddr=L["u_movem_to_reg_pi"],
                    op_size=mm_sz,
                )
            if ea_ctrl:
                return DecEntry(
                    ea_uaddr=ea_ctrlword_then_addr_sub(),
                    exec_uaddr=L["u_movem_to_reg_ea"],
                    op_size=mm_sz,
                    use_ea_sub=1,
                )
            return ill

        # r11_9 == 7 ($4E00..$4EFF)
        if b7_6 == 0:
            return ill
        if b7_6 == 1:
            op5_0 = ir & 0x3F
            if (op5_0 >> 4) == 0:
                return DecEntry(exec_uaddr=L["u_trap"], chg_of_flow=1)
            if m5_3 == 2:
                return DecEntry(exec_uaddr=L["u_link_w"], op_size=OP_SIZE["SZ_WORD"])
            if m5_3 == 3:
                return DecEntry(exec_uaddr=L["u_unlk"], op_size=OP_SIZE["SZ_LONG"])
            if m5_3 == 4:
                return DecEntry(exec_uaddr=L["u_move_an_to_usp"], priv_inst=1)
            if m5_3 == 5:
                return DecEntry(exec_uaddr=L["u_move_usp_to_an"], priv_inst=1)
            if m5_3 == 6:
                misc_tbl = {
                    0: DecEntry(exec_uaddr=L["u_reset_inst"], priv_inst=1),
                    1: DecEntry(exec_uaddr=L["u_nop"]),
                    2: DecEntry(exec_uaddr=L["u_stop"], priv_inst=1, chg_of_flow=1),
                    3: DecEntry(exec_uaddr=L["u_rte"], priv_inst=1, chg_of_flow=1),
                    4: DecEntry(exec_uaddr=L["u_rtd"], chg_of_flow=1),
                    5: DecEntry(exec_uaddr=L["u_rts"], chg_of_flow=1),
                    6: DecEntry(exec_uaddr=L["u_trapv"], chg_of_flow=1),
                    7: DecEntry(exec_uaddr=L["u_rtr"], chg_of_flow=1),
                }
                return misc_tbl[r2_0]
            if r2_0 == 2:
                return DecEntry(exec_uaddr=L["u_movec_rc_to_rn"], priv_inst=1)
            if r2_0 == 3:
                return DecEntry(exec_uaddr=L["u_movec_rn_to_rc"], priv_inst=1)
            return ill
        if not ea_ctrl:
            return ill
        return DecEntry(
            ea_uaddr=ea_addr_sub(),
            exec_uaddr=L["u_jsr"] if (b7_6 == 2) else L["u_jmp"],
            op_size=OP_SIZE["SZ_LONG"],
            use_ea_sub=1,
            chg_of_flow=1,
        )

    # ------------------------------------------------------------------ Line $5
    if line == 0x5:
        if b7_6 == 3:
            if ea_an:
                cc = (ir >> 8) & 0xF
                return DecEntry(
                    exec_uaddr=L["u_dbf"] if (cc == 1) else L["u_dbcc"],
                    op_size=OP_SIZE["SZ_WORD"],
                    chg_of_flow=1,
                )
            if ea_pcd:
                return DecEntry(
                    exec_uaddr=L["u_trapcc_w"],
                    op_size=OP_SIZE["SZ_WORD"],
                    chg_of_flow=1,
                )
            if ea_pci:
                return DecEntry(
                    exec_uaddr=L["u_trapcc_l"],
                    op_size=OP_SIZE["SZ_LONG"],
                    chg_of_flow=1,
                )
            if ea_imm:
                return DecEntry(
                    exec_uaddr=L["u_trapcc_none"],
                    op_size=OP_SIZE["SZ_WORD"],
                    chg_of_flow=1,
                )
            if ea_dn:
                return DecEntry(
                    exec_uaddr=L["u_scc_dn"],
                    op_size=OP_SIZE["SZ_BYTE"],
                )
            if ea_memalt:
                return DecEntry(
                    ea_uaddr=ea_addr_sub(),
                    exec_uaddr=L["u_scc_ea"],
                    op_size=OP_SIZE["SZ_BYTE"],
                    use_ea_sub=1,
                )
            return ill
        qop = "subq" if b8 else "addq"
        if ea_dn:
            return DecEntry(exec_uaddr=L[f"u_{qop}_dn"], op_size=b7_6)
        if ea_an:
            if b7_6 == OP_SIZE["SZ_BYTE"]:
                return ill
            return DecEntry(exec_uaddr=L[f"u_{qop}_an"], op_size=OP_SIZE["SZ_LONG"])
        if ea_memalt:
            return DecEntry(
                ea_uaddr=ea_val_sub(b7_6),
                exec_uaddr=L[f"u_{qop}_ea"],
                op_size=b7_6,
                use_ea_sub=1,
                ea_read_val=1,
                ea_is_rmw=1,
            )
        return ill

    # ------------------------------------------------------------------ Line $6
    if line == 0x6:
        cc = (ir >> 8) & 0xF
        disp8 = ir & 0xFF
        b_name = "bra" if (cc == 0) else ("bsr" if (cc == 1) else "bcc")
        if disp8 == 0x00:
            return DecEntry(
                exec_uaddr=L[f"u_{b_name}_w"],
                op_size=OP_SIZE["SZ_WORD"],
                chg_of_flow=1,
            )
        if disp8 == 0xFF:
            return DecEntry(
                exec_uaddr=L[f"u_{b_name}_l"],
                op_size=OP_SIZE["SZ_LONG"],
                chg_of_flow=1,
            )
        return DecEntry(
            exec_uaddr=L[f"u_{b_name}_b"],
            op_size=OP_SIZE["SZ_BYTE"],
            chg_of_flow=1,
        )

    # ------------------------------------------------------------------ Line $7
    if line == 0x7:
        if b8:
            return ill
        return DecEntry(exec_uaddr=L["u_moveq"], op_size=OP_SIZE["SZ_LONG"])

    # ------------------------------------------------------------------ Line $8
    if line == 0x8:
        opm = (ir >> 6) & 0x7
        if opm in (3, 7):
            if not ea_data:
                return ill
            div_tag = "divs_w" if (opm == 7) else "divu_w"
            if ea_dn:
                return DecEntry(exec_uaddr=L[f"u_{div_tag}_dn"], op_size=OP_SIZE["SZ_WORD"])
            return DecEntry(
                ea_uaddr=ea_val_sub(OP_SIZE["SZ_WORD"]),
                exec_uaddr=L[f"u_{div_tag}_ea"],
                op_size=OP_SIZE["SZ_WORD"],
                use_ea_sub=1,
                ea_read_val=1,
            )
        if opm == 4:
            if ea_dn:
                return DecEntry(exec_uaddr=L["u_sbcd_reg"], op_size=OP_SIZE["SZ_BYTE"])
            if ea_an:
                return DecEntry(exec_uaddr=L["u_sbcd_mem"], op_size=OP_SIZE["SZ_BYTE"], ea_is_rmw=1)
        if opm in (5, 6) and (ea_dn or ea_an):
            pk = "pack" if (opm == 5) else "unpk"
            rm = "reg" if ea_dn else "mem"
            return DecEntry(
                exec_uaddr=L[f"u_{pk}_{rm}"],
                op_size=OP_SIZE["SZ_BYTE"] if (opm == 5) else OP_SIZE["SZ_WORD"],
                ea_is_rmw=(0 if ea_dn else 1),
            )
        if opm in (4, 5, 6):
            if not ea_memalt:
                return ill
            return DecEntry(
                ea_uaddr=ea_val_sub(b7_6),
                exec_uaddr=L["u_or_dn_to_ea"],
                op_size=b7_6,
                use_ea_sub=1,
                ea_read_val=1,
                ea_is_rmw=1,
            )
        # opm in (0, 1, 2): OR <ea>,Dn
        if not ea_data:
            return ill
        if ea_dn:
            return DecEntry(exec_uaddr=L["u_or_dn_to_dn"], op_size=b7_6)
        return DecEntry(
            ea_uaddr=ea_val_sub(b7_6),
            exec_uaddr=L["u_or_ea_to_dn"],
            op_size=b7_6,
            use_ea_sub=1,
            ea_read_val=1,
        )

    # ------------------------------------------------------------ Lines $9, $D
    if line in (0x9, 0xD):
        opm = (ir >> 6) & 0x7
        alu_tag = "add" if (line == 0xD) else "sub"
        if opm in (3, 7):
            if not ea_any:
                return ill
            w_l = "l" if b8 else "w"
            sz = OP_SIZE["SZ_LONG"] if b8 else OP_SIZE["SZ_WORD"]
            if ea_dn:
                return DecEntry(exec_uaddr=L[f"u_{alu_tag}a_dn_{w_l}"], op_size=sz)
            if ea_an:
                return DecEntry(exec_uaddr=L[f"u_{alu_tag}a_an_{w_l}"], op_size=sz)
            return DecEntry(
                ea_uaddr=ea_val_sub(sz),
                exec_uaddr=L[f"u_{alu_tag}a_ea_{w_l}"],
                op_size=sz,
                use_ea_sub=1,
                ea_read_val=1,
            )
        if opm in (4, 5, 6):
            if ea_dn:
                return DecEntry(exec_uaddr=L[f"u_{alu_tag}x_reg"], op_size=b7_6)
            if ea_an:
                return DecEntry(exec_uaddr=L[f"u_{alu_tag}x_mem"], op_size=b7_6, ea_is_rmw=1)
            if ea_memalt:
                return DecEntry(
                    ea_uaddr=ea_val_sub(b7_6),
                    exec_uaddr=L[f"u_{alu_tag}_dn_to_ea"],
                    op_size=b7_6,
                    use_ea_sub=1,
                    ea_read_val=1,
                    ea_is_rmw=1,
                )
            return ill
        # opm in (0, 1, 2): SUB/ADD <ea>,Dn
        if (not ea_any) or (ea_an and b7_6 == OP_SIZE["SZ_BYTE"]):
            return ill
        if ea_dn:
            return DecEntry(exec_uaddr=L[f"u_{alu_tag}_dn_to_dn"], op_size=b7_6)
        if ea_an:
            return DecEntry(exec_uaddr=L[f"u_{alu_tag}_an_to_dn"], op_size=b7_6)
        return DecEntry(
            ea_uaddr=ea_val_sub(b7_6),
            exec_uaddr=L[f"u_{alu_tag}_ea_to_dn"],
            op_size=b7_6,
            use_ea_sub=1,
            ea_read_val=1,
        )

    # ------------------------------------------------------------------ Line $A
    if line == 0xA:
        return linea

    # ------------------------------------------------------------------ Line $B
    if line == 0xB:
        opm = (ir >> 6) & 0x7
        if opm in (3, 7):
            if not ea_any:
                return ill
            w_l = "l" if b8 else "w"
            sz = OP_SIZE["SZ_LONG"] if b8 else OP_SIZE["SZ_WORD"]
            if ea_dn:
                return DecEntry(exec_uaddr=L[f"u_cmpa_dn_{w_l}"], op_size=sz)
            if ea_an:
                return DecEntry(exec_uaddr=L[f"u_cmpa_an_{w_l}"], op_size=sz)
            return DecEntry(
                ea_uaddr=ea_val_sub(sz),
                exec_uaddr=L[f"u_cmpa_ea_{w_l}"],
                op_size=sz,
                use_ea_sub=1,
                ea_read_val=1,
            )
        if opm in (4, 5, 6):
            if ea_an:
                return DecEntry(exec_uaddr=L["u_cmpm"], op_size=b7_6)
            if ea_dn:
                return DecEntry(exec_uaddr=L["u_eor_dn_to_dn"], op_size=b7_6)
            if ea_memalt:
                return DecEntry(
                    ea_uaddr=ea_val_sub(b7_6),
                    exec_uaddr=L["u_eor_dn_to_ea"],
                    op_size=b7_6,
                    use_ea_sub=1,
                    ea_read_val=1,
                    ea_is_rmw=1,
                )
            return ill
        # opm in (0, 1, 2): CMP <ea>,Dn
        if (not ea_any) or (ea_an and b7_6 == OP_SIZE["SZ_BYTE"]):
            return ill
        if ea_dn:
            return DecEntry(exec_uaddr=L["u_cmp_dn_to_dn"], op_size=b7_6)
        if ea_an:
            return DecEntry(exec_uaddr=L["u_cmp_an_to_dn"], op_size=b7_6)
        return DecEntry(
            ea_uaddr=ea_val_sub(b7_6),
            exec_uaddr=L["u_cmp_ea_to_dn"],
            op_size=b7_6,
            use_ea_sub=1,
            ea_read_val=1,
        )

    # ------------------------------------------------------------------ Line $C
    if line == 0xC:
        opm = (ir >> 6) & 0x7
        if opm in (3, 7):
            if not ea_data:
                return ill
            mul_tag = "muls_w" if (opm == 7) else "mulu_w"
            if ea_dn:
                return DecEntry(exec_uaddr=L[f"u_{mul_tag}_dn"], op_size=OP_SIZE["SZ_WORD"])
            return DecEntry(
                ea_uaddr=ea_val_sub(OP_SIZE["SZ_WORD"]),
                exec_uaddr=L[f"u_{mul_tag}_ea"],
                op_size=OP_SIZE["SZ_WORD"],
                use_ea_sub=1,
                ea_read_val=1,
            )
        if opm == 4:
            if ea_dn:
                return DecEntry(exec_uaddr=L["u_abcd_reg"], op_size=OP_SIZE["SZ_BYTE"])
            if ea_an:
                return DecEntry(exec_uaddr=L["u_abcd_mem"], op_size=OP_SIZE["SZ_BYTE"], ea_is_rmw=1)
        if opm == 5 and ea_dn:
            return DecEntry(exec_uaddr=L["u_exg_dd"], op_size=OP_SIZE["SZ_LONG"])
        if opm == 5 and ea_an:
            return DecEntry(exec_uaddr=L["u_exg_aa"], op_size=OP_SIZE["SZ_LONG"])
        if opm == 6 and ea_an:
            return DecEntry(exec_uaddr=L["u_exg_da"], op_size=OP_SIZE["SZ_LONG"])
        if opm == 6 and ea_dn:
            return ill
        if opm in (4, 5, 6):
            if not ea_memalt:
                return ill
            return DecEntry(
                ea_uaddr=ea_val_sub(b7_6),
                exec_uaddr=L["u_and_dn_to_ea"],
                op_size=b7_6,
                use_ea_sub=1,
                ea_read_val=1,
                ea_is_rmw=1,
            )
        # opm in (0, 1, 2): AND <ea>,Dn
        if not ea_data:
            return ill
        if ea_dn:
            return DecEntry(exec_uaddr=L["u_and_dn_to_dn"], op_size=b7_6)
        return DecEntry(
            ea_uaddr=ea_val_sub(b7_6),
            exec_uaddr=L["u_and_ea_to_dn"],
            op_size=b7_6,
            use_ea_sub=1,
            ea_read_val=1,
        )

    # ------------------------------------------------------------------ Line $E
    if line == 0xE:
        sh_names = ["as", "ls", "rox", "ro"]
        if b7_6 != 3:
            st = (ir >> 3) & 0x3
            d_ch = "l" if b8 else "r"
            src = "reg" if ((ir >> 5) & 1) else "imm"
            return DecEntry(
                exec_uaddr=L[f"u_{sh_names[st]}{d_ch}_{src}"],
                op_size=b7_6,
                sub_mode=((b8 << 2) | st),
            )
        if ((ir >> 11) & 1) == 0:
            # Memory 1-bit shift/rotate (.W)
            if not ea_memalt:
                return ill
            st = (ir >> 9) & 0x3
            d_ch = "l" if b8 else "r"
            return DecEntry(
                ea_uaddr=ea_val_sub(OP_SIZE["SZ_WORD"]),
                exec_uaddr=L[f"u_{sh_names[st]}{d_ch}_mem"],
                op_size=OP_SIZE["SZ_WORD"],
                use_ea_sub=1,
                ea_read_val=1,
                ea_is_rmw=1,
                sub_mode=((b8 << 2) | st),
            )
        # Bitfield $E8C0..$EFFF
        bf_op = (ir >> 8) & 0x7
        bf_names = [
            "bftst",
            "bfextu",
            "bfchg",
            "bfexts",
            "bfclr",
            "bfffo",
            "bfset",
            "bfins",
        ]
        bf_ro = bf_op in (0, 1, 3, 5)
        if ea_dn:
            return DecEntry(
                exec_uaddr=L[f"u_{bf_names[bf_op]}_dn"],
                op_size=OP_SIZE["SZ_LONG"],
                sub_mode=bf_op,
            )
        if (ea_ctrl if bf_ro else ea_ctrlalt):
            return DecEntry(
                ea_uaddr=ea_ctrlword_then_addr_sub(),
                exec_uaddr=L[f"u_{bf_names[bf_op]}_mem"],
                op_size=OP_SIZE["SZ_LONG"],
                use_ea_sub=1,
                ea_is_rmw=(0 if bf_ro else 1),
                sub_mode=bf_op,
            )
        return ill

    # ------------------------------------------------------------------ Line $F
    if r11_9 == 0:  # CpID == 0 ($F000..$F1FF)
        if cpu_model != MODEL_MC68030:
            return linef
        if ((ir >> 6) & 0x7) != 0:
            return linef
        if ea_pcd or ea_pci or ea_imm or ea_bad:
            return DecEntry(exec_uaddr=L["u_pmmu_bad_ea"], priv_inst=1)
        if ea_dn or ea_an or ea_pi or ea_pd:
            return DecEntry(exec_uaddr=L["u_pmmu_reg_only"], priv_inst=1)
        # ea_ctrlalt: PMOVE / PLOAD / PFLUSH / PFLUSHA / PTEST
        return DecEntry(
            ea_uaddr=ea_ctrlword_then_addr_sub(),
            exec_uaddr=L["u_pmmu_ea"],
            op_size=OP_SIZE["SZ_LONG"],
            use_ea_sub=1,
            priv_inst=1,
        )

    if r11_9 == 1:  # CpID == 1 ($F200..$F3FF, MC68881/MC68882 FPU)
        cp_type = (ir >> 6) & 0x7
        if cp_type == 0:  # cpGEN
            if ea_bad:
                return DecEntry(exec_uaddr=L["u_cpgen_badea"])
            return DecEntry(exec_uaddr=L["u_cpgen"])
        if cp_type == 1:  # cpDBcc / cpTRAPcc / cpScc
            if ea_an:
                return DecEntry(
                    exec_uaddr=L["u_cpdbcc"],
                    op_size=OP_SIZE["SZ_WORD"],
                    chg_of_flow=1,
                )
            if ea_pcd:
                return DecEntry(
                    exec_uaddr=L["u_cptrapcc_w"],
                    op_size=OP_SIZE["SZ_WORD"],
                    chg_of_flow=1,
                )
            if ea_pci:
                return DecEntry(
                    exec_uaddr=L["u_cptrapcc_l"],
                    op_size=OP_SIZE["SZ_LONG"],
                    chg_of_flow=1,
                )
            if ea_imm:
                return DecEntry(
                    exec_uaddr=L["u_cptrapcc_none"],
                    op_size=OP_SIZE["SZ_WORD"],
                    chg_of_flow=1,
                )
            if ea_dn:
                return DecEntry(
                    exec_uaddr=L["u_cpscc_dn"],
                    op_size=OP_SIZE["SZ_BYTE"],
                )
            if ea_memalt:
                return DecEntry(
                    ea_uaddr=ea_ctrlword_then_addr_sub(),
                    exec_uaddr=L["u_cpscc_ea"],
                    op_size=OP_SIZE["SZ_BYTE"],
                    use_ea_sub=1,
                )
            return linef
        if cp_type == 2:  # cpBcc.W
            return DecEntry(
                exec_uaddr=L["u_cpbcc_w"],
                op_size=OP_SIZE["SZ_WORD"],
                chg_of_flow=1,
            )
        if cp_type == 3:  # cpBcc.L
            return DecEntry(
                exec_uaddr=L["u_cpbcc_l"],
                op_size=OP_SIZE["SZ_LONG"],
                chg_of_flow=1,
            )
        if cp_type == 4:  # cpSAVE
            if ea_pd:
                return DecEntry(
                    exec_uaddr=L["u_cpsave_pd"],
                    op_size=OP_SIZE["SZ_LONG"],
                    priv_inst=1,
                )
            if ea_ctrlalt:
                return DecEntry(
                    ea_uaddr=ea_addr_sub(),
                    exec_uaddr=L["u_cpsave_ea"],
                    op_size=OP_SIZE["SZ_LONG"],
                    use_ea_sub=1,
                    priv_inst=1,
                )
            return linef
        if cp_type == 5:  # cpRESTORE
            if ea_pi:
                return DecEntry(
                    exec_uaddr=L["u_cprestore_pi"],
                    op_size=OP_SIZE["SZ_LONG"],
                    priv_inst=1,
                )
            if ea_ctrl:
                return DecEntry(
                    ea_uaddr=ea_addr_sub(),
                    exec_uaddr=L["u_cprestore_ea"],
                    op_size=OP_SIZE["SZ_LONG"],
                    use_ea_sub=1,
                    priv_inst=1,
                )
            return linef
        return linef

    return linef


def build_and_verify_decode_rom(
    labels: Dict[str, int], ucode_len: int
) -> Tuple[List[int], int, Dict[int, Dict[str, int]]]:
    """Build 2048x36b decode table and exhaustively verify 0 collisions on 3 x 65,536 opcodes."""
    ill_default = DecEntry(exec_uaddr=labels["u_illegal_trap"], is_illegal=1)
    table: List[Optional[DecEntry]] = [None] * DEC_DEPTH
    first_src: List[Optional[Tuple[int, int]]] = [None] * DEC_DEPTH
    stats: Dict[int, Dict[str, int]] = {}

    for model in (MODEL_MC68020, MODEL_MC68EC030, MODEL_MC68030):
        m_stats = {"legal": 0, "illegal": 0, "linea": 0, "linef": 0, "priv": 0}
        for ir in range(0x10000):
            idx = ir_to_dec_idx(ir, model)
            if not (0 <= idx < DEC_DEPTH):
                raise AssertionError(f"Index {idx} out of 0..{DEC_DEPTH-1} for IR={ir:#06x}")
            entry = decode_ir_exact(ir, model, labels)
            if table[idx] is None:
                table[idx] = entry
                first_src[idx] = (model, ir)
            elif table[idx] != entry:
                prev_model, prev_ir = first_src[idx]  # type: ignore[misc]
                raise AssertionError(
                    f"Decode pre-hash collision at idx={idx}: "
                    f"(model={prev_model}, ir={prev_ir:#06x}) -> {table[idx]} vs "
                    f"(model={model}, ir={ir:#06x}) -> {entry}"
                )

            if entry.is_linea:
                m_stats["linea"] += 1
            elif entry.is_linef:
                m_stats["linef"] += 1
            elif entry.is_illegal:
                m_stats["illegal"] += 1
            else:
                m_stats["legal"] += 1
                if entry.priv_inst:
                    m_stats["priv"] += 1
        stats[model] = m_stats

    used_indices = sum(1 for e in table if e is not None)
    packed = [(e if e is not None else ill_default).pack36() for e in table]

    # Validate all referenced microcode entry addresses
    assert ucode_len > 0
    for idx, e in enumerate(table):
        if e is None:
            continue
        if not (0 <= e.exec_uaddr < DEC_DEPTH):
            raise AssertionError(f"dec[{idx}] exec_uaddr out of range: {e.exec_uaddr}")
        if e.use_ea_sub and not (0 <= e.ea_uaddr < DEC_DEPTH):
            raise AssertionError(f"dec[{idx}] ea_uaddr out of range: {e.ea_uaddr}")

    return packed, used_indices, stats


def main() -> int:
    repo_root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description="MC68030 microassembler & decode generator")
    parser.add_argument(
        "--uasm",
        type=Path,
        default=repo_root / "tools/ucode/mc68030.uasm",
        help="Input microprogram .uasm file",
    )
    parser.add_argument(
        "--decode-out",
        type=Path,
        default=repo_root / "rtl/cpu/mc68030/rom/mc68030_decode.memh",
        help="Output 2048x36b decode M10K hex file",
    )
    parser.add_argument(
        "--ucode-out",
        type=Path,
        default=repo_root / "rtl/cpu/mc68030/rom/mc68030_ucode.memh",
        help="Output 2048x80b MicroROM M10K hex file",
    )
    args = parser.parse_args()

    ucode_rom, labels, used_uwords = assemble_uasm(args.uasm)
    decode_rom, used_dec, stats = build_and_verify_decode_rom(labels, used_uwords)

    args.decode_out.parent.mkdir(parents=True, exist_ok=True)
    args.ucode_out.parent.mkdir(parents=True, exist_ok=True)

    args.decode_out.write_text(
        "\n".join(f"{w:09x}" for w in decode_rom) + "\n",
        encoding="utf-8",
    )
    args.ucode_out.write_text(
        "\n".join(f"{w:020x}" for w in ucode_rom) + "\n",
        encoding="utf-8",
    )

    max_upc = max(labels.values())
    print(
        f"[mc68030_uasm] MicroROM: {used_uwords}/{UCODE_DEPTH} words used "
        f"({len(labels)} labels, highest label={max_upc:#05x})"
    )
    print(
        f"[mc68030_uasm] Decode M10K: {used_dec}/{DEC_DEPTH} equivalence classes populated "
        f"(0 collisions across 3 x 65,536 = 196,608 opcodes)"
    )
    model_names = {
        MODEL_MC68020: "MC68020  ",
        MODEL_MC68EC030: "MC68EC030",
        MODEL_MC68030: "MC68030  ",
    }
    for m, st in stats.items():
        print(
            f"[mc68030_uasm]   {model_names[m]}: legal={st['legal']:5d} (priv={st['priv']:4d}), "
            f"illegal={st['illegal']:5d}, linea={st['linea']:4d}, linef={st['linef']:4d}"
        )
    print("[mc68030_uasm] SELF-TEST PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
