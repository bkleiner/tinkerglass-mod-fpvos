#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
ceva_asm.py — Clean-room CEVA-XC disassembler and macro-assembler for Sparrow2 Radio DSP.

Supports 128-bit fetch-line swizzling, scalar/AGU/ALU/CPM/hardware-loop (`SQ.bkrep`)
encodings, and 16-wide dual-unit vector (`VA`/`VB`/`LS0`/`LS1`) SIMD instructions.

Architecture summary:
  - Fetch line swizzle : 128-bit LE fetch lines (reverse 8 x u16 per 16 B line)
  - VLIW parallel bit  : bit 14 (`0x4000`) marks parallel packet continuation (`||`)
  - Scalar registers   : `r0..r7` (0..7), `g0..g7` (8..15), `modu0..3` (16..19),
                         `mod4` (22), `mod3` (23), `s0..s3` (24..27),
                         `mod0..2` (28..30), `sp` (31); accumulators `a0..a15`
                         (aliased as `d0..d15` in legacy helpers)
  - Predicates         : `pr0..3` (branch: 0..3), `prs0..3` (branch: 0x10..0x13,
                         cmpzs/st_pred: 0..3), `prg0..2` (branch: 0x14..0x16,
                         cmpzs/st_pred: 4..6), always (`0x1F`)
  - Vector units       : Dual 8x32-bit units (64 B = 16 packed int16 I/Q samples
                         per register `vi0..vi11` = 0..11, `vo0..vo3` = 12..15),
                         constants `vc0..vc3`, enabled via `SC.lbf #0x1,vux`
  - Store saturation   : ON after reset; turn off with `S.mov #0x1B,modg`
                         (`0x8DE2 0x001B`). The 3x `0xBFF5` sequence
                         configures vector `VB.vlbf` (`vsatmod/vrndx/vrndv`), NOT
                         scalar `modg`.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import struct
import sys

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))
import dsp_container


# ---- Register, predicate, and mode tables -----------------------------------

SC_REGS: dict[str, int] = {
    **{f"r{i}": i for i in range(8)},
    **{f"g{i}": 8 + i for i in range(8)},
    **{f"modu{i}": 16 + i for i in range(4)},
    "mod4": 22,
    "mod3": 23,
    **{f"s{i}": 24 + i for i in range(4)},
    "mod0": 28,
    "mod1": 29,
    "mod2": 30,
    "sp": 31,
}
SC_REG_NAMES: dict[int, str] = {v: k for k, v in SC_REGS.items()}

BR_PREDS: dict[str, int] = {
    "": 0x1F,
    "always": 0x1F,
    **{f"pr{i}": i for i in range(4)},
    **{f"prs{i}": 0x10 + i for i in range(4)},
    **{f"prg{i}": 0x14 + i for i in range(3)},
}
BR_PRED_NAMES: dict[int, str] = {v: k for k, v in BR_PREDS.items() if k and k != "always"}

# Predicate IDs for `SC.cmpzs` and predicated `LS0.st{dw} ...,?PRED` (0x8x38)
SC_PREDS: dict[str, int] = {
    **{f"prs{i}": i for i in range(4)},
    **{f"prg{i}": 4 + i for i in range(3)},
}
SC_PRED_NAMES: dict[int, str] = {v: k for k, v in SC_PREDS.items()}

# `VB.vlbf #imm8, field` (0xBFF5, (code << 8) | imm8)
VLBF_FIELDS: dict[str, int] = {
    "vps0": 0xC6,
    "vmsn0": 0xAC,
    "vsatmod": 0xC2,
    "vrndx": 0xCA,
    "vrndv": 0x9E,
}
VLBF_NAMES: dict[int, str] = {v: k for k, v in VLBF_FIELDS.items()}

# Hardware-mapped `vps0` right-shift table for `VA.vmpyxp{8op,conj}`:
# `None` means hardware outputs 0 for every element (avoid vps0 = 6, 7, 16!).
VPS0_SHIFT_TABLE: dict[int, int | None] = {
    0: 16,
    1: 15,
    2: 15,
    3: 14,
    4: 13,
    5: 12,
    6: None,
    7: None,
    8: 11,
    9: 10,
    10: 9,
    11: 8,
    12: 7,
    13: 6,
    14: 5,
    15: 4,
    16: None,
}

# `VB` 8-op vector ALU opcode & second-cell base
VB_ALU_SPECS: dict[str, tuple[int, int]] = {
    "vadd32": (0xBFE4, 0x0000),
    "vadd16": (0xBFE4, 0x4000),
    "vsub32": (0xBFE4, 0x8000),
    "vsub16": (0xBFE4, 0xC000),
    "vand": (0xBFE5, 0x8000),
    "vxor": (0xBFE6, 0x4000),
}
VB_ALU_NAMES: dict[tuple[int, int], str] = {v: k for k, v in VB_ALU_SPECS.items()}

# Signed minimum and maximum of each lane (run on Goggles 3, 2026-12-25)
VB_MINMAX: dict[str, int] = {"vmax32": 0xBFD0, "vmax16": 0xBFD1, "vmin32": 0xBFD2, "vmin16": 0xBFD3}
VB_MINMAX_NAMES: dict[int, str] = {v: k for k, v in VB_MINMAX.items()}

# Verified `SC.lbf` control-field encodings (vux / stride0 / stride1)
SC_LBF_FIXED: dict[tuple[str, int], tuple[int, int]] = {
    ("vux", 1): (0xB3E0, 0x001C),
    ("stride0", 0x0C): (0xB3E0, 0x00C8),
    ("stride1", 0x00): (0xB3E0, 0x000A),
}
SC_LBF_REV: dict[tuple[int, int], tuple[str, int]] = {v: k for k, v in SC_LBF_FIXED.items()}

# Device-measured safe issue distances (packets; distance 1 = next packet)
PIPELINE_LATENCIES_SAFE: dict[str, int] = {
    "m_alu_to_any": 5,
    "m_add_to_sc_mov_ar": 4,
    "m_add_to_ls0_st": 1,
    "s_to_any": 5,
    "s_and_to_sc_mov_ar": 3,
    "s_mov_imm_to_any": 4,
    "s_mov_ra_to_ls0_st": 1,
    "ls0_ld_to_any": 5,
    "sc_mov_imm_to_any": 3,
    "sc_adds_to_any": 3,
    "sc_adds_to_ls0_addr": 2,
    "sc_mov_ar_to_sc": 2,
    "sc_cmpzs_to_st_pred": 2,
    "sq_mov_lci0_extra": 3,   # SQ.mov aN,lci0 reads aN 3 packets early (LAT + 3)
    "vb_alu_to_vb": 3,        # vadd/vsub/vshift -> VB (reading early returns 0!)
    "vb_vxor_to_vb": 2,
    "vlddw_to_vb": 1,
    "vb_to_vstdw": 1,
    "vstdw_to_vlddw": 1,
    "vb_vmovi_to_vshift": 3,
    "vb_vmova_to_vfill": 2,
    "va_to_vb": 4,
}


def resolve_sc_reg(reg: int | str) -> int:
    """Resolve scalar register index (0..31) or name ('r0'..'r7','g0'..'g7','s0'..'s3','sp',...)."""
    if isinstance(reg, str):
        key = reg.lower()
        if key not in SC_REGS:
            raise ValueError(f"Unknown SC register: {reg!r}")
        return SC_REGS[key]
    if not (0 <= reg <= 31):
        raise ValueError(f"SC register out of range (0..31): {reg}")
    return reg


def resolve_vreg(reg: int | str) -> int:
    """Resolve 4-bit vector register index: vi0..vi11 -> 0..11, vo0..vo3 -> 12..15."""
    if isinstance(reg, int):
        if not (0 <= reg <= 15):
            raise ValueError(f"Vector register index out of range (0..15): {reg}")
        return reg
    s = reg.strip().lower()
    if s.endswith("[0]"):
        s = s[:-3]
    if s.startswith("vi") and s[2:].isdigit():
        idx = int(s[2:])
        if 0 <= idx <= 11:
            return idx
    if s.startswith("vo") and s[2:].isdigit():
        idx = int(s[2:])
        if 0 <= idx <= 3:
            return 12 + idx
    raise ValueError(f"Invalid vector register: {reg!r} (expected vi0..vi11 or vo0..vo3)")


def format_vreg(idx: int) -> str:
    return f"vi{idx}[0]" if idx < 12 else f"vo{idx - 12}[0]"


def resolve_sc_pred(pred: int | str) -> int:
    if isinstance(pred, str):
        key = pred.lower().lstrip("?")
        if key not in SC_PREDS:
            raise ValueError(f"Unknown SC predicate: {pred!r} (expected prs0..3 or prg0..2)")
        return SC_PREDS[key]
    if not (0 <= pred <= 6):
        raise ValueError(f"SC predicate id out of range (0..6): {pred}")
    return pred


def resolve_br_pred(pred: int | str) -> int:
    if isinstance(pred, str):
        key = pred.lower().lstrip("?")
        if key not in BR_PREDS:
            raise ValueError(f"Unknown branch predicate: {pred!r}")
        return BR_PREDS[key]
    if not (0 <= pred <= 0x1F):
        raise ValueError(f"Branch predicate out of range (0..0x1f): {pred:#x}")
    return pred


def unswizzle_128(data: bytes) -> list[int]:
    """Convert 128-bit LE PMEM fetch lines into execution-order 16-bit halfwords."""
    if len(data) % 16 != 0:
        raise ValueError(f"PMEM payload length {len(data)} is not a multiple of 16 bytes")
    out: list[int] = []
    for off in range(0, len(data), 16):
        out.extend(reversed(struct.unpack_from("<8H", data, off)))
    return out


def swizzle_128(words: list[int], pad_word: int = 0x0000) -> bytes:
    """Pack execution-order 16-bit halfwords into 128-bit LE PMEM fetch lines."""
    padded = list(words)
    rem = len(padded) % 8
    if rem:
        padded.extend([pad_word] * (8 - rem))
    out = bytearray()
    for i in range(0, len(padded), 8):
        out.extend(struct.pack("<8H", *reversed(padded[i : i + 8])))
    return bytes(out)


# ---- Verified CEVA-XC scalar encoders ---------------------------------------

def enc_nop() -> list[int]:
    """NOP (0x3CA0 — 6,350 occurrences in stock PMEM)."""
    return [0x3CA0]


def enc_halt() -> list[int]:
    """1-cell unconditional self-branch halt (`0x3007`; device-verified safe halt)."""
    return [0x3007]


def enc_ret() -> list[int]:
    """Unconditional RET (`0x3C1F`)."""
    return [0x3C1F]


def enc_mov_modg(imm16: int, parallel: bool = False) -> list[int]:
    """
    `S.mov #imm16,modg` (`0x8DE2 imm16`).
    `S.mov #0x1B,modg` disables scalar store saturation after reset (verified at
    stock PMEM `0x064ba` / `0x068e0` and on hardware).
    """
    if not (0 <= imm16 <= 0xFFFF):
        raise ValueError(f"modg imm16 out of range: {imm16:#x}")
    return [0xCDE2 if parallel else 0x8DE2, imm16]


def enc_modg_nosat() -> list[int]:
    """`S.mov #0x1B,modg` — turn scalar 32-bit store saturation off."""
    return enc_mov_modg(0x001B)


def enc_sc_lbf(imm: int, field: str, parallel: bool = False) -> list[int]:
    """
    Verified `SC.lbf #imm,field` encodings (bootstrap @ `0x03de..0x03e6`):
      - `SC.lbf #0x1,vux`     -> `0xB3E0 0x001C` (enable dual vector units)
      - `SC.lbf #0x0C,stride0`-> `0xB3E0 0x00C8` (64-byte unaligned vector load stride)
      - `SC.lbf #0x0,stride1` -> `0xB3E0 0x000A`
    """
    key = (field.lower(), imm)
    if key not in SC_LBF_FIXED:
        raise ValueError(f"Unsupported SC.lbf ({field!r}, {imm:#x}); supported: {sorted(SC_LBF_FIXED)}")
    op0, op1 = SC_LBF_FIXED[key]
    return [op0 | (0x4000 if parallel else 0), op1]


def enc_vlbf(imm8: int, field: str, parallel: bool = False) -> list[int]:
    """
    `VB.vlbf #imm8,field` (`0xBFF5, (code << 8) | imm8`).
    Fields: `vps0` (0xC6), `vmsn0` (0xAC), `vsatmod` (0xC2), `vrndx` (0xCA), `vrndv` (0x9E).
    """
    f = field.lower()
    if f not in VLBF_FIELDS:
        raise ValueError(f"Unknown VB.vlbf field {field!r}; expected one of {sorted(VLBF_FIELDS)}")
    if not (0 <= imm8 <= 0xFF):
        raise ValueError(f"VB.vlbf imm8 out of range: {imm8:#x}")
    return [0xFFF5 if parallel else 0xBFF5, (VLBF_FIELDS[f] << 8) | imm8]


def enc_vb_mode_init() -> list[int]:
    """
    Vector-unit `VB.vlbf` mode initialization:
      - `VB.vlbf #0x0F,vsatmod` (`0xBFF5 0xC20F`)
      - `VB.vlbf #0x0,vrndx`    (`0xBFF5 0xCA00`)
      - `VB.vlbf #0x0,vrndv`    (`0xBFF5 0x9E00`)
    Note: These configure vector saturation/rounding, NOT scalar `modg`!
    To turn off scalar store saturation after reset, also emit `enc_modg_nosat()`.
    """
    return [
        *enc_vlbf(0x0F, "vsatmod"),
        *enc_vlbf(0x00, "vrndx"),
        *enc_vlbf(0x00, "vrndv"),
    ]


def enc_mod_init() -> list[int]:
    """Backwards-compatible alias for `enc_vb_mode_init()` (bootstrap @ `0x03ea..0x03f4`)."""
    return enc_vb_mode_init()


def enc_vec_init(enable_stride: bool = True, include_modg: bool = True) -> list[int]:
    """
    Complete verified vector-unit initialization prologue:
      1. Optional `S.mov #0x1B,modg` (scalar store saturation off)
      2. `SC.lbf #0x1,vux` + `nop` (vector units on)
      3. `VB.vlbf #0x0F,vsatmod`, `VB.vlbf #0x0,vrndx`, `VB.vlbf #0x0,vrndv`
      4. Optional `SC.lbf #0x0C,stride0` + `SC.lbf #0x0,stride1` (64-byte unaligned loads)
    """
    out: list[int] = []
    if include_modg:
        out.extend(enc_modg_nosat())
    out.extend(enc_sc_lbf(1, "vux"))
    out.extend(enc_nop())
    out.extend(enc_vb_mode_init())
    if enable_stride:
        out.extend(enc_sc_lbf(0x0C, "stride0"))
        out.extend(enc_sc_lbf(0x00, "stride1"))
    return out


def enc_mov12_r(imm12: int, reg: int | str, parallel: bool = False) -> list[int]:
    """
    `SC.mov #imm12, REG` via `b3b4/b3b5 ZZZR`.
    Register map: 0..7=r0..r7, 8..15=g0..g7, 16..19=modu0..3, 22=mod4, 23=mod3,
    24..27=s0..s3, 28..30=mod0..2, 31=sp.
    """
    if not (0 <= imm12 <= 0xFFF):
        raise ValueError(f"imm12 out of range: {imm12:#x}")
    r = resolve_sc_reg(reg)
    bit11 = (imm12 >> 11) & 1
    lo11 = imm12 & 0x7FF
    op0 = (0xF3B4 if parallel else 0xB3B4) | bit11
    op1 = (lo11 << 5) | (r & 0x1F)
    return [op0, op1]


def enc_mov32_r(imm32: int, reg: int | str, parallel: bool = False) -> list[int]:
    """
    `SC.mov #imm32, REG` via `f8XX YYYY | b3b4/b3b5 ZZZR`.
    Supports all 32 SC register indices/names (r0..r7, g0..g7, s0..s3, mod0..4, modu0..3, sp).
    """
    r = resolve_sc_reg(reg)
    u = imm32 & 0xFFFFFFFF
    ext20 = (u >> 12) & 0xFFFFF
    bit11 = (u >> 11) & 1
    lo11 = u & 0x7FF
    e0 = 0xF800 | ((ext20 >> 16) & 0xFF)
    e1 = ext20 & 0xFFFF
    op0 = (0xF3B4 if parallel else 0xB3B4) | bit11
    op1 = (lo11 << 5) | (r & 0x1F)
    return [e0, e1, op0, op1]


def enc_mov32_d(
    imm32: int,
    dreg: int = 0,
    parallel: bool = False,
    bit13: int | None = None,
    unsigned: bool | None = None,
) -> list[int]:
    """
    `S.mov[{u}] #imm32, aN` (accumulator `a0..a15`) via `f8XX YYYY | 8dec/8ded ZZZZ`.
    Bit 13 of `op1` is `{u}` (1 = unsigned / zero-extended, 0 = signed / sign-extended).
    If neither `unsigned` nor `bit13` is specified, defaults to `(imm32 >> 31) & 1`
    (matching stock PMEM behavior on all bit31=1 constants).
    """
    if not (0 <= dreg <= 15):
        raise ValueError(f"accumulator out of range (0..15): {dreg}")
    u = imm32 & 0xFFFFFFFF
    ext21 = (u >> 11) & 0x1FFFFF
    b10 = (u >> 10) & 1
    b9_8 = (u >> 8) & 3
    lo8 = u & 0xFF
    e0 = 0xF800 | ((ext21 >> 16) & 0xFF)
    e1 = ext21 & 0xFFFF
    if unsigned is not None:
        b13 = 1 if unsigned else 0
    elif bit13 is not None:
        b13 = bit13 & 1
    else:
        b13 = (u >> 31) & 1
    op0 = (0xCDEC if parallel else 0x8DEC) | b10
    op1 = (b9_8 << 14) | (b13 << 13) | (1 << 12) | ((dreg & 0xF) << 8) | lo8
    return [e0, e1, op0, op1]


def enc_ldw_short(ptr_reg: int, dreg: int, post_inc: bool = False) -> list[int]:
    """1-cell signed `LS0.ld{dw} (r0..r7)[+], a0..a15` (`0x4200`/`0x4240`)."""
    if not (0 <= ptr_reg <= 7):
        raise ValueError(f"ptr_reg out of range (0..7): {ptr_reg}")
    if not (0 <= dreg <= 15):
        raise ValueError(f"dreg out of range (0..15): {dreg}")
    w = 0x4200 | (0x40 if post_inc else 0) | ((dreg >> 3) << 8) | (ptr_reg << 3) | (dreg & 7)
    return [w]


def enc_ldw(
    ptr_reg: int,
    dreg: int,
    post_inc: bool = False,
    parallel: bool = False,
    unsigned: bool = True,
    unit: int = 0,
) -> list[int]:
    """
    32-bit `LS0/LS1.ld{dw[,u]} (r0..r7)[+], a0..a15` (`0x8720`/`0xA720`).
    Default `unit=0` (LS0), `unsigned=True` zero-extends 32-bit loads into 40-bit accumulators.
    """
    if not (0 <= dreg <= 15):
        raise ValueError(f"dreg out of range (0..15): {dreg}")
    if not (0 <= ptr_reg <= 7):
        raise ValueError(f"LD.W ptr_reg out of range (0..7): {ptr_reg}")
    if unit not in (0, 1):
        raise ValueError(f"LS unit must be 0 (LS0) or 1 (LS1), got {unit}")
    op0 = (0xA720 if unit == 1 else 0x8720) | (0x4000 if parallel else 0)
    op1 = (0x8006 if unsigned else 0x0006) | (dreg << 9) | (0x40 if post_inc else 0x00) | (ptr_reg << 3)
    return [op0, op1]


def enc_stw(dreg: int, ptr_reg: int, post_inc: bool = False) -> list[int]:
    """
    1-cell `LS0.st{dw} a0..a15, (r0..r7)[+]` (`0x4800..0x497f`).
    Bit 8 encodes `a[3]`, bits 5:3 encode `r[2:0]`, bits 2:0 encode `a[2:0]`, bit 6 = `+`.
    Silicon-verified 1-cell 32-bit store.
    """
    if not (0 <= dreg <= 15):
        raise ValueError(f"dreg out of range (0..15): {dreg}")
    if not (0 <= ptr_reg <= 7):
        raise ValueError(f"ptr_reg out of range (0..7): {ptr_reg}")
    word = 0x4800 | (0x40 if post_inc else 0x00) | ((dreg >> 3) << 8) | (ptr_reg << 3) | (dreg & 7)
    return [word]


def enc_stw_2cell(
    dreg: int,
    ptr_reg: int,
    post_inc: bool = False,
    parallel: bool = False,
    unit: int = 0,
) -> list[int]:
    """2-cell `LS0/LS1.st{dw} a0..a15, (r0..r7)[+]` (`0x8738` / `0xA738`)."""
    if not (0 <= dreg <= 15):
        raise ValueError(f"dreg out of range (0..15): {dreg}")
    if not (0 <= ptr_reg <= 7):
        raise ValueError(f"ptr_reg out of range (0..7): {ptr_reg}")
    if unit not in (0, 1):
        raise ValueError(f"LS unit must be 0 (LS0) or 1 (LS1), got {unit}")
    op0 = (0xA738 if unit == 1 else 0x8738) | (0x4000 if parallel else 0)
    op1 = 0x0006 | (dreg << 9) | (0x40 if post_inc else 0) | (ptr_reg << 3)
    return [op0, op1]


_LS_2DW_MODES: dict[str, int] = {
    "none": 0x000,
    "inc":  0x040,
    "dec":  0x080,
    "s0":   0x0C0,
    "s1":   0x100,
    "s2":   0x140,
    "s3":   0x180,
}


def enc_ld2dw(
    ptr_reg: int,
    dreg: int,
    mode: str = "inc",
    unit: int = 0,
    parallel: bool = False,
) -> list[int]:
    """
    2-cell `LS0/LS1.ld{2dw} (rP)[+|-|+s0..s3], aK, a(K+1)` (`0x8720` / `0xA720`, `w1[2:0]=0x2`).
    Loads two consecutive 32-bit words (`8 B`) into `aK` (`[rP+0]`) and `a(K+1)` (`[rP+4]`).
    """
    if not (0 <= dreg <= 14):
        raise ValueError(f"ld2dw dreg out of range (0..14): {dreg}")
    if not (0 <= ptr_reg <= 7):
        raise ValueError(f"ld2dw ptr_reg out of range (0..7): {ptr_reg}")
    if unit not in (0, 1):
        raise ValueError(f"LS unit must be 0 (LS0) or 1 (LS1), got {unit}")
    if mode not in _LS_2DW_MODES:
        raise ValueError(f"ld2dw mode must be one of {sorted(_LS_2DW_MODES)}, got {mode!r}")
    op0 = (0xA720 if unit == 1 else 0x8720) | (0x4000 if parallel else 0)
    op1 = 0x0002 | (dreg << 9) | _LS_2DW_MODES[mode] | (ptr_reg << 3)
    return [op0, op1]


def enc_st2dw(
    dreg: int,
    ptr_reg: int,
    mode: str = "inc",
    unit: int = 0,
    parallel: bool = False,
) -> list[int]:
    """
    2-cell `LS0/LS1.st{2dw} aK, a(K+1), (rP)[+|-|+s0..s3]` (`0x8738` / `0xA738`, `w1[2:0]=0x2`).
    Stores two consecutive 32-bit words (`8 B`): `aK` to `[rP+0]` and `a(K+1)` to `[rP+4]`.
    """
    if not (0 <= dreg <= 14):
        raise ValueError(f"st2dw dreg out of range (0..14): {dreg}")
    if not (0 <= ptr_reg <= 7):
        raise ValueError(f"st2dw ptr_reg out of range (0..7): {ptr_reg}")
    if unit not in (0, 1):
        raise ValueError(f"LS unit must be 0 (LS0) or 1 (LS1), got {unit}")
    if mode not in _LS_2DW_MODES:
        raise ValueError(f"st2dw mode must be one of {sorted(_LS_2DW_MODES)}, got {mode!r}")
    op0 = (0xA738 if unit == 1 else 0x8738) | (0x4000 if parallel else 0)
    op1 = 0x0002 | (dreg << 9) | _LS_2DW_MODES[mode] | (ptr_reg << 3)
    return [op0, op1]


def enc_stw_r(src_r: int, ptr_reg: int, post_inc: bool = False) -> list[int]:
    """1-cell `LS0.st{dw} r0..r7, (r0..r7)[+]` (`0x5E00`/`0x5E40`)."""
    if not (0 <= src_r <= 7 and 0 <= ptr_reg <= 7):
        raise ValueError(f"r register out of range (0..7): src={src_r}, ptr={ptr_reg}")
    return [0x5E00 | (0x40 if post_inc else 0) | (ptr_reg << 3) | src_r]


def enc_stw_g(src_g: int, ptr_reg: int, post_inc: bool = False) -> list[int]:
    """1-cell `LS0.st{dw} g0..g7, (r0..r7)[+]` (`0x5F00`/`0x5F40`)."""
    if not (0 <= src_g <= 7 and 0 <= ptr_reg <= 7):
        raise ValueError(f"g/r register out of range (0..7): src_g={src_g}, ptr={ptr_reg}")
    return [0x5F00 | (0x40 if post_inc else 0) | (ptr_reg << 3) | src_g]


def enc_stw_pred(
    dreg: int,
    ptr_reg: int,
    pred: int | str,
    post_inc: bool = False,
    parallel: bool = False,
) -> list[int]:
    """
    2-cell predicated store `LS0.st{dw} aY,(rN)[+],?PRED` (`0x8x38`).
    When PRED is false, skips BOTH the memory write and the `+` pointer increment.
    PRED: `prs0..3` (0..3) or `prg0..2` (4..6).
    """
    if not (0 <= dreg <= 15):
        raise ValueError(f"dreg out of range (0..15): {dreg}")
    if not (0 <= ptr_reg <= 7):
        raise ValueError(f"ptr_reg out of range (0..7): {ptr_reg}")
    p = resolve_sc_pred(pred)
    op0 = (0xC038 if parallel else 0x8038) | (p << 8)
    op1 = 0x0006 | (dreg << 9) | (0x40 if post_inc else 0) | (ptr_reg << 3)
    return [op0, op1]


def enc_mov_r_r(dst_r: int, src_r: int) -> list[int]:
    """
    1-cell `SC.mov r_src/g_src, r_dst/g_dst` (`0x0E00 | (dst << 4) | src`).
    Note: indices 0..7 = `r0..r7`, 8..15 = `g0..g7`.
    Verified on FFT_DISP (`0ee0`, `0ed1`, `0ef2`, `0e0e`, `0e1d`, `0e3f`).
    """
    if not (0 <= dst_r <= 15 and 0 <= src_r <= 15):
        raise ValueError(f"r/g register out of range (0..15): dst={dst_r}, src={src_r}")
    return [0x0E00 | (dst_r << 4) | src_r]


def enc_mov_d_to_r(dst_r: int, src_d: int) -> list[int]:
    """
    1-cell `SC.mov a_src, r_dst/g_dst` (`0x0F00 | (dst << 4) | src_d`).
    Indices 0..7 = `r0..r7`, 8..15 = `g0..g7`.
    Silicon-verified accumulator-to-scalar move.
    """
    if not (0 <= dst_r <= 15 and 0 <= src_d <= 15):
        raise ValueError(f"register out of range (0..15): dst={dst_r}, src_d={src_d}")
    return [0x0F00 | (dst_r << 4) | src_d]


def enc_mov_a_to_sc(src_a: int, dst_sc: int | str, parallel: bool = False) -> list[int]:
    """
    2-cell `SC.mov aN, SC_REG` (`0xB3D8, (src_a << 5) | dst_sc`).
    Verified at stock PMEM `0x00344` (`0xB3D8 0x005F` = `SC.mov a2, sp`).
    """
    if not (0 <= src_a <= 31):
        raise ValueError(f"src_a out of range (0..31): {src_a}")
    r = resolve_sc_reg(dst_sc)
    return [0xF3D8 if parallel else 0xB3D8, (src_a << 5) | r]


def enc_mov_a_to_a(dst_a: int, src_a: int) -> list[int]:
    """1-cell `S.mov a_src, a_dst` (`0x1300 | (dst << 4) | src`)."""
    if not (0 <= dst_a <= 15 and 0 <= src_a <= 15):
        raise ValueError(f"accumulator out of range (0..15): dst={dst_a}, src={src_a}")
    return [0x1300 | (dst_a << 4) | src_a]


def enc_add(a: int, b: int, dst: int, unit: int = 0, parallel: bool = False) -> list[int]:
    """`M0/M1.add aA,aB,aD` (32-bit add: `aD := aA + aB`). Verified at PMEM `0x0033a`."""
    if not (0 <= a <= 15 and 0 <= b <= 15 and 0 <= dst <= 15):
        raise ValueError(f"accumulator out of range (0..15): a={a}, b={b}, dst={dst}")
    if unit not in (0, 1):
        raise ValueError(f"unit must be 0 (M0) or 1 (M1), got {unit}")
    op0 = (0x8BE6 if unit == 1 else 0x89E6) | (0x4000 if parallel else 0)
    op1 = 0x4000 | (dst << 8) | (b << 4) | a
    return [op0, op1]


def enc_sub(a: int, b: int, dst: int, unit: int = 0, parallel: bool = False, bit15: bool = False) -> list[int]:
    """
    `M0/M1.sub aA,aB,aD` (32-bit subtract: `aD := aA - aB`).
    Verified at PMEM `0x07a9e` (`89e6 0232`). Set `bit15=True` only for the stock `0x8xxx` form.
    """
    if not (0 <= a <= 15 and 0 <= b <= 15 and 0 <= dst <= 15):
        raise ValueError(f"accumulator out of range (0..15): a={a}, b={b}, dst={dst}")
    if unit not in (0, 1):
        raise ValueError(f"unit must be 0 (M0) or 1 (M1), got {unit}")
    op0 = (0x8BE6 if unit == 1 else 0x89E6) | (0x4000 if parallel else 0)
    op1 = (0x8000 if bit15 else 0x0000) | (dst << 8) | (b << 4) | a
    return [op0, op1]


def enc_add_imm(a: int, imm8: int, dst: int, parallel: bool = False) -> list[int]:
    """`M0.add aA,#imm8,aD` (`0x89E9`, 8-bit unsigned immediate 0..255)."""
    if not (0 <= a <= 15 and 0 <= dst <= 15):
        raise ValueError(f"accumulator out of range (0..15): a={a}, dst={dst}")
    if not (0 <= imm8 <= 0xFF):
        raise ValueError(f"imm8 out of range (0..255): {imm8}")
    op0 = 0xC9E9 if parallel else 0x89E9
    op1 = ((imm8 >> 4) << 12) | (dst << 8) | ((imm8 & 0xF) << 4) | a
    return [op0, op1]


def enc_sub_imm(a: int, imm8: int, dst: int, parallel: bool = False) -> list[int]:
    """`M0.sub aA,#imm8,aD` (`0x89E8`, 8-bit unsigned immediate 0..255). Verified PMEM `0x04746`."""
    if not (0 <= a <= 15 and 0 <= dst <= 15):
        raise ValueError(f"accumulator out of range (0..15): a={a}, dst={dst}")
    if not (0 <= imm8 <= 0xFF):
        raise ValueError(f"imm8 out of range (0..255): {imm8}")
    op0 = 0xC9E8 if parallel else 0x89E8
    op1 = ((imm8 >> 4) << 12) | (dst << 8) | ((imm8 & 0xF) << 4) | a
    return [op0, op1]


def _enc_m0_mul_payload(a: int, a_hi: bool, b: int, b_hi: bool, dst: int, mode_bits: int = 0) -> int:
    if not (0 <= a <= 15 and 0 <= b <= 15 and 0 <= dst <= 15):
        raise ValueError(f"accumulator out of range (0..15): a={a}, b={b}, dst={dst}")
    if not (0 <= mode_bits <= 3):
        raise ValueError(f"mode_bits out of range (0..3): {mode_bits}")
    b15 = 0 if b_hi else 1
    b14 = 0 if a_hi else 1
    return (b15 << 15) | (b14 << 14) | (mode_bits << 12) | (dst << 8) | (b << 4) | a


def enc_mac(
    a: int,
    a_hi: bool,
    b: int,
    b_hi: bool,
    dst: int,
    mode_bits: int = 0,
    unit: int = 0,
    parallel: bool = False,
) -> list[int]:
    """`M0/M1.mac aA{l|h},aB{l|h},aD` (`0x89CC`/`0x8BCC`): `aD += aA.half * aB.half` (16x16->32)."""
    if unit not in (0, 1):
        raise ValueError(f"unit must be 0 (M0) or 1 (M1), got {unit}")
    op0 = (0x8BCC if unit == 1 else 0x89CC) | (0x4000 if parallel else 0)
    return [op0, _enc_m0_mul_payload(a, a_hi, b, b_hi, dst, mode_bits=mode_bits)]


def enc_mpy(
    a: int,
    a_hi: bool,
    b: int,
    b_hi: bool,
    dst: int,
    mode_bits: int = 0,
    unit: int = 0,
    parallel: bool = False,
) -> list[int]:
    """`M0/M1.mpy aA{l|h},aB{l|h},aD` (`0x89D8`/`0x8BD8`): `aD := aA.half * aB.half` (16x16->32)."""
    if unit not in (0, 1):
        raise ValueError(f"unit must be 0 (M0) or 1 (M1), got {unit}")
    op0 = (0x8BD8 if unit == 1 else 0x89D8) | (0x4000 if parallel else 0)
    return [op0, _enc_m0_mul_payload(a, a_hi, b, b_hi, dst, mode_bits=mode_bits)]


def enc_mpy2b(
    a: int,
    a_hi: bool,
    b: int,
    b_hi: bool,
    dst: int,
    parallel: bool = False,
) -> list[int]:
    """`M0.mpy{2b} aA{l|h},aB{l|h},aD` (`0x89E4`): two 8x8->16 byte-lane products."""
    op0 = 0xC9E4 if parallel else 0x89E4
    return [op0, _enc_m0_mul_payload(a, a_hi, b, b_hi, dst, mode_bits=0)]


def enc_abs(a: int, dst: int, parallel: bool = False) -> list[int]:
    """`M0.abs{dw} aA,aD` (`0x89EA 0xC000`)."""
    if not (0 <= a <= 15 and 0 <= dst <= 15):
        raise ValueError(f"accumulator out of range (0..15): a={a}, dst={dst}")
    return [0xC9EA if parallel else 0x89EA, 0xC000 | (dst << 8) | (a << 4)]


def enc_neg(a: int, dst: int, parallel: bool = False) -> list[int]:
    """`M0.neg aA,aD` (`0x89EA 0x6000`). Verified PMEM `0x122dc`."""
    if not (0 <= a <= 15 and 0 <= dst <= 15):
        raise ValueError(f"accumulator out of range (0..15): a={a}, dst={dst}")
    return [0xC9EA if parallel else 0x89EA, 0x6000 | (dst << 8) | (a << 4)]


def enc_and(src_a: int, dst_a: int) -> list[int]:
    """1-cell `S.and aS,aD` (`0x1700`): `aD := aD & aS` (note: SECOND operand is destination!)."""
    if not (0 <= src_a <= 15 and 0 <= dst_a <= 15):
        raise ValueError(f"accumulator out of range (0..15): src={src_a}, dst={dst_a}")
    return [0x1700 | (dst_a << 4) | src_a]


def enc_or(src_a: int, dst_a: int) -> list[int]:
    """1-cell `S.or aS,aD` (`0x1900`): `aD := aD | aS` (SECOND operand is destination)."""
    if not (0 <= src_a <= 15 and 0 <= dst_a <= 15):
        raise ValueError(f"accumulator out of range (0..15): src={src_a}, dst={dst_a}")
    return [0x1900 | (dst_a << 4) | src_a]


def enc_xor(src_a: int, dst_a: int) -> list[int]:
    """1-cell `S.xor aS,aD` (`0x1E00`): `aD := aD ^ aS` (SECOND operand is destination)."""
    if not (0 <= src_a <= 15 and 0 <= dst_a <= 15):
        raise ValueError(f"accumulator out of range (0..15): src={src_a}, dst={dst_a}")
    return [0x1E00 | (dst_a << 4) | src_a]


def enc_shift(
    src_a: int,
    imm: int,
    dst_a: int,
    logical: bool = False,
    parallel: bool = False,
    force_2cell: bool = False,
) -> list[int]:
    """
    `S.shift{dw,ar|lg} aA,#imm,aD`: positive = left shift, negative = right shift.
    Sign for arithmetic right shift always comes from bit 31.
    Uses 1-cell `0x1A00`/`0x1B00` when `src_a == dst_a`, `-8 <= imm <= 7`, and not parallel;
    otherwise uses 2-cell `0x8DCE` (`-64 <= imm <= 63`). Verified at PMEM `0x00a9c` and `0x00992`.
    """
    if not (0 <= src_a <= 15 and 0 <= dst_a <= 15):
        raise ValueError(f"accumulator out of range (0..15): src={src_a}, dst={dst_a}")
    if not (-64 <= imm <= 63):
        raise ValueError(f"shift immediate out of range (-64..63): {imm}")
    if not force_2cell and not parallel and src_a == dst_a and -8 <= imm <= 7:
        base = 0x1B00 if logical else 0x1A00
        return [base | ((imm & 0xF) << 4) | src_a]
    u7 = imm & 0x7F
    op0 = 0xCDCE if parallel else 0x8DCE
    op1 = (0x8000 if logical else 0x0000) | (((u7 >> 4) & 7) << 12) | (dst_a << 8) | ((u7 & 0xF) << 4) | src_a
    return [op0, op1]


def enc_adds_r(
    src_r: int,
    imm6: int,
    dst_r: int,
    parallel: bool = False,
    force_2cell: bool = False,
) -> list[int]:
    """
    `SC.adds rA,#imm6,rD` (`0..63`).
    Uses 1-cell `0x0000` for `r0..r7` with `0 <= imm6 <= 7`; 2-cell `0xB390` for `0..63`
    (also supports `g0..g7` as 8..15 in 2-cell form, verified at PMEM `0x0046c`).
    """
    if not (0 <= imm6 <= 63):
        raise ValueError(f"imm6 out of range (0..63): {imm6}")
    if not force_2cell and not parallel and 0 <= src_r <= 7 and 0 <= dst_r <= 7 and imm6 <= 7:
        return [(imm6 << 8) | (dst_r << 4) | src_r]
    if not (0 <= src_r <= 15 and 0 <= dst_r <= 15):
        raise ValueError(f"src/dst register out of range (0..15): src={src_r}, dst={dst_r}")
    op0 = 0xF390 if parallel else 0xB390
    op1 = (imm6 << 10) | (dst_r << 5) | src_r
    return [op0, op1]


def enc_cmpzs(reg_r: int, pred: int | str, neq: bool = False) -> list[int]:
    """1-cell `SC.cmpzs{eq|neq} r0..r7, PRED` (`0x0900` / `0x0980`)."""
    if not (0 <= reg_r <= 7):
        raise ValueError(f"reg_r out of range (0..7): {reg_r}")
    p = resolve_sc_pred(pred)
    return [(0x0980 if neq else 0x0900) | (p << 4) | reg_r]


def enc_tsts_bit(g_reg: int, bit_idx: int, pred: int | str = "prs0", parallel: bool = False) -> list[int]:
    """
    `SC.tsts{bit} gN,#bit,PRED` (`0xB3D4`).
    Verified at PMEM `0x047e4` (`SC.tsts{bit} g1,#0x1D,prs0` = `0xB3D4 0x03A9` — DDMA busy bit 29).
    """
    if not (0 <= g_reg <= 7):
        raise ValueError(f"g_reg out of range (0..7): {g_reg}")
    if not (0 <= bit_idx <= 31):
        raise ValueError(f"bit_idx out of range (0..31): {bit_idx}")
    p = resolve_sc_pred(pred)
    if p != 0:
        raise ValueError(f"SC.tsts{{bit}} verified for prs0 (0); got pred={pred!r}")
    op0 = 0xF3D4 if parallel else 0xB3D4
    op1 = (bit_idx << 5) | (8 + g_reg)
    return [op0, op1]


def enc_cmp_eq_imm4(dreg: int, imm4: int, pr: int = 0) -> list[int]:
    """
    32-bit standalone CMP_EQ aN, #imm4 -> prP (`0x8dc6, (pr<<8)|(imm4<<4)|dreg`).
    Sets predicate prP (0..3) true when aN == imm4 (0..15).
    Silicon-verified 4-bit immediate compare.
    """
    if not (0 <= dreg <= 15):
        raise ValueError(f"dreg out of range (0..15): {dreg}")
    if not (0 <= imm4 <= 15):
        raise ValueError(f"imm4 out of range (0..15): {imm4}")
    if not (0 <= pr <= 3):
        raise ValueError(f"predicate register out of range (0..3): {pr}")
    return [0x8DC6, (pr << 8) | (imm4 << 4) | dreg]


def enc_cmp_eq_zero(dreg: int, pr: int = 0) -> list[int]:
    """32-bit CMP_EQ aN, #0 -> prP (special case of `enc_cmp_eq_imm4`)."""
    return enc_cmp_eq_imm4(dreg, 0, pr=pr)


def enc_cmp_eq_imm5(dreg: int, imm5: int, pr: int = 0, slot1: bool = False) -> list[int]:
    """
    48-bit parallel CMP_EQ / BIT_TEST aN, #imm -> prP (`0xcdc6/0xc9d6, (pr<<8)|dreg, 0x3800|imm`).
    Verified on FFT_DISP `0x26968..0x269a6`.
    """
    if not (0 <= dreg <= 15):
        raise ValueError(f"dreg out of range (0..15): {dreg}")
    if not (0 <= imm5 <= 63):
        raise ValueError(f"imm out of range (0..63): {imm5}")
    if not (0 <= pr <= 3):
        raise ValueError(f"predicate register out of range (0..3): {pr}")
    return [0xC9D6 if slot1 else 0xCDC6, (pr << 8) | dreg, 0x3800 | imm5]


# ---- Hardware loops, branches, interrupts, and CPM I/O ----------------------

def enc_sq_mov_lci0(areg: int, pred: int | str = 0x1F, parallel: bool = False) -> list[int]:
    """
    `SQ.mov aN,lci0` (`0x9E80, (aN << 10) | 0x80 | pred`).
    Always defaults to `pred = 0x1F` (always) to avoid the hidden-predicate trap!
    SILICON TRAP: The sequencer reads `aN` 3 packets earlier than normal units (`LAT + 3`).
    Verified at stock PMEM `0x0138c` (`9e80 009f`).
    """
    if not (0 <= areg <= 31):
        raise ValueError(f"accumulator out of range (0..31): {areg}")
    p = resolve_br_pred(pred)
    op0 = 0xDE80 if parallel else 0x9E80
    op1 = (areg << 10) | 0x80 | p
    return [op0, op1]


def enc_sq_bkrep(disp_bytes: int, parallel: bool = False) -> list[int]:
    """
    `SQ.bkrep lci0, LABEL` (`0x9C40 | ((disp/2)>>9), (((disp/2)&0x1FF)<<7) | 0x07`).
    `disp_bytes = label_addr - pc` (0..0xFFE, even), pointing to the loop's LAST instruction.
    SILICON RULES:
      - Runs `(lci0 & 0xFFFF) + 1` times (only low 16 bits of `lci0` count).
      - The 2 packets immediately AFTER the last instruction execute on EVERY pass
        (must be two NOPs).
      - A 1-instruction body does NOT loop.
    Verified at stock PMEM `0x01396` (`9c40 5e87`).
    """
    if disp_bytes < 0 or disp_bytes > 0xFFE or (disp_bytes & 1):
        raise ValueError(f"SQ.bkrep displacement out of range (even, 0..0xFFE): {disp_bytes:#x}")
    u = disp_bytes >> 1
    op0 = (0xDC40 if parallel else 0x9C40) | ((u >> 9) & 7)
    op1 = ((u & 0x1FF) << 7) | 0x07
    return [op0, op1]


def enc_sq_modlci() -> list[int]:
    """`SQ.modlci lci0<<1+1` (`0x3C84`): `lci0 := 2*lci0 + 1`."""
    return [0x3C84]


def enc_dint() -> list[int]:
    """`SQ.dint` (`0x9C80 0x0000`) — disable interrupts. Verified PMEM `0x00572`."""
    return [0x9C80, 0x0000]


def enc_eint() -> list[int]:
    """`SQ.eint` (`0x9C80 0x0001`) — enable interrupts. Verified PMEM `0x00608`."""
    return [0x9C80, 0x0001]


def enc_set_imask(mask6: int = 0x3F) -> list[int]:
    """`SQ.set #mask6,imask` (`0x9E00, 0x0800 | mask6`)."""
    if not (0 <= mask6 <= 0x3F):
        raise ValueError(f"imask out of range (0..0x3f): {mask6:#x}")
    return [0x9E00, 0x0800 | mask6]


def enc_rst_ipendt(mask4: int = 0x0F) -> list[int]:
    """`SQ.rst #mask4,ipendt` (`0x9E00, 0x6100 | mask4`)."""
    if not (0 <= mask4 <= 0x0F):
        raise ValueError(f"ipendt mask out of range (0..0xf): {mask4:#x}")
    return [0x9E00, 0x6100 | mask4]


def enc_mov_modp(dst_r: int = 0) -> list[int]:
    """`SC.mov modp,r0` (`0xB3EC 0x000D`, verified at PMEM `0x004fc`)."""
    if dst_r != 0:
        raise ValueError("SC.mov modp verified for dst_r=0 (r0)")
    return [0xB3EC, 0x000D]


def enc_mov_modpb(dst_r: int = 1) -> list[int]:
    """`SC.mov modpb,r1` (`0xB3EC 0x0031`, verified at PMEM `0x00500`)."""
    if dst_r != 1:
        raise ValueError("SC.mov modpb verified for dst_r=1 (r1)")
    return [0xB3EC, 0x0031]


def enc_cpm_out(src_reg: int | str, ptr_r: int, parallel: bool = False) -> list[int]:
    """
    `SC.out{dw,cpm} rN|gN,(rP)` (`0xB3B9, 0xA000 | (ptr_r << 5) | src_idx`).
    Silicon-verified CPM register write.
    """
    src = resolve_sc_reg(src_reg)
    if not (0 <= src <= 15):
        raise ValueError(f"CPM out src must be r0..r7 or g0..g7, got {src_reg!r}")
    if not (0 <= ptr_r <= 7):
        raise ValueError(f"CPM ptr_r out of range (0..7): {ptr_r}")
    return [0xF3B9 if parallel else 0xB3B9, 0xA000 | (ptr_r << 5) | src]


def enc_cpm_in(ptr_r: int, dst_reg: int | str, parallel: bool = False) -> list[int]:
    """
    `SC.in{dw,cpm} (rP),rN|gN` (`0xB3B8, 0xA000 | ((dst>>3)<<8) | (ptr_r<<5) | (dst&7)`).
    Silicon-verified CPM register read.
    """
    dst = resolve_sc_reg(dst_reg)
    if not (0 <= dst <= 15):
        raise ValueError(f"CPM in dst must be r0..r7 or g0..g7, got {dst_reg!r}")
    if not (0 <= ptr_r <= 7):
        raise ValueError(f"CPM ptr_r out of range (0..7): {ptr_r}")
    return [0xF3B8 if parallel else 0xB3B8, 0xA000 | (((dst >> 3) & 1) << 8) | (ptr_r << 5) | (dst & 7)]


def enc_sp_init_dmem() -> list[int]:
    """
    Switch SP from SHARERAM boot stack (`0x733f4ffc`) to local DMEM (`0x0007effc`),
    matching stock PMEM `0x0000032a..0x00000346` with safe `S.mov -> M0.add` spacing.
    Required before calling any SIMD kernel that spills wide vector registers onto `[SP]`.
    """
    return [
        0xF800, 0x0003, 0x8DED, 0xF1FC,  # S.mov{u} #0x00001ffc, a1
        0xF800, 0x00FA, 0x8DEC, 0x1200,  # S.mov #0x0007d000, a2
        0x3CA0, 0x3CA0, 0x3CA0,          # nop x3 (safe 4-pkt S.mov -> M0 distance)
        0x89E6, 0x4212,                  # M0.add a2, a1, a2 (a2 = 0x0007effc)
        0x3CA0, 0x3CA0, 0x3CA0,          # nop x3 (4-pkt M0.add -> SC.mov a2, sp)
        0xB3D8, 0x005F,                  # SC.mov a2, sp
        0x3CA0, 0x3CA0,                  # nop x2
    ]


def enc_br32(disp_bytes: int, is_call: bool = False, cc: int | str = 0x1F, parallel: bool = False) -> list[int]:
    """
    64-bit extended PC-relative BR32/CALL32 (`f8XX YYYY | 9aa0/9ae0 ZZZZ`).
    `disp_bytes` is relative to the address of the `f8XX` halfword (must be even).
    Silicon-verified 32-bit PC-relative branch/call.
    """
    if disp_bytes % 2 != 0:
        raise ValueError(f"Branch displacement must be even: {disp_bytes}")
    p = resolve_br_pred(cc) if isinstance(cc, str) else (cc & 0x7F)
    units = disp_bytes >> 1
    units_u = (units & ((1 << 38) - 1)) if units < 0 else units
    lo14 = units_u & 0x3FFF
    ext24 = (units_u >> 14) & 0xFFFFFF
    e0 = 0xF800 | ((ext24 >> 16) & 0xFF)
    e1 = ext24 & 0xFFFF
    sub = 0x60 if is_call else 0x20
    op0 = (0xDA80 if parallel else 0x9A80) | sub | ((lo14 >> 9) & 0x1F)
    op1 = ((lo14 & 0x1FF) << 7) | p
    return [e0, e1, op0, op1]


def enc_br_abs(
    addr: int,
    cc: int | str = 0x1F,
    taken: bool = False,
    parallel: bool = False,
) -> list[int]:
    """64-bit extended absolute branch `SQ.br{nt|t} ADDR[,?PRED]` (`f8XX YYYY | 9b00/9b20 ZZZZ`)."""
    if addr % 2 != 0:
        raise ValueError(f"BR_ABS target must be even: {addr:#x}")
    p = resolve_br_pred(cc)
    u = (addr >> 1) & 0x7FFFFFFFF
    lo9 = u & 0x1FF
    mid5 = (u >> 9) & 0x1F
    ext24 = (u >> 14) & 0xFFFFFF
    e0 = 0xF800 | ((ext24 >> 16) & 0xFF)
    e1 = ext24 & 0xFFFF
    base = 0x9B20 if taken else 0x9B00
    op0 = (base | (0x4000 if parallel else 0)) | mid5
    op1 = (lo9 << 7) | (p & 0x1F)
    return [e0, e1, op0, op1]


def enc_call_abs(addr: int, delay_slots: int = 0, cc: int | str = 0x1F, parallel: bool = False) -> list[int]:
    """
    64-bit extended absolute CALL (`f8XX YYYY | 9b60..9b7f ZZZZ`).
    `delay_slots` (0..3) is encoded in `op1[6:5]` (0->0x1f, 1->0x3f, 2->0x5f, 3->0x7f).
    Verified byte-exact on PMEM `0x26a76` (`CALL_ABS 0x000096ac`, flags=0x5f).
    """
    if addr % 2 != 0:
        raise ValueError(f"CALL_ABS target must be even: {addr:#x}")
    if not (0 <= delay_slots <= 3):
        raise ValueError(f"delay_slots out of range (0..3): {delay_slots}")
    p = resolve_br_pred(cc)
    u = (addr >> 1) & 0x7FFFFFFFF
    lo9 = u & 0x1FF
    mid5 = (u >> 9) & 0x1F
    ext24 = (u >> 14) & 0xFFFFFF
    e0 = 0xF800 | ((ext24 >> 16) & 0xFF)
    e1 = ext24 & 0xFFFF
    op0 = (0xDB60 if parallel else 0x9B60) | mid5
    op1 = (lo9 << 7) | ((delay_slots & 3) << 5) | (p & 0x1F)
    return [e0, e1, op0, op1]


def enc_br_self_short() -> list[int]:
    """Short 32-bit unconditional self-loop `BR .` (`0x9AA0 0x001F` — exact stock IVT halt)."""
    return [0x9AA0, 0x001F]


# ---- 16-Wide Vector / SIMD ISA encoders (LS0/LS1, VB, VA) -------------------

def enc_vlddw(
    ptr_reg: int,
    vreg: int | str,
    mode: str = "none",
    unit: int = 0,
    parallel: bool = False,
    imm: int | None = None,
    vu: int | None = None,
) -> list[int]:
    """
    `LS0/LS1.vlddw{8dw[,vu0|vu1]} (rP)[+|+s0..s3|+#imm], viK[0]|voK[0]`.
    With `stride0=0x0C, stride1=0`, pulls 64 consecutive bytes across both 8x32-bit units
    from any 4-byte-aligned address.
      - `mode`: `"none"`, `"inc"` (`+`), `"s0"`, `"s1"`, `"s2"`, `"s3"`.
      - `imm` : optional signed 16-byte-aligned post-increment (`-32768..+32752`, `vi0..vi11` only),
                emitting the 3-cell form `0xC740/0xE740 ... 0x3800..0x3BFF`.
      - `vu`  : optional `0` (`vu0`, lanes 0..7, 32 B) or `1` (`vu1`, lanes 8..15, 32 B)
                single-unit 2-cell load (`0x87F0..0x87F7` / `0xA7F0..0xA7F7`, all `vi0..vo3`!).
      - `unit`: `0` (`LS0`) or `1` (`LS1`).
    """
    if not (0 <= ptr_reg <= 7):
        raise ValueError(f"ptr_reg out of range (0..7): {ptr_reg}")
    if unit not in (0, 1):
        raise ValueError(f"unit must be 0 (LS0) or 1 (LS1), got {unit}")
    v = resolve_vreg(vreg)
    mode_map = {"none": 0x000, "inc": 0x040, "s0": 0x0C0, "s1": 0x100, "s2": 0x140, "s3": 0x180}
    if vu is not None:
        if vu not in (0, 1):
            raise ValueError(f"vlddw vu must be 0 (vu0) or 1 (vu1), got {vu}")
        if imm is not None:
            raise ValueError("vlddw vu0/vu1 does not take imm")
        if mode not in mode_map:
            raise ValueError(f"mode must be one of {sorted(mode_map)}, got {mode!r}")
        base = 0xA7F0 if unit == 1 else 0x87F0
        op0 = base | (0x4000 if parallel else 0) | (v >> 1)
        op1 = 0x4000 | ((v & 1) << 15) | mode_map[mode] | (ptr_reg << 3) | vu
        return [op0, op1]
    if imm is not None:
        if v >= 12:
            raise ValueError("vlddw immediate stride only supports vi0..vi11")
        if imm % 16 != 0 or not (-32768 <= imm <= 32752):
            raise ValueError(f"vlddw imm must be a multiple of 16 in [-32768, 32752], got {imm}")
        imm16 = imm // 16
        lo2 = imm16 & 3
        hi10 = (imm16 >> 2) & 0x3FF
        base = 0xE740 if unit == 1 else 0xC740
        op0 = base | ((v >> 2) << 3) | (lo2 << 1) | ((v >> 1) & 1)
        op1 = 0x4000 | ((v & 1) << 15) | (ptr_reg << 3)
        return [op0, op1, 0x3800 | hi10]
    if mode not in mode_map:
        raise ValueError(f"mode must be one of {sorted(mode_map)}, got {mode!r}")
    if v >= 12:
        if unit != 0 or mode != "s0":
            raise ValueError("vlddw into vo0..vo3 is only defined for LS0 with mode='s0'")
        vo = v - 12
        op0 = (0xC760 if parallel else 0x8760) | (vo >> 1)
        op1 = 0x40C3 | ((vo & 1) << 15) | (ptr_reg << 3)
        return [op0, op1]
    if unit == 1 and mode == "inc":
        raise ValueError("LS1.vlddw{8dw} verified for mode='none' and mode='s0..s3'")
    base = 0xA760 if unit == 1 else 0x8760
    op0 = base | (0x4000 if parallel else 0) | (v >> 1)
    op1 = 0x4000 | ((v & 1) << 15) | mode_map[mode] | (ptr_reg << 3)
    return [op0, op1]


def enc_vstdw(
    vreg: int | str,
    ptr_reg: int,
    mode: str = "none",
    concat: bool = False,
    parallel: bool = False,
) -> list[int]:
    """
    `LS0.vstdw{8dw[,concat]} viK[0]|voK[0], (rP)[+s0..s3]` (stores 64 bytes: unit 0 then unit 1).
    Emits 2 cells for `K in {0, 4, 8, 12}` (`vi0/vi4/vi8/vo0`), or 3 cells with extension
    `0x3E00 | (K & 3)` for all other registers.
    Verified against stock PMEM `0x01d36` (`87c0 40c0`).
    """
    if not (0 <= ptr_reg <= 7):
        raise ValueError(f"ptr_reg out of range (0..7): {ptr_reg}")
    v = resolve_vreg(vreg)
    mode_map = {"none": 0x000, "s0": 0x0C0, "s1": 0x100, "s2": 0x140, "s3": 0x180}
    if mode not in mode_map:
        raise ValueError(f"vstdw mode must be one of {sorted(mode_map)}, got {mode!r}")
    if concat:
        if v != 0 or mode != "s0":
            raise ValueError("LS0.vstdw{8dw,concat} verified for vi0[0], (rP)+s0")
        return [0xC7C2 if parallel else 0x87C2, 0x40C0 | (ptr_reg << 3)]
    if v >= 12:
        vo = v - 12
        op1 = 0xC000 | mode_map[mode] | (ptr_reg << 3)
        if vo == 0:
            return [0xC7C1 if parallel else 0x87C1, op1]
        return [0xC7C1, op1, 0x3E00 | vo]
    op0_base = 0x87C0 | (v >> 3)
    op1 = 0x4000 | (((v >> 2) & 1) << 15) | mode_map[mode] | (ptr_reg << 3)
    if (v & 3) == 0:
        return [op0_base | (0x4000 if parallel else 0), op1]
    return [op0_base | 0x4000, op1, 0x3E00 | (v & 3)]


def enc_vb_alu(
    op: str,
    va: int | str,
    vb: int | str,
    vd: int | str,
    parallel: bool = False,
) -> list[int]:
    """
    `VB.{vadd16|vsub16|vadd32|vsub32|vxor|vand}{8op} vA[0], vB[0], vD[0]`.
    Supports all 16 vector registers (`vi0..vi11` = 0..11, `vo0..vo3` = 12..15).
    Automatically emits 3-cell form with `0x3808` extension when `vb >= 8`.
    Note: 16-bit forms operate on independent 16-bit lanes (no cross-lane carry);
    32-bit forms wrap on overflow.
    Verified against stock PMEM `0x0b362` (`ffe4 417e 3808`) and `0x138a0` (`bfe5 8f1d`).
    """
    op_l = op.lower()
    if op_l not in VB_ALU_SPECS:
        raise ValueError(f"Unknown VB ALU op {op!r}; expected {sorted(VB_ALU_SPECS)}")
    a, b, d = resolve_vreg(va), resolve_vreg(vb), resolve_vreg(vd)
    op0, base = VB_ALU_SPECS[op_l]
    c1 = base | (b & 3) | (((b >> 2) & 1) << 13) | 0x1C | (a << 5) | (d << 9)
    if b < 8:
        return [op0 | (0x4000 if parallel else 0), c1]
    return [op0 | 0x4000, c1, 0x3808]


def enc_vb_minmax(op: str, va: int | str, vb: int | str, vd: int | str, parallel: bool = False) -> list[int]:
    """
    `VB.{vmin|vmax}{16|32}{8op} vA[0], vB[0], vD[0]`: D in bits 15:12 (any register), B in 11:9, A in 7:5, both vi0..vi7 only. Bit 8 is not
    A's: with it the lanes are compared without sign. Bits 4:2 all set, or fewer lanes are written. All of A, B and D tried on Goggles 3, 2026-12-25.
    An operation of the same unit can read the result in the next packet, a shift or the multiplier unit in the one after.
    """
    a, b, d = resolve_vreg(va), resolve_vreg(vb), resolve_vreg(vd)
    if a >= 8 or b >= 8:
        raise ValueError(f"{op} takes vi0..vi7, got ({va}, {vb})")
    return [VB_MINMAX[op] | (0x4000 if parallel else 0), d << 12 | b << 9 | a << 5 | 0x1C]


def enc_va_add16(va: int | str, vb: int | str, vd: int | str, minus: bool = False, parallel: bool = False) -> list[int]:
    """
    Sum or difference of 16-bit lanes in the multiplier unit, beside a VB operation: A +- B, all sixteen registers each, never an extension
    word (run on Goggles 3, 2026-12-25). Bits 6:4: the 32-bit words of each half that are written, less one. The result can be stored in the next packet,
    read by an operation of either unit five packets on (the old one is there until then).
    """
    return [0xAF82 | (0x4000 if parallel else 0), minus << 15 | resolve_vreg(va) << 11 | resolve_vreg(vb) << 7 | 0x70 | resolve_vreg(vd)]


def enc_vb_vshiftw(
    va: int | str,
    vc: int,
    vd: int | str,
    logical: bool = False,
    parallel: bool = False,
) -> list[int]:
    """
    2-cell `VB.vshiftw{8op,ar|lg} vA[0], vcC, vD[0]` (`0xBFDA`):
    shifts all 32 independent 16-bit halfword lanes (16 complex int16 samples) by signed
    `vc[C]` (>0 left, <0 right). Zero extension word — bundles cleanly with LS0/LS1/VA!
    """
    a, d = resolve_vreg(va), resolve_vreg(vd)
    if not (0 <= vc <= 3):
        raise ValueError(f"vc out of range (0..3): {vc}")
    op0 = 0xFFDA if parallel else 0xBFDA
    op1 = (vc << 13) | (d << 9) | (a << 5) | (0x1D if logical else 0x1C)
    return [op0, op1]


def enc_vb_vshift(
    va: int | str,
    vc: int,
    vd: int | str,
    logical: bool = False,
    parallel: bool = False,
) -> list[int]:
    """
    `VB.vshift{8op,ar|lg} vA[0], vcN, vD[0]` (`0xBFD9`).
    Shifts every 32-bit element by signed `vcN` (+ left, - right).
    Verified against stock PMEM `0x138a8` (`bfd9 aafc`).
    """
    if not (0 <= vc <= 3):
        raise ValueError(f"vc out of range (0..3): {vc}")
    a, d = resolve_vreg(va), resolve_vreg(vd)
    op0 = 0xFFD9 if parallel else 0xBFD9
    op1 = 0x8000 | (vc << 13) | (d << 9) | (a << 5) | 0x1C | (1 if logical else 0)
    return [op0, op1]


def enc_vb_vfill(vc: int, vd: int | str, parallel: bool = False) -> list[int]:
    """
    `VB.vfill{8op,dw} vcN, vD[0]` (`0xBFF3`): fill all 16x32-bit elements with `vcN`.
    Verified against stock PMEM `0x13852` (`bff3 209e`).
    """
    if not (0 <= vc <= 3):
        raise ValueError(f"vc out of range (0..3): {vc}")
    d = resolve_vreg(vd)
    return [0xFFF3 if parallel else 0xBFF3, 0x201E | (vc << 5) | (d << 7)]


def enc_vb_vmovi(imm6: int, vc: int, parallel: bool = False) -> list[int]:
    """
    `VB.vmovi #imm6, vcN` (`0xBFF4`, signed 6-bit immediate `-32..31`).
    Verified against stock PMEM `0x12bd8` (`bff4 003d` = `VB.vmovi #-3, vc0`).
    """
    if not (-32 <= imm6 <= 31):
        raise ValueError(f"vmovi imm6 out of range (-32..31): {imm6}")
    if not (0 <= vc <= 3):
        raise ValueError(f"vc out of range (0..3): {vc}")
    return [0xFFF4 if parallel else 0xBFF4, (vc << 6) | (imm6 & 0x3F)]


def enc_vb_vmova_a0_vc0(parallel: bool = False) -> list[int]:
    """`VB.vmova{1op} a0,vc0` (`0xBFF4 0x6E00`). Verified against stock PMEM `0x11f46`."""
    return [0xFFF4 if parallel else 0xBFF4, 0x6E00]


def enc_vb_vmova_vu(vu: int, parallel: bool = False) -> list[int]:
    """
    Per-unit scalar-to-vector write:
      - `vu=0`: `VB.vmova{4op,vu0} a0,vi4[0]` (`0xBFF4 0x648C` -> writes a0..a3 to unit 0 elems 0..3)
      - `vu=1`: `VB.vmova{4op,vu1} a8,vi4[0]` (`0xBFF4 0x688D` -> writes a8..a11 to unit 1 elems 0..3)
    """
    if vu == 0:
        return [0xFFF4 if parallel else 0xBFF4, 0x648C]
    if vu == 1:
        return [0xFFF4 if parallel else 0xBFF4, 0x688D]
    raise ValueError(f"vu must be 0 or 1, got {vu}")


def enc_va_vmpyxp(va: int | str, vb: int | str, vd: int | str, conj: bool = True) -> list[int]:
    """
    `VA.vmpyxp{8op[,conj]} viA[0], viB[0], viD[0]` (`0xD6A8+(A>>1), ..., 0x38E0`).
    Computes 16 packed int16 complex products across both units:
      - `conj=True` : `viD[j] = (viA[j] * conj(viB[j])) >> shift(vps0)`
      - `conj=False`: `viD[j] = (viA[j] * viB[j]) >> shift(vps0)`
    """
    a, b, d = resolve_vreg(va), resolve_vreg(vb), resolve_vreg(vd)
    if not (a < 12 and b < 12 and d < 12):
        raise ValueError(f"VA.vmpyxp{{8op}} verified on vi0..vi11, got ({va}, {vb}, {vd})")
    op0 = 0xD6A8 | (a >> 1)
    op1 = ((a & 1) << 15) | (b << 8) | (0x10 if conj else 0x00) | d
    return [op0, op1, 0x38E0]


def enc_va_vmpyxp_conj(va: int | str, vb: int | str, vd: int | str) -> list[int]:
    """`VA.vmpyxp{8op,conj} viA[0], viB[0], viD[0]`."""
    return enc_va_vmpyxp(va, vb, vd, conj=True)


def enc_vb_vaddsub16(
    va: int | str,
    vb: int | str,
    vd_sum: int | str,
    vd_dif: int | str,
) -> list[int]:
    """
    `VB.vaddsub16{8op} vA[0], vB[0], vD_sum[0], vD_dif[0]` (`0xFFF2, 0xDxyz, 0x38Ew`).
    Simultaneously computes 16-wide packed int16 `vD_sum = vA + vB` and `vD_dif = vA - vB`
    in a single cycle (32 independent 16-bit lanes).
    """
    a, b = resolve_vreg(va), resolve_vreg(vb)
    ds, dd = resolve_vreg(vd_sum), resolve_vreg(vd_dif)
    return [0xFFF2, 0xD000 | (a << 8) | (b << 4) | ds, 0x38E0 | dd]


def enc_vb_vswasw(
    va: int | str,
    vb: int | str,
    vd0: int | str,
    vd1: int | str,
    parallel: bool = False,
) -> list[int]:
    """
    `VB.vswasw{8op,pm} vA[0], vB[0], vD0[0], vD1[0]` (`0xF8xx, YYYY, 0xBFF3/0xFFF3, 0x52zz`).
    Simultaneous +/-j radix-4 butterfly combine across 16 complex int16 lanes:
      - `vD0 = (vA.re + vB.im, vA.im - vB.re)`  (`vA - j * vB`)
      - `vD1 = (vA.re - vB.im, vA.im + vB.re)`  (`vA + j * vB`)
    """
    a, b = resolve_vreg(va), resolve_vreg(vb)
    d0, d1 = resolve_vreg(vd0), resolve_vreg(vd1)
    w0 = 0xF800 | (d1 << 2) | (d0 >> 2)
    w1 = ((d0 & 3) << 14) | 0x3800
    w2 = 0xFFF3 if parallel else 0xBFF3
    w3 = 0x5200 | (a << 5) | (b << 1)
    return [w0, w1, w2, w3]


def enc_vb_vtransdw(
    s0: int | str,
    s1: int | str,
    s2: int | str,
    s3: int | str,
    col: int,
    d0: int | str,
    d1: int | str,
    off4: int = 0,
    parallel: bool = False,
) -> list[int]:
    """
    `VB.vtransdw{4dw,2op} s0,s1,s2,s3,#col,d0[off4*4],d1[off4*4]`.
    In-register 4x2 dword transpose per 8-lane vector unit: extracts columns `col` and `col+1`
    from rows `s0..s3` (`s1..s3` in `vi0..vi7`, `col` in `0..6` even) into `d0[off..off+3]`
    and `d1[off..off+3]` (`off4=0` -> `[0..3]`, `off4=1` -> `[4..7]`).
    """
    r0, r1, r2, r3 = resolve_vreg(s0), resolve_vreg(s1), resolve_vreg(s2), resolve_vreg(s3)
    rd0, rd1 = resolve_vreg(d0), resolve_vreg(d1)
    if not (0 <= r1 <= 7 and 0 <= r2 <= 7 and 0 <= r3 <= 7):
        raise ValueError(f"vtransdw s1..s3 must be vi0..vi7, got ({s1}, {s2}, {s3})")
    if not (0 <= col <= 6 and col % 2 == 0):
        raise ValueError(f"vtransdw col must be 0, 2, 4, or 6, got {col}")
    if off4 not in (0, 1):
        raise ValueError(f"vtransdw off4 must be 0 or 1, got {off4}")
    w0 = 0xF800 | ((rd1 >> 2) & 3)
    w1 = ((rd1 & 3) << 14) | (r3 << 11) | (r2 << 4) | r1
    w2 = 0xFFED if parallel else 0xBFED
    w3 = 0x6000 | (rd0 << 9) | (r0 << 5) | (((col >> 2) & 1) << 4) | 0x0008 | (off4 << 2) | (col & 3)
    return [w0, w1, w2, w3]


def enc_va_vsqax(va: int | str, vd: int | str, parallel: bool = False) -> list[int]:
    """`VA.vsqax{8op} viA[0], viD[0]` (`0xAF78`/`0xEF78`): 16x complex squared norm."""
    a, d = resolve_vreg(va), resolve_vreg(vd)
    if not (a < 12 and d < 12):
        raise ValueError(f"VA.vsqax requires vi0..vi11, got ({va}, {vd})")
    return [0xEF78 if parallel else 0xAF78, (a << 11) | 0x0070 | d]


def enc_va_vsqacx(va: int | str, vo_dst: int | str, parallel: bool = False) -> list[int]:
    """`VA.vsqacx{8op} viA[0], voM[0]` (`0xAFA1`/`0xEFA1`): accumulate 16x complex |z|^2 into voM."""
    a, d = resolve_vreg(va), resolve_vreg(vo_dst)
    if a >= 12 or d < 12:
        raise ValueError(f"VA.vsqacx requires vi0..vi11 -> vo0..vo3, got ({va}, {vo_dst})")
    return [0xEFA1 if parallel else 0xAFA1, 0xC000 | (a << 8) | (d - 12)]


def enc_vb_vclr(vo_dst: int | str, parallel: bool = False) -> list[int]:
    """`VB.vclr{8op} voM[0]` (`0xBFF4 0x559C|(M<<5)`): zero all 16 lanes of voM."""
    d = resolve_vreg(vo_dst)
    if d < 12:
        raise ValueError(f"VB.vclr requires vo0..vo3, got {vo_dst}")
    return [0xFFF4 if parallel else 0xBFF4, 0x559C | ((d - 12) << 5)]


def enc_vb_vaddint(va: int | str, parallel: bool = False) -> list[int]:
    """`VB.vaddint{1op} viA[0], vo0[0]` (`0xBFF3 0x5800|(A<<5)`): horizontal lane sum into vo0."""
    a = resolve_vreg(va)
    if a >= 12:
        raise ValueError(f"VB.vaddint requires vi0..vi11, got {va}")
    return [0xFFF3 if parallel else 0xBFF3, 0x5800 | (a << 5)]


def enc_vliw_hdr(pc: int, n32: int, n16: int) -> int:
    """
    Encode a CEVA-XC4500 `0x3Dxx` multi-issue VLIW bundle header.
      - `n32`: count of 32-bit word-pairs (0..7)
      - `n16`: count of 16-bit halfwords / tails (1..7; packet length = 1 + n16 + 2*n32 halfwords)
      - `bits[7:6]`: 32-byte fetch-line crossing code from `(pc % 32) + total_bytes`:
          0x00 (< 32), 0x40 (> 32, crosses), 0x80 (== 32, ends on boundary).
    """
    if not (0 <= n32 <= 7):
        raise ValueError(f"VLIW n32 out of range (0..7): {n32}")
    if not (1 <= n16 <= 7):
        raise ValueError(f"VLIW n16 out of range (1..7): {n16}")
    total_bytes = (1 + n16 + 2 * n32) * 2
    end_off = (pc % 32) + total_bytes
    cross = 0 if end_off < 32 else (2 if end_off == 32 else 1)
    return 0x3D00 | (cross << 6) | ((n16 - 1) << 3) | n32


def _split_vliw_op(words: list[int]) -> tuple[list[int] | None, list[int] | None, list[int]]:
    """Split a single encoded op into `(prefix_32, main_32, tail_16_list)`."""
    n = len(words)
    if n == 1:
        return None, None, [words[0]]
    if n == 2:
        return None, [words[0] & 0xBFFF, words[1]], []
    if n == 3:
        return None, [words[0] & 0xBFFF, words[1]], [words[2]]
    if n == 4 and (words[0] & 0xFF00) == 0xF800:
        return [words[0], words[1]], [words[2] & 0xBFFF, words[3]], []
    raise ValueError(f"Unsupported op shape for VLIW bundling: {[hex(w) for w in words]}")


def bundle_vliw(ops: list[list[int]], pc: int) -> list[int]:
    """
    Pack 1 or more encoded CEVA-XC4500 instructions into a single-cycle VLIW packet.
    Validates shared-extension bit constraints (`38xx`/`3Exx`/`F8xx`) so bundled slots
    never silently corrupt each other's register or addressing fields.
    """
    if not ops:
        raise ValueError("bundle_vliw requires at least 1 op")
    if len(ops) == 1:
        return list(ops[0])

    prefixes: list[list[int]] = []
    mains: list[list[int]] = []
    tails: list[int] = []
    for op in ops:
        pfx, main, t16 = _split_vliw_op(op)
        if pfx is not None:
            prefixes.append(pfx)
        if main is not None:
            mains.append(main)
        tails.extend(t16)

    if len(prefixes) > 1:
        raise ValueError("At most one 32-bit F8xx prefix (vswasw/vtransdw) allowed per VLIW packet")

    # Allow VB.vaddsub16 (38E0..38EF) and VA.vmpyxp (38E0) to share a single 38Ex tail!
    shared_38e = False
    if len(tails) == 2 and all((t & 0xFFF0) == 0x38E0 for t in tails):
        has_vas = any((m[0] & 0xBFFF) == 0xBFF2 and (m[1] & 0xF000) == 0xD000 for m in mains)
        has_vm = any((m[0] & 0xBFF8) == 0x96A8 for m in mains)
        if has_vas and has_vm and 0x38E0 in tails:
            merged = tails[0] if tails[0] != 0x38E0 else tails[1]
            tails = [merged]
            shared_38e = True

    if len(tails) > 1 and not all((t & 0xF800) != 0x3800 for t in tails):
        raise ValueError(
            "Multiple 38xx/3Exx extension tails in one VLIW packet require dedicated F6xx packing; "
            "split into packets with at most one extension tail."
        )

    # Validate single extension-tail / F8xx-prefix sharing against LS0/LS1/SC slots
    if len(tails) == 1 and (tails[0] & 0xF800) == 0x3800:
        tail = tails[0]
        is_38 = (tail & 0xFC00) == 0x3800
        for idx_m, m in enumerate(mains):
            op0 = m[0] & 0xBFFF
            # SC.adds (0xB390..0xB393) consumes a shared 38xx tail as high immediate bits,
            # corrupting both the SC immediate and the sibling VA/VB instruction!
            # (3Exx tails used by LS0.vstdw low-2-bit reg ext do NOT collide with SC.adds.)
            if (op0 & 0xFFFC) == 0xB390 and is_38:
                raise ValueError(
                    f"VLIW conflict: SC.adds cannot share 0x{tail:04x} extension tail"
                )
            # A VB operand vi8 and up has its bit 3 in the tail (0x3808). Beside LS1.vlddw the load takes the tail and VB reads
            # vi0..vi3 instead (Goggles 3, 2026-12-23: vadd16 vo3,vi9 || LS1.vlddw added vi1).
            if ((op0 & 0xFFF8) == 0xA760 or (op0 & 0xFFF8) == 0xA7F0) and tail == 0x3808 and any(
                (x[0] & 0xBFFF) in (0xBFE4, 0xBFE5, 0xBFE6) for x in mains
            ):
                raise ValueError("VLIW conflict: VB with vb >= 8 cannot share its 0x3808 tail with LS1.vlddw (reads vb - 8)")
            # LS1.vlddw (0xA76x / 0xA7Fx) reads 38xx bits [7:5] as g-reg + lane offset
            if ((op0 & 0xFFF8) == 0xA760 or (op0 & 0xFFF8) == 0xA7F0) and is_38 and (tail & 0x00E0):
                raise ValueError(
                    f"VLIW conflict: LS1.vlddw cannot share 0x{tail:04x} tail (corrupts ptr/lane)"
                )
            # LS0.vlddw (0x876x / 0x87Fx) reads 38xx low 4 bits as lane offset and must follow single VA/VB
            if ((op0 & 0xFFF8) == 0x8760 or (op0 & 0xFFF8) == 0x87F0) and is_38:
                if shared_38e:
                    raise ValueError(
                        "VLIW conflict: LS0.vlddw degrades VB.vaddsub16 || VA.vmpyxp to {1op} when sharing 38Ex"
                    )
                if (tail & 0x000F) != 0:
                    raise ValueError(
                        f"VLIW conflict: LS0.vlddw cannot share 0x{tail:04x} tail with non-zero low nibble"
                    )
                if idx_m == 0:
                    raise ValueError(
                        "VLIW order: place VA/VB before LS0.vlddw when sharing a 0x38xx tail (avoids rowstr)"
                    )
            # LS0.vstdw (0x87Cx) shares 38xx bit 3 (r->g) and bits [1:0] (vreg[1:0]),
            # and must precede VA/VB so VA/VB keeps {8op} instead of {1op}.
            if (op0 & 0xFFFE) == 0x87C0 and is_38:
                if (tail & 0x000B) != 0:
                    raise ValueError(
                        f"VLIW conflict: LS0.vstdw (base reg % 4 == 0) cannot share 0x{tail:04x} (bits 3,1,0 must be 0)"
                    )
                if idx_m != 0:
                    raise ValueError(
                        "VLIW order: place LS0.vstdw before VA/VB when sharing a 0x38xx tail (avoids {1op})"
                    )

    if prefixes:
        pfx = prefixes[0]
        for m in mains:
            op0 = m[0] & 0xBFFF
            # SC.adds (0xB390..0xB393) cannot share an F8xx prefix (decoder interprets as 20-bit ext imm)
            if (op0 & 0xFFFC) == 0xB390:
                raise ValueError(
                    "VLIW conflict: SC.adds cannot share an F8xx prefix with VB.vswasw/vtransdw/mov32"
                )
            # Check vswasw F8xx vs LS0.vstdw/LS0.vlddw/LS1.vlddw
            if any((x[0] & 0xBFFF) == 0xBFF3 and (x[1] & 0xFE00) == 0x5200 for x in mains):
                if (op0 & 0xFFFE) == 0x87C0 and (pfx[0] & 0x000B) != 0:
                    raise ValueError(
                        "VLIW conflict: VB.vswasw with vd0>=4 or (vd1&2)!=0 corrupts LS0.vstdw vreg/r->g"
                    )
                if (op0 & 0xFFF8) == 0x8760:
                    raise ValueError("VLIW conflict: VB.vswasw cannot share F8xx prefix with LS0.vlddw")
                if (op0 & 0xFFF8) == 0xA760 and (pfx[0] & 0x0003) != 0:
                    raise ValueError(
                        "VLIW conflict: VB.vswasw with vd0>=4 shifts LS1.vlddw destination lane offset"
                    )
            # Check vtransdw F8xx vs LS0.vstdw/LS1.vlddw (shares pfx[0]&0xB / &3)
            if any((x[0] & 0xBFFF) == 0xBFED for x in mains):
                if (op0 & 0xFFFE) == 0x87C0 and (pfx[0] & 0x000B) != 0:
                    raise ValueError(
                        "VLIW conflict: VB.vtransdw F8xx bits 3,1,0 corrupt LS0.vstdw vreg/r->g"
                    )
                if (op0 & 0xFFF8) == 0xA760 and (pfx[0] & 0x0003) != 0:
                    raise ValueError(
                        "VLIW conflict: VB.vtransdw with d1>=4 shifts LS1.vlddw destination lane offset"
                    )

    # Reject LS0.vlddw || LS1.vlddw || SC.adds (bit 14 on LS1 triggers {rowstr} on LS0.vlddw!)
    if len(mains) >= 3:
        ops0 = [m[0] & 0xBFFF for m in mains]
        has_ls0_vld = any((o & 0xFFF8) in (0x8760, 0x87F0) for o in ops0)
        has_ls1_vld = any((o & 0xFFF8) in (0xA760, 0xA7F0) for o in ops0)
        has_sc_adds = any((o & 0xFFFC) == 0xB390 for o in ops0)
        if has_ls0_vld and has_ls1_vld and has_sc_adds:
            raise ValueError(
                "VLIW conflict: LS0.vlddw || LS1.vlddw || SC.adds turns LS0.vlddw into {rowstr}"
            )

    # Pure 32-bit or 32-bit + single 16-bit tail (no 0x3Dxx header required)
    if len(tails) <= 1 and (not tails or (tails[0] & 0xF800) == 0x3800):
        out: list[int] = []
        if prefixes:
            out.extend(prefixes[0])
        for i, m in enumerate(mains):
            is_last = (i == len(mains) - 1) and not tails
            out.append(m[0] if is_last else (m[0] | 0x4000))
            out.append(m[1])
        if tails:
            out.append(tails[0])
        return out

    # General 0x3Dxx multi-16-bit bundle (16-bit scalar instructions + optional 32-bit slots)
    n32 = len(prefixes) + len(mains)
    n16 = len(tails)
    hdr = enc_vliw_hdr(pc, n32, n16)
    out = [hdr]
    if prefixes:
        out.extend(prefixes[0])
    for m in mains:
        out.append(m[0] | 0x4000)
        out.append(m[1])
    out.extend(tails)
    return out


def enc_va_vmpy_vi1_vi2_vi4(a_elem: int = 0, b_hi: bool = False) -> list[int]:
    """
    Verified `VA.vmpy{8op}` signed 16x16->32 real multiply encodings (requires `vps0=0, vmsn0=3`):
      - `a_elem=0, b_hi=False`: `VA.vmpy{8op} vi1[0]l,vi2[0]l,vi4[0]` (`0xEE04 0x4080 0x38E4`)
      - `a_elem=2, b_hi=True` : `VA.vmpy{8op} vi1[2]l,vi2[0]h,vi4[0]` (`0xEE04 0x5084 0x38E4`)
    """
    if a_elem == 0 and not b_hi:
        return [0xEE04, 0x4080, 0x38E4]
    if a_elem == 2 and b_hi:
        return [0xEE04, 0x5084, 0x38E4]
    raise ValueError(f"Unverified VA.vmpy variant: a_elem={a_elem}, b_hi={b_hi}")


# ---- Symbolic Two-Pass CEVA-XC Macro-Assembler ------------------------------

class CevaAsm:
    """
    Two-pass symbolic macro-assembler for Sparrow2 CEVA-XC PMEM code sections.
    Handles symbolic labels, PC-relative BR32/CALL32, absolute BR/CALL, hardware
    zero-overhead `SQ.bkrep` loops (with silicon trap checks), 32-byte PDMA
    alignment, and 128-bit fetch-line swizzling automatically.
    """

    def __init__(self, base_addr: int) -> None:
        if base_addr % 16 != 0:
            raise ValueError(f"PMEM section base must be 16-byte aligned: {base_addr:#x}")
        self.base_addr = base_addr
        self.words: list[int] = []
        self.labels: dict[str, int] = {}
        # (kind, word_index, target_label, flags)
        self._fixups: list[tuple[str, int, str, tuple]] = []

    @property
    def pc(self) -> int:
        return self.base_addr + len(self.words) * 2

    def label(self, name: str) -> None:
        if name in self.labels:
            raise ValueError(f"Duplicate label: {name}")
        self.labels[name] = self.pc

    def emit(self, ws: list[int]) -> None:
        self.words.extend(ws)

    def nop(self, count: int = 1) -> None:
        self.words.extend([0x3CA0] * count)

    def halt(self) -> None:
        self.emit(enc_halt())

    def ret(self) -> None:
        self.emit(enc_ret())

    def pad_to(self, target_addr: int) -> None:
        if target_addr < self.pc or (target_addr - self.pc) % 2 != 0:
            raise ValueError(f"Cannot pad from {self.pc:#x} to {target_addr:#x}")
        self.nop((target_addr - self.pc) // 2)

    # Mode & vector setup
    def mov_modg(self, imm16: int, parallel: bool = False) -> None:
        self.emit(enc_mov_modg(imm16, parallel=parallel))

    def modg_nosat(self) -> None:
        self.emit(enc_modg_nosat())

    def sc_lbf(self, imm: int, field: str, parallel: bool = False) -> None:
        self.emit(enc_sc_lbf(imm, field, parallel=parallel))

    def vlbf(self, imm8: int, field: str, parallel: bool = False) -> None:
        self.emit(enc_vlbf(imm8, field, parallel=parallel))

    def vb_mode_init(self) -> None:
        self.emit(enc_vb_mode_init())

    def vec_init(self, enable_stride: bool = True, include_modg: bool = True) -> None:
        self.emit(enc_vec_init(enable_stride=enable_stride, include_modg=include_modg))

    # Scalar moves, loads, stores
    def mov12_r(self, imm12: int, reg: int | str, parallel: bool = False) -> None:
        self.emit(enc_mov12_r(imm12, reg, parallel=parallel))

    def mov32_r(self, imm: int, reg: int | str, parallel: bool = False) -> None:
        self.emit(enc_mov32_r(imm, reg, parallel=parallel))

    def mov32_d(
        self,
        imm: int,
        dreg: int,
        parallel: bool = False,
        unsigned: bool | None = None,
    ) -> None:
        self.emit(enc_mov32_d(imm, dreg, parallel=parallel, unsigned=unsigned))

    def mov_r_r(self, dst_r: int, src_r: int) -> None:
        self.emit(enc_mov_r_r(dst_r, src_r))

    def mov_d_to_r(self, dst_r: int, src_d: int) -> None:
        self.emit(enc_mov_d_to_r(dst_r, src_d))

    def mov_a_to_sc(self, src_a: int, dst_sc: int | str, parallel: bool = False) -> None:
        self.emit(enc_mov_a_to_sc(src_a, dst_sc, parallel=parallel))

    def mov_a_to_a(self, dst_a: int, src_a: int) -> None:
        self.emit(enc_mov_a_to_a(dst_a, src_a))

    def ldw_short(self, ptr_reg: int, dreg: int, post_inc: bool = False) -> None:
        self.emit(enc_ldw_short(ptr_reg, dreg, post_inc=post_inc))

    def ldw(
        self,
        ptr_reg: int,
        dreg: int,
        post_inc: bool = False,
        parallel: bool = False,
        unsigned: bool = True,
        unit: int = 0,
    ) -> None:
        self.emit(enc_ldw(ptr_reg, dreg, post_inc=post_inc, parallel=parallel, unsigned=unsigned, unit=unit))

    def stw(self, dreg: int, ptr_reg: int, post_inc: bool = False) -> None:
        self.emit(enc_stw(dreg, ptr_reg, post_inc=post_inc))

    def stw_2cell(
        self,
        dreg: int,
        ptr_reg: int,
        post_inc: bool = False,
        parallel: bool = False,
        unit: int = 0,
    ) -> None:
        self.emit(enc_stw_2cell(dreg, ptr_reg, post_inc=post_inc, parallel=parallel, unit=unit))

    def ld2dw(
        self,
        ptr_reg: int,
        dreg: int,
        mode: str = "inc",
        unit: int = 0,
        parallel: bool = False,
    ) -> None:
        self.emit(enc_ld2dw(ptr_reg, dreg, mode=mode, unit=unit, parallel=parallel))

    def st2dw(
        self,
        dreg: int,
        ptr_reg: int,
        mode: str = "inc",
        unit: int = 0,
        parallel: bool = False,
    ) -> None:
        self.emit(enc_st2dw(dreg, ptr_reg, mode=mode, unit=unit, parallel=parallel))

    def stw_r(self, src_r: int, ptr_reg: int, post_inc: bool = False) -> None:
        self.emit(enc_stw_r(src_r, ptr_reg, post_inc=post_inc))

    def stw_g(self, src_g: int, ptr_reg: int, post_inc: bool = False) -> None:
        self.emit(enc_stw_g(src_g, ptr_reg, post_inc=post_inc))

    def stw_pred(
        self,
        dreg: int,
        ptr_reg: int,
        pred: int | str,
        post_inc: bool = False,
        parallel: bool = False,
    ) -> None:
        self.emit(enc_stw_pred(dreg, ptr_reg, pred, post_inc=post_inc, parallel=parallel))

    # Scalar ALU / logic / shift / multiply
    def add(self, a: int, b: int, dst: int, unit: int = 0, parallel: bool = False) -> None:
        self.emit(enc_add(a, b, dst, unit=unit, parallel=parallel))

    def sub(self, a: int, b: int, dst: int, unit: int = 0, parallel: bool = False, bit15: bool = False) -> None:
        self.emit(enc_sub(a, b, dst, unit=unit, parallel=parallel, bit15=bit15))

    def add_imm(self, a: int, imm8: int, dst: int, parallel: bool = False) -> None:
        self.emit(enc_add_imm(a, imm8, dst, parallel=parallel))

    def sub_imm(self, a: int, imm8: int, dst: int, parallel: bool = False) -> None:
        self.emit(enc_sub_imm(a, imm8, dst, parallel=parallel))

    def mac(self, a: int, a_hi: bool, b: int, b_hi: bool, dst: int, mode_bits: int = 0, unit: int = 0) -> None:
        self.emit(enc_mac(a, a_hi, b, b_hi, dst, mode_bits=mode_bits, unit=unit))

    def mpy(self, a: int, a_hi: bool, b: int, b_hi: bool, dst: int, mode_bits: int = 0, unit: int = 0) -> None:
        self.emit(enc_mpy(a, a_hi, b, b_hi, dst, mode_bits=mode_bits, unit=unit))

    def mpy2b(self, a: int, a_hi: bool, b: int, b_hi: bool, dst: int) -> None:
        self.emit(enc_mpy2b(a, a_hi, b, b_hi, dst))

    def abs(self, a: int, dst: int) -> None:
        self.emit(enc_abs(a, dst))

    def neg(self, a: int, dst: int) -> None:
        self.emit(enc_neg(a, dst))

    def band(self, src_a: int, dst_a: int) -> None:
        self.emit(enc_and(src_a, dst_a))

    def bor(self, src_a: int, dst_a: int) -> None:
        self.emit(enc_or(src_a, dst_a))

    def bxor(self, src_a: int, dst_a: int) -> None:
        self.emit(enc_xor(src_a, dst_a))

    def shift(self, src_a: int, imm: int, dst_a: int, logical: bool = False, parallel: bool = False) -> None:
        self.emit(enc_shift(src_a, imm, dst_a, logical=logical, parallel=parallel))

    def adds_r(self, src_r: int, imm6: int, dst_r: int, parallel: bool = False) -> None:
        self.emit(enc_adds_r(src_r, imm6, dst_r, parallel=parallel))

    def cmpzs(self, reg_r: int, pred: int | str, neq: bool = False) -> None:
        self.emit(enc_cmpzs(reg_r, pred, neq=neq))

    def tsts_bit(self, g_reg: int, bit_idx: int, pred: int | str = "prs0", parallel: bool = False) -> None:
        self.emit(enc_tsts_bit(g_reg, bit_idx, pred=pred, parallel=parallel))

    def cmp_eq_zero(self, dreg: int, pr: int = 0) -> None:
        self.emit(enc_cmp_eq_zero(dreg, pr=pr))

    def cmp_eq_imm4(self, dreg: int, imm4: int, pr: int = 0) -> None:
        self.emit(enc_cmp_eq_imm4(dreg, imm4, pr=pr))

    def cmp_eq_imm5(self, dreg: int, imm5: int, pr: int = 0, slot1: bool = False) -> None:
        self.emit(enc_cmp_eq_imm5(dreg, imm5, pr=pr, slot1=slot1))

    # Vector / SIMD instructions
    def vlddw(
        self,
        ptr_reg: int,
        vreg: int | str,
        mode: str = "none",
        unit: int = 0,
        parallel: bool = False,
        imm: int | None = None,
        vu: int | None = None,
    ) -> None:
        self.emit(enc_vlddw(ptr_reg, vreg, mode=mode, unit=unit, parallel=parallel, imm=imm, vu=vu))

    def vstdw(
        self,
        vreg: int | str,
        ptr_reg: int,
        mode: str = "none",
        concat: bool = False,
        parallel: bool = False,
    ) -> None:
        self.emit(enc_vstdw(vreg, ptr_reg, mode=mode, concat=concat, parallel=parallel))

    def vshiftw(
        self,
        va: int | str,
        vc: int,
        vd: int | str,
        logical: bool = False,
        parallel: bool = False,
    ) -> None:
        self.emit(enc_vb_vshiftw(va, vc, vd, logical=logical, parallel=parallel))

    def vb_alu(self, op: str, va: int | str, vb: int | str, vd: int | str, parallel: bool = False) -> None:
        self.emit(enc_vb_alu(op, va, vb, vd, parallel=parallel))

    def vadd16(self, va: int | str, vb: int | str, vd: int | str) -> None:
        self.vb_alu("vadd16", va, vb, vd)

    def vsub16(self, va: int | str, vb: int | str, vd: int | str) -> None:
        self.vb_alu("vsub16", va, vb, vd)

    def vadd32(self, va: int | str, vb: int | str, vd: int | str) -> None:
        self.vb_alu("vadd32", va, vb, vd)

    def vsub32(self, va: int | str, vb: int | str, vd: int | str) -> None:
        self.vb_alu("vsub32", va, vb, vd)

    def vand(self, va: int | str, vb: int | str, vd: int | str) -> None:
        self.vb_alu("vand", va, vb, vd)

    def vxor(self, va: int | str, vb: int | str, vd: int | str) -> None:
        self.vb_alu("vxor", va, vb, vd)

    def vshift(self, va: int | str, vc: int, vd: int | str, logical: bool = False) -> None:
        self.emit(enc_vb_vshift(va, vc, vd, logical=logical))

    def vfill(self, vc: int, vd: int | str) -> None:
        self.emit(enc_vb_vfill(vc, vd))

    def vmovi(self, imm6: int, vc: int) -> None:
        self.emit(enc_vb_vmovi(imm6, vc))

    def vmova_a0_vc0(self) -> None:
        self.emit(enc_vb_vmova_a0_vc0())

    def vmpyxp(self, va: int | str, vb: int | str, vd: int | str, conj: bool = True) -> None:
        self.emit(enc_va_vmpyxp(va, vb, vd, conj=conj))

    def vmpyxp_conj(self, va: int | str, vb: int | str, vd: int | str) -> None:
        self.emit(enc_va_vmpyxp_conj(va, vb, vd))

    def vaddsub16(self, va: int | str, vb: int | str, vd_sum: int | str, vd_dif: int | str) -> None:
        self.emit(enc_vb_vaddsub16(va, vb, vd_sum, vd_dif))

    def vswasw(self, va: int | str, vb: int | str, vd0: int | str, vd1: int | str) -> None:
        self.emit(enc_vb_vswasw(va, vb, vd0, vd1))

    def vtransdw(
        self,
        s0: int | str,
        s1: int | str,
        s2: int | str,
        s3: int | str,
        col: int,
        d0: int | str,
        d1: int | str,
        off4: int = 0,
    ) -> None:
        self.emit(enc_vb_vtransdw(s0, s1, s2, s3, col, d0, d1, off4=off4))

    def vsqax(self, va: int | str, vd: int | str) -> None:
        self.emit(enc_va_vsqax(va, vd))

    def vsqacx(self, va: int | str, vo_dst: int | str) -> None:
        self.emit(enc_va_vsqacx(va, vo_dst))

    def vclr(self, vo_dst: int | str) -> None:
        self.emit(enc_vb_vclr(vo_dst))

    def vaddint(self, va: int | str) -> None:
        self.emit(enc_vb_vaddint(va))

    def pkt(self, *ops: list[int]) -> None:
        """Emit 1 or more encoded instructions as a single multi-issue VLIW packet."""
        self.emit(bundle_vliw(list(ops), self.pc))

    # Hardware zero-overhead loops, branches, calls, interrupts, CPM
    def mov_lci0(self, areg: int, pred: int | str = 0x1F) -> None:
        self.emit(enc_sq_mov_lci0(areg, pred=pred))

    def modlci(self) -> None:
        self.emit(enc_sq_modlci())

    def bkrep(self, end_label: str, parallel: bool = False) -> None:
        """
        Emit `SQ.bkrep lci0, end_label` (2 cells). `end_label` must point to the
        loop's LAST instruction; `finalize()` enforces the silicon tail rule (two
        NOPs immediately after the last instruction) and non-trivial body rule.
        """
        idx = len(self.words)
        self._fixups.append(("bkrep", idx, end_label, (parallel,)))
        self.words.extend([0x3CA0, 0x3CA0])

    def br(self, target: str, cc: int | str = 0x1F, parallel: bool = False) -> None:
        idx = len(self.words)
        self._fixups.append(("br32", idx, target, (False, cc, parallel)))
        self.words.extend([0x3CA0, 0x3CA0, 0x3CA0, 0x3CA0])

    def br_abs(self, target: str, cc: int | str = 0x1F, taken: bool = False, parallel: bool = False) -> None:
        idx = len(self.words)
        self._fixups.append(("br_abs", idx, target, (cc, taken, parallel)))
        self.words.extend([0x3CA0, 0x3CA0, 0x3CA0, 0x3CA0])

    def call_label(self, target: str, cc: int | str = 0x1F, parallel: bool = False) -> None:
        idx = len(self.words)
        self._fixups.append(("br32", idx, target, (True, cc, parallel)))
        self.words.extend([0x3CA0, 0x3CA0, 0x3CA0, 0x3CA0])

    def call_abs(self, addr: int, delay_slots: int = 0, cc: int | str = 0x1F, parallel: bool = False) -> None:
        self.emit(enc_call_abs(addr, delay_slots=delay_slots, cc=cc, parallel=parallel))

    def dint(self) -> None:
        self.emit(enc_dint())

    def eint(self) -> None:
        self.emit(enc_eint())

    def set_imask(self, mask6: int = 0x3F) -> None:
        self.emit(enc_set_imask(mask6))

    def rst_ipendt(self, mask4: int = 0x0F) -> None:
        self.emit(enc_rst_ipendt(mask4))

    def cpm_out(self, src_reg: int | str, ptr_r: int) -> None:
        self.emit(enc_cpm_out(src_reg, ptr_r))

    def cpm_in(self, ptr_r: int, dst_reg: int | str) -> None:
        self.emit(enc_cpm_in(ptr_r, dst_reg))

    def sp_init_dmem(self) -> None:
        self.emit(enc_sp_init_dmem())

    def align(self, align_bytes: int) -> None:
        """Pad with NOPs (`0x3CA0`) until current PC is a multiple of `align_bytes`."""
        rem = self.pc % align_bytes
        if rem:
            need = align_bytes - rem
            if need % 2 != 0:
                raise ValueError(f"Alignment {align_bytes} not 2-byte aligned at PC=0x{self.pc:x}")
            self.nop(need // 2)

    def finalize(self, align_bytes: int = 32, allow_loop_tail: bool = False) -> tuple[bytes, list[int]]:
        """
        Resolve all symbolic branches and `SQ.bkrep` loops, enforce hardware loop
        silicon rules, pad to `align_bytes`, and return `(swizzled_bytes, words)`.
        """
        out = list(self.words)
        for kind, idx, target, flags in self._fixups:
            if target not in self.labels:
                raise KeyError(f"Undefined CEVA-XC label: {target!r}")
            src_pc = self.base_addr + idx * 2
            tgt_pc = self.labels[target]
            if kind == "br32":
                is_call, cc, parallel = flags
                out[idx : idx + 4] = enc_br32(tgt_pc - src_pc, is_call=is_call, cc=cc, parallel=parallel)
            elif kind == "br_abs":
                cc, taken, parallel = flags
                out[idx : idx + 4] = enc_br_abs(tgt_pc, cc=cc, taken=taken, parallel=parallel)
            elif kind == "bkrep":
                (parallel,) = flags
                disp = tgt_pc - src_pc
                out[idx : idx + 2] = enc_sq_bkrep(disp, parallel=parallel)

        # Enforce silicon hardware-loop rules on every SQ.bkrep
        for kind, idx, target, _ in self._fixups:
            if kind != "bkrep":
                continue
            body_start_idx = idx + 2
            end_idx = (self.labels[target] - self.base_addr) // 2
            if end_idx <= body_start_idx:
                raise ValueError(
                    f"SQ.bkrep {target!r} has a 1-instruction (or empty) body at "
                    f"PC={self.base_addr + idx * 2:#x}; silicon does not loop 1-instruction bodies!"
                )
            last_len = packet_word_len(out, end_idx)
            tail_idx = end_idx + last_len
            if not allow_loop_tail:
                tail = out[tail_idx : tail_idx + 2]
                if len(tail) < 2 or tail[0] != 0x3CA0 or tail[1] != 0x3CA0:
                    raise ValueError(
                        f"SQ.bkrep {target!r} tail violation after last instruction at "
                        f"PC={self.base_addr + end_idx * 2:#x}: the two packets immediately "
                        f"after the loop end run on every pass and must be two NOPs (0x3CA0, 0x3CA0)."
                    )

        while (len(out) * 2) % align_bytes != 0:
            out.append(0x3CA0)
        return swizzle_128(out, pad_word=0x3CA0), out


# ---- Disassembler -----------------------------------------------------------

def packet_word_len(words: list[int], i: int) -> int:
    """Return total 16-bit halfword length of the VLIW packet starting at `words[i]`."""
    n = len(words)
    if i >= n:
        return 0
    v = words[i]
    # 0x3Dxx multi-issue bundle header: 1 + n16 + 2*n32 halfwords
    if (v & 0xFF00) == 0x3D00:
        n16 = ((v >> 3) & 7) + 1
        n32 = v & 7
        return min(1 + n16 + 2 * n32, n - i)
    # Walk 32-bit slots while bit 14 (`0x4000`) is set, plus optional 16-bit tail
    pos = i
    if (v & 0xFF00) == 0xF800 and pos + 2 <= n:
        pos += 2
    if pos >= n:
        return pos - i
    if (words[pos] & 0x8000) == 0:
        return 1
    while pos + 2 <= n:
        w = words[pos]
        pos += 2
        if (w & 0x4000) == 0:
            return pos - i
        if pos >= n:
            return pos - i
        nxt = words[pos]
        if (nxt & 0x8000) == 0:
            # Single 16-bit tail/instruction terminates non-0x3Dxx packet
            return (pos + 1) - i
    return pos - i


def _decode_m0_mul_args(w1: int) -> tuple[str, str, str, int]:
    a = w1 & 0xF
    b = (w1 >> 4) & 0xF
    d = (w1 >> 8) & 0xF
    mode = (w1 >> 12) & 3
    ah = "l" if (w1 & 0x4000) else "h"
    bh = "l" if (w1 & 0x8000) else "h"
    return f"a{a}{ah}", f"a{b}{bh}", f"a{d}", mode


def decode_one(words: list[int], i: int, pc: int) -> tuple[str, int]:
    """Decode one instruction at `words[i]` (execution order); returns `(mnemonic, n_cells)`."""
    n = len(words)
    rest = n - i
    v = words[i]

    # 64-bit extended instructions (`f8XX YYYY | op0 op1`)
    if (v & 0xFF00) == 0xF800 and rest >= 4 and (words[i + 2] & 0xFF00) != 0xF800:
        e0, e1, op0, op1 = words[i], words[i + 1], words[i + 2], words[i + 3]
        ext24 = ((e0 & 0xFF) << 16) | e1
        par = "|| " if (op0 & 0x4000) else "   "

        if (op0 & 0xBFFE) == 0xB3B4:
            val = ((ext24 << 12) | ((op0 & 1) << 11) | (op1 >> 5)) & 0xFFFFFFFF
            rname = SC_REG_NAMES.get(op1 & 0x1F, f"sc{op1 & 0x1F}")
            return f"{par}SC.mov #{val:#010x}, {rname}", 4
        if (op0 & 0xBFFE) == 0x8DEC:
            val = ((ext24 << 11) | ((op0 & 1) << 10) | (((op1 >> 14) & 3) << 8) | (op1 & 0xFF)) & 0xFFFFFFFF
            u_flag = "{u}" if (op1 & 0x2000) else ""
            areg = (op1 >> 8) & 0xF
            return f"{par}S.mov{u_flag} #{val:#010x}, a{areg}", 4
        if (op0 & 0xBF80) == 0x9A80:
            lo14 = ((op0 & 0x1F) << 9) | ((op1 >> 7) & 0x1FF)
            full = (ext24 << 14) | lo14
            if ext24 & 0x800000:
                full -= 1 << 38
            tgt = (pc + full * 2) & 0xFFFFFFFF
            sub = (op0 >> 5) & 3
            mnem = {0: "br0", 1: "br", 2: "br2", 3: "call"}[sub]
            cc = op1 & 0x7F
            cc_s = "" if cc == 0x1F else f", ?{BR_PRED_NAMES.get(cc, f'cc{cc:02x}')}"
            return f"{par}SQ.{mnem} {tgt:#010x}{cc_s}  (disp={full*2:+#x})", 4
        if (op0 & 0xBF00) == 0x9B00:
            addr = ((ext24 << 15) | ((op0 & 0x1F) << 10) | ((op1 >> 7) << 1)) & 0xFFFFFFFF
            sub = (op0 >> 5) & 3
            pred = op1 & 0x1F
            ds = (op1 >> 5) & 3
            if sub == 3:
                ds_s = f",ds{1 << (ds - 1) if ds else 0}" if ds else ""
                return f"{par}SQ.call{{t{ds_s}}} {addr:#010x}  (flags={op1 & 0x7f:#04x})", 4
            if sub in (0, 1):
                p_s = "" if pred == 0x1F else f", ?{BR_PRED_NAMES.get(pred, f'p{pred:02x}')}"
                return f"{par}SQ.br{{{'t' if sub == 1 else 'nt'}}} {addr:#010x}{p_s}", 4

        if (op0 & 0xBFFF) == 0xBFF3 and (op1 & 0xFE00) == 0x5200 and (e1 & 0x3FFF) == 0x3800:
            vd1 = (e0 >> 2) & 0xF
            vd0 = ((e0 & 3) << 2) | ((e1 >> 14) & 3)
            va = (op1 >> 5) & 0xF
            vb = (op1 >> 1) & 0xF
            return (
                f"{par}VB.vswasw{{8op,pm}} {format_vreg(va)}, {format_vreg(vb)}, "
                f"{format_vreg(vd0)}, {format_vreg(vd1)}"
            ), 4
        if (op0 & 0xBFFF) == 0xBFED and (op1 & 0xE008) == 0x6008:
            d1 = ((e0 & 3) << 2) | ((e1 >> 14) & 3)
            s3 = (e1 >> 11) & 7
            s2 = (e1 >> 4) & 7
            s1 = e1 & 7
            d0 = (op1 >> 9) & 0xF
            s0 = (op1 >> 5) & 0xF
            col = (((op1 >> 4) & 1) << 2) | (op1 & 3)
            off = 4 if (op1 & 4) else 0
            return (
                f"{par}VB.vtransdw{{4dw,2op}} {format_vreg(s0)},{format_vreg(s1)},{format_vreg(s2)},{format_vreg(s3)},"
                f"#{col:#x},{format_vreg(d0)[:-3]}[{off}],{format_vreg(d1)[:-3]}[{off}]"
            ), 4

    # 3-cell vector / parallel instructions
    if rest >= 3:
        w1, w2 = words[i + 1], words[i + 2]
        if v == 0xFFF2 and (w1 & 0xF000) == 0xD000 and (w2 & 0xFFF0) == 0x38E0:
            va, vb, ds, dd = (w1 >> 8) & 0xF, (w1 >> 4) & 0xF, w1 & 0xF, w2 & 0xF
            return (
                f"   VB.vaddsub16{{8op}} {format_vreg(va)}, {format_vreg(vb)}, "
                f"{format_vreg(ds)}, {format_vreg(dd)}"
            ), 3
        if (v & 0xDFC0) == 0xC740 and (w1 & 0x7FC7) == 0x4000 and (w2 & 0xFC00) == 0x3800:
            unit = "LS1" if (v & 0x2000) else "LS0"
            vk = (((v >> 3) & 3) << 2) | ((v & 1) << 1) | ((w1 >> 15) & 1)
            ptr = (w1 >> 3) & 7
            hi10 = w2 & 0x3FF
            if hi10 & 0x200:
                hi10 -= 0x400
            imm = ((hi10 << 2) | ((v >> 1) & 3)) * 16
            return f"   {unit}.vlddw{{8dw}} (r{ptr})+{imm:#x}, {format_vreg(vk)}", 3
        if (v & 0xFFF8) == 0xD6A8 and w2 == 0x38E0 and (w1 & 0x00E0) == 0x0000:
            va = ((v & 7) << 1) | ((w1 >> 15) & 1)
            vb = (w1 >> 8) & 0xF
            vd = w1 & 0xF
            cj = ",conj" if (w1 & 0x0010) else ""
            return f"   VA.vmpyxp{{8op{cj}}} {format_vreg(va)}, {format_vreg(vb)}, {format_vreg(vd)}", 3
        if v == 0xEE04 and w2 == 0x38E4:
            if w1 == 0x4080:
                return "   VA.vmpy{8op} vi1[0]l, vi2[0]l, vi4[0]", 3
            if w1 == 0x5084:
                return "   VA.vmpy{8op} vi1[2]l, vi2[0]h, vi4[0]", 3
        if (v & 0xFFFF) in (0xFFE4, 0xFFE5, 0xFFE6) and (w1 & 0x001C) == 0x001C and w2 == 0x3808:
            name = VB_ALU_NAMES.get((v & 0xBFFF, w1 & 0xC000))
            if name:
                va = (w1 >> 5) & 0xF
                vb = (w1 & 3) | (((w1 >> 13) & 1) << 2) | 8
                vd = (w1 >> 9) & 0xF
                return f"   VB.{name}{{8op}} {format_vreg(va)}, {format_vreg(vb)}, {format_vreg(vd)}", 3
        if (v & 0xFFFE) == 0xC7C0 and (w1 & 0x7F07) == 0x4000 and (w2 & 0xFFFC) == 0x3E00:
            ptr = (w1 >> 3) & 7
            mode = "+s0" if (w1 & 0xC0) == 0xC0 else ""
            if v == 0xC7C1 and (w1 & 0x8000):
                vo = w2 & 3
                return f"   LS0.vstdw{{8dw}} vo{vo}[0], (r{ptr}){mode}", 3
            vk = ((v & 1) << 3) | (((w1 >> 15) & 1) << 2) | (w2 & 3)
            return f"   LS0.vstdw{{8dw}} {format_vreg(vk)}, (r{ptr}){mode}", 3
        if v in (0xCDC6, 0xC9D6) and (w2 & 0xFFC0) == 0x3800:
            pr = (w1 >> 8) & 3
            dreg = w1 & 0xF
            imm = w2 & 0x3F
            sl = "slot1 " if v == 0xC9D6 else ""
            return f"|| cmp.eq {sl}a{dreg}, #{imm:#x} -> pr{pr}", 3

    # 1-cell instructions
    if v == 0x3CA0:
        return "   nop", 1
    if v == 0x3007:
        return "   halt", 1
    if v == 0x3C1F:
        return "   ret", 1
    if v == 0x3C84:
        return "   SQ.modlci lci0<<1+1", 1
    if v == 0x5C90:
        return "   push   lr", 1
    if v == 0x5C10:
        return "   pop    lr", 1
    if (v & 0xFE80) == 0x4800:
        dreg = ((v >> 8) & 1) << 3 | (v & 7)
        preg = (v >> 3) & 7
        inc = "+" if (v & 0x40) else ""
        return f"   LS0.st{{dw}} a{dreg}, (r{preg}){inc}", 1
    if (v & 0xFE80) == 0x4200:
        dreg = ((v >> 8) & 1) << 3 | (v & 7)
        preg = (v >> 3) & 7
        inc = "+" if (v & 0x40) else ""
        return f"   LS0.ld{{dw}} (r{preg}){inc}, a{dreg}", 1
    if (v & 0xFF80) == 0x5E00:
        inc = "+" if (v & 0x40) else ""
        return f"   LS0.st{{dw}} r{v & 7}, (r{(v >> 3) & 7}){inc}", 1
    if (v & 0xFF80) == 0x5F00:
        inc = "+" if (v & 0x40) else ""
        return f"   LS0.st{{dw}} g{v & 7}, (r{(v >> 3) & 7}){inc}", 1
    if (v & 0xFF00) == 0x0E00:
        src = SC_REG_NAMES[v & 0xF]
        dst = SC_REG_NAMES[(v >> 4) & 0xF]
        return f"   SC.mov {src}, {dst}", 1
    if (v & 0xFF00) == 0x0F00:
        dst = SC_REG_NAMES[(v >> 4) & 0xF]
        return f"   SC.mov a{v & 0xF}, {dst}", 1
    if (v & 0xFF00) == 0x1300:
        return f"   S.mov  a{v & 0xF}, a{(v >> 4) & 0xF}", 1
    if (v & 0xFF00) == 0x1700:
        return f"   S.and  a{v & 0xF}, a{(v >> 4) & 0xF}", 1
    if (v & 0xFF00) == 0x1900:
        return f"   S.or   a{v & 0xF}, a{(v >> 4) & 0xF}", 1
    if (v & 0xFF00) == 0x1E00:
        return f"   S.xor  a{v & 0xF}, a{(v >> 4) & 0xF}", 1
    if (v & 0xFE00) == 0x1A00:
        lg = "lg" if (v & 0x0100) else "ar"
        imm = (v >> 4) & 0xF
        if imm & 8:
            imm -= 16
        a = v & 0xF
        return f"   S.shift{{dw,{lg}}} a{a}, #{imm}, a{a}", 1
    if (v & 0xFF08) == 0x0900 and ((v >> 4) & 7) in SC_PRED_NAMES:
        neq = "neq" if (v & 0x80) else "eq"
        return f"   SC.cmpzs{{{neq}}} r{v & 7}, {SC_PRED_NAMES[(v >> 4) & 7]}", 1
    if (v & 0xF888) == 0x0000 and v != 0x0000:
        imm = (v >> 8) & 7
        dst = (v >> 4) & 7
        src = v & 7
        return f"   SC.adds r{src}, #{imm}, r{dst}", 1

    # 2-cell instructions
    if rest >= 2:
        w1 = words[i + 1]
        par = "|| " if (v & 0x4000) else "   "
        v_np = v & 0xBFFF

        if v_np == 0x8DE2:
            return f"{par}S.mov  #{w1:#06x}, modg", 2
        if v_np == 0xB3E0 and (v_np, w1) in SC_LBF_REV:
            fld, val = SC_LBF_REV[(v_np, w1)]
            return f"{par}SC.lbf #{val:#x}, {fld}", 2
        if v_np == 0xBFF5:
            fld = VLBF_NAMES.get(w1 >> 8)
            if fld:
                return f"{par}VB.vlbf #{w1 & 0xFF:#04x}, {fld}", 2
            return f"{par}VB.vlbf #{w1:#06x}", 2
        if (v_np & 0xFFFE) == 0xB3B4:
            imm12 = ((v & 1) << 11) | (w1 >> 5)
            rname = SC_REG_NAMES.get(w1 & 0x1F, f"sc{w1 & 0x1F}")
            return f"{par}SC.mov12 #{imm12:#05x}, {rname}", 2
        if v_np == 0xB3D8 and (w1 & 0xFC00) == 0:
            src_a = (w1 >> 5) & 0x1F
            rname = SC_REG_NAMES.get(w1 & 0x1F, f"sc{w1 & 0x1F}")
            return f"{par}SC.mov a{src_a}, {rname}", 2
        if v_np == 0xB3B9:
            rname = SC_REG_NAMES.get(w1 & 0xF, f"r{w1 & 0xF}")
            return f"{par}SC.out{{dw,cpm}} {rname}, (r{(w1 >> 5) & 7})", 2
        if v_np == 0xB3B8:
            dst = (((w1 >> 8) & 1) << 3) | (w1 & 7)
            rname = SC_REG_NAMES.get(dst, f"r{dst}")
            return f"{par}SC.in{{dw,cpm}} (r{(w1 >> 5) & 7}), {rname}", 2
        if v_np == 0xB3D4 and (w1 & 0xFC18) == 0x0008:
            return f"{par}SC.tsts{{bit}} g{w1 & 7}, #{(w1 >> 5) & 0x1F:#x}, prs0", 2
        if v_np == 0xB3EC:
            if w1 == 0x000D:
                return f"{par}SC.mov modp, r0", 2
            if w1 == 0x0031:
                return f"{par}SC.mov modpb, r1", 2
        if v_np == 0xB390:
            src = SC_REG_NAMES.get(w1 & 0x1F, f"sc{w1 & 0x1F}")
            dst = SC_REG_NAMES.get((w1 >> 5) & 0x1F, f"sc{(w1 >> 5) & 0x1F}")
            return f"{par}SC.adds {src}, #{(w1 >> 10) & 0x3F:#x}, {dst}", 2
        if (v_np & 0xDFFF) == 0x8720 and (w1 & 0x6187) == 0x0006:
            unit = "LS1" if (v_np & 0x2000) else "LS0"
            dreg = (w1 >> 9) & 0xF
            preg = (w1 >> 3) & 7
            inc = "+" if (w1 & 0x40) else ""
            u = ",u" if (w1 & 0x8000) else ""
            return f"{par}{unit}.ld{{dw{u}}} (r{preg}){inc}, a{dreg}", 2
        if (v_np & 0xDFFF) == 0x8720 and (w1 & 0xE007) == 0x0002:
            unit = "LS1" if (v_np & 0x2000) else "LS0"
            dreg = (w1 >> 9) & 0xF
            preg = (w1 >> 3) & 7
            ms = {0: "", 1: "+", 2: "-", 3: "+s0", 4: "+s1", 5: "+s2", 6: "+s3"}.get((w1 >> 6) & 7, "+?")
            return f"{par}{unit}.ld{{2dw}} (r{preg}){ms}, a{dreg}, a{dreg + 1}", 2
        if (v_np & 0xDFFF) == 0x8738 and (w1 & 0xE007) == 0x0002:
            unit = "LS1" if (v_np & 0x2000) else "LS0"
            dreg = (w1 >> 9) & 0xF
            preg = (w1 >> 3) & 7
            ms = {0: "", 1: "+", 2: "-", 3: "+s0", 4: "+s1", 5: "+s2", 6: "+s3"}.get((w1 >> 6) & 7, "+?")
            return f"{par}{unit}.st{{2dw}} a{dreg}, a{dreg + 1}, (r{preg}){ms}", 2
        if (v_np & 0xD8FF) == 0x8038 and (w1 & 0x6187) == 0x0006:
            unit = "LS1" if (v_np & 0x2000) else "LS0"
            p = (v_np >> 8) & 7
            dreg = (w1 >> 9) & 0xF
            preg = (w1 >> 3) & 7
            inc = "+" if (w1 & 0x40) else ""
            p_s = "" if p == 7 else f", ?{SC_PRED_NAMES[p]}"
            return f"{par}{unit}.st{{dw}} a{dreg}, (r{preg}){inc}{p_s}", 2
        if v_np in (0x89E6, 0x8BE6):
            unit = "M1" if v_np == 0x8BE6 else "M0"
            op = "add" if (w1 & 0x4000) else "sub"
            flg = "{8}" if (w1 & 0x8000) else ""
            return f"{par}{unit}.{op}{flg} a{w1 & 0xF}, a{(w1 >> 4) & 0xF}, a{(w1 >> 8) & 0xF}", 2
        if v_np in (0x89E8, 0x89E9):
            op = "add" if v_np == 0x89E9 else "sub"
            imm8 = (((w1 >> 12) & 0xF) << 4) | ((w1 >> 4) & 0xF)
            return f"{par}M0.{op} a{w1 & 0xF}, #{imm8:#x}, a{(w1 >> 8) & 0xF}", 2
        if v_np in (0x89CC, 0x8BCC, 0x89D8, 0x8BD8, 0x89E4):
            mnem = {
                0x89CC: "M0.mac",
                0x8BCC: "M1.mac",
                0x89D8: "M0.mpy",
                0x8BD8: "M1.mpy",
                0x89E4: "M0.mpy{2b}",
            }[v_np]
            sa, sb, sd, mode = _decode_m0_mul_args(w1)
            ms = f" [m={mode}]" if mode else ""
            return f"{par}{mnem} {sa}, {sb}, {sd}{ms}", 2
        if v_np == 0xAF78 and (w1 & 0x07F0) == 0x0070:
            return f"{par}VA.vsqax{{8op}} {format_vreg((w1 >> 11) & 0xF)}, {format_vreg(w1 & 0xF)}", 2
        if v_np == 0xAFA1 and (w1 & 0xF0FC) == 0xC000:
            return f"{par}VA.vsqacx{{8op}} {format_vreg((w1 >> 8) & 0xF)}, vo{w1 & 3}[0]", 2
        if v_np == 0xBFF4 and (w1 & 0xFF9F) == 0x559C:
            return f"{par}VB.vclr{{8op}} vo{(w1 >> 5) & 3}[0]", 2
        if v_np == 0xBFF3 and (w1 & 0xFE1F) == 0x5800:
            return f"{par}VB.vaddint{{1op}} {format_vreg((w1 >> 5) & 0xF)}, vo0[0]", 2
        if v_np == 0x89EA and (w1 & 0xF00F) in (0xC000, 0x6000):
            mnem = "M0.abs{dw}" if (w1 & 0xF000) == 0xC000 else "M0.neg"
            return f"{par}{mnem} a{(w1 >> 4) & 0xF}, a{(w1 >> 8) & 0xF}", 2
        if v_np == 0x8DCE:
            lg = "lg" if (w1 & 0x8000) else "ar"
            u7 = (((w1 >> 12) & 7) << 4) | ((w1 >> 4) & 0xF)
            imm = u7 - 128 if (u7 & 0x40) else u7
            return f"{par}S.shift{{dw,{lg}}} a{w1 & 0xF}, #{imm}, a{(w1 >> 8) & 0xF}", 2
        if v_np == 0x8DC6 and (w1 & 0xFC00) == 0:
            return f"{par}cmp.eq a{w1 & 0xF}, #{(w1 >> 4) & 0xF} -> pr{(w1 >> 8) & 3}", 2
        if v_np == 0x9E80 and (w1 & 0x03E0) == 0x0080:
            areg = (w1 >> 10) & 0x1F
            pred = w1 & 0x1F
            p_s = "" if pred == 0x1F else f", ?{BR_PRED_NAMES.get(pred, f'p{pred:02x}')}"
            return f"{par}SQ.mov a{areg}, lci0{p_s}", 2
        if (v_np & 0xFFF8) == 0x9C40 and (w1 & 0x007F) == 0x0007:
            disp = (((v_np & 7) << 9) | (w1 >> 7)) * 2
            return f"{par}SQ.bkrep lci0, {pc + disp:#010x}  (disp=+{disp:#x})", 2
        if v_np == 0x9C80 and w1 in (0x0000, 0x0001):
            return f"{par}SQ.{'eint' if w1 else 'dint'}", 2
        if v_np == 0x9E00 and (w1 & 0xFF00) == 0x0800:
            return f"{par}SQ.set #{w1 & 0x3F:#x}, imask", 2
        if v_np == 0x9E00 and (w1 & 0xFF00) == 0x6100:
            return f"{par}SQ.rst #{w1 & 0x0F:#x}, ipendt", 2
        if (v_np & 0xDFF8) == 0x8760 and (w1 & 0x4004) == 0x4000:
            unit = "LS1" if (v_np & 0x2000) else "LS0"
            ptr = (w1 >> 3) & 7
            mode = {0x000: "", 0x040: "+", 0x0C0: "+s0", 0x100: "+s1", 0x140: "+s2", 0x180: "+s3"}.get(w1 & 0x1C0, "")
            if (w1 & 3) == 3 and unit == "LS0":
                vo = ((v_np & 1) << 1) | ((w1 >> 15) & 1)
                return f"{par}LS0.vlddw{{8dw}} (r{ptr}){mode}, vo{vo}[0]", 2
            if (w1 & 3) == 0:
                vk = ((v_np & 7) << 1) | ((w1 >> 15) & 1)
                return f"{par}{unit}.vlddw{{8dw}} (r{ptr}){mode}, {format_vreg(vk)}", 2
        if (v_np & 0xDFF8) == 0x87F0 and (w1 & 0x4006) == 0x4000:
            unit = "LS1" if (v_np & 0x2000) else "LS0"
            ptr = (w1 >> 3) & 7
            vu_s = "vu1" if (w1 & 1) else "vu0"
            mode = {0x000: "", 0x040: "+", 0x0C0: "+s0", 0x100: "+s1", 0x140: "+s2", 0x180: "+s3"}.get(w1 & 0x1C0, "")
            vk = ((v_np & 7) << 1) | ((w1 >> 15) & 1)
            return f"{par}{unit}.vlddw{{8dw,{vu_s}}} (r{ptr}){mode}, {format_vreg(vk)}", 2
        if v_np == 0x87C2 and (w1 & 0xFFCF) == 0x40C0:
            return f"{par}LS0.vstdw{{8dw,concat}} vi0[0], (r{(w1 >> 3) & 7})+s0", 2
        if (v_np & 0xFFFE) == 0x87C0 and (w1 & 0x7E07) == 0x4000:
            ptr = (w1 >> 3) & 7
            mode = {0x000: "", 0x0C0: "+s0", 0x100: "+s1", 0x140: "+s2", 0x180: "+s3"}.get(w1 & 0x1C0, "")
            if v_np == 0x87C1 and (w1 & 0x8000):
                return f"{par}LS0.vstdw{{8dw}} vo0[0], (r{ptr}){mode}", 2
            vk = ((v_np & 1) << 3) | (((w1 >> 15) & 1) << 2)
            return f"{par}LS0.vstdw{{8dw}} {format_vreg(vk)}, (r{ptr}){mode}", 2
        if v_np in (0xBFE4, 0xBFE5, 0xBFE6) and (w1 & 0x001C) == 0x001C:
            name = VB_ALU_NAMES.get((v_np, w1 & 0xC000))
            if name:
                va = (w1 >> 5) & 0xF
                vb = (w1 & 3) | (((w1 >> 13) & 1) << 2)
                vd = (w1 >> 9) & 0xF
                return f"{par}VB.{name}{{8op}} {format_vreg(va)}, {format_vreg(vb)}, {format_vreg(vd)}", 2
        if v_np == 0xAF82 and (w1 & 0x70) == 0x70:
            return f"{par}VA.{'vsub16' if w1 >> 15 else 'vadd16'} {format_vreg(w1 >> 11 & 0xF)}, {format_vreg(w1 >> 7 & 0xF)}, {format_vreg(w1 & 0xF)}", 2
        if v_np in VB_MINMAX_NAMES and (w1 & 0x001C) == 0x001C:
            return f"{par}VB.{VB_MINMAX_NAMES[v_np]}{{8op{',u' if w1 & 0x100 else ''}}} {format_vreg(w1 >> 5 & 7)}, {format_vreg(w1 >> 9 & 7)}, {format_vreg(w1 >> 12)}", 2
        if v_np == 0xBFDA and (w1 & 0x801E) == 0x001C:
            lg = "lg" if (w1 & 1) else "ar"
            return (
                f"{par}VB.vshiftw{{8op,{lg}}} {format_vreg((w1 >> 5) & 0xF)}, "
                f"vc{(w1 >> 13) & 3}, {format_vreg((w1 >> 9) & 0xF)}"
            ), 2
        if v_np == 0xBFD9 and (w1 & 0x801E) == 0x801C:
            lg = "lg" if (w1 & 1) else "ar"
            return (
                f"{par}VB.vshift{{8op,{lg}}} {format_vreg((w1 >> 5) & 0xF)}, "
                f"vc{(w1 >> 13) & 3}, {format_vreg((w1 >> 9) & 0xF)}"
            ), 2
        if v_np == 0xBFF3 and (w1 & 0xF81F) == 0x201E:
            return f"{par}VB.vfill{{8op,dw}} vc{(w1 >> 5) & 3}, {format_vreg((w1 >> 7) & 0xF)}", 2
        if v_np == 0xBFF4:
            if (w1 & 0xFF00) == 0x0000:
                imm6 = w1 & 0x3F
                if imm6 & 0x20:
                    imm6 -= 64
                return f"{par}VB.vmovi #{imm6}, vc{(w1 >> 6) & 3}", 2
            if w1 == 0x6E00:
                return f"{par}VB.vmova{{1op}} a0, vc0", 2
            if w1 == 0x648C:
                return f"{par}VB.vmova{{4op,vu0}} a0, vi4[0]", 2
            if w1 == 0x688D:
                return f"{par}VB.vmova{{4op,vu1}} a8, vi4[0]", 2
        if (v_np & 0xFF80) == 0x9A80:
            hi = v_np & 0x1F
            if hi & 0x10:
                hi -= 0x20
            disp = ((hi << 9) | ((w1 >> 7) & 0x1FF)) * 2
            tgt = (pc + disp) & 0xFFFFFFFF
            cc = w1 & 0x7F
            cc_s = "" if cc == 0x1F else f", ?{BR_PRED_NAMES.get(cc, f'cc{cc:02x}')}"
            return f"{par}SQ.brr {tgt:#010x}{cc_s}  (disp={disp:+#x})", 2

    return f"   .hword 0x{v:04x}", 1


def disasm_words(words: list[int], base_addr: int = 0x73340000) -> list[str]:
    lines: list[str] = []
    i = 0
    n = len(words)
    while i < n:
        pc = base_addr + i * 2
        txt, step = decode_one(words, i, pc)
        raw = " ".join(f"{w:04x}" for w in words[i : i + step])
        lines.append(f"  {pc:08x}: {raw:20s}  {txt}")
        i += step
    return lines


# ---- Verified Hello World payload builder -----------------------------------

def build_hello_stub(base_addr: int = 0x73340000) -> bytes:
    """
    Build a minimal verified CEVA-XC bootstrap payload (`0x73340000`):
      0. Disables scalar store saturation via `S.mov #0x1B,modg` and runs stock
         vector mode init (`VB.vlbf` vsatmod/vrndx/vrndv).
      1. Writes `0x53324453` ('S2DS'), `0x12345678`, `0xCAFEBABE` ({u}=1),
         `0xCAFEBABE` ({u}=0) to local DMEM `0x00000000..0x0000000c` (ARM `0x72000000`)
         using safe device-measured pipeline distances (no saturation clamping!).
      2. Writes `0x53324453` ('S2DS'), `0x00000001` to SHARERAM `0x733f0000..0x733f0004`.
      3. Enters an infinite `BR .` self-loop (exact stock IVT halt).
    """
    code: list[int] = []

    # Disable scalar store saturation (`modg = 0x1B`) + stock vector VB.vlbf defaults
    code.extend(enc_nop() * 2)
    code.extend(enc_modg_nosat())
    code.extend(enc_vb_mode_init())
    code.extend(enc_nop() * 4)

    # Probe 1: Local DMEM 0x00000000 (ARM 0x72000000)
    code.extend(enc_mov32_r(0x00000000, reg=0))
    code.extend(enc_mov32_d(0x53324453, dreg=0))  # "S2DS"
    code.extend(enc_nop() * 3)
    code.extend(enc_stw(dreg=0, ptr_reg=0, post_inc=True))

    code.extend(enc_mov32_d(0x12345678, dreg=0))
    code.extend(enc_nop() * 3)
    code.extend(enc_stw(dreg=0, ptr_reg=0, post_inc=True))

    code.extend(enc_mov32_d(0xCAFEBABE, dreg=0, unsigned=True))
    code.extend(enc_nop() * 3)
    code.extend(enc_stw(dreg=0, ptr_reg=0, post_inc=True))

    code.extend(enc_mov32_d(0xCAFEBABE, dreg=0, unsigned=False))
    code.extend(enc_nop() * 3)
    code.extend(enc_stw(dreg=0, ptr_reg=0, post_inc=True))

    # Probe 2: SHARERAM 0x733f0000 (directly readable by ARM without DMEM window)
    code.extend(enc_mov32_r(0x733F0000, reg=1))
    code.extend(enc_mov32_d(0x53324453, dreg=0))
    code.extend(enc_nop() * 3)
    code.extend(enc_stw(dreg=0, ptr_reg=1, post_inc=True))

    code.extend(enc_mov32_d(0x00000001, dreg=0))
    code.extend(enc_nop() * 3)
    code.extend(enc_stw(dreg=0, ptr_reg=1, post_inc=True))

    # Clean halt: stock IVT `BR .` + delay-slot NOPs
    code.extend(enc_nop() * 2)
    code.extend(enc_br_self_short())
    code.extend(enc_nop() * 4)

    return swizzle_128(code, pad_word=0x3CA0)



# ---- Clean-room self-test (encoder/disassembler round-trip & loop guardrails)

def cmd_selftest() -> int:
    blob = build_hello_stub(0x73340000)
    assert swizzle_128(unswizzle_128(blob)) == blob, "128-bit swizzle round-trip failed"

    # Verify hardware-loop assembly + disassembly round-trip
    loop_asm = CevaAsm(0x00001000)
    loop_asm.mov_lci0(2)
    loop_asm.bkrep("end_loop")
    loop_asm.nop(2)
    loop_asm.label("end_loop")
    loop_asm.add(1, 3, 1)
    loop_asm.nop(2)
    _, loop_words = loop_asm.finalize(align_bytes=16)
    dis = "\n".join(disasm_words(loop_words, 0x00001000))
    assert "SQ.bkrep lci0" in dis and "M0.add a1, a3, a1" in dis, f"Loop disasm failed:\n{dis}"

    # Verify bad loop tail is rejected
    bad_tail = CevaAsm(0x00001000)
    bad_tail.bkrep("end_bad")
    bad_tail.nop(2)
    bad_tail.label("end_bad")
    bad_tail.add(1, 3, 1)
    bad_tail.nop(1)
    bad_tail.add(1, 3, 1)
    try:
        bad_tail.finalize(align_bytes=16)
        raise AssertionError("bad loop tail was not rejected")
    except ValueError:
        pass

    # Verify 1-instruction loop body is rejected
    bad_one = CevaAsm(0x00001000)
    bad_one.bkrep("end_one")
    bad_one.label("end_one")
    bad_one.add(1, 3, 1)
    bad_one.nop(2)
    try:
        bad_one.finalize(align_bytes=16)
        raise AssertionError("1-instruction loop body was not rejected")
    except ValueError:
        pass

    print("[ok] ceva_asm clean-room selftest PASSED")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Clean-room Sparrow2 CEVA-XC disassembler and macro-assembler.")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("selftest", help="Run clean-room encoder/disassembler and loop-guardrail checks.")
    p_hi = sub.add_parser("hello", help="Generate and disassemble the minimal CEVA-XC hello-world stub.")
    p_hi.add_argument("-o", "--output", type=Path, help="Optional output .bin path.")
    p_dis = sub.add_parser("disasm-container", help="Disassemble PMEM sections of a clean-room DSP container.")
    p_dis.add_argument("container", type=Path)

    args = ap.parse_args()
    if args.cmd == "selftest":
        return cmd_selftest()
    if args.cmd == "hello":
        blob = build_hello_stub(0x73340000)
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_bytes(blob)
            print(f"[ok] Wrote {len(blob)} B CEVA-XC hello stub -> {args.output}")
        for ln in disasm_words(unswizzle_128(blob), 0x73340000):
            print(ln)
        return 0
    if args.cmd == "disasm-container":
        secs, _ = dsp_container.parse_container(args.container.read_bytes())
        for s in secs:
            if s.sec_type == 1:
                print(f"=== PMEM section {s.index} @ 0x{s.dst_addr:08x} ({s.size} B) ===")
                for ln in disasm_words(unswizzle_128(s.payload), s.dst_addr):
                    print(ln)
        return 0
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
