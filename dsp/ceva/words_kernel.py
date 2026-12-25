#!/usr/bin/env python3
"""
From half a burst's soft values to corrected bits on the CEVA-XC4500. service/ar8030_dsp_rx.c, ar8030_soft_words() is the first
part in C, bit for bit; ldpc_kernel.py is the decoder.

  points   a row of soft values, scaled alike and with the tones' signs taken off, no larger than a point of its symbol should be;
           and for 16-QAM how much larger than the border each is; for 64-QAM also how far that is from the middle
  cells    the same by plane (I, Q, their sizes, those once more), symbol and tone. A word holds a value and the one six symbols on, which is the
           same bit of the pair's other code word
  axis     is there more on I than on Q? Then it is a base rate, whatever the header seemed to say (soft_rate() in C)
  gather   a pair's 2304 cells in the decoder's order, one a packet
  halves   if it may be a base rate: are the two halves of the tones alike? Then it is MCS -1, and they are added
  decode   check, and passes until all is right or the limit is reached
  pack     the data bits' signs, 16 vectors to one: the host puts them in order (FPVOS_WORDS_* in include/fpvos_bins_sched.h)

SPDX-License-Identifier: AGPL-3.0-or-later
"""
from __future__ import annotations

import ctypes
import json
import pathlib
import random
import re
import struct
import subprocess
import sys
import tempfile

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE / "sdk"))
import ceva_asm as ca  # noqa: E402
import ldpc_kernel as ldpc  # noqa: E402

ROW, ROW_VECS, TONES, HALF, SYMS = 1728, 27, 432, 216, 12
PAIR_WORDS = 1152               # a pair's table: 32 places in 16 words
LIMIT = int(re.search(r"#define AR8030_SOFT_LIMIT (\d+)", (ROOT / "include" / "ar8030_dsp_rx.h").read_text()).group(1))
# rate: code, bits a tone, pairs, where its table begins (words); the host counts them the same way. The base rates' tables come
# together: MCS 0's pair, and the lower and the upper tones of MCS -1's only word. MCS 10 has six pairs: there is only room for one
# of its tables at a time
RATES = {1: ("r12", 2, 2, 0), 2: ("r34", 2, 2, 2 * PAIR_WORDS), 3: ("r12", 4, 4, 4 * PAIR_WORDS),
         4: ("r34", 4, 4, 8 * PAIR_WORDS), 5: ("r23", 6, 6, 12 * PAIR_WORDS), 6: ("r12", 1, 1, 18 * PAIR_WORDS), 7: ("r12", 1, 1, 18 * PAIR_WORDS)}
SIX, BASE, SLOW, BASE_TABLES = 5, 6, 7, 3
DEFINES = dict(re.findall(r"#define (FPVOS_\w+)\s+\(?(\d+)", (ROOT / "include" / "fpvos_bins_sched.h").read_text()))
MAPS = json.loads((ROOT / "contract.json").read_text())["s2dsp"]
MAPS_FIRST = 12 * PAIR_WORDS    # the tables are in two pieces: this one, and the others at dsp_maps2_base
MAPS_GAP = MAPS["dsp_maps2_base"] - MAPS["dsp_maps_base"] - 4 * MAPS_FIRST
FAILS, TOOK, PAIRS = 4, 10, 6   # where the result has each pair's failing checks and passes: FPVOS_WORDS_*
DATA_COLS = {"r12": 12, "r34": 18, "r23": 16}
OUT_VECS = {"r12": 5, "r34": 7, "r23": 6}   # packed bits of a pair
RESULT_BYTES = 64 + 6 * PAIRS * 64
CODES = {"r12": 0, "r34": 1, "r23": 2}      # ar8030_ldpc_rate
PASSES = {1: 12, 2: 12, 3: 12, 4: 12, 5: 6, 6: 12, 7: 12}
BUDGET = {rate: int(DEFINES["FPVOS_WORDS_PASSES6" if rate == SIX else "FPVOS_WORDS_PASSES"]) for rate in RATES}   # for all pairs, for a job to end in time
HOPELESS = {1: 440, 2: 260, 3: 440, 4: 260, 5: 330, 6: 500, 7: 500} # so many checks fail at first: noise, or another rate
assert (int(DEFINES["FPVOS_WORDS_PAIRS"]), int(DEFINES["FPVOS_WORDS_FAILS"]), int(DEFINES["FPVOS_WORDS_WIDE"]), int(DEFINES["FPVOS_WORDS_RATES"])) == (PAIRS, FAILS, SIX, SLOW)
assert int(DEFINES["FPVOS_MAPS_FIRST"]) == 12 and int(DEFINES["FPVOS_MAPS_WORDS"]) == 21 and TOOK == FAILS + PAIRS
AXES = 9                        # vectors to a sum in 16 bits


class Where:
    """DMEM. `keep`: 12 rows of soft values from job to job; `info`: for each, the pilots' sum before it was doubled and how often
    that was; `cells`: scratch words; `big`: 151 KB; `more`: 78 KB; `consts`: what sign_blob() goes to, `decode`: what `code_blob` does."""
    def __init__(self, keep: int, info: int, chan: int, consts: int, decode: int, cells: int, big: int, more: int) -> None:
        self.keep, self.info, self.chan, self.signs = keep, info, chan, consts
        self.half, self.rate, self.budget, self.maps = cells, cells + 4, cells + 8, cells + 12     # what the caller sets
        self.left, self.up, self.pair, self.tries, self.fails, self.sym, self.most, self.hopeless, self.sure = (cells + 16 + 4 * i for i in range(9))
        self.sizes, self.factors, self.limits, self.sums = (cells + 64 * i for i in (1, 2, 3, 4))
        self.cells_end = cells + 64 * 5
        self.planes = big                               # up to 6 planes of 12 rows
        self.map = big + 4 * SYMS * ROW                 # the tables, where the last two planes would be
        self.map_one = big + 6 * SYMS * ROW             # with those: a single one. So they are made after soft_rate()'s work
        self.addr = self.map_one + 4 * PAIR_WORDS       # and two vectors
        assert self.map + 4 * 4 * PAIR_WORDS <= self.addr
        self.power = self.addr + 9216 + 128
        self.sign_row = self.power + ROW + 64
        self.raw = self.sign_row + ROW + 64 + 128       # what gather() writes, from 56 bytes before on
        self.result = self.raw + 9216 + 128             # a vector of words, then the bits
        self.big_end = self.result + RESULT_BYTES
        self.points = more                              # 12 rows of values, 12 of sizes, 12 of those once more
        self.place = ldpc.Place(more, more + 24 * ldpc.COL)
        self.more_end = max(more + 3 * SYMS * ROW, self.place.end)
        self.upper = self.place.said + 128              # MCS -1's other copy, before the decoder needs the room
        assert self.upper + 9216 + 64 <= self.place.first
        self.blob, self.decode, self.code_blob, self.tables = sign_blob(), decode, b"", {}
        for code, base in ldpc.base_matrices().items():
            self.tables[code] = decode + len(self.code_blob)
            t = ldpc.tables(base, self.place.llr)[0]
            self.code_blob += struct.pack(f"<{len(t)}I", *t)
        self.code_blob += bytes(-len(self.code_blob) % 64)


def sign_blob() -> bytes:
    """ar8030_tone_signs(): all ones where the sequence has 0, from 23 carriers before the first on."""
    seq = [0, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0]
    for i in range(11, 2047):
        seq.append(seq[i - 11] ^ seq[i - 2])
    return b"".join(b"\0\0\0\0" if seq[(i - 23) % 2047] else b"\xff\xff\xff\xff" for i in range(480))


# ---- small things. Scalar code here is not in a hurry: every result is waited for
def load(a: ca.CevaAsm, cell: int, reg: int) -> None:
    a.mov32_r(cell, 4)
    a.nop(2)
    a.ldw(4, reg)
    a.nop(4)


def store(a: ca.CevaAsm, reg: int, cell: int) -> None:
    a.mov32_r(cell, 4)
    a.nop(5)
    a.stw(reg, 4)
    a.nop(2)


def fill(a: ca.CevaAsm, reg: int, v: str) -> None:
    """All of vector v = the word in a scalar register."""
    if reg:
        a.mov_a_to_a(0, reg)
    a.nop(5)
    a.vmova_a0_vc0()
    a.nop(3)
    a.vfill(0, v)
    a.nop(2)


def fill_const(a: ca.CevaAsm, v: int, reg: str) -> None:
    a.mov32_d(v, 0)
    fill(a, 0, reg)


def repeat(a: ca.CevaAsm, n: int, label: str) -> None:
    """bkrep over n: the body follows."""
    a.mov32_d(n - 1, 1)
    a.nop(7)
    a.mov_lci0(1)
    a.nop(3)
    a.loops = getattr(a, "loops", []) + [(label, a.pc)]
    a.bkrep(label)


def if_zero(a: ca.CevaAsm, reg: int, label: str) -> None:
    a.cmp_eq_zero(reg, pr=0)
    a.nop(3)
    a.br(label, cc="pr0")
    a.nop(4)


def if_negative(a: ca.CevaAsm, reg: int, label: str, tmp: int) -> None:
    a.shift(reg, -31, tmp)
    a.nop(5)
    a.add_imm(tmp, 1, tmp)
    a.nop(5)
    if_zero(a, tmp, label)


def jump(a: ca.CevaAsm, label: str) -> None:
    a.br(label)
    a.nop(4)


def pointer(a: ca.CevaAsm, r: int, base: int, index: int, step: int) -> None:
    """r = base + step * the scalar register `index`; uses a14, a15."""
    a.mov32_d(step, 14)
    a.nop(5)
    a.mpy(index, False, 14, False, 15)
    a.mov32_d(base, 14)
    a.nop(6)
    a.add(15, 14, 15)
    a.nop(5)
    a.mov_d_to_r(r, 15)
    a.nop(4)


REGS = [f"vi{i}" for i in range(12)] + [f"vo{i}" for i in range(4)]
free = lambda *used: [r for r in REGS if r not in used]


# ---- the kernels
def kernel_points(a: ca.CevaAsm, *how: int, end: str | None = None, left: bool = True, four: bool = True) -> int:
    """r0: soft values, r1: signs, r2: power; r3: values, r5: sizes less the border. vc0 = the shift, vc1 = -15; vi7 = the
    limit's negative, vi11 = the border's factor."""
    s = ldpc.Sched(free("vi7", "vi11"))
    s.end = end

    def least(v: int) -> int:
        d = s.alu("vadd16", v, "vi7")
        return s.alu("vsub16", s.alu("vand", d, s.shr(d, 1)), "vi7")

    for _ in range(3):
        x = s.shr(s.ld(0), 0, "lshiftw" if left else "vshiftw")
        g = s.shr(x, 1)
        size = s.alu("vsub16", s.alu("vxor", x, g), g)
        m = s.alu("vxor", s.ld(1), g)
        s.st(s.alu("vsub16", s.alu("vxor", least(size), m), m), 3)
        if four:
            s.st(least(s.alu("vsub16", size, s.mul(s.ld(2), "vi11"))), 5)
    return s.run(a, *how)


def kernel_middle(a: ca.CevaAsm, *how: int, end: str | None = None) -> int:
    """64-QAM: r0: sizes less the border, r2: power; r1: how far those are from it, less half the border. vc1 = -15, vc2 = -1; vi11 =
    the border's factor."""
    s = ldpc.Sched(free("vi11"))
    s.end = end
    for _ in range(3):
        x = s.ld(0)
        g = s.shr(x, 1)
        s.st(s.alu("vsub16", s.alu("vsub16", s.alu("vxor", x, g), g), s.shr(s.mul(s.ld(2), "vi11"), 2)), 1)
    return s.run(a, *how)


def kernel_cells(a: ca.CevaAsm, *how: int, end: str | None = None) -> int:
    """r0, r1: values (I, Q) and those six symbols on; r2, r3: cells of I and Q, r4, r5: those six symbols on.
    vc1 = 16, vc2 = -16; vi6 = low halves, vi7 = high ones."""
    s = ldpc.Sched(free("vi6", "vi7"))
    s.end = end
    for _ in range(3):
        x, y = s.ld(0), s.ld(1)
        s.st(s.alu("vxor", s.alu("vand", x, "vi6"), s.shr(y, 1, "lshift")), 2)
        s.st(s.alu("vxor", s.shr(x, 2, "lshift"), s.alu("vand", y, "vi7")), 3)
        s.st(s.alu("vxor", s.alu("vand", y, "vi6"), s.shr(x, 1, "lshift")), 4)
        s.st(s.alu("vxor", s.shr(y, 2, "lshift"), s.alu("vand", x, "vi7")), 5)
    return s.run(a, *how)


def kernel_unpack(a: ca.CevaAsm, *how: int, end: str | None = None) -> int:
    """r0: places, two a word; r1: their addresses, the low halves' first. vc1 = 2, vc2 = -14; vi6 = 0x3fffc, vi7 = the cells."""
    s = ldpc.Sched(free("vi6", "vi7"))
    s.end = end
    for _ in range(4):
        w = s.ld(0)
        for vc in (1, 2):
            s.st(s.alu("vadd32", s.alu("vand", s.shr(w, vc, "lshift"), "vi6"), "vi7"), 1)
    return s.run(a, *how)


def kernel_columns(a: ca.CevaAsm, *how: int, end: str | None = None, data: bool = True) -> int:
    """r0: a column; r1, r2: where it goes, twice; a data column's bits are inverted (vi7 = 0)."""
    s = ldpc.Sched(free("vi7"))
    s.end = end
    for _ in range(ldpc.VECS):
        v = s.ld(0)
        if data:
            v = s.alu("vsub16", "vi7", v)
        s.st(v, 1)
        s.st(v, 2)
    return s.run(a, *how)


def kernel_axes(a: ca.CevaAsm, *how: int, end: str | None = None) -> int:
    """r0: values; r1: the sums of the sizes of 9 vectors, both halves by themselves. vc1 = -15."""
    s = ldpc.Sched(free())
    s.end = end
    sums = []
    for _ in range(AXES):
        x = s.ld(0)
        g = s.shr(x, 1)
        sums.append(s.alu("vsub16", s.alu("vxor", x, g), g))
    while len(sums) > 1:
        sums.append(s.alu("vadd16", sums.pop(0), sums.pop(0)))
    s.st(sums[0], 1)
    return s.run(a, *how)


def kernel_halves(a: ca.CevaAsm, *how: int, end: str | None = None) -> int:
    """r0, r1: MCS -1's bits from the lower and the upper tones, in the low halves; r2: their sums, in both halves; r3: their sums
    (low) and differences (high). vc1 = 16; vi6 = low halves."""
    s = ldpc.Sched(free("vi6"))
    s.end = end
    for _ in range(3):
        x, y = s.ld(0), s.ld(1)
        both = s.alu("vadd16", x, y)
        low = s.alu("vand", both, "vi6")
        s.st(s.alu("vxor", low, s.shr(both, 1, "lshift")), 2)
        s.st(s.alu("vxor", low, s.shr(s.alu("vsub16", x, y), 1, "lshift")), 3)
    return s.run(a, *how)


HOW = {"left4": (9, 4), "right4": (9, 4), "left2": (0, 3), "right2": (0, 3), "cells": (70, 8), "unpack": (0, 3), "data": (0, 3),
       "parity": (0, 3), "axes": (0, 5), "halves": (2, 8),
       "middle": (0, 3)}   # search()'s: 55, 55, 37, 37, 39, 28, 16, 13, 42, 24 packets
KERNELS = {"left4": (kernel_points, dict(left=True, four=True)), "right4": (kernel_points, dict(left=False, four=True)),
           "left2": (kernel_points, dict(left=True, four=False)), "right2": (kernel_points, dict(left=False, four=False)), "middle": (kernel_middle, {}),
           "cells": (kernel_cells, {}), "unpack": (kernel_unpack, {}),
           "axes": (kernel_axes, {}), "halves": (kernel_halves, {}), "data": (kernel_columns, dict(data=True)), "parity": (kernel_columns, dict(data=False))}


def kernel(a: ca.CevaAsm, name: str, n: int, label: str) -> None:
    """n times: s0 = 64 and the pointers are set."""
    f, opt = KERNELS[name]
    repeat(a, n, label)
    f(a, *HOW[name], end=label, **opt)
    a.nop(2)


GATHER_LAG = 14                 # cells the first ones come after


def emit_gather(a: ca.CevaAsm, label: str, w: Where, n: int, to: int) -> None:
    """The n words at the addresses in w.addr to `to`. A packet each: a load, half a load of two addresses, half a store of two."""
    a.mov32_r(w.addr, 4)
    a.mov32_r(to - 4 * GATHER_LAG, 5)
    for k in range(4):
        a.mov32_r(w.planes, k)
    for k in range(16):
        a.mov32_d(w.planes, k)
    assert n % 8 == 0
    a.mov32_d(n // 8 + (GATHER_LAG + 7) // 8 - 1, 1)
    a.nop(7)
    a.mov_lci0(1)
    a.nop(1)
    a.mov32_d(w.planes, 1)
    a.nop(5)
    a.bkrep(label)
    # Pair j of the addresses (a0..a7) comes at 2j, their moves to r0..r3 at 2j + 6 and + 7, the words (a8..a15) three packets later,
    # and they go out at 2j + 15
    for t in range(8):
        ops = [ca.enc_ld2dw(4, t % 8, mode="inc", unit=0) if t % 2 == 0 else
               ca.enc_st2dw(8 + (t - 15) % 8, 5, mode="inc", unit=0)]
        ops.append(ca.enc_ldw((t - 9) % 4, 8 + (t - 9) % 8, unit=1))
        ops.append(ca.enc_mov_a_to_sc((t - 6) % 8, f"r{(t - 6) % 4}"))
        if t == 7:
            a.label(label)
        a.pkt(*ops)
    a.nop(2)


GATHER_ROUNDS = 5               # of eight words, a pass of emit_sub_gather()'s loop


def emit_sub_gather(a: ca.CevaAsm, label: str, planes: int) -> None:
    """emit_gather() to call, with fewer and longer passes: r4 = the addresses, r5 = where the words go less 4 * GATHER_LAG,
    a1 = gather_passes(n) - 1. `planes`: any place that can be read."""
    a.label(label)
    for k in range(4):
        a.mov32_r(planes, k)
    for k in range(16):
        if k != 1:
            a.mov32_d(planes, k)
    a.mov_lci0(1)
    a.nop(1)
    a.mov32_d(planes, 1)
    a.nop(5)
    a.bkrep(f"{label}_end")
    for t in range(8 * GATHER_ROUNDS):
        ops = [ca.enc_ld2dw(4, t % 8, mode="inc", unit=0) if t % 2 == 0 else
               ca.enc_st2dw(8 + (t - 15) % 8, 5, mode="inc", unit=0)]
        ops.append(ca.enc_ldw((t - 9) % 4, 8 + (t - 9) % 8, unit=1))
        ops.append(ca.enc_mov_a_to_sc((t - 6) % 8, f"r{(t - 6) % 4}"))
        if t == 8 * GATHER_ROUNDS - 1:
            a.label(f"{label}_end")
        a.pkt(*ops)
    a.nop(2)
    a.ret()
    a.nop(2)


def gather_passes(n: int) -> int:
    """For n words; as many as emit_gather() takes, so nothing more is read or written than there"""
    rounds = n // 8 + (GATHER_LAG + 7) // 8
    assert n % 8 == 0 and rounds % GATHER_ROUNDS == 0
    return rounds // GATHER_ROUNDS


def emit_fetch(a: ca.CevaAsm, label: str, w: Where, to: int) -> None:
    """The 2304 cells named by the table at r0 to `to`."""
    fill_const(a, 0x3FFFC, "vi6")
    fill_const(a, w.planes, "vi7")
    a.vmovi(2, 1)
    a.vmovi(-14, 2)
    a.mov32_r(w.addr, 1)
    a.mov32_r(w.addr + 9216, 2)
    a.mov32_r(64, "s0")
    a.nop(5)
    a.vstdw("vi7", 2, mode="s0")        # gather() reads on a little
    a.vstdw("vi7", 2, mode="s0")
    kernel(a, "unpack", PAIR_WORDS // 16 // 4, f"{label}_unpack")
    emit_gather(a, f"{label}_gather", w, 2304, to)
    a.nop(6)


def emit_axes(a: ca.CevaAsm, label: str, w: Where) -> None:
    """r0: values, a1: a ninth of their vectors, less one. a0, a1: the sums of the low halves' and the high halves' sizes."""
    a.label(label)
    a.mov32_r(w.place.llr, 3)
    a.mov32_r(w.place.llr, 1)
    a.mov32_r(w.place.llr, 2)
    a.mov32_r(64, "s0")
    a.vmovi(-15, 1)
    a.nop(5)
    a.mov_lci0(1)
    a.nop(3)
    a.bkrep(f"{label}_nine")
    kernel_axes(a, *HOW["axes"], end=f"{label}_nine")
    a.nop(2)
    fill_const(a, 0xFFFF, "vi6")
    a.vmovi(-16, 1)
    a.vxor("vo0", "vo0", "vo0")
    a.vxor("vo1", "vo1", "vo1")
    a.mov_lci0(1)
    a.nop(3)
    a.bkrep(f"{label}_wide")
    a.vlddw(2, "vi0", mode="s0")
    a.nop(1)
    a.vand("vi0", "vi6", "vi1")
    a.vshift("vi0", 1, "vi2", logical=True)
    a.nop(2)
    a.vadd32("vo0", "vi1", "vo0")
    a.vadd32("vo1", "vi2", "vo1")
    a.label(f"{label}_wide")
    a.nop(1)
    a.nop(2)
    a.vstdw("vo0", 3, mode="s0")
    a.vstdw("vo1", 3, mode="s0")
    a.nop(2)
    a.mov32_r(w.place.llr, 3)
    a.mov32_d(0, 0)
    a.mov32_d(0, 1)
    a.nop(5)
    for i in range(32):
        a.ldw(3, 2, post_inc=True)
        a.nop(4)
        a.add(i // 16, 2, i // 16)
        a.nop(4)
    a.nop(1)
    a.ret()
    a.nop(2)


def emit_divide(a: ca.CevaAsm, num: int) -> None:
    """a6 = num / a4, which is above num >> 15; uses a5 and a7 to a9."""
    a.mov32_d(num >> 15, 5)
    a.mov32_d(0, 6)
    a.nop(5)
    for i in range(14, -1, -1):
        a.add(5, 5, 5)
        a.add(6, 6, 6)
        a.nop(5)
        if num >> i & 1:
            a.add_imm(5, 1, 5)
            a.nop(5)
        a.sub(5, 4, 7)
        a.nop(5)
        a.shift(7, -31, 8)
        a.nop(5)
        a.add_imm(6, 1, 6)
        a.mov_a_to_a(9, 8)
        a.nop(5)
        a.band(4, 9)
        a.add(6, 8, 6)
        a.nop(5)
        a.add(7, 9, 5)
        a.nop(5)


def emit_pack(a: ca.CevaAsm, code: str, base: list[list[int]], place: ldpc.Place) -> None:
    """The signs of the data columns, unturned, to r1: vector q to word q % vecs, the last ones in the highest bits"""
    cols, vecs = DATA_COLS[code], OUT_VECS[code]
    fill_const(a, 0x80008000, "vi7")
    a.vmovi(-1, 1)
    a.mov32_r(64, "s0")
    a.nop(3)
    turn, q = ldpc.frames(base), 0
    acc = lambda q: f"vi{q % vecs}"
    for v in range(vecs):
        a.vxor(f"vi{v}", f"vi{v}", f"vi{v}")
    for c in range(cols):
        a.mov32_r(place.llr + c * ldpc.COL + 4 * ((96 - turn[c]) % 96), 0)
        a.nop(2)
        for _ in range(ldpc.VECS):
            a.vlddw(0, "vi8", mode="s0")
            a.pkt(ca.enc_vb_vshiftw(acc(q), 1, "vi9", logical=True))
            a.vand("vi8", "vi7", "vi10")
            a.nop(2)
            a.vxor("vi9", "vi10", acc(q))
            q += 1
    a.nop(3)
    for v in range(vecs):
        a.vstdw(f"vi{v}", 1, mode="s0")


def emit_words(a: ca.CevaAsm, w: Where, dma_in: str) -> None:
    """w.half, rate and maps are set. w.result: rate, half, pairs; [FAILS + p]: failing checks of pair p's words, [TOOK + p]: passes."""
    lab = lambda s: f"words_{s}"
    a.mov32_r(64, "s0")

    # ---- the channel's power, and its mean as a factor
    fill_const(a, 0xFFFF, "vi6")
    a.vmovi(16, 1)
    a.vxor("vo0", "vo0", "vo0")
    a.mov32_r(w.chan, 0)
    a.mov32_r(w.power, 1)
    a.nop(3)
    repeat(a, ROW_VECS, lab("power"))
    a.vlddw(0, "vi0", mode="s0")
    a.nop(1)
    a.vmpyxp_conj("vi0", "vi0", "vi1")
    a.nop(4)
    a.vand("vi1", "vi6", "vi2")
    a.vshift("vi1", 1, "vi3", logical=True)
    a.nop(2)
    a.vadd32("vo0", "vi2", "vo0")
    a.vxor("vi2", "vi3", "vi4")
    a.nop(2)
    a.label(lab("power"))
    a.vstdw("vi4", 1, mode="s0")
    a.nop(2)
    a.mov32_r(w.sums, 1)
    a.nop(5)
    a.vstdw("vo0", 1, mode="s0")
    a.nop(2)
    a.mov32_r(w.sums, 1)
    a.mov32_d(0, 4)
    a.nop(5)
    for _ in range(16):
        a.ldw(1, 2, post_inc=True)
        a.nop(4)
        a.add(4, 2, 4)
        a.nop(4)
    a.nop(1)
    a.shift(4, -4, 4)                   # a4 = the divisor; 191010960 / it, or 1.0
    a.mov32_d(5829, 5)
    a.mov32_d(32767, 6)
    a.nop(5)
    a.sub(5, 4, 7)
    a.nop(5)
    if_negative(a, 7, lab("divide"), 8)
    jump(a, lab("divided"))
    a.label(lab("divide"))
    num = 191010960
    assert num >> 15 == 5829
    emit_divide(a, num)
    a.label(lab("divided"))
    a.mov_a_to_a(13, 6)                 # a13 = the factor
    load(a, w.rate, 3)
    a.sub_imm(3, SIX, 3)
    a.nop(5)
    if_zero(a, 3, lab("factor_six"))
    jump(a, lab("factor"))
    a.label(lab("factor_six"))          # 4 / sqrt(42), not 2 / sqrt(10)
    a.mov32_d(31978, 5)
    a.nop(5)
    a.mpy(6, False, 5, False, 13)
    a.nop(6)
    a.shift(13, -15, 13)
    a.nop(5)
    a.label(lab("factor"))

    # ---- each symbol's size, from the sum before it was doubled; the shift that brings the largest to bit 23
    a.mov32_r(w.info, 0)
    a.mov32_r(w.sizes, 1)
    a.mov32_d(0, 12)
    a.nop(5)
    for _ in range(SYMS):
        a.ldw(0, 2, post_inc=True)
        a.nop(5)
        a.mpy(2, False, 2, False, 3)
        a.nop(6)
        a.mac(2, True, 2, True, 3)
        a.nop(6)
        a.bor(3, 12)
        a.stw(3, 1, post_inc=True)
        a.ldw(0, 2, post_inc=True)
    a.mov32_d(0, 3)
    a.nop(5)
    for _ in range(SYMS, 16):
        a.stw(3, 1, post_inc=True)
        a.nop(2)
    a.shift(12, -8, 12)
    a.mov32_d(-8, 11)
    a.mov32_d(1 << 23, 10)
    a.nop(5)
    for _ in range(23):                 # one more as long as it is below bit 23: at most to 15
        a.sub(12, 10, 9)
        a.nop(5)
        a.shift(9, -31, 9)
        a.nop(5)
        a.sub(11, 9, 11)
        a.mov_a_to_a(8, 12)
        a.nop(5)
        a.band(9, 8)
        a.nop(5)
        a.add(12, 8, 12)
        a.nop(5)
    store(a, 11, w.up)
    a.mov32_d(0xFFFF, 0)                # the borders' factors: (size << up >> 9) * the channel's
    a.nop(5)
    a.band(0, 13)
    a.nop(5)
    fill(a, 13, "vi9")
    a.mov_a_to_a(0, 11)
    a.mov32_r(w.sizes, 0)
    a.mov32_r(w.factors, 1)
    a.nop(5)
    a.vmova_a0_vc0()
    a.vmovi(-9, 1)
    a.vlddw(0, "vi0")
    a.nop(3)
    a.vshift("vi0", 0, "vi0", logical=True)
    a.nop(3)
    a.vshift("vi0", 1, "vi0", logical=True)
    a.nop(3)
    a.vmpyxp_conj("vi0", "vi9", "vi1")
    a.nop(4)
    a.vstdw("vi1", 1)
    a.nop(2)
    fill_const(a, LIMIT, "vi9")         # and their limits' negatives, in both halves
    a.vmovi(16, 1)
    a.vxor("vi3", "vi3", "vi3")
    a.mov32_r(w.limits, 1)
    a.vmpyxp_conj("vi0", "vi9", "vi1")
    a.nop(4)
    a.vshift("vi1", 1, "vi2", logical=True)
    a.nop(3)
    a.vxor("vi1", "vi2", "vi2")
    a.nop(2)
    a.vsub16("vi3", "vi2", "vi2")
    a.nop(3)
    a.vstdw("vi2", 1)
    a.nop(2)

    # ---- the symbols' points
    a.mov32_d(0, 2)
    a.nop(5)
    store(a, 2, w.sym)
    a.label(lab("symbol"))
    load(a, w.half, 3)                  # where the sign sequence begins: 23 - symbol - 12 * half
    load(a, w.sym, 2)
    a.shift(3, 2, 4)
    a.shift(3, 3, 5)
    a.mov32_d(23, 6)
    a.nop(5)
    a.add(4, 5, 4)
    a.nop(5)
    a.add(4, 2, 4)
    a.nop(5)
    a.sub(6, 4, 6)
    a.nop(5)
    pointer(a, 0, w.signs, 6, 4)
    a.nop(2)
    a.shift(2, 31, 7, logical=True)     # the I half turns over in even symbols
    a.nop(5)
    a.shift(7, -31, 7)
    a.mov32_d(0xFFFF, 0)
    a.mov32_d(-1, 8)
    a.nop(5)
    a.bxor(8, 7)
    a.nop(5)
    a.band(7, 0)
    fill(a, 0, "vi5")
    for part, (skip, at) in enumerate(((0, 0), (HALF + 1, HALF))):     # no tone in the middle
        if part:
            pointer(a, 0, w.signs + 4 * skip, 6, 4)
        a.mov32_r(w.sign_row + 4 * at, 1)
        a.nop(2)
        repeat(a, 7, lab(f"signs{part}"))
        a.vlddw(0, "vi0", mode="s0")
        a.vlddw(0, "vi1", mode="s0")
        a.vxor("vi0", "vi5", "vi2")
        a.vxor("vi1", "vi5", "vi3")
        a.nop(1)
        a.vstdw("vi2", 1, mode="s0")
        a.label(lab(f"signs{part}"))
        a.vstdw("vi3", 1, mode="s0")
        a.nop(2)
    pointer(a, 0, w.factors, 2, 4)
    a.ldw(0, 3)
    a.nop(4)
    fill(a, 3, "vi11")
    pointer(a, 0, w.limits, 2, 4)
    a.ldw(0, 3)
    a.nop(4)
    fill(a, 3, "vi7")
    pointer(a, 0, w.info + 4, 2, 8)
    a.ldw(0, 3)
    load(a, w.up, 4)
    a.nop(2)
    a.sub(4, 3, 0)                      # a0 = the shift
    a.vmovi(-15, 1)
    a.vmovi(-1, 2)
    a.nop(5)
    a.vmova_a0_vc0()
    a.shift(0, -31, 8)
    a.nop(4)
    pointer(a, 0, w.keep, 2, ROW)
    pointer(a, 3, w.points, 2, ROW)
    pointer(a, 5, w.points + SYMS * ROW, 2, ROW)
    a.mov32_r(w.sign_row, 1)
    a.mov32_r(w.power, 2)
    load(a, w.rate, 3)
    a.sub_imm(3, 3, 3)
    a.mov32_r(64, "s0")
    a.nop(5)
    a.shift(3, -31, 3)                  # 0 at the 16-QAM rates, 3 and 4, and at 64-QAM
    a.nop(5)
    a.cmp_eq_zero(3, pr=1)
    a.cmp_eq_zero(8, pr=0)
    a.nop(3)
    a.br(lab("four"), cc="pr1")
    a.nop(4)
    for four in (False, True):
        if four:
            a.label(lab("four"))
        n = 4 if four else 2
        a.br(lab(f"left{n}"), cc="pr0")
        a.nop(4)
        kernel(a, f"right{n}", ROW_VECS // 3, lab(f"right{n}_end"))
        jump(a, lab("pointed"))
        a.label(lab(f"left{n}"))
        kernel(a, f"left{n}", ROW_VECS // 3, lab(f"left{n}_end"))
        if not four:
            jump(a, lab("symbol_on"))
    a.label(lab("pointed"))
    load(a, w.rate, 3)
    a.sub_imm(3, SIX, 3)
    a.nop(5)
    if_zero(a, 3, lab("middle"))
    jump(a, lab("symbol_on"))
    a.label(lab("middle"))
    load(a, w.sym, 2)
    a.nop(1)
    pointer(a, 0, w.points + SYMS * ROW, 2, ROW)
    pointer(a, 1, w.points + 2 * SYMS * ROW, 2, ROW)
    a.mov32_r(w.power, 2)
    a.nop(4)
    kernel(a, "middle", ROW_VECS // 3, lab("middle_end"))
    a.label(lab("symbol_on"))
    load(a, w.sym, 2)
    a.add_imm(2, 1, 2)
    a.nop(5)
    store(a, 2, w.sym)
    a.sub_imm(2, SYMS, 3)
    a.nop(5)
    if_zero(a, 3, lab("points_done"))
    jump(a, lab("symbol"))
    a.label(lab("points_done"))

    # ---- the planes
    def planes(part: int) -> None:
        if part != 1:                   # (they are still there)
            fill_const(a, 0xFFFF, "vi6")
            fill_const(a, 0xFFFF0000, "vi7")
            a.vmovi(16, 1)
            a.vmovi(-16, 2)
            a.mov32_r(64, "s0")
        src, dst = w.points + part * SYMS * ROW, w.planes + part * 2 * SYMS * ROW
        for r, at in enumerate((src, src + 6 * ROW, dst, dst + SYMS * ROW, dst + 6 * ROW, dst + (SYMS + 6) * ROW)):
            a.mov32_r(at, r)
        a.nop(3)
        kernel(a, "cells", 6 * ROW_VECS // 3, lab(f"cells{part}"))

    planes(0)
    load(a, w.rate, 3)
    a.sub_imm(3, 3, 3)
    a.nop(5)
    a.shift(3, -31, 3)
    a.nop(5)
    if_zero(a, 3, lab("sizes"))
    jump(a, lab("planes_done"))
    a.label(lab("sizes"))
    planes(1)
    a.label(lab("planes_done"))

    # ---- a base rate? What is on I but for the pilots, against what is on Q
    a.mov32_r(w.points, 0)
    a.mov32_d(SYMS * ROW_VECS // AXES - 1, 1)
    a.nop(5)
    a.call_label("words_axes")
    a.nop(2)
    a.mov32_r(w.limits, 0)              # (negative, in both halves)
    a.mov32_d(0, 5)
    a.nop(5)
    for _ in range(SYMS):
        a.ldw(0, 2, post_inc=True)
        a.nop(5)
        a.shift(2, -16, 2)
        a.nop(5)
        a.add(5, 2, 5)
        a.nop(5)
    a.shift(5, 4, 6)                    # 24 pilots a symbol
    a.shift(5, 3, 7)
    a.nop(5)
    a.add(0, 6, 0)
    a.nop(5)
    a.add(0, 7, 0)
    a.nop(5)
    a.sub(1, 0, 6)                      # a6 = off - on
    a.shift(1, 4, 7)
    a.shift(0, 4, 5)
    a.nop(5)
    a.add(7, 1, 7)
    a.nop(5)
    a.sub(7, 5, 7)                      # a7 = 17 off - 16 on
    a.nop(5)
    store(a, 7, w.sure)
    if_negative(a, 6, lab("base"), 8)
    jump(a, lab("named"))

    # Its tables. MCS -1? Its single word, from both halves of the tones, goes on as a pair
    def tables(at: int, n: int) -> None:
        load(a, w.maps, 0)
        a.mov32_d(4 * at + (MAPS_GAP if at >= MAPS_FIRST else 0), 1)
        a.nop(6)
        a.add(0, 1, 0)
        a.nop(5)
        a.mov32_d(w.map, 1)
        a.mov32_d(4 * n, 2)
        a.nop(4)
        a.call_label(dma_in)
        a.nop(2)

    def begin(rate: int) -> None:
        for v, cell in ((rate, w.rate), (RATES[rate][2], w.left), (PASSES[rate], w.most), (HOPELESS[rate], w.hopeless),
                        (BUDGET[rate], w.budget)):
            a.mov32_d(v, 4)
            a.nop(5)
            store(a, 4, cell)

    a.label(lab("base"))
    tables(RATES[BASE][3], BASE_TABLES * PAIR_WORDS)
    for name, i, to in (("lower", 1, w.raw), ("upper", 2, w.upper)):
        a.mov32_r(w.map + 4 * PAIR_WORDS * i, 0)
        a.nop(2)
        emit_fetch(a, lab(name), w, to)
    fill_const(a, 0xFFFF, "vi6")
    a.vmovi(16, 1)
    for r, at in enumerate((w.raw, w.upper, w.raw, w.upper)):
        a.mov32_r(at, r)
    a.mov32_r(64, "s0")
    a.nop(5)
    kernel(a, "halves", 144 // 3, lab("halves"))
    a.nop(2)
    a.mov32_r(w.upper, 0)
    a.mov32_d(144 // AXES - 1, 1)
    a.nop(5)
    a.call_label("words_axes")
    a.nop(2)
    a.shift(0, 2, 0)                    # 4 times the sums against 5 times the differences
    a.shift(1, 2, 2)
    a.nop(5)
    a.add(1, 2, 1)
    a.nop(5)
    a.sub(1, 0, 6)
    a.nop(5)
    if_negative(a, 6, lab("slow"), 8)
    load(a, w.sure, 7)
    a.nop(1)
    if_negative(a, 7, lab("one"), 8)
    jump(a, lab("named"))
    a.label(lab("slow"))
    begin(SLOW)
    jump(a, lab("mapped"))
    a.label(lab("one"))
    begin(BASE)
    jump(a, lab("mapped"))
    a.label(lab("named"))

    # ---- the rate's table
    load(a, w.rate, 3)
    a.nop(1)
    for some in (range(1, 5), range(5, BASE)):      # (there are four predicates)
        for i, rate in enumerate(some):
            a.cmp_eq_imm4(3, rate, pr=i)
        a.nop(3)
        for i, rate in enumerate(some):
            a.br(lab(f"map{rate}"), cc=f"pr{i}")
            a.nop(4)
    jump(a, lab("done"))
    for rate in range(1, BASE):
        a.label(lab(f"map{rate}"))
        begin(rate)
        if rate == SIX:                 # not before: the base rates' tables were there, if it looked like one
            planes(2)
        else:
            tables(RATES[rate][3], RATES[rate][2] * PAIR_WORDS)
        jump(a, lab("mapped"))
    a.label(lab("mapped"))
    load(a, w.half, 3)
    store(a, 3, w.result + 4)
    load(a, w.left, 3)
    store(a, 3, w.result + 8)
    a.mov32_d(0, 3)
    a.nop(5)
    store(a, 3, w.pair)
    for i in (0, 3, *range(4, 16)):
        store(a, 3, w.result + 4 * i)
    a.vxor("vi0", "vi0", "vi0")
    fill_const(a, ldpc.CAP * 0x10001, "vi1")
    a.mov32_r(w.place.first, 1)
    a.mov32_r(64, "s0")
    a.nop(3)
    for k in range(3 * ldpc.VECS):
        a.vstdw("vi0" if k % 3 == 2 else "vi1", 1, mode="s0")
    a.nop(2)

    # ---- pair after pair. MCS -1's bits are there already
    load(a, w.rate, 3)
    a.sub_imm(3, SLOW, 3)
    a.nop(5)
    if_zero(a, 3, lab("fetched"))
    a.label(lab("pair"))
    load(a, w.pair, 2)
    a.nop(1)
    pointer(a, 0, w.map, 2, 4 * PAIR_WORDS)
    load(a, w.rate, 3)
    a.sub_imm(3, SIX, 3)
    a.nop(5)
    if_zero(a, 3, lab("one_table"))
    jump(a, lab("table"))
    a.label(lab("one_table"))
    load(a, w.maps, 0)
    a.mov32_d(4 * PAIR_WORDS, 14)
    a.nop(5)
    a.mpy(2, False, 14, False, 15)
    a.mov32_d(4 * RATES[SIX][3] + MAPS_GAP, 14)
    a.nop(6)
    a.add(15, 14, 15)
    a.nop(5)
    a.add(0, 15, 0)
    a.mov32_d(w.map_one, 1)
    a.mov32_d(4 * PAIR_WORDS, 2)
    a.nop(5)
    a.call_label(dma_in)
    a.nop(2)
    a.mov32_r(w.map_one, 0)
    a.nop(2)
    a.label(lab("table"))
    emit_fetch(a, lab("pair"), w, w.raw)
    a.label(lab("fetched"))
    a.mov32_r(64, "s0")
    a.vxor("vi7", "vi7", "vi7")
    a.mov32_r(w.raw, 0)
    a.mov32_r(w.place.llr, 1)
    a.mov32_r(w.place.llr + ldpc.COL // 2, 2)
    a.mov32_r(ldpc.COL // 2, "s1")
    load(a, w.rate, 3)
    a.nop(1)
    fast = [rate for rate in RATES if RATES[rate][0] != "r12"]
    for i, rate in enumerate(fast):
        a.cmp_eq_imm4(3, rate, pr=i)
    a.nop(3)
    for i in range(len(fast)):
        a.br(lab(RATES[fast[i]][0]), cc=f"pr{i}")
        a.nop(4)
    bases = ldpc.base_matrices()
    for code in DATA_COLS:
        base, cols, vecs = bases[code], DATA_COLS[code], OUT_VECS[code]
        at = lambda s: lab(f"{code}_{s}")
        a.label(lab(code))
        # The two copies of a column are 384 bytes apart, so are its end and the next one's beginning: r1 and r2 skip a copy
        for name, n in (("data", cols), ("parity", 24 - cols)):
            a.mov32_d(n, 13)
            a.nop(5)
            a.label(at(name))
            KERNELS[name][0](a, *HOW[name], **KERNELS[name][1])
            a.nop(2)
            for r in (1, 2):            # (for the step)
                a.vlddw(r, "vi0", mode="s1")
            a.sub_imm(13, 1, 13)
            a.nop(5)
            if_zero(a, 13, at(f"{name}_done"))
            jump(a, at(name))
            a.label(at(f"{name}_done"))
        a.mov32_d(0, 3)
        a.nop(5)
        store(a, 3, w.tries)

        a.label(at("again"))
        a.call_label(at("check"))
        a.nop(3)
        store(a, 0, w.fails)
        if_zero(a, 0, at("decoded"))
        load(a, w.tries, 3)
        a.nop(1)
        if_zero(a, 3, at("first"))
        load(a, w.most, 4)
        a.nop(1)
        a.sub(3, 4, 4)
        a.nop(5)
        if_zero(a, 4, at("decoded"))
        jump(a, at("more"))
        a.label(at("first"))            # both hopeless, or nothing said yet
        load(a, w.fails, 5)
        a.mov32_d(0xFFFF, 6)
        load(a, w.hopeless, 7)
        a.nop(1)
        a.band(5, 6)
        a.shift(5, -16, 5, logical=True)
        a.nop(5)
        a.sub(7, 6, 6)
        a.sub(7, 5, 5)
        a.nop(5)
        a.band(5, 6)
        a.nop(5)
        if_negative(a, 6, at("decoded"), 8)
        a.vxor("vi0", "vi0", "vi0")
        a.mov32_r(w.place.said, 1)
        a.mov32_r(64, "s0")
        a.nop(3)
        repeat(a, 88, at("silent"))
        for _ in range(ldpc.VECS - 1):
            a.vstdw("vi0", 1, mode="s0")
        a.label(at("silent"))
        a.vstdw("vi0", 1, mode="s0")
        a.nop(2)
        a.label(at("more"))
        load(a, w.budget, 5)
        a.nop(1)
        if_zero(a, 5, at("decoded"))
        a.sub_imm(5, 1, 5)
        a.nop(5)
        store(a, 5, w.budget)
        load(a, w.tries, 3)
        a.add_imm(3, 1, 3)
        a.nop(5)
        store(a, 3, w.tries)
        a.mov32_r(w.tables[code], 6)
        a.mov32_d(len(base), ldpc.A_ROWS)
        a.vmovi(-ldpc.LESS[code], 1)
        a.nop(4)
        a.call_label("words_pass")
        a.nop(3)
        jump(a, at("again"))

        # The signs of the data columns, unturned: vector q to word q % vecs, the last ones in the highest bits
        a.label(at("decoded"))
        load(a, w.pair, 2)
        a.nop(1)
        pointer(a, 1, w.result + 64, 2, vecs * 64)
        emit_pack(a, code, base, w.place)
        jump(a, lab("pair_done"))

    a.label(lab("pair_done"))
    load(a, w.pair, 2)
    for i, cell in ((FAILS, w.fails), (TOOK, w.tries)):
        load(a, cell, 3)
        load(a, w.pair, 2)
        a.nop(1)
        pointer(a, 1, w.result + 4 * i, 2, 4)
        a.nop(2)
        a.stw(3, 1)
        a.nop(2)
    a.add_imm(2, 1, 2)
    load(a, w.left, 3)
    a.nop(1)
    a.sub(3, 2, 3)
    a.nop(5)
    store(a, 2, w.pair)
    if_zero(a, 3, lab("all"))
    jump(a, lab("pair"))
    a.label(lab("all"))
    load(a, w.rate, 3)
    store(a, 3, w.result)               # (0 until here: nothing decoded)
    a.label(lab("done"))


def emit_subs(a: ca.CevaAsm, w: Where) -> None:
    for code, base in ldpc.base_matrices().items():
        ldpc.emit_check(a, f"words_{code}_check", base, w.place)
    emit_axes(a, "words_axes", w)
    ldpc.emit_pass(a, "words_pass", w.place)


# ---- the check
class Tab(ctypes.Structure):
    _fields_ = [("pairs", ctypes.c_int), ("bits", ctypes.c_int), ("rate", ctypes.c_int), ("twice", ctypes.c_int), ("idx", ctypes.c_uint32 * (PAIRS * PAIR_WORDS))]


def c_code(tmp: str) -> ctypes.CDLL:
    lib = pathlib.Path(tmp) / "words.so"
    subprocess.run(["cc", "-std=gnu11", "-O2", "-shared", "-fPIC", "-D_GNU_SOURCE", "-D_DARWIN_C_SOURCE", "-I", str(ROOT / "include"), "-I",
                    str(ROOT / "gen"), "-o", str(lib), str(ROOT / "service" / "ar8030_dsp_rx.c"), str(ROOT / "service" / "ar8030_ldpc.c"), "-lm"], check=True)
    return ctypes.CDLL(str(lib))


def encoder(base: list[list[int]]):
    """Data bits to a code word, by elimination."""
    rows, k = [], (24 - len(base)) * 96
    for r in base:
        for i in range(96):
            rows.append(sum(1 << (c * 96 + (i + v) % 96) for c, v in enumerate(r) if v >= 0))
    for j in range(k, 2304):
        p = next(i for i in range(j - k, len(rows)) if rows[i] >> j & 1)
        rows[j - k], rows[p] = rows[p], rows[j - k]
        for i in range(len(rows)):
            if i != j - k and rows[i] >> j & 1:
                rows[i] ^= rows[j - k]
    return lambda data: data | sum((bin(row & data).count("1") & 1) << (k + i) for i, row in enumerate(rows))


def unpack(words: list[int], code: str) -> list[list[int]]:
    """A pair's packed bits (OUT_VECS vectors) to its words' data bits."""
    n, v = DATA_COLS[code] * ldpc.VECS, OUT_VECS[code]
    out = [[], []]
    for q in range(n):
        bit = 16 - len(range(q % v, n, v)) + q // v
        for lane in range(16):
            for k in (0, 1):
                out[k].append(words[q % v * 16 + lane] >> (16 * k + bit) & 1)
    return out


# half, the pilots' sum up to, noise. The last one is hopeless, or for the base rates as weak as they can take
CASES = ((0, 2500, 0.12), (1, 700, 0.10), (1, 12000, 0.03), (0, 2500, 3.0))
WEAK = {BASE: 0.75, SLOW: 1.1}
WEAK6 = {0.12: 0.08, 0.10: 0.06}   # at the first one the passes run out: MCS 10 stands fewer hits
FLAT = {(3, 0.10): 0.86, (SIX, 0.03): 1.10}        # Q against I, so that it could be a base rate at first, but is not


def made_up_places(rnd: random.Random, rate: int) -> list[int]:
    """An interleaver with what the real ones have in common: the bits' places."""
    _, bits, pairs, _ = RATES[rate]
    if rate == SLOW:
        return rnd.sample(range(2304), 2304)
    n = 2 * pairs * 2304
    first = list(range(n // 2))
    rnd.shuffle(first)
    first = [v + rnd.randrange(2) * n // 2 for v in first]
    return first + [(v + n // 2) % n for v in first]


def made_up_table(lib: ctypes.CDLL, rnd: random.Random, rate: int):
    """The bits' places, and the table for the DSP (at the base rates: both rates')."""
    out, idx = None, []
    for r in (BASE, SLOW) if rate >= BASE else (rate,):
        code, bits, pairs, _ = RATES[r]
        places, tab = made_up_places(rnd, r), Tab()
        assert lib.ar8030_words_table(ctypes.byref(tab), (ctypes.c_uint16 * len(places))(*places), len(places) // 2304, CODES[code], bits) == 0
        assert tab.pairs == pairs and tab.twice == (r == SLOW)
        idx += tab.idx[:(pairs + tab.twice) * PAIR_WORDS]
        out = places if r == rate else out
    return out, idx


def table_at(words: int) -> int:
    return MAPS["dsp_maps_base"] + 4 * words + (MAPS_GAP if words >= MAPS_FIRST else 0)


def coded_half(lib: ctypes.CDLL, rnd: random.Random, rate: int, half: int, places, encode):
    """Random code words, and the points of their 12 symbols (tone: complex, of mean power 1)."""
    code, bits, pairs, _ = RATES[rate]
    k, level = DATA_COLS[code] * 96, {}
    sent = [encode(rnd.getrandbits(k)) for _ in range(1 if rate == SLOW else 2 * pairs)]
    used = 384 * bits // (2 if rate == SLOW else 1)
    for v in range(len(sent)):
        for i in range(2304):
            at = places[v * 2304 + i]
            level[at // used, at % used // bits, at % bits] = (sent[v] >> i & 1) ^ (i < k)
    data = (ctypes.c_uint16 * (24 * 384))()
    lib.ar8030_gen_pilots_5m((ctypes.c_uint16 * (24 * 24))(), (ctypes.c_int8 * (24 * 24))(), data)
    signs = (ctypes.c_uint8 * (24 * 384))(), (ctypes.c_uint8 * (24 * 384))()
    lib.ar8030_tone_signs(data, ctypes.c_size_t(384), *signs)
    points = []
    for s in range(SYMS):
        row = {}
        for j in range(384):
            at, v = (half * SYMS + s) * 384 + j, []
            for part in range(min(bits, 2)):
                if bits == 6:           # 7, 5, 3 or 1
                    outer, far = (not level[s, j, part * 3 + i] for i in (1, 2))
                    size = (4 + (3 if far else 1) * (1 if outer else -1)) / 42 ** 0.5
                else:
                    size = (0.1 if level[s, j, part * 2 + 1] else 0.9) ** 0.5 if bits == 4 else bits ** -0.5
                v.append(size if level[s, j % (used // bits), part * bits // 2] != signs[part][at] else -size)
            row[data[at]] = complex(*v)
        points.append(row)
    return sent * (2 if rate == SLOW else 1), points


def example(lib: ctypes.CDLL, rnd: random.Random, w: Where, rate: int, half: int, up: int, noise: float, encode):
    """Random code words as soft values, with noise and a few hits. Returns what is in memory (address: words), the C code's soft
    bits and the words sent."""
    code, bits, pairs, _ = RATES[rate]
    h = [(3000 + 5 * t, 1000 - 3 * t) for t in range(TONES)]
    places, idx = made_up_table(lib, rnd, rate)
    tab = Tab(pairs, bits, CODES[code], rate == SLOW, (ctypes.c_uint32 * (PAIRS * PAIR_WORDS))(*idx[PAIR_WORDS if rate == SLOW else 0:]))
    sent, points = coded_half(lib, rnd, rate, half, places, encode)
    info = []                                   # the pilots' sum, how often it is doubled
    for _ in range(SYMS):
        re_, im, tw = rnd.randrange(up * 3 // 4, up), rnd.randrange(-up // 2, up // 2), 0
        while tw < 6 and max(abs(re_), abs(im)) << tw < 8192:
            tw += 1
        info.append((re_, im, tw))
    mean = sum((i * i + q * q) / 32768 for i, q in h) / TONES
    hits = 0.0005 if rate == SIX and noise < 0.08 else 0.004
    z = [[[rnd.randrange(-3000, 3000), rnd.randrange(-3000, 3000)] for _ in range(TONES)] for _ in range(SYMS)]
    for s, (re_, im, tw) in enumerate(info):
        if rate == SIX and (rate, noise) in FLAT:   # its hits are too few for that: strong pilots do it
            z[s] = [[32767, 0] if t not in points[s] else v for t, v in enumerate(z[s])]
        for t, v in points[s].items():
            one = (re_ * re_ + im * im) * 2 ** tw * 16 / 24 / 32768 * (h[t][0] ** 2 + h[t][1] ** 2) / 32768 / mean
            for part, x in enumerate((v.real, v.imag * FLAT.get((rate, noise), 1.0))):
                x = x * one + rnd.gauss(0, noise * one) + (20000 if rnd.random() < hits else 0)
                z[s][t][part] = max(-32768, min(32767, round(x)))
    word = lambda i, q: i & 0xFFFF | (q & 0xFFFF) << 16
    flat = lambda v: (ctypes.c_int16 * (2 * len(v)))(*[x for p in v for x in p])
    llr = ((ctypes.c_int16 * 2304) * (2 * PAIRS))()
    lib.ar8030_soft_words(ctypes.byref(tab), half, flat([p for row in z for p in row]), flat([(r << t, i << t) for r, i, t in info]),
                          (ctypes.c_int * SYMS)(*[t for _, _, t in info]), flat(h), llr)
    mem = {w.keep: [word(*p) for row in z for p in row], w.info: [v for r, i, t in info for v in (word(r, i), t)], w.chan: [word(*p) for p in h],
           w.half: [half, 3 if rate >= BASE else rate, 0, table_at(0)]}  # (the header names no base rate)
    if rate < BASE:
        mem[table_at(RATES[BASE][3])] = made_up_table(lib, random.Random(7), BASE)[1]
    mem[table_at(RATES[min(rate, BASE)][3])] = idx
    return mem, llr, sent


def verify(rates: list[int]) -> None:
    import ceva_sim

    class Sim(ceva_sim.CevaSim):
        def _exec_packet(self, idx: int, pc: int) -> int:
            if pc == a.labels["copy_in"]:   # the DMA
                for o in range(0, self.a[2], 4):
                    self.write_u32(self.a[1] + o, self.read_u32(self.a[0] + o))
            return super()._exec_packet(idx, pc)

    with tempfile.TemporaryDirectory() as tmp:
        lib = c_code(tmp)
    w = Where(keep=0x9000, info=0x200, chan=0x1000, consts=0x8100, decode=0x1BC00, cells=0x280, big=0x29000, more=0x4F000)
    a = ca.CevaAsm(0x1000)
    a.vec_init(enable_stride=True, include_modg=True)
    a.sp_init_dmem()
    a.vlbf(1, "vps0")
    a.vlbf(3, "vmsn0")
    a.nop(3)
    emit_words(a, w, "copy_in")
    a.label("stop")
    a.nop(4)
    a.halt()
    a.label("copy_in")
    a.ret()
    a.nop(2)
    emit_subs(a, w)
    _, words = a.finalize()
    print(f"code {len(words) * 2} bytes; big area ends at {w.big_end:#x}, the other at {w.more_end:#x}, constants {len(w.blob)} + {len(w.code_blob)}")
    bases = ldpc.base_matrices()
    encode = {c: encoder(b) for c, b in bases.items()}
    for rate, (code, _, pairs, _) in ((r, RATES[r]) for r in rates):
        rnd = random.Random(11)         # (the same for a rate whatever ran before it)
        for half, up, noise in CASES:
            noise = WEAK6.get(noise, noise) if rate == SIX else min(noise, WEAK.get(rate, noise))
            mem, llr, sent = example(lib, rnd, w, rate, half, up, noise, encode[code])
            sim = Sim(words, base_addr=0x1000, strict_timing=True)
            sim.load_bytes(w.signs, w.blob)
            sim.load_bytes(w.decode, w.code_blob)
            for at, v in mem.items():
                for i, x in enumerate(v):
                    sim.write_u32(at + 4 * i, x)
            here, taken, before, turn = 0x1000, [], 0, ldpc.frames(bases[code])
            first, after = a.labels[f"words_{code}_again"], a.labels["words_pair_done"]
            for p in range(pairs):
                sim.run(start_addr=here, stop_at={first}, max_packets=10 ** 6)
                taken.append(sim.pkt - before)
                for c in range(24):
                    for i in range(192):
                        got, j = sim.read_u32(w.place.llr + c * ldpc.COL + 4 * i), c * 96 + (i + turn[c]) % 96
                        assert got == llr[p][j] & 0xFFFF | (llr[p + pairs][j] & 0xFFFF) << 16, (rate, half, p, c, i)
                sim.run(start_addr=first, stop_at={after}, max_packets=10 ** 6)
                before, here = sim.pkt, after
            assert (taken[0] > (40000 if rate == SIX else 33000)) == (rate >= BASE or (rate, noise) in FLAT), "the base rates' tables"
            sim.run(start_addr=here, stop_at={a.labels["stop"]}, max_packets=10 ** 6)
            head = [sim.read_u32(w.result + 4 * i) for i in range(16)]
            assert head[:3] == [rate, half, pairs], head
            wrong, size = 0, OUT_VECS[code] * 16
            for i in range(2 * pairs):          # the C decoder has as many checks left after as many passes
                bits, soft, n = (ctypes.c_uint8 * 2304)(), llr[i], head[TOOK + i % pairs]
                if n:
                    lib.ar8030_ldpc_decode_word_at(CODES[code], soft, None, n, bits, None)
                else:
                    bits[:] = [v < 0 for v in soft]
                left = lib.ar8030_ldpc_syndrome_at(CODES[code], bits, None, None)
                assert left == head[FAILS + i % pairs] >> 16 * (i // pairs) & 0xFFFF, (rate, half, i, n, left)
            for p in range(pairs):
                got = unpack([sim.read_u32(w.result + 64 + 4 * (p * size + i)) for i in range(size)], code)
                for i in (0, 1):
                    ok = got[i] == [sent[p + i * pairs] >> j & 1 for j in range(len(got[i]))]
                    assert ok or head[FAILS + p] >> 16 * i & 0xFFFF, (rate, p, i)
                    wrong += not ok
            print(f"rate {rate}, half {half}, noise {noise}: soft bits as in C; {wrong} of {2 * pairs} words wrong, all known to be; checks failing "
                  f"{[(x & 0xFFFF, x >> 16) for x in head[FAILS:FAILS + pairs]]}, passes {head[TOOK:TOOK + pairs]}; packets {sim.pkt}, before each pair's first check {taken}")
            assert noise > 1 or (sum(head[TOOK:]) == BUDGET[rate] if (rate, noise) == (SIX, 0.08) else not wrong)


def search(tries: int) -> None:
    for name, (f, opt) in KERNELS.items():
        k, seed, keep = ldpc.search(lambda a, *how: f(a, *how, **opt), tries)
        print(f'"{name}": ({seed}, {keep}),   # {k} packets')


if __name__ == "__main__":
    if sys.argv[1:2] == ["search"]:
        search(int(sys.argv[2]))
    else:
        verify([int(v) for v in sys.argv[1:]] or list(RATES))
