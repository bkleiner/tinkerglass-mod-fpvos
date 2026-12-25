#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""
build_fpvos_burst.py: the part of the Sparrow2 radio DSP's image that receives the wide links (assets/fpvos_burst<m>*.bin).

It lies in program memory behind build_fpvos_dsp.py's program. Its loader goes on to that one's, so a start brings in both, and the
5 MHz one begins. The data memory is not enough for both: job OP_OTHER of either fetches the other's constants from the images, which
stay in SHARERAM, and starts it. No reset is needed for that. Unlike build_fpvos_dsp.py's, which works on blocks of 1 ms, it takes a burst symbol by symbol out of the sample ring, and corrects
a half burst a few pairs of code words at a time, so that our reply's symbols can go in between. m = 1 (5 MHz), 2 (10) or 4 (20 and
40 MHz) times 432 used tones; all rates, though the bridge does not ask for MCS 10 yet. service/ar8030_burst.c is the same in C, from the transformed symbols on bit for bit;
include/fpvos_burst.h is what it shares with the AP bridge and the host.

    build_fpvos_burst.py            simulate its jobs with the timing checks on, then write the files
    build_fpvos_burst.py --check    the same, but only compare with the files in assets/
"""
from __future__ import annotations

import argparse
import collections
import contextlib
import ctypes
import dataclasses
import json
import math
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.dont_write_bytecode = True
sys.path[:0] = [str(HERE), str(HERE / "sdk")]

import build_fpvos_dsp as base  # noqa: E402
import ceva_asm as ca  # noqa: E402
import ceva_sim  # noqa: E402
import dsp_container  # noqa: E402
import dsp_kernels as kern  # noqa: E402
import ldpc_kernel as ldpc  # noqa: E402
import words_kernel as wk  # noqa: E402
from words_kernel import fill, fill_const, if_negative, if_zero, jump, load, pointer, repeat, store  # noqa: E402

D = {k: int(v, 0) for k, v in re.findall(r"#define FPVOS_BURST_(\w+)\s+(0x[0-9a-fA-F]+|\d+)\b", (ROOT / "include" / "fpvos_burst.h").read_text())}
W = {k: int(v, 0) for k, v in re.findall(r"#define FPVOS_BEND_(\w+)\s+(0x[0-9a-fA-F]+|\d+)u?\s", (ROOT / "include" / "fpvos_bend.h").read_text())}
K = {k: int(str(v), 0) for k, v in json.loads((ROOT / "contract.json").read_text())["s2dsp"].items()
     if k in ("dsp_burst_boot_base", "dsp_burst_base", "dsp_burst_cells_base", "dsp_burst_thin_base", "dsp_burst_out_base", "dsp_burst_stash_base", "dsp_magic", "iq_ring_base",
              "rxdfe_door2_lane_stride")}
BOOT_BASE, STAGE_BASE, MAGIC = K["dsp_burst_boot_base"], K["dsp_burst_base"], K["dsp_magic"] ^ 0xB
PMEM_BASE = ENTRY = base.WIDE_PMEM
assert D["MAGIC"] == 0xB

# The mailbox is build_fpvos_dsp.py's. Jobs:
OP_MEASURE = 1      # a0 = 1,408 samples of two antennas in the ring, a2 = the ring's end, a3 = its size: COV as fpvos_comb_measure() has it
OP_SYMBOLS = 2      # a0 = symbol k's window in the ring, a1 = k | how many << 8, a2, a3 as before. With symbol 0 the turns and the offsets are new
                    # Four antennas, symbols 15 on: a1 | 1 << 16 only keeps their samples, turned and added up, in STASH; | 2 << 16 goes on
                    # from there. So the ring may be shorter than a burst: the first half's code words are corrected in between.
OP_PAIRS = 3        # a0 = pair p's cells (of the rate), a1 = p | how many << 8, a2 = where the bits go, a3 = passes there are left for it, a4 = where the numbers and the head go, or 0
OP_REPLY = base.OP_REPLY    # as there
OP_OTHER = base.OP_OTHER    # back to the 5 MHz program
MB_MAGIC, MB_OP, MB_A0, MB_JOBS = base.MB_MAGIC, base.MB_OP, base.MB_A0, base.MB_JOBS
FFT_ARG, FFT_OUT, FFT_SCR = base.FFT_ARG, base.FFT_OUT, 0x190
IN, LEFT, SYM, TRY, ALONG1, ALL1, SIGNS, HALF = (0x1A0 + 4 * i for i in range(8))   # the next window, how many more, which symbol; ...
PAIR, TRIES, FAILS, HOPELESS, BUDGET, OUT, MOST, CODE, COUNT, THIN = (0x1C0 + 4 * i for i in range(10))   # ...; the rate's: passes, code, pairs, tables of a pair or 0
KEEP = 0x1E8                       # OP_SYMBOLS' a1 >> 16
# OP_SYMBOLS fetches the next symbol's samples while one is at work (window_next): a window's bytes, how many of its antennas' are there or on
# their way, that right after its first, whether a symbol of the job is before it
BYTES, GOT, FIRST_GOT, FIRST = PAIR, TRIES, FAILS, HOPELESS     # (cells of OP_PAIRS)
G = 0x1EC                          # emit_follow(): how far to shift what it found
STEP, LANE, TO = 0x1F0, 0x1F8, 0x1FC    # bytes from a window to the next; with four antennas: which one's turn it is, where its samples go
HAVE = 0x1F4                        # the table at NEXT, by its address, or 0
# Four antennas, a ring each (fpvos_burst.h): not 0; how many bytes later each one's samples are; what job 1 leaves then
QUAD, LANES, COV4, STRIDE = D["AT_QUAD"], D["AT_LANES"], D["AT_COV4"], D["STRIDE"]
STASH, STASH_STEP = K["dsp_burst_stash_base"], 8192     # symbol 15's samples, 16's, ...
assert K["dsp_burst_out_base"] + 8 * D["SLOT"] <= STASH and STASH + 12 * STASH_STEP <= 0x73290000 and D["STASH_FROM"] == 15
assert STRIDE == K["rxdfe_door2_lane_stride"] and STRIDE % 1024 == 0 and STRIDE >> 10 < 32768 and D["COARSE2"] == D["TURN_WORDS"] + 4 and D["TURN_WORDS4"] == D["COARSE2"] + 64
NUM = 0x200
HEAD = NUM + 4 * D["NUM_WORDS"]
COV = 0x480
TURNS = 0x4C0
DC = TURNS + 4 * D["TURN_WORDS"]
CHAN, POWER, PILOTS, SEQ, SYM0, FFT_TABLES, DECODE, EVERY = 0x800, 0x2400, 0x3F00, 0x6300, D["AT_SYM0"], 0xB480, 0xF380, 0xFC00
TURN = 0x10000
WORK, PLANES = 0x14000, D["PLANES"]
# while a symbol is at work
WINDOW, SAMPLES, BINS, SCRATCH, TONES, SIGN_ROW, VALUES, OVERS, SUMS = 0x14000, 0x18400, 0x1A800, 0x1C800, 0x1E840, 0x20400, 0x22000, 0x23C00, 0x25800
INNERS, NOWHERE = BINS, SCRATCH      # MCS 10, once the row is made
SIX_PLANES = ((VALUES, 0), (INNERS, 0), (OVERS, 1), (OVERS, 0), (VALUES, 1), (INNERS, 1))    # where each comes from, I or Q: bits 0, 2, 4, 1, 3, 5
HEADS, HEAD_STEP, SUM, CHAN0, SIGNED, SAID = PLANES, 0x1C00, PLANES + 0x5480, PLANES + 0x7000, PLANES + 0x8C00, PLANES + 0xA800     # nothing is in the planes then
# The channel by the pilots, 20 and 40 MHz only (emit_follow()). The first ones are for good, the others while a symbol is at work
NODE_TAB, RAMP, ONE = 0x2AA00, 0x2B500, 0xFC80      # [6][112], a vector, 31 words
PILOT_X, PILOT_H, OFF, EVEN, NODE_A, NODE_B, NODES, BROAD, FOLD, NODE_AT = 0x25C00, 0x25E00, 0x26040, 0x26240, 0x26400, 0x26600, 0x26800, 0x26A00, 0x25900, 0x25A00
NODE_ROW = 7 * 64
assert (NUM, HEAD, COV, TURNS, DC) == tuple(D[f"AT_{n}"] for n in ("NUM", "HEAD", "COV", "TURNS", "DC"))
assert SAID == D["AT_SAID"]     # the bridge looks there
assert HEAD + 4 * D["HEAD_WORDS"] <= COV and COV + 36 <= TURNS and TURNS + 4 * D["TURN_WORDS4"] <= CHAN and PLANES + 4 * 12 * 6912 <= 0x7D000
assert CHAN + 4 * 1728 <= COV4 and COV4 + 4 * 29 <= POWER and LANES + 16 <= FFT_OUT
TAKEN = 1408
QUARTER = TAKEN * 4                 # an antenna's samples of a measurement, with four
LATE = 16                           # so many bytes more are fetched of an antenna's ring: its samples can be up to 12 bytes on (LANES)
QSTEP = QUARTER + 64
OTHER = 0x2080                      # four antennas' windows by turns at WINDOW and so far behind it
CODES = ("r12", "r34", "r23")
SIX = 7                             # MCS 10's rate: six bits a tone
RATES = {1: (0, 440, D["MOST"], 0), 2: (1, 260, D["MOST"], 0), 3: (0, 440, D["MOST"], 1), 4: (1, 260, D["MOST"], 1), 5: (0, 500, D["MOST_BASE"], 1),
         6: (0, 500, D["MOST_BASE"], 2), SIX: (2, 330, D["MOST"], 0)}   # code, so many checks fail at first: noise or another rate, passes for a pair,
                                                                        # tables of a pair, 0: one of the kind for MCS 6, 8 and 10 (emit_high())
PAIRS_OF = lambda rate, m: (4 * m, 4 * m, 2 * m, 2 * m, m, m // 2, 6 * m)[rate - 1]
assert max(most for _, _, most, _ in RATES.values()) < 16   # in the head beside the failing checks
assert len(RATES) == D["RATES"]
LIMIT = wk.LIMIT
# How the new kernels are put in order: search()'s
HOW = {"chan": (0, 3)}


class Pairs:
    """words_kernel's memory for the decoder, here while no symbol is at work"""
    planes = PLANES
    place = ldpc.Place(WORK, WORK + 24 * ldpc.COL)
    addr = (place.end + 63) // 64 * 64              # a pair's cells, and two vectors
    raw = addr + 9216 + 128 + 64
    result = raw + 9216 + 128
    end = result + 7 * 64


BEND = D["AT_BEND"]                 # the bridge's: the transmitter's flaws, 20 and 40 MHz only
ODDS = 0x2B620                      # for each code and column: which of the vectors at EVERY has ones where FPVOS_BURST_ODD is
assert RAMP + 64 <= BEND and BEND + 4 * W["WORDS"] <= ODDS and ODDS + 4 * 24 * len(CODES) <= PLANES
# emit_still(): the symbol's points with nothing around them, what is off, its sum of parts, a row of 128 bytes for each tone away. What is left
# of the samples and the transform lies there; the next symbol's samples are at WINDOW already
POINTS, AWAY, OFFS, PARTS = SAMPLES + 64, SAMPLES + 0x1C00, BINS, SCRATCH
assert POINTS + 4 * 1728 + 64 <= AWAY and OFFS + 4 * 1728 <= PARTS and PARTS + 4 * 1728 <= TONES
BORDER, LIMITS, SHIFT_BY, K4, NEARS = (SUMS + 64 + 4 * i for i in range(5))
assert Pairs.end <= NODE_TAB and NODE_TAB + 6 * NODE_ROW <= RAMP and RAMP + 64 <= PLANES
MORE = PLANES + 2 * 12 * 6912                    # at MCS -1 the values of the other tones: over those there are no use for then


# The next pair's table, fetched while a pair is corrected; it stays from job to job. In front of it the planes' stores go a vector too far, behind
# it are the transpose's scratch and the stack
NEXT = 0x7D080
assert PLANES + 4 * 12 * 6912 + 64 <= NEXT and NEXT + 4 * D["THIN"] <= 0x7E400


class Shape:
    def __init__(self, m: int) -> None:
        self.m, self.tones, self.fft = m, 432 * m, 2048 if m == 4 else 1024
        self.row, self.vecs, self.symbol = 4 * self.tones, 27 * m, self.fft + self.fft // 16
        self.window, self.pairs, self.more = 8 * self.fft, 4 * m, m // 2
        spec = next(sp for sp in kern.FFT_SPECS if sp.n == self.fft)    # one halving more, in the first stage: 1/128 or 1/256
        self.spec = dataclasses.replace(spec, s1=(False, True, *spec.s1[2:]))
        self.tables = kern.build_fft_tables(base_dmem=FFT_TABLES, specs=(self.spec, base.FFT512))
        assert FFT_TABLES + len(self.tables.blob) <= DECODE, hex(len(self.tables.blob))
        self.code_blob, self.passes = b"", {}
        for code in CODES:
            self.passes[code] = DECODE + len(self.code_blob)
            t = ldpc.tables(ldpc.base_matrices()[code], Pairs.place.llr)[0]
            self.code_blob += struct.pack(f"<{len(t)}I", *t)
        assert DECODE + len(self.code_blob) <= EVERY


class Tables(ctypes.Structure):
    """ar8030_burst_tables"""
    class Mark(ctypes.Structure):
        _fields_ = [("at", ctypes.c_uint16), ("positive", ctypes.c_uint8)]
    _fields_ = [("m", ctypes.c_int), ("tones", ctypes.c_int), ("fft", ctypes.c_int), ("symbol", ctypes.c_int), ("pilots", ctypes.c_uint16 * 96 * 24),
                ("signs", ctypes.c_int8 * 96 * 24), ("turned", ctypes.c_uint8 * 1728 * 24), ("sym0", ctypes.c_int8 * 1728 * 2), ("marks", ctypes.c_int), ("mark", Mark * 56),
                ("rates", ctypes.c_uint8), ("cells", ctypes.c_uint32 * (56 * D["THIN"])), ("thin", ctypes.c_uint32 * (24 * 1152))]


def c_code() -> ctypes.CDLL:
    """The receiver's C code: the image's constants come from it, and the check compares with it."""
    with tempfile.TemporaryDirectory() as tmp:
        lib = Path(tmp) / "burst.so"
        subprocess.run(["cc", "-std=gnu11", "-O2", "-shared", "-fPIC", "-D_GNU_SOURCE", "-D_DARWIN_C_SOURCE", "-DFPVOS_BURST_LIB", "-I", str(ROOT / "include"), "-I", str(ROOT / "gen"),
                        "-o", str(lib), *(str(ROOT / "service" / f"{f}.c") for f in ("ar8030_burst", "ar8030_rx_wide", "ar8030_dsp_rx", "ar8030_ldpc")),
                        str(ROOT / "test" / "ar8030_burst_test.c"), "-lm"], check=True)
        return ctypes.CDLL(str(lib))


def constants(s: Shape, t: Tables) -> list[tuple[int, bytes]]:
    n, half = s.tones, s.tones // 2
    pilots = b"".join(struct.pack("<hH", t.signs[d][j], 4 * t.pilots[d][j]) for d in range(24) for j in range(24 * s.m))
    # A symbol's signs are one sequence, a place further back with every symbol, and without the middle tone: from symbol 23's first on
    seq = {}
    for d in range(24):
        for i in range(n):
            at = 23 - d + i + (i >= half)
            assert seq.setdefault(at, t.turned[d][i]) == t.turned[d][i]
    signs = b"".join(struct.pack("<I", 0xFFFFFFFF * seq.get(i, 0)) for i in range(23 + n + 1))
    word = lambda sg: struct.pack("<2h", sg * D["SYM0_RE"], sg * D["SYM0_IM"])
    sym0 = b"".join(word(t.sym0[w][i]) for w in (0, 1) for i in range(n))
    every = struct.pack("<32I", *([0xFFFFFFFF, 0] * 8 + [0, 0xFFFFFFFF] * 8))
    odds = b"".join(struct.pack("<I", EVERY + 64 * (turn % 2)) for code in CODES for turn in ldpc.frames(ldpc.base_matrices()[code]))
    out = [(PILOTS, pilots), (SEQ, signs), (SYM0, sym0), (EVERY, every), (FFT_TABLES, s.tables.blob), (DECODE, s.code_blob), (ODDS, odds)]
    if s.m == 4:
        out += follow_tables(t)
    ends = sorted(out)
    assert all(a + len(x) <= b for (a, x), (b, _) in zip(ends, ends[1:])) and EVERY + len(every) <= TURN and ONE + 31 * 4 <= TURN
    # In whole 32 bytes: the code behind them in the image must begin at such a place in SHARERAM (tried: from others the chip loads it wrongly)
    out = [(a, x + bytes(-len(x) % 32)) for a, x in out]
    ends = sorted(out)
    assert all(a + len(x) <= b for (a, x), (b, _) in zip(ends, ends[1:])) and EVERY + len(every) <= TURN and ONE + 31 * 4 <= TURN
    return out


def fetch_constants(a: ca.CevaAsm, image: bytes, at: int) -> None:
    """The image's constants to data memory, from where it lies in SHARERAM"""
    for sec in dsp_container.parse_container(image)[0]:
        if sec.sec_type == 2:
            ext = at + sec.offset + dsp_container.HDR_SIZE
            assert ext % 16 == 0 and sec.dst_addr % 16 == 0 and sec.size % 16 == 0
            a.mov32_d(ext, 0)
            a.mov32_d(sec.dst_addr, 1)
            a.mov32_d(sec.size, 2)
            base.dma(a, "dma_in")


def follow_tables(t: Tables) -> list[tuple[int, bytes]]:
    """For emit_follow(): of each of the pilots' six places in turn where the pilot before every 16th tone is, and how far on that tone lies."""
    pilots, tab = 24 * t.m, b""
    for d in range(6):
        first = t.pilots[d][0]
        assert all(t.pilots[e][j] + (t.pilots[e][j] >= t.tones // 2) == first + 18 * j for e in range(d, 24, 6) for j in range(pilots))
        places = [16 * v + (16 * v >= t.tones // 2) - first for v in range(t.tones // 16 + 1)]
        j = [min(max(p, 0) // 18, pilots - 1) for p in places]
        tab += struct.pack("<112I", *(4 * i | ((max(p, 0) - 18 * i) * 1820 & 32767) << 16 for p, i in zip(places, j)), 0, 0, 0)
    return [(NODE_TAB, tab), (RAMP, struct.pack("<16I", *(2048 * i for i in range(16)))), (ONE, struct.pack("<31I", *([0] * 15 + [0xFFFFFFFF] + [0] * 15)))]


# ---- kernels
def split(q: bool):
    """r0: values, I and Q; r1: cells of this symbol, r2: of the one six on: one of the halves in the low half, in the high one.
    vc1 = 16, vc2 = -16; vi6 = low halves, vi7 = high ones."""
    def body(s: ldpc.Sched) -> None:
        x = s.ld(0)
        s.st(s.shr(x, 2, "lshift") if q else s.alu("vand", x, "vi6"), 1)
        s.st(s.alu("vand", x, "vi7") if q else s.shr(x, 1, "lshift"), 2)
    return body


def join(q: bool):
    """The same into cells whose other halves are there: r3, r4: where r1 and r2 are read."""
    def body(s: ldpc.Sched) -> None:
        x = s.ld(0)
        s.st(s.alu("vxor", s.ld(3), s.shr(x, 2, "lshift") if q else s.alu("vand", x, "vi6")), 1)
        s.st(s.alu("vxor", s.ld(4), s.alu("vand", x, "vi7") if q else s.shr(x, 1, "lshift")), 2)
    return body


def num(name: str, i: int = 0) -> int:
    return NUM + 4 * (D[name] + i)


def const(a: ca.CevaAsm, v: int, cell: int) -> None:
    a.mov32_d(v, 2)
    a.nop(5)
    store(a, 2, cell)


def halves(a: ca.CevaAsm, w0: int, w1: int, v: str) -> None:
    """v = the words at the cells w0 and w1 by turns; uses vi5, vi6."""
    a.mov32_r(EVERY, 3)
    a.mov32_r(64, "s0")
    a.nop(3)
    a.vlddw(3, "vi5", mode="s0")
    a.vlddw(3, "vi6", mode="s0")
    a.nop(2)
    for cell, mask in ((w0, "vi5"), (w1, "vi6")):
        load(a, cell, 0)
        fill(a, 0, v)
        a.vand(v, mask, mask)
        a.nop(3)
    a.vxor("vi5", "vi6", v)
    a.nop(3)


def piped(a: ca.CevaAsm, label: str, n: int, body, regs: list[str] | None = None, most: int = 8) -> None:
    """n vectors through body(Sched), as many a pass of a loop as divide n, up to `most`; one behind the other in the units, so that
    a vector takes little more than its operations. The pointers are set."""
    per = max(d for d in range(1, most + 1) if n % d == 0)
    assert per > 1 and n // per > 1
    k = ldpc.Sched(regs or wk.REGS)
    k.end = label
    for _ in range(per):
        body(k)
    a.mov32_r(64, "s0")
    repeat(a, n // per, label)
    scheduled(a, k, 2)


def emit_sub_rows(a: ca.CevaAsm, s: Shape) -> None:
    """What is done to whole rows in many places. From r0 to r2: copy_side, xor_side (with vi3) half a row; times_row (by the conjugates
    of the row at r1), times_vi9 (of vi9 in every place) a row. split_i .. join_q: a row of values into the planes' cells."""
    side = (s.tones // 2 + 15) // 16
    cells = wk.free("vi6", "vi7")
    for label, n, body, regs in (("copy_side", side, lambda k: k.st(k.ld(0), 2), None),
                                 ("xor_side", side, lambda k: k.st(k.alu("vxor", k.ld(0), "vi3"), 2), wk.free("vi3")),
                                 ("times_row", s.vecs, lambda k: k.st(k.mul(k.ld(0), k.ld(1)), 2), None),
                                 ("times_vi9", s.vecs, lambda k: k.st(k.mul(k.ld(0), "vi9"), 2), wk.free("vi9")),
                                 ("split_i", s.vecs, split(False), cells), ("split_q", s.vecs, split(True), cells),
                                 ("join_i", s.vecs, join(False), cells), ("join_q", s.vecs, join(True), cells)):
        a.label(label)
        piped(a, f"{label}_end", n, body, regs)
        a.ret()
        a.nop(2)


def emit_sub_smooth(a: ca.CevaAsm, s: Shape) -> None:
    """CHAN = the row at SUM, which has room for 5 words on both sides, over 11 tones, mirrored at the ends: base.emit_smooth() in two
    passes over the row instead of six, the sums in the same order."""
    n = s.vecs * 16
    weights = ("vi9", "vi10", "vi11")
    a.label("smooth")
    for i in range(1, 6):
        for to, of in ((-i, i), (n - 1 + i, n - 1 - i)):
            load(a, SUM + 4 * of, 2)
            store(a, 2, SUM + 4 * to)

    def near(k: ldpc.Sched) -> None:
        x = k.mul(k.ld(0), weights[0])
        for j in (1, 2):
            x = k.alu("vadd16", x, k.mul(k.alu("vadd16", k.ld(2 * j - 1), k.ld(2 * j)), weights[j]))
        k.st(x, 7)

    def far(k: ldpc.Sched) -> None:
        x = k.ld(6)
        for j in range(3):
            x = k.alu("vadd16", x, k.mul(k.alu("vadd16", k.ld(2 * j), k.ld(2 * j + 1)), weights[j]))
        k.st(x, 7)

    for part, (body, at) in enumerate(((near, (0, -1, 1, -2, 2)), (far, (-3, 3, -4, 4, -5, 5)))):
        for w, v in zip(base.SMOOTH[3 * part:], weights):
            fill_const(a, w, v)
        for r, i in enumerate(at):
            a.mov32_r(SUM + 4 * i, r)
            a.nop(1)
        a.mov32_r(CHAN, 6)
        a.mov32_r(CHAN, 7)
        piped(a, f"smooth{part}", s.vecs, body, wk.free(*weights), 3)
    a.ret()
    a.nop(2)


def emit_fetch(a: ca.CevaAsm, nbytes: int | None, at: int, lane: int | None = None, to: int | None = WINDOW, wait: bool = True) -> None:
    """nbytes (None: as the cell BYTES says) of the ring from the address in `at` on to `to` (None: to where the cell TO says). `lane`: the cell
    that says which antenna's own ring, where the address is antenna 0's. Without `wait` they are only on their way: "dma_wait"."""
    load(a, at, 0)
    if to is None:
        load(a, TO, 1)
    else:
        a.mov32_d(to, 1)
    if nbytes is None:
        load(a, BYTES, 2)
    else:
        a.mov32_d(nbytes, 2)
    if lane is None:
        a.mov32_d(0, 14)
    else:
        load(a, lane, 14)
    a.nop(5)
    a.call_label("fetch")
    a.nop(2)
    if wait:
        a.call_label("dma_wait")
        a.nop(2)


def emit_subs_fetch(a: ca.CevaAsm) -> None:
    """fetch: a2 bytes from a0 in the ring to a1; a14 = the antenna, 0 with two of them. It goes round the ring's end and waits for a DMA before
    it, not for its own. dma_wait: until there is none. The DMA takes whole 16 bytes from such places only."""
    def wait(label: str) -> None:
        a.mov12_r(0x024, "r1")
        a.nop(4)
        a.label(label)
        a.cpm_in(1, "g1")
        a.nop(6)
        a.tsts_bit(1, 29, "prs0")
        a.nop(1)
        a.br_abs(label, cc="prs0")
        a.nop(2)

    a.label("fetch")
    a.mov32_r(MB_A0 + 8, 4)
    a.mov32_d(STRIDE >> 10, 15)         # (16 bits are multiplied)
    a.nop(5)
    a.ldw(4, 3, post_inc=True)
    a.ldw(4, 4, post_inc=True)
    a.mpy(14, False, 15, False, 15)
    a.nop(6)
    a.shift(15, 10, 15)
    a.nop(5)
    a.add(0, 15, 0)
    a.add(3, 15, 3)
    a.nop(5)
    a.sub(3, 0, 5)                      # what there is before the ring's end
    a.sub(3, 4, 4)                      # its beginning
    a.nop(5)
    a.sub(5, 2, 5)
    a.nop(5)
    a.shift(5, -31, 6)
    a.nop(5)
    a.band(5, 6)                        # less what is behind the end, or 0
    a.nop(5)
    a.add(2, 6, 2)
    a.nop(5)
    a.label("fetch_part")
    wait("fetch_wait")
    a.mov32_d(0x1C000000, 7)
    a.nop(5)
    a.bor(2, 7)
    a.nop(4)
    for reg, cpm in ((0, 0x01C), (1, 0x020), (7, 0x024)):
        a.mov_d_to_r(9, reg)
        a.mov12_r(cpm, "r1")
        a.nop(2)
        a.cpm_out("g1", 1)
    a.nop(12)                           # until it says that it is at work
    a.cmp_eq_zero(6, pr=0)
    a.nop(3)
    a.br("fetch_on", cc="pr0")
    a.nop(4)
    a.mov_a_to_a(0, 4)
    a.add(1, 2, 1)
    a.mov32_d(0, 5)
    a.nop(5)
    a.sub(5, 6, 2)
    a.mov_a_to_a(6, 5)
    a.nop(5)
    jump(a, "fetch_part")
    a.label("fetch_on")
    a.ret()
    a.nop(2)
    a.label("dma_wait")
    wait("dma_wait_end")
    a.ret()
    a.nop(2)


def emit_measure(a: ca.CevaAsm) -> None:
    """fpvos_comb_measure() of samples one after the other. Antenna 0's are the even words."""
    n = TAKEN * 8 // 64
    emit_fetch(a, n * 64, MB_A0)
    a.mov32_r(WINDOW, 0)
    a.mov32_r(WINDOW, 2)
    a.vxor("vo2", "vo2", "vo2")
    a.vxor("vo3", "vo3", "vo3")
    a.vmovi(16, 0)
    a.vmovi(-16, 1)
    a.nop(2)

    # The samples' own sums, and their highest bit
    def add() -> None:
        a.vxor("vi0", "vi0", "vi2")
        a.nop(2)
        a.vadd16("vi0", "vi2", "vi2")
        a.nop(2)

    def by_antenna(cells: list[int]) -> None:
        """The two sums in vo0, vo1 (low, high halves) of the even and the odd words, to four cells: low 0, high 0, low 1, high 1"""
        a.call_label("sub_by_antenna")
        a.nop(2)
        for i, cell in enumerate(cells):
            if cell:
                store(a, 4 + i, cell)

    sums(a, "measure_sums", [WINDOW], add, n)
    by_antenna([COV + 4 * i for i in (5, 6, 7, 8)])
    with highest_called():
        base.emit_highest(a, "measure_top", WINDOW, n, 1024, 0, SUMS)
    a.add_imm(7, 3, 7)
    a.nop(5)
    store(a, 7, COV)
    a.mov_a_to_a(0, 7)
    a.nop(5)
    a.vmova_a0_vc0()
    a.nop(3)

    def up() -> None:
        a.vshiftw("vi0", 0, "vi2", logical=True)
        a.nop(3)

    base.rows(a, "measure_up", [WINDOW], WINDOW, up, n)

    def power() -> None:
        a.vmpyxp_conj("vi0", "vi0", "vi2")
        a.nop(4)

    def cross() -> None:
        a.vmpyxp_conj("vi0", "vi1", "vi2")
        a.nop(4)

    sums(a, "measure_power", [WINDOW], power, n)
    by_antenna([COV + 4, 0, COV + 8, 0])
    sums(a, "measure_cross", [WINDOW, WINDOW + 4], cross, n)
    by_antenna([COV + 12, COV + 16, 0, 0])


def sums(a: ca.CevaAsm, label: str, src: list[int], body, n: int) -> None:
    """base.emit_sums(), with what comes after the rows as a call: it is the same in seven places."""
    a.vmovi(16, 0)
    a.vmovi(-16, 1)
    a.vxor("vo0", "vo0", "vo0")
    a.vxor("vo1", "vo1", "vo1")
    a.nop(2)

    def add() -> None:
        body()
        a.vshift("vi2", 0, "vi6")
        a.vshift("vi2", 1, "vi7")
        a.nop(2)
        a.vshift("vi6", 1, "vi6")
        a.vadd32("vo1", "vi7", "vo1")
        a.nop(2)
        a.vadd32("vo0", "vi6", "vo0")
        a.nop(2)

    for i, at in enumerate(src):
        a.mov32_r(at, i)
    a.nop(2)
    base.rows_at(a, label, len(src), add, n, store=False)
    a.call_label("sub_sums_of")
    a.nop(2)


def divide(a: ca.CevaAsm, n: int) -> None:
    """a6 = n / a4, which is above n >> 15"""
    a.mov32_d(n >> 15, 5)
    a.mov32_d((n & 0x7FFF) << 17, 10)
    a.nop(5)
    a.call_label("sub_divide")
    a.nop(2)


@contextlib.contextmanager
def highest_called():
    """base.emit_highest_of() as a call of the one there is here"""
    keep = base.emit_highest_of

    def call(a: ca.CevaAsm, top: int, downs: int, tmp: int = SUMS) -> None:
        assert (top, downs, tmp) == (1024, 0, SUMS)
        a.call_label("sub_highest_of")
        a.nop(2)

    base.emit_highest_of = call
    try:
        yield
    finally:
        base.emit_highest_of = keep


def emit_subs_measure(a: ca.CevaAsm) -> None:
    """sub_by_antenna: the two sums in vo0, vo1 (low, high halves) of the even and the odd words, to a4 .. a7: low 0, high 0, low 1,
    high 1. sub_highest_of: base.emit_highest_of()."""
    a.label("sub_highest_of")
    base.emit_highest_of(a, 1024, 0, SUMS)
    a.ret()
    a.nop(2)
    a.label("sub_sums_of")              # a4, a5: the sums of the low and of the high halves in vo0, vo1
    a.mov32_r(SUMS, 3)
    a.nop(3)
    a.vstdw("vo0", 3, mode="s0")
    a.vstdw("vo1", 3, mode="s0")
    a.nop(2)
    a.mov32_r(SUMS, 3)
    a.mov32_d(0, 4)
    a.mov32_d(0, 5)
    a.nop(5)
    for d in (4, 5):
        repeat(a, 16, f"sub_sums_of_end{d}")
        a.ldw(3, 2, post_inc=True)
        a.nop(4)
        a.add(d, 2, d)
        a.nop(3)
        a.label(f"sub_sums_of_end{d}")
        a.nop(1)
        a.nop(2)
    a.ret()
    a.nop(2)
    a.label("sub_divide")               # wk.emit_divide(): a6 = a number / a4; a5 = its highest bits, a10 its last 15, at the top. Uses a1 and a7 to a9
    a.mov32_d(0, 6)
    repeat(a, 15, "sub_divide_end")
    a.shift(10, -31, 9, logical=True)
    a.add(5, 5, 5)
    a.add(6, 6, 6)
    a.nop(5)
    a.add(5, 9, 5)
    a.add(10, 10, 10)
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
    a.nop(4)
    a.label("sub_divide_end")
    a.nop(1)
    a.nop(2)
    a.ret()
    a.nop(2)
    a.label("sub_by_antenna")
    if True:
        a.mov32_r(SUMS, 3)
        a.mov32_r(64, "s0")
        a.nop(3)
        a.vstdw("vo0", 3, mode="s0")
        a.vstdw("vo1", 3, mode="s0")
        a.nop(2)
        a.mov32_r(SUMS, 3)
        for d in range(4, 8):
            a.mov32_d(0, d)
        a.nop(5)
        for half in (0, 1):
            repeat(a, 8, f"sub_by_antenna_end{half}")
            for d in (4, 6):
                a.ldw(3, 2, post_inc=True)
                a.nop(4)
                a.add(d + half, 2, d + half)
            a.nop(3)
            a.label(f"sub_by_antenna_end{half}")
            a.nop(1)
            a.nop(2)
    a.ret()
    a.nop(2)


def emit_measure4(a: ca.CevaAsm) -> None:
    """The same of four antennas, each in its own ring: what fpvos_comb_read_n(, 4,) reads, to COV4. The 5 MHz program's parts
    (emit_subs_measure4()), on TAKEN samples one after the other."""
    const(a, 0, LANE)
    a.label("measure4_lane")
    load(a, LANE, 6)
    a.mov32_d(QSTEP, 14)
    a.nop(5)
    a.mpy(6, False, 14, False, 15)
    a.mov32_d(WINDOW, 14)
    a.nop(6)
    a.add(15, 14, 15)
    a.nop(5)
    store(a, 15, TO)
    emit_fetch(a, QUARTER + LATE, MB_A0, LANE, None)
    next_lane(a, "measure4_lane")
    a.vxor("vo0", "vo0", "vo0")
    a.nop(2)
    for ant in range(4):
        lane_pointer(a, 0, WINDOW + ant * QSTEP, ant)
        a.mov32_r(COV4 + 4 * (17 + 2 * ant), 5)
        a.mov32_r(COV4 + 4 * (25 + ant), 6)
        a.nop(3)
        a.call_label("sub_seen_clip_mean1")
        a.nop(2)
    a.vxor("vi5", "vi5", "vi5")
    a.nop(2)
    a.vxor("vo0", "vi5", "vi4")
    a.nop(2)
    a.call_label("sub_highest_of")
    a.nop(2)
    a.add_imm(7, 3, 7)
    a.mov32_r(COV4, 5)
    a.nop(5)
    a.stw(7, 5, post_inc=True)
    a.mov_a_to_a(0, 7)
    a.nop(5)
    a.vmova_a0_vc0()
    a.nop(3)
    for ant in range(4):                # shifted up, and to where the fetched ones begin: there every antenna's are the same samples
        lane_pointer(a, 0, WINDOW + ant * QSTEP, ant)
        a.mov32_r(WINDOW + ant * QSTEP, 1)
        a.nop(3)
        a.call_label("sub_shift_lane")
        a.nop(2)
    a.mov32_r(COV4 + 4, 5)
    a.nop(3)
    for ant in range(4):
        a.mov32_r(WINDOW + ant * QSTEP, 0)
        a.nop(3)
        a.call_label("sub_pow1")
        a.nop(2)
    for i, j in base.COMB4_PAIRS:
        a.mov32_r(WINDOW + i * QSTEP, 0)
        a.mov32_r(WINDOW + j * QSTEP, 1)
        a.nop(3)
        a.call_label("sub_cross1")
        a.nop(2)


def next_lane(a: ca.CevaAsm, again: str) -> None:
    """On to the next antenna, at `again`, if there is one"""
    load(a, LANE, 6)
    a.nop(1)
    a.add_imm(6, 1, 6)
    a.nop(5)
    store(a, 6, LANE)
    a.cmp_eq_imm4(6, 4, pr=0)
    a.nop(3)
    a.br(f"{again}_all", cc="pr0")
    a.nop(4)
    jump(a, again)
    a.label(f"{again}_all")


def lane_pointer(a: ca.CevaAsm, r: int, at: int, lane: int | None = None) -> None:
    """r = at + how far on that antenna's (None: antenna LANE's) samples are"""
    if lane is None:
        load(a, LANE, 6)
        pointer(a, 5, LANES, 6, 4)
        a.ldw(5, 2)
        a.nop(4)
    else:
        load(a, LANES + 4 * lane, 2)
    a.mov32_d(at, 3)
    a.nop(5)
    a.add(2, 3, 2)
    a.nop(5)
    a.mov_d_to_r(r, 2)
    a.nop(4)


def emit_subs_measure4(a: ca.CevaAsm) -> None:
    """The 5 MHz program's parts for it, with this one's memory; and sub_shift_lane: an antenna's vectors from r0 shifted up by vc0, to r1,
    which may be up to a vector before r0."""
    assert base.Q4_BYTES == QUARTER and WINDOW + 4 * QSTEP <= BINS
    keep = base.SUMS
    base.SUMS = SUMS
    try:
        base.emit_sub_seen_clip_mean1(a)
        base.emit_sub_pow1(a)
        base.emit_sub_cross1(a)
    finally:
        base.SUMS = keep
    a.label("sub_shift_lane")
    a.mov32_r(64, "s0")
    repeat(a, base.Q4_VECS // 2, "sub_shift_lane_end")
    a.vlddw(0, "vi0", mode="s0")
    a.pkt(ca.enc_vb_vshiftw("vi0", 0, "vi0", logical=True), ca.enc_vlddw(0, "vi1", mode="s0", unit=1))
    a.pkt(ca.enc_vstdw("vi0", 1, mode="s0"), ca.enc_vb_vshiftw("vi1", 0, "vi1", logical=True))
    a.label("sub_shift_lane_end")
    a.vstdw("vi1", 1, mode="s0")
    a.nop(2)
    a.ret()
    a.nop(2)


def emit_turns4(a: ca.CevaAsm, s: Shape) -> None:
    """With four antennas: TURN has each antenna's factor for every 64 samples, 16 times each, antenna after antenna. The 64 that go
    round within them are used as the bridge gives them."""
    a.mov32_r(64, "s0")
    for part, at in enumerate((D["COARSE"], D["COARSE2"])):
        a.mov32_r(TURNS + 4 * at, 5)
        a.mov32_r(TURN + part * 64 * 64, 2)
        a.nop(3)
        repeat(a, 64, f"turns4_{part}")
        a.ldw(5, 0, post_inc=True)
        a.nop(5)
        a.vmova_a0_vc0()
        a.nop(3)
        a.vfill(0, "vi0")
        a.nop(2)
        a.label(f"turns4_{part}")
        a.vstdw("vi0", 2, mode="s0")
        a.nop(3)


def other_window(a: ca.CevaAsm, lane: int) -> None:
    """TO = where the samples of the antenna in that register go"""
    a.mov32_d(1, 7)
    a.mov32_d(OTHER, 14)
    a.mov32_d(WINDOW, 15)
    a.nop(5)
    a.band(lane, 7)
    a.nop(5)
    a.mpy(7, False, 14, False, 7)
    a.nop(6)
    a.add(7, 15, 7)
    a.nop(5)
    store(a, 7, TO)


def emit_samples4(a: ca.CevaAsm, s: Shape) -> None:
    """Four antennas' windows, one after the other: shifted up, less the offset, times the antenna's factor, added up in SAMPLES; then
    all of it times the 64 that go round. While one is added up the next one comes; the first, or the first two, are on their way before."""
    chunks = s.fft // 64
    assert TURN + 4 * 32 * 64 <= WINDOW and 4 * s.fft + LATE <= OTHER and OTHER + 4 * s.fft + LATE <= SAMPLES - WINDOW

    def one(k: ldpc.Sched) -> None:
        c = k.ld(1)
        for _ in range(4):
            k.st(k.alu("vadd16", k.ld(3), k.mul(k.alu("vsub16", k.shr(k.ld(0), 0, "lshiftw"), "vi7"), c, conj=False)), 2)

    a.mov32_r(SAMPLES, 2)
    a.mov32_r(64, "s0")
    a.vxor("vi0", "vi0", "vi0")
    a.nop(3)
    repeat(a, s.fft // 128, "samples4_none")
    for _ in range(7):
        a.vstdw("vi0", 2, mode="s0")
    a.label("samples4_none")
    a.vstdw("vi0", 2, mode="s0")
    a.nop(2)
    const(a, 0, LANE)
    a.label("samples4_lane")
    a.call_label("dma_wait")
    a.nop(2)
    load(a, GOT, 2)
    load(a, LANE, 3)
    a.cmp_eq_imm4(2, 4, pr=0)
    a.sub(3, 2, 3)
    a.nop(5)
    a.br("samples4_all_come", cc="pr0")
    a.nop(4)
    a.add_imm(3, 1, 3)
    a.nop(5)
    if_negative(a, 3, "samples4_all_come", 7)   # it has to go where the next one is
    other_window(a, 2)
    emit_fetch(a, 4 * s.fft + LATE, IN, GOT, None, wait=False)
    load(a, GOT, 2)
    a.add_imm(2, 1, 2)
    a.nop(5)
    store(a, 2, GOT)
    a.label("samples4_all_come")
    load(a, LANE, 6)
    pointer(a, 5, DC, 6, 4)
    a.ldw(5, 0)
    a.nop(4)
    fill(a, 0, "vi7")
    load(a, LANE, 6)
    other_window(a, 6)
    pointer(a, 5, LANES, 6, 4)
    a.ldw(5, 2)
    load(a, TO, 3)
    a.nop(4)
    a.add(2, 3, 2)
    a.nop(5)
    a.mov_d_to_r(0, 2)
    pointer(a, 1, TURN, 6, 32 * 64)
    load(a, TURNS + 4 * D["TIMES"], 0)
    a.nop(1)
    a.vmova_a0_vc0()
    for r in (2, 3):
        a.mov32_r(SAMPLES, r)
    piped(a, "samples4_turn", chunks, one, wk.free("vi7"), 2)
    next_lane(a, "samples4_lane")
    a.mov32_r(TURNS + 4 * D["FINE"], 3)
    a.mov32_r(64, "s0")
    a.nop(3)
    for i in range(4):
        a.vlddw(3, f"vi{4 + i}", mode="s0")
    a.nop(2)
    for r, at in ((0, SAMPLES), (2, SAMPLES)):
        a.mov32_r(at, r)

    def fine(k: ldpc.Sched) -> None:
        for i in range(4):
            k.st(k.mul(k.ld(0), f"vi{4 + i}", conj=False), 2)

    piped(a, "samples4_fine", chunks, fine, wk.free("vi4", "vi5", "vi6", "vi7"), 2)


def emit_turns(a: ca.CevaAsm, s: Shape) -> None:
    """TURN: for every sample both antennas' factors, from the bridge's few."""
    a.mov32_r(TURNS + 4 * D["FINE"], 0)
    a.mov32_r(SAMPLES, 1)
    a.nop(3)
    repeat(a, 64, "turns_fine")
    a.ldw(0, 2, post_inc=True)
    a.nop(5)
    a.stw(2, 1, post_inc=True)
    a.nop(2)
    a.label("turns_fine")
    a.stw(2, 1, post_inc=True)
    a.nop(2)
    a.mov32_r(EVERY, 3)
    a.mov32_r(64, "s0")
    a.nop(3)
    a.vlddw(3, "vi10", mode="s0")
    a.vlddw(3, "vi11", mode="s0")
    a.mov32_r(TURNS + 4 * D["COARSE"], 5)
    a.mov32_r(TURNS + 4 * D["COARSE"] + 128, 6)
    a.mov32_r(TURN, 2)
    a.nop(3)
    repeat(a, s.fft // 64, "turns_coarse")
    for r, v, mask in ((5, "vi8", "vi10"), (6, "vi9", "vi11")):
        a.ldw(r, 0, post_inc=True)
        a.nop(5)
        a.vmova_a0_vc0()
        a.nop(3)
        a.vfill(0, v)
        a.nop(2)
        a.vand(v, mask, v)
        a.nop(3)
    a.vxor("vi8", "vi9", "vi9")
    a.mov32_r(SAMPLES, 0)
    a.nop(3)
    for k in range(8):
        a.vlddw(0, f"vi{k}", mode="s0")
    a.nop(1)
    for k in range(8):
        a.vmpyxp(f"vi{k}", "vi9", f"vi{k}", conj=False)
    a.nop(4)
    for k in range(8):
        if k == 7:
            a.label("turns_coarse")
        a.vstdw(f"vi{k}", 2, mode="s0")
    a.nop(3)


def emit_samples(a: ca.CevaAsm, s: Shape) -> None:
    """The window's samples shifted up, less the offsets, turned and weighted, both antennas' added up: SAMPLES."""
    halves(a, DC, DC + 4, "vi7")
    load(a, TURNS + 4 * D["TIMES"], 0)
    a.nop(1)
    a.vmova_a0_vc0()
    for r, at in enumerate((WINDOW, TURN, WINDOW)):
        a.mov32_r(at, r)
    piped(a, "samples_turn", s.window // 64, lambda k: k.st(k.mul(k.alu("vsub16", k.shr(k.ld(0), 0, "lshiftw"), "vi7"), k.ld(1), conj=False), 2),
          wk.free("vi7"))
    # A sample's sum is read before its place is written, and the word behind a vector before the next vector's sum goes there
    for r, at in enumerate((WINDOW, WINDOW + 4, WINDOW)):
        a.mov32_r(at, r)
    piped(a, "samples_add", s.window // 64, lambda k: k.st(k.alu("vadd16", k.ld(0), k.ld(1)), 2))
    a.call_label("pick")
    a.nop(2)


def emit_bins(a: ca.CevaAsm, s: Shape) -> None:
    """SAMPLES' bins to BINS"""
    if s.m == 4:
        emit_bend(a)
    # The transform begins at the symbol, in the middle of the window's part of the prefix: what is before that is as the symbol's end
    a.mov32_r(SAMPLES, 0)
    a.mov32_r(SAMPLES + 4 * s.fft, 1)
    a.mov32_r(64, "s0")
    a.nop(3)
    for _ in range(s.fft // 32 * 4 // 64):
        a.vlddw(0, "vi0", mode="s0")
        a.nop(1)
        a.vstdw("vi0", 1, mode="s0")
    a.nop(3)
    for v, cell in ((SAMPLES + s.fft // 32 * 4, FFT_ARG), (BINS, FFT_OUT), (SCRATCH, FFT_SCR)):
        const(a, v, cell)
    fourstep(a, s.spec, s.tables, FFT_ARG, FFT_OUT, FFT_SCR)


def bend(k: ldpc.Sched) -> None:
    """A vector of samples at r0, and again at r1, corrected to r2. vc0: FPVOS_BEND_UP, vc1 = 4, vc2 = -15; vi0 = B, vo1 = the limit, vo2 = A."""
    v = k.ld(0)
    p = k.mul(v, v)
    up = k.shr(p, 0, "lshiftw")
    g = k.mul(k.alu("vand", k.alu("vadd16", k.mul(up, "vi0", conj=False), "vo2"), k.shr(k.alu("vsub16", p, "vo1"), 2)), up, conj=False)
    last = k.ld(1)                      # loaded again where it is wanted: there are not the registers to keep it
    k.need(last, v, 14)
    k.st(k.alu("vadd16", last, k.shr(k.mul(last, g, conj=False), 1, "lshiftw")), 2)


def emit_bend(a: ca.CevaAsm) -> None:
    """fpvos_bend.h on the 2,048 words at SAMPLES: of symbols 3 and 4 the sizes; then the correction."""
    cell = lambda name, i=0: BEND + 4 * (W[name] + i)

    def unless(bit: str, label: str) -> None:
        load(a, cell("HOW"), 0)
        a.mov32_d(W[bit], 1)
        a.nop(5)
        a.band(0, 1)
        a.nop(5)
        if_zero(a, 1, label)

    def shift(name: str) -> None:
        load(a, cell(name), 0)
        a.nop(1)
        a.vmova_a0_vc0()

    def into(regs: tuple[int, int], cells: int) -> None:
        a.call_label("sub_sums_of")
        a.nop(2)
        for r, i in zip(regs, (0, 4)):
            store(a, r, cells + i)

    # ---- symbols 3 and 4
    load(a, SYM, 2)
    a.sub_imm(2, 3, 2)
    a.nop(5)
    if_zero(a, 2, "bend_size")
    a.sub_imm(2, 1, 3)
    a.nop(5)
    if_zero(a, 3, "bend_size")
    jump(a, "bend_do")
    a.label("bend_size")
    unless("SIZES", "bend_do")
    shift("UP_SUMS")
    sums4 = [f"vi{8 + i}" for i in range(4)] + [f"vo{i}" for i in range(4)]
    for v in sums4:
        a.vxor(v, v, v)
    a.nop(2)
    a.mov32_r(SAMPLES, 0)
    a.mov32_r(64, "s0")
    repeat(a, 32, "bend_size_end")
    for i in range(4):
        a.vlddw(0, f"vi{i}", mode="s0")
    a.nop(1)
    for i in range(4):
        a.vmpyxp(f"vi{i}", f"vi{i}", f"vi{i}", conj=True)
    a.nop(1)
    for i in range(4):
        a.vshiftw(f"vi{i}", 0, f"vi{i}", logical=True)
    for i in range(4):
        a.vmpyxp(f"vi{i}", f"vi{i}", f"vi{4 + i}", conj=True)
    for i in range(4):
        a.vadd32(sums4[i], f"vi{i}", sums4[i])
    for i in range(4):
        if i == 3:
            a.label("bend_size_end")
        a.vadd32(sums4[4 + i], f"vi{4 + i}", sums4[4 + i])
    a.nop(2)
    # the four of each: through memory, a vector after the other, sub_sums_of adds two at a time
    for part in range(2):
        for i in range(2):
            if part == 0:
                a.vadd32(sums4[2 * i], sums4[2 * i + 1], f"vi{4 + i}")
            else:
                a.vadd32(sums4[4 + 2 * i], sums4[5 + 2 * i], f"vi{6 + i}")
    a.nop(2)
    a.vadd32("vi4", "vi5", "vo0")
    a.vadd32("vi6", "vi7", "vo1")
    a.nop(2)
    a.call_label("sub_sums_of")
    a.nop(2)
    load(a, SYM, 2)
    a.sub_imm(2, 3, 2)
    a.nop(5)
    a.shift(2, 3, 2)
    a.mov32_d(cell("SIZE"), 3)
    a.nop(5)
    a.add(2, 3, 2)
    a.nop(5)
    a.mov_a_to_sc(2, 1)
    a.nop(4)
    a.stw(4, 1, post_inc=True)
    a.stw(5, 1, post_inc=True)
    a.nop(2)

    # ---- the correction
    a.label("bend_do")
    unless("ON", "bend_done")
    for name, v in (("LIMIT", "vo1"), ("A", "vo2"), ("B", "vi0")):
        load(a, cell(name), 0)
        fill(a, 0, v)
    shift("UP")
    a.vmovi(4, 1)
    a.vmovi(-15, 2)
    for r in range(3):
        a.mov32_r(SAMPLES, r)
    piped(a, "bend_end", 128, bend, wk.free("vi0", "vo1", "vo2"), 4)
    a.label("bend_done")


def emit_still(a: ca.CevaAsm, s: Shape) -> None:
    """ar8030_burst_still() on the row at TONES, which it shifts by SHIFT_BY first; that is 0 then. BORDER has the borders' factor."""
    n, row = s.vecs, s.row

    def ends(to: list[tuple[int, int]]) -> None:
        for r, at in to:
            a.mov32_r(at, r)

    def away(first: int, store_at: int) -> None:
        """r1, r2: the points k tones below and above; r3, r4: k + 1; r<store_at> = the row of k. K4 = 4 k goes on by two."""
        load(a, K4, 2)
        a.mov32_d(POINTS, 3)
        a.mov32_d(AWAY, 7)
        a.nop(5)
        a.shift(2, 5, 8)
        a.sub(3, 2, 4)
        a.add(3, 2, 5)
        a.add_imm(2, 8, 2)
        a.nop(5)
        a.add(7, 8, 7)
        a.sub_imm(4, 4, 6)
        a.add_imm(5, 4, 3)
        a.nop(5)
        store(a, 2, K4)
        for src, r in ((4, 1), (5, 2), (6, 3), (3, 4), (7, store_at)):
            a.mov_a_to_sc(src, r)
        a.nop(4)
        a.mov32_r(first, 0)
        a.nop(2)

    def each(label: str, body) -> None:
        """`body` for k = 1, 3, .. below 2 NEAR"""
        const(a, 4, K4)
        load(a, BEND + 4 * W["NEAR"], 2)
        a.nop(1)
        store(a, 2, NEARS)
        a.label(label)
        body()
        load(a, NEARS, 2)
        a.sub_imm(2, 1, 2)
        a.nop(5)
        store(a, 2, NEARS)
        if_zero(a, 2, f"{label}_done")
        jump(a, label)
        a.label(f"{label}_done")

    load(a, BEND + 4 * W["NEAR"], 2)
    a.nop(1)
    if_zero(a, 2, "still_done")
    load(a, num("RATE"), 2)             # 7: MCS 10
    a.sub_imm(2, SIX, 2)
    a.nop(5)
    if_zero(a, 2, "still")
    load(a, num("RATE"), 2)             # 1 and 2: MCS 6 and 8
    a.sub_imm(2, 1, 2)
    a.nop(5)
    a.shift(2, -1, 2)
    a.nop(5)
    if_zero(a, 2, "still")
    jump(a, "still_done")

    # ---- the tones in the soft values' size
    a.label("still")
    load(a, SHIFT_BY, 0)
    a.nop(1)
    a.vmova_a0_vc0()
    a.shift(0, -31, 3)
    ends([(0, TONES), (2, TONES)])
    a.nop(5)
    if_zero(a, 3, "still_up")
    piped(a, "still_down_end", n, lambda k: k.st(k.shr(k.ld(0), 0), 2))
    jump(a, "still_points")
    a.label("still_up")
    piped(a, "still_up_end", n, lambda k: k.st(k.shr(k.ld(0), 0, "lshiftw"), 2))
    # ---- the points, at one and three times half the border (at MCS 10 one, three, five and seven times a quarter), and what is off, both times 32
    a.label("still_points")
    const(a, 0, SHIFT_BY)
    load(a, BORDER, 0)
    fill(a, 0, "vi11")
    a.vmovi(5, 0)
    a.vmovi(-15, 1)
    a.vmovi(-1, 2)
    a.vmovi(-2, 3)

    def points(k: ldpc.Sched) -> None:
        v = k.ld(0)
        sign, border = k.shr(v, 1), k.mul(k.ld(1), "vi11")
        big = k.alu("vand", border, k.shr(k.alu("vsub16", border, k.alu("vxor", v, sign)), 1))
        p = k.alu("vxor", k.shr(k.alu("vadd16", k.shr(border, 2), big), 0, "lshiftw"), sign)
        k.st(p, 2)
        k.st(k.alu("vsub16", k.shr(v, 0, "lshiftw"), p), 3)

    def points_six(k: ldpc.Sched) -> None:
        v = k.ld(0)
        sign, border = k.shr(v, 1), k.mul(k.ld(1), "vi11")
        over, half = k.alu("vsub16", k.alu("vxor", v, sign), border), k.shr(border, 2)
        up = k.shr(over, 1)
        far = k.alu("vand", half, k.shr(k.alu("vsub16", half, k.alu("vxor", over, up)), 1))
        at = k.alu("vadd16", border, k.alu("vxor", k.alu("vadd16", k.shr(border, 3), far), up))
        p = k.alu("vxor", k.shr(at, 0, "lshiftw"), sign)
        k.st(p, 2)
        k.st(k.alu("vsub16", k.shr(v, 0, "lshiftw"), p), 3)

    load(a, num("RATE"), 2)
    a.sub_imm(2, SIX, 2)
    a.nop(5)
    if_zero(a, 2, "still_six")
    ends([(0, TONES), (1, POWER), (2, POINTS), (3, OFFS)])
    piped(a, "still_points_end", n, points, wk.free("vi11"), 3)
    jump(a, "still_known")
    a.label("still_six")
    ends([(0, TONES), (1, POWER), (2, POINTS), (3, OFFS)])
    piped(a, "still_six_end", n, points_six, wk.free("vi11"), 2)
    a.label("still_known")
    # ---- nothing at both ends, and no parts yet
    a.vxor("vi0", "vi0", "vi0")
    ends([(0, POINTS - 64), (1, POINTS + row), (2, PARTS)])
    a.mov32_r(64, "s0")
    a.nop(3)
    a.vstdw("vi0", 0)
    a.vstdw("vi0", 1)
    repeat(a, n // 6, "still_none_end")
    for _ in range(5):
        a.vstdw("vi0", 2, mode="s0")
    a.label("still_none_end")
    a.vstdw("vi0", 2, mode="s0")
    a.nop(2)
    # ---- the points' size, of every other vector, by lanes
    a.vmovi(-3, 0)
    a.vmovi(-5, 1)
    a.vxor("vi4", "vi4", "vi4")
    ends([(1, POINTS), (2, AWAY)])
    a.mov32_r(128, "s0")
    a.nop(3)
    a.vlddw(1, "vi0", mode="s0")
    a.vlddw(1, "vi1", mode="s0")
    repeat(a, n // 4, "still_size_end")
    a.vmpyxp("vi0", "vi0", "vi0", conj=True)
    a.vmpyxp("vi1", "vi1", "vi1", conj=True)
    a.nop(3)
    a.vshiftw("vi0", 0, "vi2")
    a.vshiftw("vi1", 0, "vi3")
    a.vlddw(1, "vi0", mode="s0")
    a.pkt(ca.enc_vb_alu("vadd16", "vi2", "vi4", "vi4"), ca.enc_vlddw(1, "vi1", mode="s0", unit=0))
    a.nop(2)
    a.label("still_size_end")
    a.vadd16("vi3", "vi4", "vi4")
    a.nop(2)
    a.vshiftw("vi4", 1, "vi4")
    a.mov32_r(64, "s0")
    a.nop(3)
    a.vstdw("vi4", 2, mode="s0")
    a.vstdw("vi4", 2, mode="s0")
    # ---- the parts from k tones below and above, by lanes: what is off times the conjugate points there
    fill_const(a, 0xFFFF, "vi9")
    fill_const(a, 0xFFFF0000, "vi10")
    a.vmovi(-4, 0)

    def seek() -> None:
        away(OFFS, 5)
        a.mov32_r(128, "s0")
        for i in range(4):
            a.vxor(f"vo{i}", f"vo{i}", f"vo{i}")
        for r in range(4):
            a.vlddw(1 + r, f"vi{r}", mode="s0")
        a.vlddw(0, "vi8", mode="s0")
        # Two vectors a pass, one's four products in vi0 to vi3, the other's in vi4 to vi7: the next ones are loaded beside
        beside = [(1, 4), (2, 5), (3, 6), (0, 8), (4, 7)] + 3 * [None] + [(1, 0), (2, 1), (3, 2), (4, 3), (0, 8)] + 3 * [None]
        repeat(a, n // 4, "still_seek_end")
        for i, x in enumerate(beside):
            if i == 15:
                a.label("still_seek_end")
            v = f"vi{i % 8}"
            op = ca.enc_va_vmpyxp("vi8", v, v, conj=True) if i < 8 else ca.enc_vb_alu("vadd16", f"vo{i % 4}", v, f"vo{i % 4}")
            a.pkt(op, *([ca.enc_vlddw(x[0], f"vi{x[1]}", mode="s0", unit=0)] if x else []))
        a.nop(2)
        a.mov32_r(64, "s0")
        for i in (0, 2):
            a.vsub16(f"vo{i}", f"vo{i + 1}", f"vi{4 + i}")
            a.vadd16(f"vo{i}", f"vo{i + 1}", f"vi{5 + i}")
        a.nop(2)
        for i in (4, 6):
            a.vand(f"vi{i}", "vi9", f"vi{i}")
            a.vand(f"vi{i + 1}", "vi10", f"vi{i + 1}")
        a.nop(2)
        for i in (4, 6):
            a.vxor(f"vi{i}", f"vi{i + 1}", f"vi{i}")
        a.nop(2)
        for i in (4, 6):
            a.vshiftw(f"vi{i}", 0, f"vi{i}")
        a.nop(2)
        for i in (4, 4, 6, 6):
            a.vstdw(f"vi{i}", 5, mode="s0")
        a.nop(2)

    each("still_seek", seek)
    # ---- the lanes' sums, in every lane: each row lies twice, so it can be read turned
    rows = 14
    assert rows >= 1 + 2 * max(W["NEAR_20"], W["NEAR_40"]) and AWAY + 128 * rows <= OFFS
    a.mov32_r(128, "s0")
    for turn in (32, 16, 8, 4):
        ends([(0, AWAY), (1, AWAY + turn), (2, AWAY), (3, AWAY + 64)])
        a.nop(2)
        repeat(a, rows // 2, f"still_turn{turn}")
        a.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))
        a.pkt(ca.enc_vb_alu("vadd16", "vi0", "vi1", "vi4"), ca.enc_vlddw(0, "vi2", mode="s0", unit=0), ca.enc_vlddw(1, "vi3", mode="s0", unit=1))
        a.vadd16("vi2", "vi3", "vi5")
        a.nop(2)
        for i, r in ((4, 2), (4, 3), (5, 2)):
            a.vstdw(f"vi{i}", r, mode="s0")
        a.label(f"still_turn{turn}")
        a.vstdw("vi5", 3, mode="s0")
        a.nop(2)
    # ---- by the size
    load(a, AWAY, 4)
    a.mov32_d(1024, 5)
    a.mov32_d(32767, 6)
    a.nop(5)
    a.sub(5, 4, 7)
    a.nop(5)
    if_negative(a, 7, "still_divide", 8)
    jump(a, "still_divided")
    a.label("still_divide")
    divide(a, 1 << 25)
    a.label("still_divided")
    fill(a, 6, "vi9")
    ends([(0, AWAY + 128), (2, AWAY + 128)])
    a.nop(2)
    repeat(a, rows // 2 - 1, "still_by_end")
    a.vlddw(0, "vi0", mode="s0")
    a.vlddw(0, "vi1", mode="s0")
    a.vmpyxp("vi0", "vi9", "vi0", conj=True)
    a.vmpyxp("vi1", "vi9", "vi1", conj=True)
    a.nop(4)
    a.vstdw("vi0", 2, mode="s0")
    a.label("still_by_end")
    a.vstdw("vi1", 2, mode="s0")
    a.nop(2)

    # ---- all parts together, and off
    def part(k: ldpc.Sched) -> None:
        x = k.ld(0)
        for i in range(2):
            x = k.alu("vadd16", x, k.mul(k.ld(1 + 2 * i), f"vi{i}", conj=False))
            x = k.alu("vsub16", x, k.mul(k.ld(2 + 2 * i), f"vi{i}"))
        k.st(x, 5)

    def add() -> None:
        away(PARTS, 5)
        a.mov32_r(128, "s0")
        a.nop(3)
        a.vlddw(5, "vi0", mode="s0")
        a.vlddw(5, "vi1", mode="s0")
        a.mov32_r(PARTS, 5)
        a.nop(2)
        piped(a, "still_add_end", n, part, wk.free("vi0", "vi1"), 4)

    each("still_add", add)
    fill_const(a, 0x00100010, "vi2")
    a.vmovi(-5, 1)
    ends([(0, TONES), (1, PARTS), (2, TONES)])
    piped(a, "still_off_end", n, lambda k: k.st(k.alu("vsub16", k.ld(0), k.shr(k.alu("vadd16", k.ld(1), "vi2"), 1)), 2), wk.free("vi2"))
    a.label("still_done")


def fourstep(a: ca.CevaAsm, spec: kern.FftSpec, tables: kern.FftTableLayout, *cells: int) -> None:
    """The SDK's transform with the first stage halving too"""
    call = a.call_label
    a.call_label = lambda name: call({"sub_r4_stage0_v2_nosc": "sub_r4_stage0_v2_div2", "sub_r4_stage2_v2_div4": "sub_r4_stage2_v2_quarter"}.get(name, name))
    try:
        kern.emit_fourstep_fft_body(a, spec, tables, *cells)
    finally:
        a.call_label = call


def emit_symbol(a: ca.CevaAsm, s: Shape, t: Tables) -> None:
    """The symbol in BINS to its row, and that into the channel or into the planes."""
    vecs, row = s.vecs, s.row

    def shifted(logical: bool) -> None:
        a.mov32_r(TONES, 0)
        a.mov32_r(TONES, 2)
        piped(a, "up" if logical else "down", vecs, lambda k: k.st(k.shr(k.ld(0), 0, "lshiftw" if logical else "vshiftw"), 2))

    def copy() -> None:
        a.vxor("vi3", "vi0", "vi2")
        a.nop(2)

    def times(by: int | None) -> None:
        """The row at r0 times the conjugates of the row at `by` (0: r1 is set), or of vi9 in every place, to r2"""
        if by:
            a.mov32_r(by, 1)
        a.call_label("times_vi9" if by is None else "times_row")
        a.nop(2)

    def product(src: int, by: int | None, dst: int) -> None:
        a.mov32_r(src, 0)
        a.mov32_r(dst, 2)
        times(by)

    a.label("symbol_ready")
    # Four antennas: the next symbol's first has long come, now its second
    load(a, GOT, 2)
    a.nop(1)
    a.sub_imm(2, 1, 2)
    a.nop(5)
    if_zero(a, 2, "second_come")
    jump(a, "second_not")
    a.label("second_come")
    const(a, 2, GOT)
    const(a, 1, LANE)
    const(a, WINDOW + OTHER, TO)
    emit_fetch(a, None, IN, LANE, None, wait=False)
    a.label("second_not")
    # ---- the used tones side by side; symbol 0's highest bit to bit 12, the others alike
    for src, dst in ((BINS + 4 * (s.fft - s.tones // 2), TONES), (BINS + 4, TONES + 2 * s.tones)):
        a.mov32_r(src, 0)
        a.mov32_r(dst, 2)
        a.call_label("copy_side")
        a.nop(2)
    load(a, SYM, 2)
    a.nop(1)
    if_zero(a, 2, "peak")
    jump(a, "shift")
    a.label("peak")
    base.emit_highest(a, "peak_seen", TONES, vecs, 4096, 2, SUMS)
    store(a, 7, num("UP"))
    a.label("shift")
    load(a, num("UP"), 0)
    a.nop(1)
    a.vmova_a0_vc0()
    a.shift(0, -31, 3)
    a.nop(5)
    if_zero(a, 3, "shift_up")
    shifted(False)
    jump(a, "shifted")
    a.label("shift_up")
    shifted(True)
    a.label("shifted")
    load(a, SYM, 2)
    a.sub_imm(2, 3, 3)
    a.nop(5)
    if_negative(a, 3, "header", 4)
    jump(a, "data")

    # ---- header: into step with symbol 0's window
    a.label("header")
    pointer(a, 3, TURNS + 4 * D["LEAD"], 2, 4)
    a.ldw(3, 0)
    a.nop(4)
    fill(a, 0, "vi9")
    load(a, SYM, 2)
    a.nop(1)
    pointer(a, 2, HEADS, 2, HEAD_STEP)
    a.mov32_r(TONES, 0)
    times(None)
    load(a, SYM, 2)
    a.sub_imm(2, 2, 2)
    a.nop(5)
    if_zero(a, 2, "head2")
    jump(a, "symbol_done")

    # The channel by symbol 0 tells the other two's signs, then all three together give it again
    a.label("head2")
    const(a, 0, TRY)
    const(a, 0, CHAN + row)             # (behind its last tone)
    a.label("head_try")
    load(a, SIGNS, 5)
    a.nop(1)
    pointer(a, 1, SYM0, 5, row)
    a.mov32_r(HEADS, 0)
    a.mov32_r(SIGNED, 2)
    times(0)
    a.vxor("vi3", "vi3", "vi3")
    a.nop(2)
    base.rows(a, "sum0", [SIGNED], SUM, copy, vecs)
    a.call_label("smooth")
    a.nop(2)
    for at in (0, 2 * s.tones):         # (with m = 1 half a vector more, which nothing is behind)
        a.mov32_r(CHAN + at, 0)
        a.mov32_r(CHAN0 + at, 2)
        a.call_label("copy_side")
        a.nop(2)
    a.vmovi(16, 0)
    a.vmovi(-31, 1)
    a.nop(3)

    def add_signed() -> None:
        a.vlddw(3, "vi4", mode="s0")
        a.vmpyxp_conj("vi0", "vi1", "vi5")
        a.nop(4)
        a.vshift("vi5", 0, "vi5")
        a.nop(3)
        a.vshift("vi5", 1, "vi5")
        a.nop(3)
        a.vxor("vi0", "vi5", "vi6")
        a.nop(2)
        a.vsub16("vi6", "vi5", "vi6")
        a.nop(2)
        a.vadd16("vi4", "vi6", "vi2")
        a.nop(2)

    for sym in (1, 2):
        a.mov32_r(SUM, 3)
        base.rows(a, f"sum{sym}", [HEADS + sym * HEAD_STEP, CHAN0], SUM, add_signed, vecs)
    a.call_label("smooth")
    a.nop(2)
    for sym in range(3):
        product(HEADS + sym * HEAD_STEP if sym else SIGNED, CHAN, SAID + sym * row)

    def slope() -> None:
        a.vmpyxp_conj("vi1", "vi0", "vi2")
        a.nop(4)

    def power() -> None:
        a.vmpyxp_conj("vi0", "vi0", "vi2")
        a.nop(4)

    def size() -> None:
        a.vshiftw("vi0", 2, "vi1")
        a.nop(3)
        a.vxor("vi0", "vi1", "vi2")
        a.nop(2)
        a.vsub16("vi2", "vi1", "vi2")
        a.nop(2)

    sums(a, "slope", [CHAN, CHAN + 4], slope, vecs)
    store(a, 4, num("SLOPE"))
    store(a, 5, num("SLOPE", 1))
    sums(a, "power", [CHAN], power, vecs)
    store(a, 4, num("POWER"))
    a.vmovi(-15, 2)
    sums(a, "size", [SAID], size, vecs)
    a.add(4, 5, 4)
    a.nop(5)
    store(a, 4, num("ALL"))
    a.vxor("vi3", "vi3", "vi3")
    a.nop(2)
    sums(a, "along", [SAID], copy, vecs)
    store(a, 4, num("ALONG"))

    # Is it that symbol 0? If it is not clear the other one, and then the one that fits better
    load(a, TRY, 6)
    a.nop(1)
    if_zero(a, 6, "try_first")
    a.sub_imm(6, 1, 6)
    a.nop(5)
    if_zero(a, 6, "try_other")
    jump(a, "head_known")
    a.label("try_first")
    load(a, num("ALONG"), 4)
    load(a, num("ALL"), 5)
    a.shift(4, 2, 7)
    a.shift(5, 2, 8)
    a.nop(5)
    a.add(4, 7, 7)
    a.nop(5)
    a.sub(8, 7, 7)                      # below 0: sure
    a.nop(5)
    if_negative(a, 7, "head_known", 8)
    a.shift(4, -11, 4)
    a.shift(5, -11, 5)
    a.nop(5)
    store(a, 4, ALONG1)
    store(a, 5, ALL1)
    a.label("try_signs")
    load(a, SIGNS, 2)
    load(a, TRY, 6)
    a.mov32_d(1, 3)
    a.nop(5)
    a.bxor(3, 2)
    a.add(6, 3, 6)
    a.nop(5)
    store(a, 2, SIGNS)
    store(a, 6, TRY)
    jump(a, "head_try")
    a.label("try_other")
    load(a, num("ALONG"), 4)
    load(a, num("ALL"), 5)
    load(a, ALONG1, 7)
    load(a, ALL1, 8)
    a.shift(4, -11, 4)
    a.shift(5, -11, 5)
    a.nop(5)
    a.mpy(4, False, 8, False, 9)
    a.mpy(7, False, 5, False, 10)
    a.nop(6)
    a.sub(9, 10, 9)
    a.nop(5)
    if_negative(a, 9, "try_signs", 10)
    a.label("head_known")
    load(a, SIGNS, 2)
    a.nop(1)
    store(a, 2, num("SIGNS"))
    emit_rate(a, s, t)
    emit_scale(a, s)
    fill_const(a, 0xFFFF, "vi8")        # each tone's power in both halves
    a.vmovi(16, 1)
    a.nop(2)

    def powers() -> None:
        a.vmpyxp_conj("vi0", "vi0", "vi1")
        a.nop(4)
        a.vand("vi1", "vi8", "vi3")
        a.vshift("vi1", 1, "vi4", logical=True)
        a.nop(3)
        a.vxor("vi3", "vi4", "vi2")
        a.nop(3)

    base.rows(a, "powers", [CHAN], POWER, powers, vecs)
    jump(a, "symbol_done")

    # ---- data: times the channel's conjugate, then times that of the pilots' sum
    a.label("data")
    if s.m == 4:
        emit_follow(a, s)
        a.label("followed")
    product(TONES, CHAN, TONES)
    emit_pilots(a, s)
    # a12, a13 = the sum as it was, a14 = how often it was doubled, a4 = both halves of that
    load(a, SYM, 2)
    a.sub_imm(2, 3, 2)
    a.nop(5)
    store(a, 14, OUT)
    pointer(a, 1, num("SUMS") + 8, 2, 16)
    a.stw(4, 1, post_inc=True)
    a.nop(2)
    load(a, OUT, 11)
    a.nop(1)
    a.stw(11, 1)
    a.nop(2)
    fill(a, 4, "vi9")
    a.mov32_r(TONES, 0)
    a.mov32_r(TONES, 2)
    times(None)
    # a7 = its power, scaled by the header's shift, as a factor up to 1
    a.mpy(12, False, 12, False, 7)
    a.nop(6)
    a.mac(13, False, 13, False, 7)
    a.nop(6)
    load(a, num("SHIFT"), 0)
    a.sub_imm(0, 9, 0)
    a.nop(5)
    a.mov_a_to_a(6, 0)
    a.nop(5)
    fill(a, 7, "vi0")
    a.mov_a_to_a(0, 6)
    a.nop(5)
    a.vmova_a0_vc0()
    a.nop(3)
    a.vshift("vi0", 0, "vi0", logical=True)
    a.mov32_r(SUMS, 3)
    a.nop(5)
    a.vstdw("vi0", 3)
    a.nop(2)
    load(a, SUMS, 7)
    a.shift(7, -15, 8, logical=True)
    a.nop(5)
    if_zero(a, 8, "not_over")
    a.mov32_d(32767, 7)
    a.nop(5)
    a.label("not_over")
    load(a, num("LESS"), 5)
    a.mov32_d(LIMIT, 6)
    a.nop(5)
    a.mpy(7, False, 5, False, 8)        # the borders' factor
    a.mpy(7, False, 6, False, 9)        # the limit
    a.nop(6)
    a.shift(8, -15, 8)
    a.shift(9, -15, 9)
    a.mov32_d(0, 5)
    a.mov32_d(0xFFFF, 6)
    a.nop(5)
    a.sub(5, 9, 9)
    a.nop(5)
    a.band(9, 6)
    a.shift(9, 16, 9)
    a.nop(5)
    a.bor(6, 9)
    a.nop(5)
    store(a, 8, BORDER)
    store(a, 9, LIMITS)
    load(a, SYM, 2)
    a.sub_imm(2, 3, 2)
    a.nop(5)
    pointer(a, 0, num("SUMS") + 12, 2, 16)
    a.ldw(0, 3)
    load(a, num("SHIFT"), 4)
    a.nop(1)
    a.sub(4, 3, 4)
    a.nop(5)
    store(a, 4, SHIFT_BY)
    if s.m == 4:
        emit_still(a, s)

    # The tones' signs: the I half turns over in even symbols
    load(a, SYM, 2)
    a.sub_imm(2, 3, 2)
    a.mov32_d(23, 6)
    a.nop(5)
    a.sub(6, 2, 6)
    a.shift(2, 31, 7, logical=True)     # (an odd one: as it is)
    a.nop(5)
    a.shift(7, -31, 7)
    a.mov32_d(0xFFFF, 0)
    a.mov32_d(-1, 8)
    a.nop(5)
    a.bxor(8, 7)
    a.nop(5)
    a.band(7, 0)
    a.nop(5)
    fill(a, 0, "vi3")
    for part, (skip, at) in enumerate(((0, 0), (s.tones // 2 + 1, s.tones // 2))):     # no tone in the middle
        pointer(a, 0, SEQ + 4 * skip, 6, 4)
        a.mov32_r(SIGN_ROW + 4 * at, 2)
        a.call_label("xor_side")
        a.nop(2)

    # Values, and how far their sizes are over the border, to the cells of this symbol and of the one six symbols away
    load(a, BORDER, 0)
    fill(a, 0, "vi11")
    load(a, LIMITS, 0)
    fill(a, 0, "vi7")
    load(a, SHIFT_BY, 0)
    a.vmovi(-15, 1)
    a.nop(5)
    a.vmova_a0_vc0()
    a.shift(0, -31, 8)
    a.nop(5)
    for r, at in ((0, TONES), (1, SIGN_ROW), (2, POWER), (3, VALUES), (5, OVERS)):
        a.mov32_r(at, r)
    a.mov32_r(64, "s0")
    a.nop(3)
    if_zero(a, 8, "points_left")
    wk.kernel(a, "right4", vecs // 3, "points_right_end")
    jump(a, "points_done")
    a.label("points_left")
    wk.kernel(a, "left4", vecs // 3, "points_left_end")
    a.label("points_done")
    load(a, num("RATE"), 3)
    a.sub_imm(3, SIX, 3)
    a.nop(5)
    if_zero(a, 3, "points_six")
    jump(a, "points_all")
    a.label("points_six")
    a.vmovi(-1, 2)
    for r, at in ((0, OVERS), (2, POWER), (1, INNERS)):
        a.mov32_r(at, r)
    a.mov32_r(64, "s0")
    a.nop(5)
    wk.kernel(a, "middle", vecs // 3, "points_middle_end")
    a.label("points_all")
    load(a, SYM, 2)
    a.sub_imm(2, 9, 3)                  # below 0: one of the first six of the first half
    a.sub_imm(2, 15, 4)
    a.sub_imm(2, 3, 5)
    a.nop(5)
    a.shift(4, -31, 6)                  # all ones in the first half
    a.mov32_d(12, 7)
    a.nop(5)
    a.mov_a_to_a(8, 7)
    a.sub_imm(5, 12, 5)
    a.nop(5)
    a.band(6, 8)
    a.nop(5)
    a.add(5, 8, 5)                      # a5 = the symbol in its half
    a.add_imm(6, 1, 6)
    a.nop(5)
    store(a, 6, HALF)
    store(a, 5, OUT)
    fill_const(a, 0xFFFF, "vi6")
    fill_const(a, 0xFFFF0000, "vi7")
    a.vmovi(16, 1)
    a.vmovi(-16, 2)
    load(a, num("RATE"), 3)
    a.sub_imm(3, SIX, 3)
    a.nop(5)
    if_zero(a, 3, "six_planes")
    load(a, OUT, 5)
    a.sub_imm(5, 6, 6)
    a.nop(5)
    if_negative(a, 6, "first_six", 7)
    for name, first in (("join", False), ("split", True)):
        if first:
            a.label("first_six")
        for part, src in enumerate((VALUES, OVERS)):
            for q in (0, 1):
                plane = PLANES + (2 * part + q) * 12 * row
                load(a, OUT, 5)
                a.nop(1)
                other = plane + (6 if first else -6) * row
                pointer(a, 1, plane, 5, row)
                pointer(a, 2, other, 5, row)
                if not first:
                    pointer(a, 3, plane, 5, row)
                    pointer(a, 4, other, 5, row)
                a.mov32_r(src, 0)
                a.call_label(f"{name}_{'iq'[q]}")
                a.nop(2)
        jump(a, "symbol_done")

    # MCS 10: a value is there once, the first six symbols' in low halves. What the rows' code has for the other place goes to NOWHERE
    a.label("six_planes")
    load(a, OUT, 5)
    a.sub_imm(5, 6, 6)
    a.nop(5)
    if_negative(a, 6, "six_first", 7)
    for name, first in (("join", False), ("split", True)):
        if first:
            a.label("six_first")
        for i, (src, q) in enumerate(SIX_PLANES):
            load(a, OUT, 5)
            a.nop(1)
            for r in (1,) if first else (2, 4):
                pointer(a, r, PLANES + (6 * i - (0 if first else 6)) * row, 5, row)
            for r in (2,) if first else (1, 3):
                a.mov32_r(NOWHERE, r)
            a.mov32_r(src, 0)
            a.call_label(f"{name}_{'iq'[q]}")
            a.nop(2)
        if not first:
            jump(a, "symbol_done")
    a.label("symbol_done")


def emit_fold(a: ca.CevaAsm) -> None:
    """a4, a5 = the sums of the 16 words at FOLD and of those at FOLD + 64"""
    a.label("fold")
    for r, at in enumerate((FOLD, FOLD + 64)):
        a.mov32_r(at, r)
    for step in (32, 16, 8, 4):
        for r, at in enumerate((FOLD + step, FOLD + 64 + step)):
            a.mov32_r(at, 2 + r)
        a.nop(3)
        for r in range(4):
            a.vlddw(r, f"vi{r}")
        a.nop(1)
        a.vadd32("vi0", "vi2", "vi0")
        a.vadd32("vi1", "vi3", "vi4")
        a.nop(2)
        a.vstdw("vi0", 0)
        a.vstdw("vi4", 1)
        a.nop(2)
    a.ldw(0, 4)
    a.ldw(1, 5)
    a.nop(5)
    a.ret()
    a.nop(2)


def sizes(s: ldpc.Sched, x: int) -> list[int]:
    """How large both halves are, words"""
    g = s.shr(x, 1)
    v = s.alu("vsub16", s.alu("vxor", x, g), g)
    return [s.alu("vand", v, "vi11"), s.shr(v, 2, "lshift")]


def total(s: ldpc.Sched, words: list[int], ptr: int) -> None:
    while len(words) > 1:
        words.append(s.alu("vadd32", words.pop(0), words.pop(0)))
    s.st(words[0], ptr)


def emit_follow(a: ca.CevaAsm, s: Shape) -> None:
    """follow() of ar8030_burst.c: the pilots tell what the channel is by now; CHAN and POWER become that. Vectors are stored at multiples
    of 64 bytes only: the DSP cannot do otherwise, whatever the simulator does."""
    n, vecs = 24 * s.m, 24 * s.m // 16
    vregs = [f"vi{i}" for i in range(12)]

    def pointers(*at: int) -> None:
        for r, x in enumerate(at):
            a.mov32_r(x, r)
            a.nop(1)
        a.mov32_r(64, "s0")
        a.nop(3)

    def symbol_row(r: int) -> None:     # the pilots' signs and places
        load(a, SYM, 2)
        a.sub_imm(2, 3, 2)
        a.nop(5)
        pointer(a, r, PILOTS, 2, 4 * n)

    # ---- the pilots of the symbol and of the channel side by side: pilot l of 16 is read into place l, all else masked out
    symbol_row(0)
    a.ldw(0, 3)
    a.nop(5)
    a.shift(3, -16, 3, logical=True)    # the first one's place
    a.mov32_d(TONES, 4)
    a.mov32_d(CHAN, 5)
    a.nop(5)
    a.add(3, 4, 4)
    a.add(3, 5, 5)
    a.nop(5)
    a.mov_d_to_r(0, 4)
    a.mov_d_to_r(1, 5)
    a.mov32_r(PILOT_X, 3)
    a.mov32_r(PILOT_H, 5)
    a.mov32_r(68, "s1")
    a.nop(1)
    a.mov32_r(0xFFFFFFFC, "s2")
    a.mov32_r(64, "s0")
    a.nop(3)
    for half in range(2):
        if half:                        # no tone in the middle
            a.nop(3)
            for r in (0, 1):
                a.vlddw(r, "vi0", mode="s2")
            a.nop(2)
        repeat(a, n // 32, f"follow_take{half}")
        a.mov32_r(ONE + 15 * 4, 2)
        a.vxor("vo0", "vo0", "vo0")
        a.vxor("vo1", "vo1", "vo1")
        a.nop(1)
        for _ in range(4):
            for i in range(4):
                a.pkt(ca.enc_vlddw(0, f"vi{i}", mode="s1", unit=0), ca.enc_vlddw(1, f"vi{4 + i}", mode="s1", unit=1))
            for i in range(4):
                a.vlddw(2, f"vi{8 + i}", mode="s2")
            for i in range(8):
                a.vand(f"vi{i // 2 + i % 2 * 4}", f"vi{8 + i // 2}", f"vi{i // 2 + i % 2 * 4}")
            for i in range(8):
                a.vxor(f"vo{i % 2}", f"vi{i // 2 + i % 2 * 4}", f"vo{i % 2}")
        for r in (0, 1):                # the next 16 begin at place 0 again: 64 on
            a.vlddw(r, "vi0", mode="s0")
        a.vstdw("vo0", 3, mode="s0")
        a.nop(1)
        a.label(f"follow_take{half}")
        a.vstdw("vo1", 5, mode="s0")
        a.nop(3)

    # ---- their sum along the channel, signs undone
    symbol_row(6)
    pointers(PILOT_X, PILOT_H)
    a.mov32_r(FOLD, 3)
    a.mov32_r(FOLD + 64, 5)
    a.vmovi(16, 1)
    a.vmovi(-31, 2)
    a.vmovi(-16, 3)
    a.nop(3)
    k = ldpc.Sched(wk.REGS)
    low, high = [], []
    signed = lambda k, v, m: k.alu("vsub16", k.alu("vxor", v, m), m)
    mask = lambda k: k.shr(k.shr(k.ld(6), 1, "lshift"), 2, "ashift")
    for _ in range(vecs):
        v = signed(k, k.mul(k.ld(0), k.ld(1)), mask(k))
        low.append(k.shr(k.shr(v, 1, "lshift"), 3, "ashift"))
        high.append(k.shr(v, 3, "ashift"))
    total(k, low, 3)
    total(k, high, 5)
    scheduled(a, k)
    a.call_label("fold")
    a.nop(2)

    # ---- / 16 m, doubled up to 14 bits, and as often what it should be: a4, a5, a3
    load(a, num("DUE"), 3)
    a.shift(4, -4 - s.more, 4)
    a.shift(5, -4 - s.more, 5)
    a.nop(5)
    a.shift(4, -31, 6)
    a.shift(5, -31, 7)
    a.nop(5)
    a.bxor(4, 6)
    a.bxor(5, 7)
    a.nop(5)
    a.bor(7, 6)
    a.mov32_d(8192, 7)
    a.nop(5)
    for _ in range(6):
        a.sub(6, 7, 8)
        a.nop(4)
        a.shift(8, -31, 8)
        for d in (3, 4, 5, 6):
            a.mov_a_to_a(9 + d - 3, d)
        a.nop(4)
        for d in (9, 10, 11, 12):
            a.band(8, d)
        a.nop(4)
        for d in (3, 4, 5, 6):
            a.add(d, 9 + d - 3, d)
        a.nop(4)
    a.shift(3, -1, 3)
    a.mpy(4, False, 4, False, 7)
    a.nop(6)
    a.mac(5, False, 5, False, 7)
    a.nop(6)
    a.shift(7, -13, 7, logical=True)    # a7 = its power
    a.mpy(3, False, 3, False, 8)
    a.mov32_d(32767, 9)
    a.mov32_d(4096, 10)
    a.nop(6)
    a.shift(8, -13, 8)
    a.sub(9, 3, 9)
    a.sub(7, 10, 10)
    a.nop(5)
    a.sub(7, 8, 8)
    a.nop(5)
    a.bor(9, 8)
    a.nop(5)
    a.bor(10, 8)
    a.nop(5)
    if_negative(a, 8, "followed", 9)    # that symbol tells nothing

    # ---- a6 = a3 * 22528 / a7, 15 bits; then the factor
    a.mov32_d(22528, 9)
    a.nop(5)
    a.mpy(3, False, 9, False, 9)
    a.mov32_d(0, 6)
    a.nop(6)
    for i in range(14, -1, -1):
        a.shift(7, i, 10)
        a.add(6, 6, 6)
        a.nop(4)
        a.sub(9, 10, 11)
        a.add_imm(6, 1, 6)
        a.nop(4)
        a.shift(11, -31, 12)            # all ones: too much
        a.nop(4)
        a.band(12, 10)
        a.add(6, 12, 6)
        a.nop(4)
        a.add(11, 10, 9)
        a.nop(4)
    a.mpy(4, False, 6, False, 4)
    a.mpy(5, False, 6, False, 5)
    a.mov32_d(0xFFFF, 7)
    a.nop(6)
    a.shift(4, -13, 4)
    a.shift(5, -13, 5)
    a.nop(5)
    a.shift(5, 16, 5)
    a.band(7, 4)
    a.nop(5)
    a.bor(5, 4)
    a.nop(5)
    fill(a, 4, "vi10")

    # ---- how far the channel is off at the pilots, in units of 4
    fill_const(a, 0xFFFF, "vi11")
    symbol_row(6)
    pointers(PILOT_X, PILOT_H, OFF)
    a.mov32_r(FOLD, 3)
    a.vmovi(1, 0)
    a.nop(2)
    k = ldpc.Sched(vregs[:10] + ["vo0", "vo1", "vo2", "vo3"])
    a.vmovi(16, 1)
    a.vmovi(-31, 2)
    a.vmovi(-2, 3)
    a.nop(3)
    for _ in range(vecs):
        z = k.shr(k.mul(k.ld(0), "vi10"), 0, "lshiftw")
        k.st(k.alu("vsub16", signed(k, z, mask(k)), k.shr(k.ld(1), 3)), 2)
    scheduled(a, k)

    # ---- three more at either end, mirrored; then smoothed over 7, and the sizes before and after
    for i in range(1, 4):
        for to, of in ((-i, i), (n - 1 + i, n - 1 - i)):
            load(a, OFF + 4 * of, 2)
            store(a, 2, OFF + 4 * to)
    for w, v in zip((8192, 6992, 4096, 1200), ("vi7", "vi8", "vi9", "vi10")):
        fill_const(a, w, v)
    pointers(OFF, OFF - 4, OFF + 4, OFF - 8, OFF + 8, OFF - 12, OFF + 12, EVEN)
    repeat(a, vecs // 2, "follow_smooth")
    k = ldpc.Sched([f"vi{i}" for i in range(7)] + ["vo0", "vo1", "vo2", "vo3"])
    k.end = "follow_smooth"
    for _ in range(2):
        x = k.mul(k.ld(0), "vi7")
        for i, w in ((1, "vi8"), (2, "vi9"), (3, "vi10")):
            x = k.alu("vadd16", x, k.mul(k.alu("vadd16", k.ld(2 * i - 1), k.ld(2 * i)), w))
        k.st(x, 7)
    scheduled(a, k)
    a.vmovi(-15, 1)
    a.vmovi(-16, 2)
    pointers(OFF, EVEN)
    a.mov32_r(FOLD, 3)
    a.mov32_r(FOLD + 64, 5)
    a.nop(3)
    k = ldpc.Sched(vregs[:11] + ["vo0", "vo1", "vo2", "vo3"])
    for ptr, to in ((0, 3), (1, 5)):
        total(k, [w for _ in range(vecs) for w in sizes(k, k.ld(ptr))], to)
    scheduled(a, k)
    a.call_label("fold")
    a.nop(2)
    # a0 = the shift: down by 2, none, up by 1
    a.shift(5, 6, 5)
    a.shift(4, 5, 6)
    a.shift(4, 2, 7)
    a.nop(5)
    a.sub(6, 4, 8)                      # 31 times the size before
    a.add(6, 7, 9)                      # 36 times
    a.nop(5)
    a.sub(5, 8, 8)
    a.sub(5, 9, 9)
    a.nop(5)
    a.shift(8, -31, 8)
    a.shift(9, -31, 9)
    a.mov32_d(1, 7)
    a.nop(5)
    a.add(8, 8, 8)
    a.nop(5)
    a.add(7, 8, 7)
    a.nop(5)
    a.add(7, 9, 7)                      # 1, 0 or 1 - 2 - 1
    a.nop(5)
    store(a, 7, G)

    # ---- every 16th tone
    load(a, EVEN + 4 * (n - 1), 2)
    store(a, 2, EVEN + 4 * n)
    load(a, SYM, 2)
    a.sub_imm(2, 3, 2)
    a.mov32_d(43, 3)
    a.nop(5)
    a.mpy(2, False, 3, False, 3)
    a.mov32_d(6, 5)
    a.nop(6)
    a.shift(3, -8, 3)
    a.nop(5)
    a.mpy(3, False, 5, False, 3)
    a.nop(6)
    a.sub(2, 3, 2)                      # the symbol % 6
    a.nop(5)
    store(a, 2, OUT)
    fill_const(a, EVEN, "vi10")
    pointer(a, 0, NODE_TAB, 2, NODE_ROW)
    a.mov32_r(NODE_AT, 2)
    a.mov32_r(64, "s0")
    a.nop(3)
    k = ldpc.Sched(vregs[:10] + ["vo0", "vo1", "vo2", "vo3"])
    for _ in range(7):
        k.st(k.alu("vadd32", k.alu("vand", k.ld(0), "vi11"), "vi10"), 2)
    scheduled(a, k)
    a.mov32_r(NODE_AT, 4)
    a.mov32_r(NODE_A, 5)
    a.mov32_r(NODE_B, 6)
    a.nop(3)
    repeat(a, NODE_ROW // 16, "follow_nodes")
    for i in range(4):
        a.ldw(4, i, post_inc=True)
    a.nop(2)
    for i in range(4):
        a.mov_d_to_r(i, i)
    a.nop(1)
    for i in range(4):
        a.ldw(i, 4 + i, post_inc=True)
    for i in range(4):
        a.ldw(i, 8 + i)
    for i in range(4):
        a.stw(4 + i, 5, post_inc=True)
    a.nop(1)
    for i in range(4):
        if i == 3:
            a.label("follow_nodes")
        a.stw(8 + i, 6, post_inc=True)
    a.nop(3)
    load(a, OUT, 2)
    a.nop(1)
    pointer(a, 2, NODE_TAB, 2, NODE_ROW)
    a.vmovi(-16, 1)
    for r, at in ((0, NODE_A), (1, NODE_B), (3, NODES)):
        a.mov32_r(at, r)
    a.mov32_r(64, "s0")
    a.nop(3)
    k = ldpc.Sched(vregs)
    for _ in range(7):
        x = k.ld(0)
        k.st(k.alu("vadd16", x, k.mul(k.alu("vsub16", k.ld(1), x), k.shr(k.ld(2), 1, "lshift"))), 3)
    scheduled(a, k)

    # ---- a vector of each, and from one to the next in a straight line; the channel, and each tone's power in both halves
    # Eight of them into both halves of a register; four times the same row, turned, is two of them in every place (as "pick" does it)
    a.mov32_r(NODES, 0)
    a.mov32_r(NODES, 1)
    a.mov32_r(BROAD, 2)
    a.mov32_r(32, "s1")
    a.mov32_r(64, "s0")
    repeat(a, (s.vecs + 8) // 8, "follow_broad")
    a.pkt(ca.enc_vlddw(0, "vi0", mode="s1", unit=0, vu=0), ca.enc_vlddw(1, "vi0", mode="s1", unit=1, vu=1))
    for col in range(0, 8, 2):
        for off in (0, 1):
            a.vtransdw("vi0", "vi0", "vi0", "vi0", col, f"vi{4 + col}", f"vi{5 + col}", off)
    for i in range(8):
        if i == 7:
            a.label("follow_broad")
        a.vstdw(f"vi{4 + i}", 2, mode="s0")
    a.nop(3)
    a.mov32_r(RAMP, 0)
    a.nop(3)
    a.vlddw(0, "vi10")
    a.nop(1)
    fill_const(a, 0xFFFF, "vi11")
    load(a, G, 0)
    a.nop(1)
    a.vmova_a0_vc0()
    a.vmovi(16, 1)
    pointers(BROAD, BROAD + 64, CHAN, CHAN)
    a.mov32_r(POWER, 5)
    a.nop(3)
    repeat(a, s.vecs // 3, "follow_chan")
    kernel_chan(a, *HOW["chan"], end="follow_chan")
    a.nop(2)


def scheduled(a: ca.CevaAsm, k: ldpc.Sched, after: int = 4) -> None:
    """A piece of straight-line code, by the shortest of a few tries"""
    best = None
    k.beside = True
    for keep in range(3, 9):
        for seed in range(24):
            try:
                n = k_run(k, None, seed, keep)
            except ldpc.NoRegister:
                continue
            if best is None or n < best[0]:
                best = (n, seed, keep)
    k_run(k, a, *best[1:])
    a.nop(after)


def k_run(k: ldpc.Sched, a: ca.CevaAsm | None, seed: int, keep: int) -> int:
    ops = list(k.ops)                   # run() turns operands round in it
    try:
        return k.run(a or ca.CevaAsm(0), seed, keep)
    finally:
        k.ops = ops


def kernel_chan(a: ca.CevaAsm, *how: int, end: str | None = None) -> int:
    """r0, r1: how far off here and at the next vector; r2, r3: the channel; r5: its power in both halves. vc0 = the shift, vc1 = 16;
    vi10 = the way from one to the next, vi11 = low halves."""
    s = ldpc.Sched(wk.free("vi10", "vi11"))
    s.end = end
    for _ in range(3):
        x = s.ld(0)
        c = s.alu("vadd16", x, s.mul(s.alu("vsub16", s.ld(1), x), "vi10"))
        h = s.alu("vadd16", s.ld(2), s.shr(c, 0))
        s.st(h, 3)
        p = s.mul(h, h)
        s.st(s.alu("vxor", s.alu("vand", p, "vi11"), s.shr(p, 1, "lshift")), 5)
    return s.run(a, *how)


def emit_pilots(a: ca.CevaAsm, s: Shape) -> None:
    """The pilots' sum to its place; a12, a13: / 16 m, a4: that doubled up to 14 bits, a14: how often"""
    load(a, SYM, 2)
    a.sub_imm(2, 3, 2)
    a.nop(5)
    pointer(a, 0, PILOTS, 2, 24 * s.m * 4)
    pointer(a, 1, num("SUMS"), 2, 16)
    a.mov32_d(TONES, 7)
    for d in (2, 3, 4, 5):
        a.mov32_d(0, d)
    a.mov32_d(6 * s.m - 1, 1)
    a.nop(7)
    a.mov_lci0(1)
    a.nop(3)
    a.bkrep("pilots_end")
    for d in (8, 9, 10, 11):
        a.ldw(0, d, post_inc=True)
    a.nop(4)
    for d in (8, 9, 10, 11):
        a.shift(d, -16, d + 4, logical=True)
    a.nop(5)
    for d in (12, 13, 14, 15):
        a.add(7, d, d)
    a.nop(5)
    for i in range(4):
        a.mov_d_to_r(4 + i, 12 + i)
    a.nop(4)
    for i in range(4):
        a.ldw(4 + i, 12 + i)
    a.nop(4)
    for i in range(4):                  # two pairs of sums by turns: a sum is ready after 5
        if i == 2:
            a.nop(3)
        if i == 3:
            a.label("pilots_end")
        re_, im = ((4, 5), (2, 3))[i % 2]
        a.pkt(ca.enc_mac(12 + i, False, 8 + i, False, re_, unit=0), ca.enc_mac(12 + i, True, 8 + i, False, im, unit=1))
    a.nop(6)
    a.add(4, 2, 4)
    a.add(5, 3, 5)
    a.nop(5)
    a.stw(4, 1, post_inc=True)
    a.nop(2)
    a.stw(5, 1, post_inc=True)
    a.shift(4, -4 - s.more, 4)
    a.shift(5, -4 - s.more, 5)
    a.mov32_d(0, 14)
    a.nop(5)
    a.mov_a_to_a(12, 4)
    a.mov_a_to_a(13, 5)
    a.shift(4, -31, 6)
    a.shift(5, -31, 7)
    a.nop(5)
    a.bxor(4, 6)
    a.bxor(5, 7)
    a.nop(5)
    a.bor(7, 6)                         # a6: the bits either has
    a.mov32_d(8192, 7)
    a.nop(5)
    for _ in range(6):
        a.sub(6, 7, 8)
        a.nop(5)
        a.shift(8, -31, 8)
        a.nop(5)
        a.sub(14, 8, 14)
        for d in (4, 5, 6):
            a.mov_a_to_a(9 + d - 4, d)
        a.nop(5)
        for d in (9, 10, 11):
            a.band(8, d)
        a.nop(5)
        for d in (4, 5, 6):
            a.add(d, 9 + d - 4, d)
        a.nop(5)
    a.mov32_d(0xFFFF, 7)
    a.shift(5, 16, 5)
    a.nop(5)
    a.band(7, 4)
    a.nop(5)
    a.bor(5, 4)
    a.nop(5)


def emit_rate(a: ca.CevaAsm, s: Shape, t: Tables) -> None:
    """The rate whose signs the marked tones follow best, by the sum of their sizes. Tones that have the same sign at every rate are summed up first."""
    alike = {}
    for i in range(t.marks):
        alike.setdefault(t.mark[i].positive & t.rates, []).append(t.mark[i].at)
    cells = {signs: SUMS + 0x100 + 4 * i for i, signs in enumerate(alike)}
    for signs, places in alike.items():
        a.mov32_d(0, 4)
        a.nop(5)
        for at in places:
            a.mov32_r(SAID + s.row + 4 * at, 0)
            a.nop(3)
            a.ldw(0, 11)
            a.nop(5)
            a.shift(11, 16, 11)
            a.nop(5)
            a.shift(11, -16, 11)
            a.nop(5)
            a.add(4, 11, 4)
            a.nop(5)
        store(a, 4, cells[signs])
    first = True
    for r in range(8):
        if not t.rates >> r & 1:
            continue
        a.mov32_d(0, 5)
        a.nop(5)
        for signs, cell in cells.items():
            load(a, cell, 11)
            a.nop(1)
            (a.add if signs >> r & 1 else a.sub)(5, 11, 5)
            a.nop(5)
        if first:                       # a6 = the most, a7 = whose
            a.mov_a_to_a(6, 5)
            a.mov32_d(r + 1, 7)
            a.nop(5)
            first = False
            continue
        a.mov32_d(r + 1, 9)
        a.sub(6, 5, 8)
        a.nop(5)
        a.shift(8, -31, 8)              # all ones: this is more
        a.sub(5, 6, 10)
        a.sub(9, 7, 9)
        a.nop(5)
        a.band(8, 10)
        a.band(8, 9)
        a.nop(5)
        a.add(6, 10, 6)
        a.add(7, 9, 7)
        a.nop(5)
    store(a, 7, num("RATE"))


def emit_scale(a: ca.CevaAsm, s: Shape) -> None:
    """The soft values' factor and shift, by the channel's power"""
    load(a, num("POWER"), 3)
    a.nop(1)
    if s.more:
        a.shift(3, -s.more, 3)
        a.nop(5)
    a.shift(3, -4, 4)                   # a4 = the divisor; 191010960 / it, or 1.0
    a.shift(3, -9, 9)
    a.mov32_d(21183, 10)
    a.nop(5)
    a.mpy(9, False, 10, False, 9)
    a.nop(6)
    a.shift(9, -15, 9)                  # what the pilots' sum should be
    a.nop(5)
    store(a, 9, num("DUE"))
    a.mpy(9, False, 9, False, 12)
    a.nop(6)
    a.shift(12, -1, 10)
    a.nop(5)
    a.add(12, 10, 12)
    a.nop(5)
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
    store(a, 11, num("SHIFT"))
    a.mov32_d(5829, 5)
    a.mov32_d(32767, 6)
    a.nop(5)
    a.sub(5, 4, 7)
    a.nop(5)
    if_negative(a, 7, "divide", 8)
    jump(a, "divided")
    a.label("divide")
    divide(a, 191010960)
    a.label("divided")
    load(a, num("RATE"), 3)
    a.sub_imm(3, SIX, 3)
    a.nop(5)
    if_zero(a, 3, "less_six")
    jump(a, "less_known")
    a.label("less_six")                 # 4 / sqrt(42), not 2 / sqrt(10)
    a.mov32_d(31978, 5)
    a.nop(5)
    a.mpy(6, False, 5, False, 6)
    a.nop(6)
    a.shift(6, -15, 6)
    a.nop(5)
    a.label("less_known")
    store(a, 6, num("LESS"))


def gather(a: ca.CevaAsm, to: int) -> None:
    """The 2304 words at the addresses in Pairs.addr to `to`"""
    a.mov32_r(Pairs.addr, 4)
    a.mov32_r(to - 4 * wk.GATHER_LAG, 5)
    a.mov32_d(wk.gather_passes(2304) - 1, 1)
    a.call_label("gather")
    a.nop(8)


def emit_thin(a: ca.CevaAsm, label: str, to: int) -> None:
    """The values of the cells that the thin table at IN names, to `to`"""
    w = Pairs
    load(a, IN, 0)
    a.mov32_d(w.raw, 1)
    a.mov32_d(4 * D["THIN"], 2)
    a.nop(5)
    a.call_label("dma_in")
    a.nop(2)
    load(a, IN, 0)
    a.mov32_d(4 * D["THIN"], 2)
    a.nop(5)
    a.add(0, 2, 0)
    a.nop(5)
    store(a, 0, IN)
    fill_const(a, 0x3FFFC, "vi6")
    fill_const(a, w.planes, "vi7")
    a.vmovi(2, 1)
    a.vmovi(-14, 2)
    a.mov32_r(w.raw, 0)
    a.mov32_r(w.addr, 1)
    a.mov32_r(64, "s0")
    a.nop(5)
    wk.kernel(a, "unpack", D["THIN"] // 16 // 4, f"{label}_unpack")
    gather(a, to)


def column(k: ldpc.Sched) -> None:
    """A column's cells, r0, to their addresses, r1. r3: at EVERY, ones where a bit is in the planes' other half; a8: the next column's such
    place. vc1 = 2, vc2 = -14; vi5 = the way to that half, vi6 = the cells' bits, vi7 = the planes."""
    ones = k.ld(3)
    here = k.alu("vadd32", k.alu("vand", ones, "vi5"), "vi7")
    for _ in range(ldpc.VECS // 2):
        w = k.ld(0)
        for vc in (1, 2):
            k.st(k.alu("vadd32", k.alu("vand", k.shr(w, vc, "lshift"), "vi6"), here), 1)
    k.scalar("sc", lambda: ca.enc_mov_a_to_sc(8, "r3"), after=((ones, 5),), before_end=6)


def swap(k: ldpc.Sched) -> None:
    """32 bits' values, r1 to r2: the halves change places where the cell, r0, has its highest bit. vc0 = -15, vc1 = 16, vc2 = -16; vi6 = low halves."""
    ones = k.shr(k.ld(0), 0)
    low = k.alu("vand", ones, "vi6")
    for mask, there, back in ((low, 2, 1), (k.alu("vxor", ones, low), 1, 2)):
        x = k.ld(1)
        differ = k.alu("vand", k.alu("vxor", x, k.shr(x, there, "lshift")), mask)
        k.st(k.alu("vxor", k.alu("vxor", x, differ), k.shr(differ, back, "lshift")), 2)


def emit_high(a: ca.CevaAsm, s: Shape) -> None:
    """The values of the pair whose table is at IN to Pairs.raw, at MCS 6, 8 and 10"""
    w = Pairs
    cells = NEXT

    def fetch() -> None:                # from a0
        store(a, 0, HAVE)
        a.mov32_d(cells, 1)
        a.mov32_d(4 * D["THIN"], 2)
        a.mov32_d(0, 6)
        a.nop(5)
        a.call_label("fetch_part")
        a.nop(2)

    load(a, IN, 0)
    load(a, HAVE, 2)
    a.nop(1)
    a.sub(0, 2, 2)
    a.nop(5)
    if_zero(a, 2, "high_there")
    fetch()
    a.label("high_there")
    a.call_label("dma_wait")
    a.nop(2)
    load(a, IN, 0)
    a.mov32_d(4 * D["THIN"], 2)
    a.nop(5)
    a.add(0, 2, 0)
    a.nop(5)
    store(a, 0, IN)
    fill_const(a, w.planes, "vi7")
    load(a, num("RATE"), 3)
    a.sub_imm(3, SIX, 3)
    a.nop(5)
    if_zero(a, 3, "high_six")
    fill_const(a, 0x3FFFC, "vi6")
    fill_const(a, 24 * s.row, "vi5")
    jump(a, "high_known")
    a.label("high_six")
    fill_const(a, 0x1FFFC, "vi6")
    fill_const(a, 18 * s.row, "vi5")
    a.label("high_known")
    a.vmovi(2, 1)
    a.vmovi(-14, 2)
    load(a, CODE, 3)
    a.nop(1)
    pointer(a, 5, ODDS, 3, 4 * 24)
    a.ldw(5, 9, post_inc=True)
    a.mov32_r(cells, 0)
    a.mov32_r(w.addr, 1)
    a.nop(3)
    a.mov_d_to_r(3, 9)
    a.mov32_r(64, "s0")
    a.nop(4)
    k = ldpc.Sched(wk.free("vi5", "vi6", "vi7"))
    k.end = "high_column"
    column(k)
    repeat(a, 24, "high_column")
    a.ldw(5, 8, post_inc=True)          # alone: the chip does not stand such a load on LS1 beside a vector operation
    scheduled(a, k, 2)
    gather(a, w.raw)
    load(a, num("RATE"), 3)
    a.sub_imm(3, SIX, 3)
    a.nop(5)
    if_zero(a, 3, "high_swap")
    jump(a, "high_next")
    a.label("high_swap")
    fill_const(a, 0xFFFF, "vi6")
    a.vmovi(-15, 0)
    a.vmovi(16, 1)
    a.vmovi(-16, 2)
    for r, at in ((0, cells), (1, w.raw), (2, w.raw)):
        a.mov32_r(at, r)
    a.nop(5)
    piped(a, "high_swapped", 72, swap, wk.free("vi6"), 4)
    a.label("high_next")                # the next pair's table, behind the last pair the first one's for the next half burst
    load(a, IN, 0)
    load(a, PAIR, 2)
    load(a, COUNT, 3)
    a.mov32_d(4 * D["THIN"], 5)
    a.nop(5)
    a.sub_imm(3, 1, 6)
    a.mpy(3, False, 5, False, 5)
    a.nop(6)
    a.sub(6, 2, 6)
    a.nop(5)
    if_zero(a, 6, "high_first")
    jump(a, "high_go")
    a.label("high_first")
    a.sub(0, 5, 0)
    a.nop(5)
    a.label("high_go")
    fetch()
    jump(a, "gathered")


def emit_pairs(a: ca.CevaAsm, s: Shape) -> None:
    """A few pairs of the half burst in the planes; words_kernel.emit_words() does the same for the other image."""
    w = Pairs
    load(a, MB_A0 + 4, 2)
    a.mov32_d(0xFF, 3)
    a.nop(5)
    a.band(2, 3)
    a.shift(2, -8, 4)
    a.nop(5)
    store(a, 3, PAIR)
    store(a, 4, LEFT)
    load(a, MB_A0, 5)
    load(a, MB_A0 + 8, 6)
    load(a, MB_A0 + 12, 7)
    a.nop(1)
    store(a, 5, IN)
    store(a, 6, OUT)
    store(a, 7, BUDGET)
    for rate, (code, hopeless, most, thin) in RATES.items():
        if not PAIRS_OF(rate, s.m):
            continue
        load(a, num("RATE"), 3)
        a.sub_imm(3, rate, 3)
        a.nop(5)
        if_zero(a, 3, f"is{rate}")
        jump(a, f"not{rate}")
        a.label(f"is{rate}")
        for v, cell in ((code, CODE), (hopeless, HOPELESS), (most, MOST), (PAIRS_OF(rate, s.m), COUNT), (thin, THIN)):
            const(a, v, cell)
        jump(a, "rate_known")
        a.label(f"not{rate}")
    jump(a, "done")
    a.label("rate_known")
    load(a, PAIR, 3)
    a.nop(1)
    if_zero(a, 3, "head_new")
    jump(a, "head_there")
    a.label("head_new")
    a.vxor("vi0", "vi0", "vi0")
    a.mov32_r(HEAD, 1)
    a.mov32_r(64, "s0")
    a.nop(3)
    for _ in range(D["HEAD_WORDS"] // 16):
        a.vstdw("vi0", 1, mode="s0")
    a.nop(3)
    for cell, i in ((num("RATE"), D["H_RATE"]), (HALF, D["H_HALF"]), (COUNT, D["H_PAIRS"])):
        load(a, cell, 3)
        a.nop(1)
        store(a, 3, HEAD + 4 * i)
    a.label("head_there")
    a.vxor("vi0", "vi0", "vi0")
    fill_const(a, ldpc.CAP * 0x10001, "vi1")
    a.mov32_r(w.place.first, 1)
    a.mov32_r(64, "s0")
    a.nop(3)
    for k in range(3 * ldpc.VECS):
        a.vstdw("vi0" if k % 3 == 2 else "vi1", 1, mode="s0")
    a.nop(2)
    fill_const(a, w.planes, "vi7")
    a.mov32_r(w.addr + 9216, 2)
    a.mov32_r(64, "s0")
    a.nop(5)
    a.vstdw("vi7", 2, mode="s0")        # gather() reads on a little
    a.vstdw("vi7", 2, mode="s0")
    a.nop(2)

    a.label("pair")
    load(a, THIN, 3)
    a.nop(1)
    if_zero(a, 3, "thick")
    a.sub_imm(3, 1, 3)
    a.nop(5)
    if_zero(a, 3, "thin_last")
    emit_thin(a, "thin_first", MORE)
    a.label("thin_last")
    emit_thin(a, "thin_second", w.raw)
    load(a, THIN, 3)
    a.nop(1)
    a.sub_imm(3, 1, 3)
    a.nop(5)
    if_zero(a, 3, "gathered")
    a.mov32_r(64, "s0")
    for r, at in ((0, MORE), (1, w.raw), (2, w.raw)):
        a.mov32_r(at, r)
    a.nop(3)
    repeat(a, 144, "both")
    a.vlddw(0, "vi0", mode="s0")
    a.vlddw(1, "vi1", mode="s0")
    a.nop(3)
    a.vadd16("vi0", "vi1", "vi2")
    a.nop(3)
    a.label("both")
    a.vstdw("vi2", 2, mode="s0")
    a.nop(2)
    jump(a, "gathered")
    a.label("thick")
    emit_high(a, s)
    a.label("gathered")
    a.mov32_r(64, "s0")
    a.vxor("vi7", "vi7", "vi7")
    a.mov32_r(w.raw, 0)
    a.mov32_r(w.place.llr, 1)
    load(a, CODE, 3)
    a.nop(1)
    if_zero(a, 3, "r12")
    a.sub_imm(3, 1, 3)
    a.nop(5)
    if_zero(a, 3, "r34")
    jump(a, "r23")
    bases = ldpc.base_matrices()
    for code in CODES:
        matrix, cols, vecs = bases[code], wk.DATA_COLS[code], wk.OUT_VECS[code]
        at = lambda x: f"{code}_{x}"
        a.label(code)
        # A column lies there twice, one copy behind the other
        for name, n in (("data", cols), ("parity", 24 - cols)):     # a data column's bits are inverted (vi7 = 0)
            k = ldpc.Sched(wk.free("vi7"))
            k.end = at(name)
            column = [k.ld(0) for _ in range(ldpc.VECS)]
            if name == "data":
                column = [k.alu("vsub16", "vi7", v) for v in column]
            for v in 2 * column:
                k.st(v, 1)
            repeat(a, n, at(name))
            scheduled(a, k, 2)
        const(a, 0, TRIES)

        a.label(at("again"))
        a.call_label(at("check"))
        a.nop(3)
        store(a, 0, FAILS)
        if_zero(a, 0, at("decoded"))
        load(a, TRIES, 3)
        a.nop(1)
        if_zero(a, 3, at("first"))
        load(a, MOST, 4)
        a.nop(1)
        a.sub(3, 4, 4)
        a.nop(5)
        if_zero(a, 4, at("decoded"))
        jump(a, at("more"))
        a.label(at("first"))            # both hopeless, or nothing said yet
        load(a, FAILS, 5)
        a.mov32_d(0xFFFF, 6)
        load(a, HOPELESS, 7)
        a.nop(5)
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
        repeat(a, 88 // 4, at("silent"))
        for _ in range(4 * ldpc.VECS - 1):
            a.vstdw("vi0", 1, mode="s0")
        a.label(at("silent"))
        a.vstdw("vi0", 1, mode="s0")
        a.nop(2)
        a.label(at("more"))
        load(a, BUDGET, 5)
        a.nop(1)
        if_zero(a, 5, at("decoded"))
        a.sub_imm(5, 1, 5)
        a.nop(5)
        store(a, 5, BUDGET)
        load(a, TRIES, 3)
        a.add_imm(3, 1, 3)
        a.nop(5)
        store(a, 3, TRIES)
        a.mov32_r(s.passes[code], 6)
        a.mov32_d(len(matrix), ldpc.A_ROWS)
        a.vmovi(-ldpc.LESS[code], 1)
        a.nop(4)
        a.call_label("pass")
        a.nop(3)
        jump(a, at("again"))

        a.label(at("decoded"))
        a.mov32_r(w.result, 1)
        a.nop(3)
        wk.emit_pack(a, code, matrix, w.place)
        a.mov32_d(vecs * 64, 2)
        a.nop(5)
        jump(a, "packed")

    a.label("packed")                   # a2 = the bits' bytes
    a.call_label("dma_wait")            # for the next table
    a.nop(2)
    load(a, OUT, 1)
    a.nop(1)
    a.add(1, 2, 3)
    a.nop(5)
    store(a, 3, OUT)
    a.mov32_d(w.result, 0)
    a.nop(5)
    a.call_label("dma_out")
    a.nop(2)
    load(a, FAILS, 3)
    load(a, TRIES, 5)
    a.nop(1)
    a.shift(5, 12, 5)
    a.nop(5)
    a.bor(5, 3)
    load(a, PAIR, 2)
    a.nop(1)
    pointer(a, 1, HEAD + 4 * D["H_FAILS"], 2, 4)
    a.nop(2)
    a.stw(3, 1)
    a.nop(2)
    load(a, PAIR, 2)
    load(a, LEFT, 3)
    a.add_imm(2, 1, 2)
    a.sub_imm(3, 1, 3)
    a.nop(5)
    store(a, 2, PAIR)
    store(a, 3, LEFT)
    if_zero(a, 3, "pairs_done")
    jump(a, "pair")
    a.label("pairs_done")
    load(a, MB_A0 + 16, 1)
    a.nop(1)
    if_zero(a, 1, "done")
    a.mov32_d(NUM, 0)
    a.mov32_d(D["BITS_AT"], 2)
    a.nop(5)
    a.call_label("dma_out")
    a.nop(2)


D["BITS_AT"] = 4 * (D["NUM_WORDS"] + D["HEAD_WORDS"])
MARKS = {1: 12, 2: 27, 4: 56}


def build(m: int, lib: ctypes.CDLL, first: bytes) -> tuple[bytes, bytes, ca.CevaAsm, list[int], list[int], Shape, Tables]:
    """`first`: the 5 MHz program's image"""
    s, t = Shape(m), Tables()
    assert lib.ar8030_burst_tables_make(ctypes.byref(t), m) == 0 and t.symbol == s.symbol and t.marks == MARKS[m]
    boot, boot_words = kern.build_clean_bootstrap(boot_addr=BOOT_BASE, stage_addr=STAGE_BASE, entry_pmem=base.BOOT_BASE)
    # The constants come first: so their places in the image do not depend on the code
    data = [(2, at, x) for at, x in constants(s, t)]
    a = ca.CevaAsm(PMEM_BASE)
    a.sp_init_dmem()
    a.vec_init(enable_stride=True, include_modg=True)
    a.vlbf(1, "vps0")
    a.vlbf(3, "vmsn0")
    a.nop(3)
    fetch_constants(a, dsp_container.pack_container(data), STAGE_BASE)
    for cell in (MB_OP, MB_JOBS, SIGNS, HAVE):
        const(a, 0, cell)
    const(a, MAGIC, MB_MAGIC)

    a.label("idle")
    a.mov32_r(MB_OP, 4)
    a.nop(2)
    a.ldw(4, 1)
    a.nop(4)
    a.cmp_eq_zero(1, pr=0)
    for op in (OP_MEASURE, OP_SYMBOLS, OP_PAIRS):
        a.cmp_eq_imm4(1, op, pr=op)
    a.nop(2)
    a.br("idle", cc="pr0")
    a.nop(1)
    for op, name in ((OP_MEASURE, "op_measure"), (OP_SYMBOLS, "op_symbols"), (OP_PAIRS, "op_pairs")):
        a.br(name, cc=f"pr{op}")
        a.nop(1)
    a.cmp_eq_imm4(1, OP_REPLY, pr=0)
    a.nop(3)
    a.br("op_reply", cc="pr0")
    a.nop(1)
    a.cmp_eq_imm4(1, OP_OTHER, pr=0)
    a.nop(3)
    a.br("op_other", cc="pr0")
    a.nop(1)
    jump(a, "done")

    a.label("op_other")
    fetch_constants(a, first, base.STAGE_BASE)
    a.labels["first"] = base.ENTRY
    jump(a, "first")

    a.label("op_reply")
    base.emit_reply(a, s.tables)
    jump(a, "done")
    a.label("op_measure")
    load(a, QUAD, 0)
    a.nop(1)
    if_zero(a, 0, "measure_two")
    emit_measure4(a)
    jump(a, "done")
    a.label("measure_two")
    emit_measure(a)
    jump(a, "done")
    a.label("op_pairs")
    emit_pairs(a, s)
    jump(a, "done")

    a.label("op_symbols")
    load(a, MB_A0, 0)
    load(a, MB_A0 + 4, 2)
    a.mov32_d(0xFF, 3)
    a.nop(5)
    a.mov_a_to_a(5, 2)
    a.shift(2, -8, 4)
    a.nop(5)
    a.band(3, 4)
    a.band(2, 3)
    a.shift(5, -16, 6)
    a.nop(5)
    store(a, 0, IN)
    store(a, 3, SYM)
    store(a, 4, LEFT)
    store(a, 6, KEEP)
    const(a, 1, FIRST)
    assert 4 * s.fft <= STASH_STEP and STASH + 12 * STASH_STEP <= RING

    def stash(r: int) -> None:
        """a<r> = where this symbol's samples are kept"""
        load(a, SYM, 6)
        a.mov32_d(STASH - 15 * STASH_STEP, 7)
        a.nop(4)
        a.shift(6, 13, 6)
        a.nop(5)
        a.add(6, 7, r)
        a.nop(5)

    def kept(is_: int, label: str) -> None:
        load(a, KEEP, 6)
        a.nop(1)
        a.cmp_eq_imm4(6, is_, pr=0)
        a.nop(3)
        a.br(label, cc="pr0")
        a.nop(4)

    def way(step: int, nbytes: int, got: int) -> None:
        for v, cell in ((step, STEP), (nbytes, BYTES), (got, FIRST_GOT)):
            const(a, v, cell)

    load(a, QUAD, 0)
    a.nop(1)
    if_zero(a, 0, "way_two")
    kept(2, "way_kept")
    way(4 * s.symbol, 4 * s.fft + LATE, 1)
    jump(a, "window_next")
    a.label("way_kept")
    stash(0)
    store(a, 0, IN)
    way(STASH_STEP, 4 * s.fft, 4)
    jump(a, "window_next")
    a.label("way_two")
    way(8 * s.symbol, s.window, 4)

    a.label("window_next")              # the samples at IN are on their way: the job's first, or the next symbol's while this one is at work
    emit_fetch(a, None, IN, wait=False)
    load(a, FIRST_GOT, 2)
    a.nop(1)
    store(a, 2, GOT)
    load(a, FIRST, 2)
    a.nop(1)
    if_zero(a, 2, "window_on")
    const(a, 0, FIRST)
    load(a, SYM, 3)
    a.nop(1)
    if_zero(a, 3, "burst_new")
    jump(a, "symbol_next")
    a.label("burst_new")
    load(a, QUAD, 0)
    a.nop(1)
    if_zero(a, 0, "burst_new2")
    emit_turns4(a, s)
    jump(a, "symbol_next")
    a.label("burst_new2")
    emit_turns(a, s)

    a.label("symbol_next")
    load(a, QUAD, 0)
    a.nop(1)
    if_zero(a, 0, "samples_two")
    kept(2, "samples_kept")
    emit_samples4(a, s)
    kept(1, "samples_keep")
    jump(a, "samples_over")
    a.label("samples_keep")
    stash(1)
    a.mov32_d(SAMPLES, 0)
    a.mov32_d(4 * s.fft, 2)
    a.nop(5)
    a.call_label("dma_out")
    a.nop(2)
    jump(a, "samples_over")
    a.label("samples_kept")
    a.call_label("dma_wait")
    a.nop(2)
    for r, at in ((0, WINDOW), (2, SAMPLES)):
        a.mov32_r(at, r)
    piped(a, "samples_kept_end", s.fft // 16, lambda k: k.st(k.ld(0), 2))
    jump(a, "samples_over")
    a.label("samples_two")
    a.call_label("dma_wait")
    a.nop(2)
    emit_samples(a, s)

    a.label("samples_over")             # WINDOW is free
    load(a, IN, 0)                      # on to the next one; the ring goes round
    load(a, STEP, 1)
    load(a, MB_A0 + 8, 3)
    load(a, MB_A0 + 12, 5)
    a.nop(5)
    a.add(0, 1, 0)
    a.nop(5)
    a.sub(0, 3, 6)
    a.nop(5)
    a.shift(6, -31, 6)                  # all ones: not at its end yet
    a.nop(5)
    a.band(5, 6)
    a.sub(0, 5, 0)
    a.nop(5)
    a.add(0, 6, 0)
    a.nop(5)
    store(a, 0, IN)
    const(a, 0, GOT)
    load(a, LEFT, 3)
    a.sub_imm(3, 1, 3)
    a.nop(5)
    store(a, 3, LEFT)
    if_zero(a, 3, "window_on")          # no more: no DMA may be at work when a job is done
    jump(a, "window_next")
    a.label("window_on")
    kept(1, "symbol_on")
    a.label("samples_have")
    emit_bins(a, s)
    emit_symbol(a, s, t)
    a.label("symbol_on")
    load(a, SYM, 2)
    load(a, LEFT, 3)
    a.add_imm(2, 1, 2)
    a.nop(5)
    store(a, 2, SYM)
    if_zero(a, 3, "done")
    jump(a, "symbol_next")

    a.label("done")
    load(a, MB_JOBS, 1)
    a.add_imm(1, 1, 1)
    a.nop(5)
    store(a, 1, MB_JOBS)
    a.mov32_d(0, 0)
    a.nop(5)
    store(a, 0, MB_OP)
    jump(a, "idle")

    if m == 4:
        emit_fold(a)
    emit_sub_rows(a, s)
    emit_sub_smooth(a, s)
    emit_subs_measure(a)
    emit_subs_measure4(a)
    emit_subs_fetch(a)
    wk.emit_sub_gather(a, "gather", PLANES)
    kern.emit_sub_ddma(a, is_out=False, label="dma_in")
    kern.emit_sub_ddma(a, is_out=True, label="dma_out")
    base.emit_sub_pick_even(a, "pick", WINDOW, SAMPLES, s.window)
    base.emit_sub_turn(a, "reply_turn", base.REPLY_SYM, base.SYMBOL)
    kern.emit_sub_transpose_vtrans(a)
    kern.emit_sub_bitrev_stage0(a, 1, "sub_stage0_v1")
    for v in (1, 2, 4) if m == 4 else (1, 2):
        for div2 in (False, True):
            kern.emit_sub_fft_stage(a, v, div2, f"sub_stage_v{v}_{'div2' if div2 else 'nosc'}")
    if m == 4:
        kern.emit_sub_bitrev_stage0(a, 4, "sub_stage0_v4")
    kern.emit_sub_twiddle_mul(a)
    kern.emit_sub_stage_tw2d_v2(a)
    kern.emit_sub_r4_stage0_v2(a, True, "sub_r4_stage0_v2_div2")
    kern.emit_sub_r4_stage2_v2(a, False, "sub_r4_stage2_v2_div2")
    kern.emit_sub_r4_stage2_v2(a, False, "sub_r4_stage2_v2_div4")      # /2: see base.FFT512
    kern.emit_sub_r4_stage2_v2(a, True, "sub_r4_stage2_v2_quarter")
    for code, matrix in ldpc.base_matrices().items():
        if code in CODES:
            ldpc.emit_check(a, f"{code}_check", matrix, Pairs.place)
    ldpc.emit_pass(a, "pass", Pairs.place)
    # A body of two vector stores (8 bytes) went round once only on the goggles (2026-12-25); the simulator does not know that
    assert all(a.labels[label] - at >= 16 for label, at in a.loops), [x for x in a.loops if a.labels[x[0]] - x[1] < 16]
    code, words = a.finalize(align_bytes=32)
    assert PMEM_BASE + len(code) <= 0x40000
    parts = [(1, PMEM_BASE + o, code[o:o + 4096]) for o in range(0, len(code), 4096)]
    return boot, dsp_container.pack_container(data + parts), a, words, boot_words, s, t


# ---- the check
class State(ctypes.Structure):
    """ar8030_burst_state"""
    _fields_ = [("head", ctypes.c_uint32 * 1728 * 3), ("said", ctypes.c_uint32 * 1728 * 3), ("h", ctypes.c_uint32 * 1728), ("power", ctypes.c_int16 * 1728),
                ("soft", ctypes.c_int16 * 1728 * 12 * 6), ("num", ctypes.c_int32 * D["NUM_WORDS"]), ("signs", ctypes.c_int), ("follow", ctypes.c_int), ("near", ctypes.c_int)]


# m, MCS, which symbol 0, SNR, how loud, antenna 1's share, the passes there are for a half burst
CASES = ((4, 3, 1, 7.0, 300.0, 0.5, 48), (4, 5, 0, 11.0, 60.0, 0.4, 48), (4, 0, 0, 4.0, 300.0, 0.0, 24), (4, -1, 1, 1.0, 300.0, 0.5, 24), (2, 3, 0, 7.0, 200.0, 0.4, 24),
         (2, 5, 1, 11.0, 500.0, 0.0, 24), (2, 0, 1, 4.0, 300.0, 0.4, 12), (2, -1, 0, 1.0, 300.0, 0.4, 12), (1, 3, 0, 10.0, 300.0, 0.0, 12), (1, 5, 1, 14.0, 90.0, 0.5, 12),
         (4, 6, 0, 13.0, 300.0, 0.5, 96), (4, 8, 1, 16.5, 60.0, 0.4, 96), (4, 8, 0, 13.5, 700.0, 0.0, 40), (1, 6, 1, 12.0, 6.0, 0.5, 24), (1, 8, 0, 25.0, 900.0, 0.0, 24),
         (2, 8, 0, 17.0, 200.0, 0.4, 48),
         (4, 8, 0, 25.0, 300.0, 0.0, 96), (4, 6, 0, 14.0, 300.0, 0.0, 96),
         (4, 6, 0, 6.0, 300.0, 0.0, 96), (4, 8, 1, 9.0, 300.0, 0.0, 96), (2, 6, 0, 6.0, 300.0, 0.0, 48),
         (4, 10, 0, 12.5, 300.0, 0.0, 72), (4, 10, 1, 19.5, 60.0, 0.4, 72), (2, 10, 0, 20.0, 300.0, 0.4, 36), (1, 10, 1, 25.0, 300.0, 0.0, 18))
# These: four antennas, each in a ring of its own, at a noise that one of them alone is not read through (test/ar8030_burst_test.c)
QUADS = range(18, 22)
KEPT = 19           # this one's second half is kept first (OP_SYMBOLS), and its ring is lost while the first is corrected
QUAD_SIZE, QUAD_PHASE, QUAD_LATE = (1.0, 0.7, 0.9, 0.5), (0.7, 2.1, -1.3, 2.9), (0, 4, 0, 8)     # as there; bytes
# For emit_follow(): a reflection that moves, its size and the symbol without a signal
FOLLOWING = {16: (0.5, 5), 17: (0.25, -9)}
# For emit_bend(): how squashed it is told a burst is, 2^12 is 1; for emit_still(): FPVOS_BEND_NEAR, if not as at 20 MHz
BENDING = {1: 1400, 16: 500, 18: 500, 22: 500, KEPT: 1100}
NEAR = {11: 0, 12: W["NEAR_40"], 17: W["NEAR_40"], 21: W["NEAR_40"], KEPT: W["NEAR_40"]}
RING, RING_BYTES = K["iq_ring_base"], 8 * 89600


class Aligned(base.Sim):
    """The DSP stores vectors at multiples of 64 bytes only; the simulator would do it anywhere. (m = 1, which nothing uses, has two others, and the
    5 MHz program is not looked at.)

    Its DMA takes the time that it takes on the goggles: 2.25 GB/s in, 3.3 out, at 832 M packets/s. Until it is done its bit says so, and what is
    to come is not there: who reads it too early gets something else, and what is written there or changed at the source meanwhile shows too."""
    until, move, waited, wide, slow = 0, None, 0, (), True

    def _exec_packet(self, idx: int, pc: int) -> int:
        if self.move and self.pkt >= self.until:
            src, dst, size = self.move
            self.load_bytes(dst, self.dump_bytes(src, size))
            self.move = None
        status = 1 << 29 if self.move else 0
        self.cpm[0x24] = status
        n = ceva_sim.CevaSim._exec_packet(self, idx, pc)
        assert len(self._ret_stack) <= 1, f"nested SQ.call at PC={pc:#x}"
        self.waited += any(at <= pc < end for at, end in self.wide)
        ctl = self.cpm[0x24]
        if ctl != status:
            assert not self.move, f"a DMA at PC {pc:#x} before the last one is done"
            ext, dm, size, out = self.cpm[0x1C], self.cpm[0x20], ctl & 0xFFFFFF, ctl >> 24 == 0x5C
            assert size and ext % 16 == 0 and dm % 16 == 0 and size % 16 == 0
            self.move = (dm, ext, size) if out else (ext, dm, size)
            self.until = self.pkt + (math.ceil(size * 832 / (3300 if out else 2250)) if self.slow else 0)
            self.load_bytes(self.move[1], b"\x5A\xA5" * (size // 2))
        return n
    def _exec_vstdw(self, vk: int, ptr: int, mode_bits: int, pc: int) -> None:
        assert pc < PMEM_BASE or self.sc[ptr] % 64 == 0, f"a vector stored at {self.sc[ptr]:#x}, PC {pc:#x}"
        super()._exec_vstdw(vk, ptr, mode_bits, pc)


class Slow(Aligned):
    """m = 1"""
    _exec_vstdw = ceva_sim.CevaSim._exec_vstdw


class Loader(ceva_sim.CevaSim):
    """The simulator, with both DMAs of the loaders"""
    pmem: dict[int, bytes] = {}

    def _exec_packet(self, idx: int, pc: int) -> int:
        n = super()._exec_packet(idx, pc)
        if self.cpm[0x10]:
            assert self.cpm[0x08] % 32 == 0, f"code at {self.cpm[0x08]:#x}: the chip loads it wrongly"
            self.pmem[self.cpm[0x0C]] = self.dump_bytes(self.cpm[0x08], self.cpm[0x10])
            self.cpm[0x10] = 0
        if self.cpm[0x24]:
            assert self.cpm[0x24] >> 24 == 0x1C
            self.load_bytes(self.cpm[0x20], self.dump_bytes(self.cpm[0x1C], self.cpm[0x24] & 0xFFFFFF))
            self.cpm[0x24] = 0
        return n


def verify_loaders(loaders, images, programs) -> None:
    """One after the other they bring both programs to their places, and the first one's constants on top."""
    mem, Loader.pmem = {}, {}
    for at, words, to in loaders:
        b = Loader(words, base_addr=at, strict_timing=True, cpm_regs={0x10: 0, 0x24: 0})
        b.mem = mem
        for place, x in images:
            b.load_bytes(place, x)
        try:
            b.run(start_addr=at, max_packets=20000)
            raise AssertionError("the loader does not leave")
        except ceva_sim.SimError as e:
            assert f"0x{to:08x}" in str(e), e
    for at, words in programs:
        code = ca.swizzle_128(words, pad_word=0x3CA0)
        assert b"".join(x for o, x in sorted(Loader.pmem.items()) if at <= o < at + len(code)) == code, hex(at)
    for sec in dsp_container.parse_container(images[0][1])[0]:
        assert sec.sec_type != 2 or b.dump_bytes(sec.dst_addr, sec.size) == sec.payload


def verify(case: int) -> None:
    m, mcs, which, snr, loud, share, passes = CASES[case]
    quad = case in QUADS
    lib = c_code()
    boot5, first, a5, words5, boot_words5 = base.build()
    boot, image, a, words, boot_words, s, t = build(m, lib, first)
    images = ((base.STAGE_BASE, first), (STAGE_BASE, image))
    verify_loaders(((BOOT_BASE, boot_words, base.BOOT_BASE), (base.BOOT_BASE, boot_words5, base.ENTRY)), images, ((base.PMEM_BASE, words5), (PMEM_BASE, words)))
    idle4, idle5, ready = a.labels["idle"], a5.labels["idle"], a.labels["symbol_ready"]
    idle = idle4                        # of the program that runs
    # Both programs, as they lie in program memory; the first one's constants, as the loaders leave them
    sim = (Aligned if m > 1 else Slow)(words5 + [0x3CA0] * ((PMEM_BASE - base.PMEM_BASE) // 2 - len(words5)) + words, base_addr=base.PMEM_BASE, strict_timing=True)
    waits = [(prog.labels[f"{x}_wait"], prog.labels[f"{x}_wait"] + 34) for prog in (a5, a) for x in ("dma_in", "dma_out")]
    sim.wide = waits + [(a.labels["fetch_wait"], a.labels["fetch_wait"] + 34), (a.labels["dma_wait_end"], a.labels["dma_wait_end"] + 34)]
    for at, x in images:
        sim.load_bytes(at, x)
    consts = [[sec for sec in dsp_container.parse_container(x)[0] if sec.sec_type == 2] for _, x in images]
    for sec in consts[0]:
        sim.load_bytes(sec.dst_addr, sec.payload)
    sim.run(start_addr=base.ENTRY, stop_at={idle5}, max_packets=50000)
    assert sim.read_u32(MB_MAGIC) == base.MAGIC and sim.read_u32(MB_OP) == 0
    taps = sim.dump_bytes(base.COEF, base.PHASES * base.TAPS * 64)

    def other(wide: bool) -> int:
        """The job that goes on to the wide program, or back"""
        sim.slow = False
        here, to = (idle5, idle4) if wide else (idle4, idle5)
        sim.write_u32(MB_MAGIC, 0)
        sim.write_u32(MB_JOBS, 77)
        sim.write_u32(MB_OP, OP_OTHER)
        p0, nxt = sim.pkt, sim._exec_packet((here - base.PMEM_BASE) // 2, here)
        sim.pkt += 1
        sim.run(start_addr=base.PMEM_BASE + 2 * nxt, stop_at={to}, max_packets=sim.pkt + 50_000)
        assert [sim.read_u32(c) for c in (MB_MAGIC, MB_OP, MB_JOBS)] == [MAGIC if wide else base.MAGIC, 0, 0]
        for sec in consts[wide]:
            assert sim.dump_bytes(sec.dst_addr, sec.size) == sec.payload, f"constants at {sec.dst_addr:#x}"
        assert wide or sim.dump_bytes(base.COEF, len(taps)) == taps
        sim.slow = wide
        return sim.pkt - p0

    there = other(True)

    def job(op: int, *args: int, at_ready=None) -> int:
        for i, v in enumerate(args):
            sim.write_u32(MB_A0 + 4 * i, v & 0xFFFFFFFF)
        sim.write_u32(MB_OP, op)
        p0, jobs = sim.pkt, sim.read_u32(MB_JOBS)
        here = base.PMEM_BASE + 2 * sim._exec_packet((idle - base.PMEM_BASE) // 2, idle)
        sim.pkt += 1
        if at_ready:
            for stop, then in at_ready:
                sim.run(start_addr=here, stop_at={stop}, max_packets=sim.pkt + 200_000)
                then()
                here = stop
        sim.run(start_addr=here, stop_at={idle}, max_packets=sim.pkt + 900_000)
        assert not sim.move, "a DMA is at work at a job's end"
        assert sim.read_u32(MB_OP) == 0 and sim.read_u32(MB_JOBS) == jobs + 1
        return sim.pkt - p0

    read = lambda at, n: [sim.read_u32(at + 4 * i) for i in range(n)]
    s16 = lambda v: (v & 0xFFFF) - ((v & 0x8000) << 1)
    # The burst goes round the ring's end
    lead, size = 2048, 2048 + 27 * 2176 + 512
    x, sent = (ctypes.c_int16 * (4 * size))(), (ctypes.c_uint8 * (4 * D["PAIRS"] * 2304))()
    carrier = -44.4 if m < 4 else -22.6
    sim.write_u32(QUAD, int(quad))
    if quad:
        # A ring is shorter than the burst: before each job it gets what the job reads. An antenna's samples lie QUAD_LATE further on.
        xs = [(ctypes.c_int16 * (2 * size))() for _ in range(4)]
        each = lambda at: (ctypes.POINTER(ctypes.c_int16) * 4)(*(ctypes.cast(ctypes.addressof(v) + 4 * at, ctypes.POINTER(ctypes.c_int16)) for v in xs))
        n = lib.burst_test_make_n(ctypes.byref(t), mcs, which, ctypes.c_double(snr), ctypes.c_double(carrier), ctypes.c_double(loud), 5 + case, each(0), 4, 1, sent)
        raws, first, ring_end, ring_bytes = [bytes(v) for v in xs], STRIDE - 4 * 20000, RING + STRIDE, STRIDE
        ring = lambda sample: RING + (first + 4 * sample) % STRIDE
        for lane, late in enumerate(QUAD_LATE):
            sim.write_u32(LANES + 4 * lane, late)

        def put(sample: int, count: int) -> None:
            for lane, late in enumerate(QUAD_LATE):
                at, part = (first + 4 * sample + late) % STRIDE, raws[lane][4 * sample:4 * (sample + count)]
                sim.load_bytes(RING + lane * STRIDE + at, part[:STRIDE - at])
                sim.load_bytes(RING + lane * STRIDE, part[STRIDE - at:])
    else:
        n = lib.burst_test_make(ctypes.byref(t), mcs, which, ctypes.c_double(snr), ctypes.c_double(carrier), ctypes.c_double(loud), 5 + case, x, sent)
        if FOLLOWING.get(case):
            carrier, (reflection, gone) = 0.0, FOLLOWING[case]
            n = lib.burst_test_moving(ctypes.byref(t), mcs, ctypes.c_double(reflection), ctypes.c_double(snr), gone, 5 + case, x, sent)
        raw = bytes(x)[:8 * n]
        first, ring_end, ring_bytes = RING_BYTES - (len(raw) // 3) // 64 * 64, RING + RING_BYTES, RING_BYTES
        sim.load_bytes(RING + first, raw[:RING_BYTES - first])
        sim.load_bytes(RING, raw[RING_BYTES - first:])
        ring = lambda sample: RING + (first + 8 * sample) % RING_BYTES
        put = lambda sample, count: None

    # What the antennas have together, where there is a burst and where there is not
    for sample in (lead + 3 * s.symbol + 64, 8, lead + 9 * s.symbol // 64 * 64):
        put(sample, TAKEN)
        packets = job(OP_MEASURE, ring(sample), 0, ring_end, ring_bytes)
        if quad:
            part = [[xs[a][2 * (sample + i) + c] for a in range(4) for c in (0, 1)] for i in range(TAKEN)]
            seen, up = 0, 3
            for v in part:
                for c in v:
                    seen |= c ^ c >> 31
            while up < 9 and seen < 1024:
                up, seen = up + 1, seen * 2
            want = [up] + [0] * 28
            for v in part:
                xx = [s16(c << up) for c in v]
                for i in range(8):
                    want[17 + i] += v[i]
                    want[25 + i // 2] += (v[i] ^ v[i] >> 31) >= 0x07C0
                for i in range(4):
                    want[1 + i] += (xx[2 * i] * xx[2 * i] + xx[2 * i + 1] * xx[2 * i + 1]) >> 15
                for j, (i, o) in enumerate(base.COMB4_PAIRS):
                    want[5 + 2 * j] += (xx[2 * i] * xx[2 * o] + xx[2 * i + 1] * xx[2 * o + 1]) >> 15
                    want[6 + 2 * j] += (xx[2 * i + 1] * xx[2 * o] - xx[2 * i] * xx[2 * o + 1]) >> 15
            got = read(COV4, 29)
            assert got == [w & 0xFFFFFFFF for w in want], [(i, g, w & 0xFFFFFFFF) for i, (g, w) in enumerate(zip(got, want)) if g != w & 0xFFFFFFFF]
            continue
        part = [x[4 * sample + 4 * i:4 * sample + 4 * i + 4] for i in range(TAKEN)]
        seen, up = 0, 3
        for v in part:
            for c in v:
                seen |= c ^ c >> 31
        while up < 9 and seen < 1024:
            up, seen = up + 1, seen * 2
        want = [up, 0, 0, 0, 0] + [sum(c) for c in zip(*part)]
        for v in part:
            p, q, r, z = (u << up for u in v)
            for i, y in enumerate((p * p + q * q, r * r + z * z, p * r + q * z, q * r - p * z)):
                want[1 + i] += y >> 15
        assert read(COV, 9) == [w & 0xFFFFFFFF for w in want], (read(COV, 9), want)
    print(f"m {m}: {len(image)} B; measured as in C, {packets} packets without the DMA")

    if quad:    # each by its size, all turned to antenna 0's phase
        w = ((ctypes.c_int32 * 2) * 4)(*((round(16384 * z / sum(QUAD_SIZE) * math.cos(QUAD_PHASE[0] - ph)), round(16384 * z / sum(QUAD_SIZE) * math.sin(QUAD_PHASE[0] - ph)))
                                         for z, ph in zip(QUAD_SIZE, QUAD_PHASE)))
        turns, dc = (ctypes.c_uint32 * D["TURN_WORDS4"])(), (ctypes.c_int16 * 8)()
        lib.burst_test_turns_n(ctypes.c_double(carrier / s.fft), ctypes.c_double(loud), w, 4, s.symbol, turns, dc)
    else:
        w = ((ctypes.c_int32 * 2) * 2)((int(16000 * (1 - share)), 0), (int(16000 * share * 0.17), int(-16000 * share * 0.985)))
        turns = (ctypes.c_uint32 * D["TURN_WORDS"])()
        dc = (ctypes.c_int16 * 4)()
        lib.burst_test_turns(ctypes.c_double(carrier / s.fft), ctypes.c_double(loud), w, s.symbol, turns, dc)
    for i, v in enumerate(turns):
        if not D["TURN_WORDS"] <= i < D["COARSE2"]:     # the offsets' place
            sim.write_u32(TURNS + 4 * i, v)
    for i in range(len(dc) // 2):
        sim.write_u32(DC + 4 * i, struct.unpack("<I", bytes(dc)[4 * i:4 * i + 4])[0])
    bend, st = (ctypes.c_uint32 * W["WORDS"])(), State()
    if m == 4:
        lib.burst_test_bend(20, ctypes.c_double(loud), ctypes.c_double(0.5), BENDING.get(case, 0), bend)
        assert bend[W["HOW"]] == 2 + (case in BENDING) and bend[W["NEAR"]] == W["NEAR_20"]
        if case == 11:
            bend[W["HOW"]] = 0
        st.near = bend[W["NEAR"]] = NEAR.get(case, W["NEAR_20"])
        for i, v in enumerate(bend):
            sim.write_u32(BEND + 4 * i, v)
    sim.write_u32(SIGNS, 1 - which if snr > 14 else which)
    st.follow = int(m == 4)             # that program always does, the others cannot
    st.signs = 1 - which if snr > 14 else which
    most, far, much = {"header": 0, "data": 0}, 0, collections.Counter()
    rate = 1 + (6, 8, 3, 5, 0, -1, 10).index(mcs)
    code, pairs, thin = CODES[RATES[rate][0]], PAIRS_OF(rate, m), RATES[rate][3]
    table = 4 * D["THIN"] * max(thin, 1)
    source = bytes(t.thin if thin else t.cells)[4 * D["THIN"] * {1: 0, 2: 16, SIX: 32, 3: 0, 4: 8, 5: 16, 6: 20}[rate]:]
    vecs, left = wk.OUT_VECS[code], passes
    mark, took = [0, 0], 0

    def symbol(k: int) -> list:
        """Where to stop in its job, and what to compare there"""
        row, samples = (ctypes.c_uint32 * 1728)(), (ctypes.c_uint32 * 2048)()

        def exact() -> None:
            nonlocal far
            bins = read(BINS, s.fft)
            got = bins[s.fft - s.tones // 2:] + bins[1:s.tones // 2 + 1]
            at = 4 * (lead + 8 + s.fft // 32 + k * s.symbol)
            here = (ctypes.c_int16 * (4 * s.fft))(*x[at:at + 4 * s.fft]) if not quad else None
            two = (ctypes.POINTER(ctypes.c_int16) * 2)(*(ctypes.cast(ctypes.addressof(here) + 4 * i, ctypes.POINTER(ctypes.c_int16)) for i in range(2))) if not quad else None
            lib.ar8030_burst_row_bent(ctypes.byref(t), turns, dc, *((each(at // 4), 4, 1) if quad else (two, 2, 2)), k, (ctypes.c_uint32 * len(bend))(*bend), row)
            off = [max(abs(s16(u >> sh) - s16(v >> sh)) for sh in (0, 16)) for u, v in zip(got, row)]
            far = max(far, max(off))
            if "-v" in sys.argv and k in (3, 4):
                size = sum(s16(v) ** 2 + s16(v >> 16) ** 2 for v in row) / s.tones
                err = sum((s16(u) - s16(v)) ** 2 + (s16(u >> 16) - s16(v >> 16)) ** 2 for u, v in zip(got, row)) / s.tones
                print(f"symbol {k}: size {size ** .5:.0f}, error {err ** .5:.2f} rms, largest", sorted(((o, i - s.tones // 2) for i, o in enumerate(off)), reverse=True)[:8])
            row[:len(got)] = got

        def before() -> None:
            samples[:] = read(SAMPLES, 2048)
            lib.ar8030_burst_bend(samples, k, bend)

        def after() -> None:
            assert read(SAMPLES, 2048) == list(samples), (k, [(i, hex(u), hex(v)) for i, (u, v) in enumerate(zip(read(SAMPLES, 2048), samples)) if u != v][:8])
            assert read(BEND, W["WORDS"]) == list(bend), (k, [(i, u, v) for i, (u, v) in enumerate(zip(read(BEND, W["WORDS"]), bend)) if u != v])

        def done() -> None:
            part = "header" if k < 3 else "data"
            most[part] = max(sim.pkt - sim.waited - mark[0] + mark[1], most[part])
            mark[:] = sim.pkt, sim.waited
            lib.ar8030_burst_symbol(ctypes.byref(t), ctypes.byref(st), turns, k, row)
            if k == 2:
                assert read(CHAN, s.tones) == list(st.h[:s.tones]) and [v & 0xFFFF for v in read(POWER, s.tones)] == list(st.power[:s.tones])
            if k >= 3 and st.follow:
                much[{0xFFFFFFFE: "a 16th", 0: "a quarter", 1: "half", 99: "nothing"}[sim.read_u32(G)]] += 1
                sim.write_u32(G, 99)
                assert read(CHAN, s.tones) == list(st.h[:s.tones]) and [v & 0xFFFF for v in read(POWER, s.tones)] == list(st.power[:s.tones]), k
            if k >= 2:
                assert read(NUM, D["NUM_WORDS"]) == [v & 0xFFFFFFFF for v in st.num], (k, read(NUM, 80), list(st.num)[:80])

        ends = [(a.labels["samples_have"], before), (a.labels["bend_done"], after), (ready, exact)] if m == 4 else [(ready, exact)]
        return ends + [(a.labels["symbol_on"], done)]

    def symbols(k: int, n: int, how: int) -> int:
        """A job for n symbols from symbol k on, as the bridge orders them"""
        at = lead + 8 + s.fft // 32 + k * s.symbol
        sim.write_u32(G, 99)
        mark[:] = sim.pkt, sim.waited
        if how != 2:
            put(at, (n - 1) * s.symbol + s.fft + 4)
        packets = job(OP_SYMBOLS, ring(at) if how != 2 else 0, k | n << 8 | how << 16, ring_end, ring_bytes, at_ready=[e for i in range(k, k + n) for e in symbol(i)] if how != 1 else None)
        assert how == 2 or sim.read_u32(IN) == ring(at + n * s.symbol)
        return packets

    # As many symbols a job as there may be, or by turns
    order, k = ((4,), (1, 3, 2), (2, 4, 1))[case % 3], 0
    for size in (order[i % len(order)] for i in range(27)):
        if k == 27:
            break
        n = min(size, (3 if k < 3 else 15 if k < 15 else 27) - k)
        took += symbols(k, n, 2 if case == KEPT and k >= 15 else 0)
        k += n - 1                      # the last one of the job
        if k not in (14, 26):
            k += 1
            continue
        if case == KEPT and k == 14:
            waited = sim.waited
            for j in range(15, 27, 4):
                packets = symbols(j, 4, 1)
                took += packets
                most["kept"] = max(most.get("kept", 0), (packets - sim.waited + waited) // 4)
                waited = sim.waited
            for lane in range(4):
                sim.load_bytes(RING + lane * STRIDE, bytes(STRIDE))
        for i, plane in enumerate((0, 4, 3, 2, 1, 5) if rate == SIX else ()):
            for d in range(6):
                want = [(u & 0xFFFF) | (v & 0xFFFF) << 16 for u, v in zip(st.soft[plane][d][:s.tones], st.soft[plane][d + 6][:s.tones])]
                assert read(PLANES + (6 * i + d) * s.row, s.tones) == want, (k, plane, d)
        for plane in range(4 if rate != SIX else 0):
            for d in range(12):
                want = [(u & 0xFFFF) | (v & 0xFFFF) << 16 for u, v in zip(st.soft[plane][d][:s.tones], st.soft[plane][(d + 6) % 12][:s.tones])]
                assert read(PLANES + (12 * plane + d) * s.row, s.tones) == want, (k, plane, d)
        half = int(k == 26)
        cells, out, info = K["dsp_burst_thin_base" if thin else "dsp_burst_cells_base"], K["dsp_burst_out_base"] + 64 + D["BITS_AT"], K["dsp_burst_out_base"] + 64
        sim.load_bytes(cells, source[:table * pairs])
        head, packed = (ctypes.c_uint32 * D["HEAD_WORDS"])(), (ctypes.c_uint8 * (D["PAIRS"] * 448))()
        wrong = lib.ar8030_burst_decode(ctypes.byref(t), ctypes.byref(st), half, passes, head, packed)
        left, used, busy = passes, 0, 0
        for p in range(0, pairs, 2):
            if p == 2 or pairs < 3:
                base.verify_reply(sim, job, __import__("random").Random(3), 0x73101870)
            waited = sim.waited
            used += job(OP_PAIRS, cells + table * p, p | min(2, pairs - p) << 8, out + 64 * vecs * p, left, info if p + 2 >= pairs else 0)
            used -= sim.waited - waited
            busy += sim.waited - waited
            left = passes - sum(v >> 12 & 15 for v in read(HEAD + 4 * D["H_FAILS"], pairs))
        assert read(HEAD, D["HEAD_WORDS"]) == list(head), (read(HEAD, 48), list(head))
        assert read(info, D["NUM_WORDS"] + D["HEAD_WORDS"]) == read(NUM, D["NUM_WORDS"] + D["HEAD_WORDS"])
        assert b"".join(struct.pack("<I", v) for v in read(out, 16 * vecs * pairs)) == bytes(packed)[:64 * vecs * pairs]
        print(f"MCS {mcs}, {snr} dB, half {half}: bits as in C, {wrong} words wrong after {passes - left} passes, {used} packets, {(used + busy) / 832:.0f} us with the DMA")
        k += 1
    print(f"symbols: up to {far} from the C transform; packets: header {most['header']}, data {most['data']}" + (f", kept {most['kept']}" if "kept" in most else "") + (f"; of the pilots taken over: {dict(much)}" if st.follow else "") + f"; all 27 with the DMA {took / 832:.0f} us")

    # Back at 5 MHz, over what the wide program left in data memory; and there once more
    sim.write_u32(QUAD, 0)              # (that program's MB_COMB)
    back = other(False)
    idle, rnd = idle5, __import__("random").Random(4)
    base.verify_reply(sim, job, rnd, 0x73101870)
    base.verify_soft(sim, job, 0x732F0000 + 2 * base.RING_BLOCK, 0x732D0000, *base.SOFT_CASES[case % len(base.SOFT_CASES)])
    other(True)
    print(f"from one program to the other: {there} packets there, {back} back, without the DMA")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument("--check", action="store_true")
    ap.add_argument("-v", action="store_true")
    ap.add_argument("--case", type=int, help="only this one of the check")
    args = ap.parse_args()
    if args.case is not None:
        verify(args.case)
        return 0
    lib, first = c_code(), base.build()[1]
    built = {m: build(m, lib, first)[:2] for m in (1, 2, 4)}
    assert STAGE_BASE + max(len(i) for _, i in built.values()) <= K["dsp_burst_cells_base"], "the image reaches into the code words' tables"
    if any([p.wait() for p in [subprocess.Popen([sys.executable, __file__, "--case", str(i)]) for i in range(len(CASES))]]):
        return 1
    rc = 0
    if (ROOT / "assets" / "fpvos_dsp.bin").read_bytes() != first:
        print("fpvos_dsp.bin: DIFFERS from what this part goes with: build_fpvos_dsp.py first")
        return 1
    assert all(b == built[4][0] for b, _ in built.values()), "one loader for all"
    for name, data in (("fpvos_burst_boot.bin", built[4][0]), *((f"fpvos_burst{m}.bin", built[m][1]) for m in built)):
        p = ROOT / "assets" / name
        if args.check:
            same = p.exists() and p.read_bytes() == data
            print(f"{name}: {len(data)} B {'as built' if same else 'DIFFERS'}")
            rc |= not same
        else:
            p.write_bytes(data)
            print(f"{name}: {len(data)} B")
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
