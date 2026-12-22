#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""
build_fpvos_dsp.py: our own image for the Sparrow2 radio DSP (assets/fpvos_dsp_boot.bin, assets/fpvos_dsp.bin).

It replaces the stock DSP firmware while the stock L1C runs on (dsp/m7/ap_bridge.c, dsp_swap). The AP's Cortex-M7 gives it
jobs through a mailbox in DMEM; `op` goes back to 0 when a job is done.

    build_fpvos_dsp.py            simulate every job with the timing checks on, then write the two files
    build_fpvos_dsp.py --check    the same, but only compare with the files in assets/
"""
from __future__ import annotations

import argparse
import cmath
import dataclasses
import json
import math
from pathlib import Path
import random
import struct
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(HERE / "sdk"))

import ceva_asm as ca  # noqa: E402
import ceva_sim  # noqa: E402
import dsp_container  # noqa: E402
import dsp_kernels as kern  # noqa: E402

K = {k: int(str(v), 0) for k, v in json.loads((ROOT / "contract.json").read_text())["s2dsp"].items()
     if k in ("dsp_image_boot_base", "dsp_image_base", "dsp_magic")}
BOOT_BASE, STAGE_BASE, MAGIC = K["dsp_image_boot_base"], K["dsp_image_base"], K["dsp_magic"]

PMEM_BASE, ENTRY = 0x2C0, 0x2D0
# Mailbox in DMEM
MB_MAGIC, MB_OP, MB_A0, MB_JOBS, MB_DC = 0x100, 0x104, 0x108, 0x11C, 0x120  # a0..a4 follow each other
FFT_IN, FFT_OUT, FFT_LEFT, FFT_ARG = 0x180, 0x184, 0x188, 0x18C     # op_bins's own cells: the next window, its place, how many more
OP_RING_BLOCK, OP_RESAMPLE, OP_BINS = 1, 2, 3
OPS = {OP_RING_BLOCK: "op_ring_block", OP_RESAMPLE: "op_resample", OP_BINS: "op_bins"}

# One block of the IQ dump ring: 15,360 samples, each followed by a zero word of the antenna that is off
RING_BLOCK = 122880
RAW, IQ = 0x20000, 0x40000      # DMEM: as fetched; one antenna's samples, the last 64 of the block before ahead of them
N0 = 32768 - 64                 # the first USB buffer has a 64-byte header
N1 = RING_BLOCK // 2 - N0

# Resampling to 5.6 MS/s; service/ar8030_dsp_rx.c, ar8030_slot_ddc_run() is the same in C, bit for bit.
# 96 samples give 35, and 16 such pieces are worked on at once: lane n of every vector belongs to piece n.
PHASES, TAPS, LANES, PIECE, HIST, DELAY = 35, 48, 16, 1536, 64, 24
OUT = 0x10000                   # 350 vectors
X8 = 0x50000                    # samples times 8, history ahead of them
ROWS = 0x60000                  # row t: sample t - 48 of each lane's piece
COEF = 0x62800                  # a vector per tap, each coefficient 16 times
OUT_BYTES = PIECE * 10 // 96 * PHASES * 4

# The symbols' transforms: 512 bins each, 1/32 of the plain sum, of samples turned by TURN (its conjugate is stored; the
# host writes it). TURN has one entry a sample, from the first window's place in the resampler's cycle of 35 on.
SYMBOL, BINS_MAX = 544, 11
TURN = 0x1000                   # 35 + 512 + 15 words
TIME = 0x2000                   # samples in time order, TIME_HIST of the block before ahead of them
TIME_HIST = 576
BINS = 0x9000
TURNED = 0x1D000                # one window
SUMS = 0x1D800
# The SDK's 512 halves only from its third stage on, and noise at full scale wraps there. One halving moved from the
# second pass (its last radix-4 stage is the /2 one, under the /4 label the SDK calls) to the first.
FFT512 = dataclasses.replace(next(sp for sp in kern.FFT_SPECS if sp.n == 512), s1=(False, True, True, False, True))
FFT_TABLES = kern.build_fft_tables(specs=(FFT512,))

DMEM_USE = [(0x100, 0x190), (TURN, TURN + 562 * 4), (TIME, TIME + (TIME_HIST + 5600 + 13) * 4),
            (BINS, BINS + BINS_MAX * 2048), (OUT, OUT + OUT_BYTES),
            (FFT_TABLES.base_dmem, FFT_TABLES.base_dmem + len(FFT_TABLES.blob)),
            (kern.CLEAN_FFT_SCRATCH_A, kern.CLEAN_FFT_SCRATCH_A + 2048), (TURNED, TURNED + 2048), (SUMS, SUMS + 128), (RAW, RAW + RING_BLOCK), (IQ - HIST * 4, IQ + RING_BLOCK // 2),
            (X8 - HIST * 4, X8 + RING_BLOCK // 2), (ROWS, ROWS + 144 * 64), (COEF, COEF + PHASES * TAPS * 64),
            (0x7D000, 0x7F000)]     # the last: the transpose's scratch and the stack
assert all(a[1] <= b[0] for a, b in zip(DMEM_USE, DMEM_USE[1:]))


def bessel_i0(x: float) -> float:
    s = t = 1.0
    for k in range(1, 40):
        v = x / (2.0 * k)
        t *= v * v
        s += t
    return s


def filter_taps() -> tuple[list[int], list[list[tuple[int, int]]]]:
    """Per output phase: the oldest sample's place in the piece; its 48 coefficients, oldest first, conjugated."""
    half, i0b = PHASES * TAPS // 2, bessel_i0(4.5)
    first, coef = [], []
    for p in range(PHASES):
        newest, phase = divmod(half + p * 96, PHASES)
        v = []
        for k in range(TAPS):
            m = float(k * PHASES + phase - half)
            x, u = math.pi * m / 96.0, 2.0 * m / (PHASES * TAPS)
            v.append((1.0 if m == 0.0 else math.sin(x) / x) * bessel_i0(4.5 * math.sqrt(max(1.0 - u * u, 0.0))) / i0b)
        g = [32767.0 * x / sum(v) for x in v]
        w = [2.0 * math.pi * k / 32.0 for k in range(TAPS)]
        coef.append([(math.floor(g[k] * math.cos(w[k]) + 0.5), math.floor(g[k] * math.sin(w[k]) + 0.5))
                     for k in reversed(range(TAPS))])
        first.append(newest - DELAY - (TAPS - 1))
    return first, coef


FIRST, TAPS_Q15 = filter_taps()


def coef_blob() -> bytes:
    return b"".join(struct.pack("<2h", *c) * LANES for row in TAPS_Q15 for c in row)


def emit_sub_times8(a: ca.CevaAsm, label: str, src: int, dst: int, nbytes: int) -> None:
    assert nbytes % 128 == 0
    a.label(label)
    a.mov32_r(src, 0)
    a.mov32_r(dst, 1)
    a.mov32_r(64, "s0")
    a.vmovi(3, 0)
    a.mov32_d(nbytes // 128 - 1, 1)
    a.nop(7)
    a.mov_lci0(1)
    a.nop(3)
    a.bkrep(f"{label}_end")
    a.vlddw(0, "vi0", mode="s0", unit=1)
    a.pkt(ca.enc_vb_vshiftw("vi0", 0, "vi0", logical=True), ca.enc_vlddw(0, "vi1", mode="s0", unit=1))
    a.pkt(ca.enc_vstdw("vi0", 1, mode="s0"), ca.enc_vb_vshiftw("vi1", 0, "vi1", logical=True))
    a.label(f"{label}_end")
    a.vstdw("vi1", 1, mode="s0")
    a.nop(2)
    a.ret()
    a.nop(2)


def emit_sub_fir(a: ca.CevaAsm, label: str) -> None:
    """One piece: 35 vectors from ROWS to (r2)+. Two packets a tap: multiply and load the next sample row, add and load
    the next coefficient. The sums alternate between two registers, and those between odd and even outputs."""
    a.label(label)
    step = [b - c for b, c in zip(FIRST[1:], FIRST)] + [0]
    assert set(step[:-1]) == {2, 3}
    back = {n: (n - (TAPS - 1)) * 64 & 0xFFFFFFFF for n in (2, 3)}
    a.mov32_r(ROWS + (FIRST[0] + 48) * 64, 0)
    a.mov32_r(COEF, 1)
    a.mov32_r(64, "s0")
    a.mov32_r(back[2], "s1")
    a.mov32_r(back[3], "s2")
    a.nop(3)
    n_all = PHASES * TAPS
    row = lambda i: ca.enc_vlddw(0, f"vi{8 + i % 2}", unit=0,
                                 mode="s0" if i % TAPS != TAPS - 1 else {2: "s1", 3: "s2", 0: "s0"}[step[i // TAPS]])
    acc = lambda i: f"vi{2 * (i // TAPS % 2) + i % 2}"
    prod = lambda i: acc(i) if i % TAPS < 2 else f"vi{4 + i % 3}"
    for i in range(n_all + 4):
        ops = []
        if 1 <= i <= n_all:
            ops.append(ca.enc_va_vmpyxp_conj(f"vi{8 + (i - 1) % 2}", "vi10", prod(i - 1)))
        if i < n_all:
            ops.append(row(i))
        done = i - 4                            # the last tap summed so far
        if i >= 5 and done % TAPS == 0:         # the output before is complete
            o = acc(done - 1)
            a.vadd16(acc(done - 2), o, "vi11")
            a.vstdw("vi11", 2, mode="s0")
        if ops:
            a.pkt(*ops)
        else:
            a.nop(1)
        ops = []
        j = i - 3                               # product j is ready
        if 0 <= j < n_all and j % TAPS >= 2:
            ops.append(ca.enc_vb_alu("vadd16", acc(j), prod(j), acc(j)))
        if i < n_all:
            ops.append(ca.enc_vlddw(1, "vi10", mode="s0", unit=0))
        if ops:
            a.pkt(*ops)
        else:
            a.nop(1)
    a.nop(2)
    a.vadd16(acc(n_all - 2), acc(n_all - 1), "vi11")
    a.vstdw("vi11", 2, mode="s0")
    a.ret()
    a.nop(2)


def emit_sub_pick_even(a: ca.CevaAsm, label: str, src: int, dst: int, nbytes: int) -> None:
    """dst[k] = src[2k] (32-bit words), nbytes of input, a multiple of 512.

    Per pass 512 bytes in, 256 out. Each vector unit works on its own 64 bytes of every 128: two 4x8 transposes keep the
    even columns, the third puts them back into rows."""
    assert nbytes % 512 == 0

    def ld(v: str, step: str) -> None:
        a.pkt(ca.enc_vlddw(0, v, mode=step, unit=0, vu=0), ca.enc_vlddw(1, v, mode=step, unit=1, vu=1))

    a.label(label)
    a.mov32_r(src, 0)
    a.mov32_r(src + 64, 1)
    a.mov32_r(dst, 2)
    a.mov32_r(64, "s0")
    a.mov32_r(128, "s1")
    a.mov32_r(0xFFFFFFA0, "s2")     # -96
    a.mov32_r(96, "s3")
    a.mov32_d(nbytes // 512 - 1, 1)
    a.nop(7)
    a.mov_lci0(1)
    a.nop(3)
    a.bkrep(f"{label}_end")
    for off in (0, 1):              # rows at +0, +128, +32, +160 (of 512), then the same 256 further on
        ld("vi0", "s1")
        ld("vi1", "s2")
        ld("vi2", "s1")
        ld("vi3", "s3")
        a.nop(1)
        a.vtransdw(0, 1, 2, 3, 0, "vi7", "vi11", off)
        a.vtransdw(0, 1, 2, 3, 2, "vi4", "vi11", off)
        a.vtransdw(0, 1, 2, 3, 4, "vi5", "vi11", off)
        a.vtransdw(0, 1, 2, 3, 6, "vi6", "vi11", off)
    a.nop(2)
    a.vtransdw("vi7", "vi4", "vi5", "vi6", 0, "vi8", "vi9", 0)
    a.vtransdw("vi7", "vi4", "vi5", "vi6", 2, "vi8", "vi9", 1)
    a.vtransdw("vi7", "vi4", "vi5", "vi6", 4, "vi10", "vo0", 0)
    a.vtransdw("vi7", "vi4", "vi5", "vi6", 6, "vi10", "vo0", 1)
    a.nop(1)
    a.vstdw("vi8", 2, mode="s0")
    a.vstdw("vi9", 2, mode="s0")
    a.vstdw("vi10", 2, mode="s0")
    a.label(f"{label}_end")
    a.vstdw("vo0", 2, mode="s0")
    a.nop(2)
    a.ret()
    a.nop(2)


def emit_sub_less_mean(a: ca.CevaAsm, label: str) -> None:
    """Take the mean of the 5,600 samples at OUT off them; it also goes to MB_DC."""
    n = OUT_BYTES // 64
    a.label(label)
    a.mov32_r(OUT, 0)
    a.mov32_r(SUMS, 1)
    a.mov32_r(64, "s0")
    a.vmovi(16, 0)              # shift counts: left (or up), right with sign
    a.vmovi(-16, 1)
    a.vxor("vi4", "vi4", "vi4")
    a.vxor("vi5", "vi5", "vi5")
    a.mov32_d(n - 1, 1)
    a.nop(7)
    a.mov_lci0(1)
    a.nop(3)
    a.bkrep(f"{label}_sum")
    a.vlddw(0, "vi0", mode="s0")
    a.nop(1)
    a.vshift("vi0", 0, "vi1")           # I alone
    a.vshift("vi0", 1, "vi2")           # Q
    a.nop(1)
    a.vshift("vi1", 1, "vi1")
    a.vadd32("vi5", "vi2", "vi5")
    a.nop(1)
    a.label(f"{label}_sum")
    a.vadd32("vi4", "vi1", "vi4")
    a.nop(3)
    a.vstdw("vi4", 1, mode="s0")
    a.vstdw("vi5", 1, mode="s0")
    a.nop(2)
    a.mov32_r(SUMS, 1)
    for d in (4, 5):                    # a4, a5 = the sums over the 16 lanes
        a.mov32_d(0, d)
        a.mov32_d(15, 1)
        a.nop(7)
        a.mov_lci0(1)
        a.nop(3)
        a.bkrep(f"{label}_lanes{d}")
        a.ldw(1, 2, post_inc=True)
        a.nop(4)
        a.label(f"{label}_lanes{d}")
        a.add(d, 2, d)
        a.nop(4)
    a.mov32_d(23967, 6)                 # 2^27 / 5600
    a.shift(4, -12, 4)
    a.shift(5, -12, 5)
    a.nop(4)
    a.mpy(4, False, 6, False, 7)
    a.mpy(5, False, 6, False, 8)
    a.nop(6)
    a.shift(7, -15, 7)
    a.shift(8, -15, 8)
    a.mov32_d(0xFFFF, 9)
    a.nop(4)
    a.band(9, 7)
    a.shift(8, 16, 8)
    a.nop(5)
    a.bor(7, 8)
    a.mov32_r(MB_DC, 1)
    a.nop(5)
    a.stw(8, 1)
    a.mov_a_to_a(0, 8)
    a.nop(5)
    a.vmova_a0_vc0()
    a.mov32_r(OUT, 0)
    a.mov32_r(OUT, 1)
    a.nop(3)
    a.vfill(0, "vi3")
    a.mov32_d(n // 2 - 1, 1)
    a.nop(7)
    a.mov_lci0(1)
    a.nop(3)
    a.bkrep(f"{label}_end")
    a.vlddw(0, "vi0", mode="s0")
    a.vlddw(0, "vi1", mode="s0")
    a.vsub16("vi0", "vi3", "vi0")
    a.vsub16("vi1", "vi3", "vi1")
    a.vstdw("vi0", 1, mode="s0")
    a.label(f"{label}_end")
    a.vstdw("vi1", 1, mode="s0")
    a.nop(2)
    a.ret()
    a.nop(2)


def emit_sub_turn(a: ca.CevaAsm, label: str) -> None:
    """TURNED[k] = a0[k] * conj(a1[k]), 512 samples; both may start at any sample."""
    a.label(label)
    a.mov_d_to_r(0, 0)
    a.mov_d_to_r(1, 1)
    a.mov32_r(TURNED, 2)
    a.mov32_r(64, "s0")
    a.mov32_d(7, 1)
    a.nop(7)
    a.mov_lci0(1)
    a.nop(3)
    a.bkrep(f"{label}_end")
    for k in range(4):
        ops = [ca.enc_vlddw(0, f"vi{k}", mode="s0", unit=0), ca.enc_vlddw(1, f"vi{4 + k}", mode="s0", unit=1)]
        a.pkt(*ops)
    for k in range(4):
        a.vmpyxp_conj(f"vi{k}", f"vi{4 + k}", f"vi{8 + k}")
    a.nop(2)
    for k in range(4):
        if k == 3:
            a.label(f"{label}_end")
        a.vstdw(f"vi{8 + k}", 2, mode="s0")
    a.nop(2)
    a.ret()
    a.nop(2)


def load_arg(a: ca.CevaAsm, i: int, areg: int) -> None:
    a.mov32_r(MB_A0 + 4 * i, 4)
    a.nop(2)
    a.ldw(4, areg)


def dma(a: ca.CevaAsm, sub: str) -> None:
    a.nop(4)
    a.call_label(sub)
    a.nop(2)


def build() -> tuple[bytes, bytes, ca.CevaAsm, list[int], list[int]]:
    boot, boot_words = kern.build_clean_bootstrap(boot_addr=BOOT_BASE, stage_addr=STAGE_BASE, entry_pmem=ENTRY)
    a = ca.CevaAsm(PMEM_BASE)
    a.pad_to(ENTRY)
    a.sp_init_dmem()
    a.vec_init(enable_stride=True, include_modg=True)
    a.vlbf(1, "vps0")
    a.vlbf(3, "vmsn0")
    a.nop(3)
    a.mov32_r(MB_OP, 0)
    a.mov32_r(MB_JOBS, 1)
    a.mov32_r(MB_MAGIC, 2)
    a.mov32_d(0, 0)
    a.mov32_d(MAGIC, 1)
    a.nop(4)
    a.stw(0, 0)
    a.stw(0, 1)
    a.nop(2)
    a.stw(1, 2)

    a.label("idle")
    a.mov32_r(MB_OP, 4)
    a.nop(2)
    a.ldw(4, 1)
    a.nop(4)
    a.cmp_eq_zero(1, pr=0)
    for op, _ in OPS.items():
        assert op < 4
        a.cmp_eq_imm4(1, op, pr=op)
    a.nop(2)
    a.br("idle", cc="pr0")
    a.nop(1)
    for op, name in OPS.items():
        a.br(name, cc=f"pr{op}")
        a.nop(1)
    a.br("done")
    a.nop(2)

    def fetch() -> None:                # a0 = the block in the ring
        a.mov32_r(IQ + RING_BLOCK // 2 - HIST * 4, 0)
        a.mov32_r(IQ - HIST * 4, 1)
        a.mov32_r(64, "s0")
        a.nop(3)
        for _ in range(HIST * 4 // 64):
            a.vlddw(0, "vi0", mode="s0")
            a.nop(1)
            a.vstdw("vi0", 1, mode="s0")
        a.nop(2)
        load_arg(a, 0, 0)
        a.mov32_d(RAW, 1)
        a.mov32_d(RING_BLOCK, 2)
        dma(a, "dma_in")
        a.call_label("pick_ring")
        a.nop(2)

    # a1/a2 = where its first N0 and last N1 bytes of samples go
    a.label("op_ring_block")
    fetch()
    a.mov32_d(IQ, 0)
    load_arg(a, 1, 1)
    a.mov32_d(N0, 2)
    dma(a, "dma_out")
    a.mov32_d(IQ + N0, 0)
    load_arg(a, 2, 1)
    a.mov32_d(N1, 2)
    dma(a, "dma_out")
    a.br("done")
    a.nop(2)

    def resample() -> None:             # a0 = the block in the ring; 350 vectors to OUT
        fetch()
        a.call_label("times8")
        a.nop(2)
        a.mov32_r(OUT, 2)
        for piece in range(RING_BLOCK // 8 // PIECE):
            a.mov32_r(OUT + piece * PHASES * 64, 12)    # g4: the transpose needs r0..r6
            a.mov32_d(X8 + (piece * PIECE - 48) * 4, 0)
            a.mov32_d(ROWS, 1)
            a.mov32_d(1, 2)
            a.mov32_d(9, 3)
            a.mov32_d(96 * 4, 4)
            a.mov32_d(64, 5)
            dma(a, "sub_transpose_vtrans")
            a.adds_r(12, 0, 2)
            a.nop(3)
            a.call_label("fir")
            a.nop(2)

    # a1 = where the 5,600 samples at 5.6 MS/s go
    a.label("op_resample")
    resample()
    a.mov32_d(OUT, 0)
    load_arg(a, 1, 1)
    a.mov32_d(OUT_BYTES, 2)
    dma(a, "dma_out")
    a.br("done")
    a.nop(2)

    # a1 = where the bins go, a2 = first sample of the first window in this block (from -TIME_HIST), a3 = how many symbols,
    # a4 = that window's place in the cycle of 35
    a.label("op_bins")
    resample()
    a.call_label("less_mean")
    a.nop(2)
    a.mov32_r(TIME + 5600 * 4, 0)
    a.mov32_r(TIME, 1)
    a.mov32_r(64, "s0")
    a.nop(3)
    for _ in range(TIME_HIST * 4 // 64):
        a.vlddw(0, "vi0", mode="s0")
        a.nop(1)
        a.vstdw("vi0", 1, mode="s0")
    a.nop(2)
    # A piece's 35 rows of 16 lanes to 16 runs of 35. The last tile writes 13 words too many a run: it goes first.
    for piece in range(RING_BLOCK // 8 // PIECE):
        for row, tiles in ((32, 1), (0, 2)):
            a.mov32_d(OUT + (piece * PHASES + row) * 64, 0)
            a.mov32_d(TIME + (TIME_HIST + piece * PHASES * LANES + row) * 4, 1)
            a.mov32_d(tiles, 2)
            a.mov32_d(1, 3)
            a.mov32_d(64, 4)
            a.mov32_d(PHASES * 4, 5)
            dma(a, "sub_transpose_vtrans")
    load_arg(a, 3, 1)
    a.nop(5)
    a.cmp_eq_zero(1, pr=0)
    a.nop(3)
    a.br("done", cc="pr0")
    a.nop(2)
    load_arg(a, 2, 0)
    a.mov32_d(TIME + TIME_HIST * 4, 2)
    a.mov32_d(BINS, 3)
    a.nop(5)
    a.shift(0, 2, 0)
    a.nop(5)
    a.add(0, 2, 0)
    a.mov32_r(FFT_IN, 4)
    a.mov32_r(FFT_OUT, 5)
    a.mov32_r(FFT_LEFT, 6)
    a.nop(5)
    a.stw(0, 4)
    a.stw(3, 5)
    a.stw(1, 6)
    a.nop(2)

    a.label("bins_loop")                # a4 = the window's place in the cycle, kept in the mailbox
    a.mov32_r(FFT_IN, 4)
    a.nop(2)
    a.ldw(4, 0)
    load_arg(a, 4, 1)
    a.mov32_d(TURN, 2)
    a.nop(5)
    a.shift(1, 2, 1)
    a.nop(5)
    a.add(1, 2, 1)
    dma(a, "turn")
    a.mov32_r(FFT_ARG, 4)
    a.mov32_d(TURNED, 0)
    a.nop(5)
    a.stw(0, 4)
    a.nop(2)
    kern.emit_fourstep_fft_body(a, FFT512, FFT_TABLES, FFT_ARG, FFT_OUT, 0)
    # on to the next symbol
    a.mov32_r(FFT_IN, 4)
    a.mov32_r(FFT_OUT, 5)
    a.mov32_r(MB_A0 + 16, 6)
    a.mov32_r(FFT_LEFT, 7)
    a.nop(2)
    a.ldw(4, 0)
    a.ldw(5, 1)
    a.ldw(6, 2)
    a.ldw(7, 3)
    a.mov32_d(SYMBOL * 4, 4)
    a.mov32_d(2048, 5)
    a.mov32_d(35 - SYMBOL % 35, 6)
    a.nop(5)
    a.add(0, 4, 0)
    a.add(1, 5, 1)
    a.sub(2, 6, 2)                      # the place goes on by 544, less a cycle if it is past one
    a.sub_imm(3, 1, 3)
    a.nop(5)
    a.shift(2, -31, 7)                  # all ones if below 0
    a.mov32_d(35, 8)
    a.nop(5)
    a.band(7, 8)
    a.nop(5)
    a.add(2, 8, 2)
    a.stw(0, 4)
    a.stw(1, 5)
    a.stw(3, 7)
    a.nop(4)
    a.stw(2, 6)
    a.cmp_eq_zero(3, pr=0)
    a.nop(3)
    a.br("bins_out", cc="pr0")
    a.nop(2)
    a.br("bins_loop")
    a.nop(4)
    a.label("bins_out")
    a.mov32_d(BINS, 0)
    load_arg(a, 1, 1)
    load_arg(a, 3, 2)
    a.nop(5)
    a.shift(2, 11, 2)
    dma(a, "dma_out")
    a.br("done")
    a.nop(2)

    a.label("done")
    a.mov32_r(MB_JOBS, 4)
    a.mov32_r(MB_OP, 1)
    a.nop(2)
    a.ldw(4, 1)
    a.nop(4)
    a.add_imm(1, 1, 1)
    a.mov32_d(0, 0)
    a.nop(5)
    a.stw(1, 4)
    a.nop(2)
    a.stw(0, 1)
    a.nop(2)
    a.br("idle")
    a.nop(4)

    kern.emit_sub_ddma(a, is_out=False, label="dma_in")
    kern.emit_sub_ddma(a, is_out=True, label="dma_out")
    emit_sub_pick_even(a, "pick_ring", RAW, IQ, RING_BLOCK)
    emit_sub_times8(a, "times8", IQ - HIST * 4, X8 - HIST * 4, RING_BLOCK // 2 + HIST * 4)
    kern.emit_sub_transpose_vtrans(a)
    emit_sub_fir(a, "fir")
    emit_sub_less_mean(a, "less_mean")
    emit_sub_turn(a, "turn")
    kern.emit_sub_bitrev_stage0(a, 1, "sub_stage0_v1")
    for div2 in (False, True):
        kern.emit_sub_fft_stage(a, 1, div2, f"sub_stage_v1_{'div2' if div2 else 'nosc'}")
    kern.emit_sub_twiddle_mul(a)
    kern.emit_sub_r4_stage0_v2(a, True, "sub_r4_stage0_v2_div2")
    kern.emit_sub_r4_stage2_v2(a, False, "sub_r4_stage2_v2_div4")     # /2: see FFT512
    code, words = a.finalize(align_bytes=32)
    assert len(code) < 0x3F000
    # PMEM in pieces of 4 KiB, as the stock loader does
    parts = [(1, PMEM_BASE + o, code[o:o + 4096]) for o in range(0, len(code), 4096)]
    return boot, dsp_container.pack_container(
        parts + [(2, COEF, coef_blob()), (2, FFT_TABLES.base_dmem, FFT_TABLES.blob)]), a, words, boot_words


class Sim(ceva_sim.CevaSim):
    """The simulator, with DMA that moves data."""

    def _exec_packet(self, idx: int, pc: int) -> int:
        self.cpm.pop(0x24, None)
        n = super()._exec_packet(idx, pc)
        ctl = self.cpm.get(0x24)
        if ctl:
            ext, dm, size = self.cpm[0x1C], self.cpm[0x20], ctl & 0xFFFFFF
            assert ext % 16 == 0 and dm % 16 == 0 and size % 16 == 0
            src, dst = (dm, ext) if ctl >> 24 == 0x5C else (ext, dm)
            for o in range(0, size, 4):
                self.write_u32(dst + o, self.read_u32(src + o))
        return n


def verify(a: ca.CevaAsm, words: list[int], boot_words: list[int], image: bytes) -> None:
    b = ceva_sim.CevaSim(boot_words, base_addr=BOOT_BASE, strict_timing=True, cpm_regs={0x10: 0, 0x24: 0})
    b.load_bytes(STAGE_BASE, image)
    try:
        b.run(start_addr=BOOT_BASE, max_packets=5000)
        raise AssertionError("the loader does not leave for the image")
    except ceva_sim.SimError as e:
        assert f"0x{ENTRY:08x}" in str(e), e

    idle = a.labels["idle"]
    s = Sim(words, base_addr=PMEM_BASE, strict_timing=True)
    for sec in dsp_container.parse_container(image)[0]:
        if sec.sec_type == 2:
            s.load_bytes(sec.dst_addr, sec.payload)
    s.run(start_addr=ENTRY, stop_at={idle}, max_packets=500)
    assert s.read_u32(MB_MAGIC) == MAGIC and s.read_u32(MB_OP) == 0

    def job(op: int, *args: int) -> int:
        for i, v in enumerate(args):
            s.write_u32(MB_A0 + 4 * i, v)
        s.write_u32(MB_OP, op)
        p0, jobs = s.pkt, s.read_u32(MB_JOBS)
        nxt = s._exec_packet((idle - PMEM_BASE) // 2, idle)
        s.pkt += 1
        s.run(start_addr=PMEM_BASE + 2 * nxt, stop_at={idle}, max_packets=s.pkt + 200_000)
        assert s.read_u32(MB_OP) == 0 and s.read_u32(MB_JOBS) == jobs + 1
        return s.pkt - p0

    rnd = random.Random(1)
    src, d0, d1 = 0x732F0000 + 2 * RING_BLOCK, 0x732C0040, 0x732D0000

    def block() -> list[tuple[int, int]]:   # 12-bit samples, full scale in places
        iq = [(rnd.choice((2047, -2048)), rnd.choice((2047, -2048))) if k % 1000 < 40 else
              (rnd.randint(-700, 700), rnd.randint(-700, 700)) for k in range(RING_BLOCK // 8)]
        for k, (i, q) in enumerate(iq):
            s.write_u32(src + 8 * k, i & 0xFFFF | (q & 0xFFFF) << 16)
            s.write_u32(src + 8 * k + 4, 0xDEAD0000 | k)
        return iq

    iq = block()
    n = job(OP_RING_BLOCK, src, d0, d1)
    got = [s.read_u32(d0 + o) for o in range(0, N0, 4)] + [s.read_u32(d1 + o) for o in range(0, N1, 4)]
    assert got == [i & 0xFFFF | (q & 0xFFFF) << 16 for i, q in iq], "samples differ"
    assert s.read_u32(d0 + N0) == 0 and s.read_u32(d1 + N1) == 0 and s.read_u32(d0 - 4) == 0
    print(f"ring block: {n} packets without the DMA")

    def resampled(x: list[tuple[int, int]]) -> list[list[tuple[int, int]]]:    # [piece * 35 + output][lane]
        rows = []
        for piece in range(10):
            for p in range(PHASES):
                row = []
                for lane in range(LANES):
                    b = HIST + piece * PIECE + lane * 96 + FIRST[p]
                    sr = si = 0
                    for (i, q), (cr, ci) in zip(x[b:b + TAPS], TAPS_Q15[p]):
                        sr += (8 * i * cr + 8 * q * ci) >> 15
                        si += (8 * q * cr - 8 * i * ci) >> 15
                    row.append((sr, si))
                rows.append(row)
        return rows

    iq2 = block()
    n = job(OP_RESAMPLE, src, d1)
    at = 0
    for k, row in enumerate(resampled(iq[-HIST:] + iq2)):
        for lane, (sr, si) in enumerate(row):
            assert s.read_u32(d1 + at) == sr & 0xFFFF | (si & 0xFFFF) << 16, f"resampled: row {k} lane {lane} differs"
            at += 4
    assert at == OUT_BYTES and s.read_u32(d1 + at) == got[(d1 + at - d1) // 4 + N0 // 4]
    print(f"resample: {n} packets without the DMA")
    verify_bins(s, job, block, resampled, iq2, src, d1)


def verify_bins(s: Sim, job, block, resampled, before, src: int, dst: int) -> None:
    """Two blocks in a row: the second one's first window begins in the first."""
    eps = 0.13
    turn = [cmath.exp(-2j * math.pi * (3 * k / 35 + eps * k / 512)) for k in range(562)]
    for k, t in enumerate(turn):
        s.write_u32(TURN + 4 * k, round(32767 * t.real) & 0xFFFF | (round(-32767 * t.imag) & 0xFFFF) << 16)
    s16 = lambda v: v - 0x10000 if v & 0x8000 else v
    word = lambda v: complex(s16(v & 0xFFFF), s16(v >> 16))
    time: list[complex] = []
    for first, count, place in ((300, 9, 11), (300 + 9 * 544 - 5600, 11, (11 + 9 * 19) % 35), (0, 0, 0)):
        iq = block()
        rows = resampled(before[-HIST:] + iq)
        before = iq
        x = [complex(*rows[t * PHASES + p][lane]) for t in range(10) for lane in range(LANES) for p in range(PHASES)]
        n = job(OP_BINS, src, dst, first & 0xFFFFFFFF, count, place)
        dc = word(s.read_u32(MB_DC))
        assert abs(dc - sum(x) / 5600) < 2, f"mean: {dc} for {sum(x) / 5600}"
        assert s.read_u32(MB_A0 + 8) == first & 0xFFFFFFFF
        time = time[-TIME_HIST:] + [v - dc for v in x]
        base = len(time) - 5600
        signal = noise = 0.0
        for sym in range(count):
            at, r = base + first + sym * SYMBOL, (place + sym * 19) % 35
            want = fft([time[at + k] * turn[r + k] / 32 for k in range(512)])
            for k in range(512):
                have = word(s.read_u32(dst + sym * 2048 + 4 * k))
                signal += abs(want[k]) ** 2
                noise += abs(want[k] - have) ** 2
        if count:
            print(f"bins: {count} symbols, {n} packets without the DMA, error {10 * math.log10(noise / signal):.1f} dB")
            assert noise < signal * 1e-5
        else:
            print(f"bins: no symbol, {n} packets without the DMA")


def fft(x: list[complex]) -> list[complex]:
    if len(x) == 1:
        return x
    even, odd = fft(x[::2]), fft(x[1::2])
    t = [cmath.exp(-2j * math.pi * k / len(x)) * v for k, v in enumerate(odd)]
    return [a + b for a, b in zip(even, t)] + [a - b for a, b in zip(even, t)]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args()
    boot, image, a, words, boot_words = build()
    verify(a, words, boot_words, image)
    rc = 0
    for name, data in (("fpvos_dsp_boot.bin", boot), ("fpvos_dsp.bin", image)):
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
