#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
dsp_kernels.py — 100% Clean-Room CEVA-XC DSP Bootstrap, DDMA, SIMD & Four-Step FFT Library.

Generates all Sparrow2 CEVA-XC DSP code and mathematical twiddle tables from scratch
using only silicon-verified instructions in `ceva_asm.py` (zero proprietary DJI
binary bytes, zero proprietary binary inputs).

Included clean-room components:
  1. Bootstrap loader (`0x73340000`): initializes `modg=0x1B`, DMEM stack, dual vector
     units (`vux=1`, `stride0=0x0C`, `stride1=0`, `vps0=1`, `vmsn0=3`), walks the
     32-byte section container at `0x73200000` using hardware PDMA (PMEM) & DDMA (DMEM),
     and jumps to PMEM `0x000002d0`.
  2. Hardware 128-bit DDMA (`OP_DDMA_IN`, `OP_DDMA_OUT`) via CPM `0x1C`/`0x20`/`0x24`.
  3. 16-wide SIMD kernels: `OP_CMUL_CONJ`, single-pass `OP_CP_PROD`, `OP_CONJ`,
     `OP_VAVG`, and exact `OP_POWER`.
  4. Unified Four-Step 16-wide SIMD FFT engine supporting ALL 6 power-of-2 sizes
     (`fft64`, `fft128`, `fft256`, `fft512`, `fft1024`, `fft2048`) plus `OP_IFFT1024`,
     using exact drop-in scaling (`1/8 .. 1/128`), Radix-4+4+2 butterflies with fused
     2D inter-stage twiddles, and a 4x4 register-tiled transpose.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import struct

import ceva_asm as ca


# ---- Clean-room DMEM layout for FFT tables & internal scratch ----------------
# Sits inside the reserved 0x00016C00..0x0001FFFF region (below caller buffers >= 0x20000).
CLEAN_DMEM_TBL_BASE    = 0x00016C00
CLEAN_FFT_SCRATCH_A    = 0x0001C800  # 2 KiB internal scratch (fft64/128/256/512)
CLEAN_FFT_SCRATCH_B    = 0x0001D000  # 1 KiB second scratch (fft64/128 padded 16x64 B)

# Scratch parameter slots inside the low RPC mailbox page (0x0100..0x01FF)
DSP_WORK_DMEM          = 0x00000140  # 8 x u32 scratch words for subroutine args/saved ptrs


@dataclass(frozen=True)
class FftSpec:
    name: str
    op_id: int
    n: int
    r: int                     # Pass 1 column FFT length (rows)
    c: int                     # Pass 2 column FFT length (cols)
    scale_div: int             # Total output divisor power-of-two scaling (8..128)
    s1: tuple[bool, ...]       # Per-stage /2 flags for Pass 1 (length log2(r))
    s2: tuple[bool, ...]       # Per-stage /2 flags for Pass 2 (length log2(c))
    needs_scratch_arg: bool    # True if caller passes a2=scratch (64, 1024, 2048)
    pad_pass2: bool            # True if r < 16 (fft64/128): transpose into 64-B-padded rows


FFT_SPECS: tuple[FftSpec, ...] = (
    FftSpec("fft64",   1,   64,  4, 16,   8, (False, True),                            (False, True, False, True),       True,  True),
    FftSpec("fft128",  2,  128,  8, 16,  16, (False, True, True),                      (False, True, False, True),       False, True),
    FftSpec("fft256",  3,  256, 16, 16,  16, (False, True, False, True),               (False, True, False, True),       False, False),
    FftSpec("fft512",  4,  512, 32, 16,  32, (False, False, True, False, True),        (False, True, True, True),        False, False),
    FftSpec("fft1024", 5, 1024, 32, 32,  64, (False, False, True, False, True),        (False, True, True, True, True),  True,  False),
    FftSpec("fft2048", 6, 2048, 64, 32, 128, (False, False, True, False, True, True),  (False, True, True, True, True),  True,  False),
)


@dataclass(frozen=True)
class FftTableLayout:
    base_dmem: int
    blob: bytes
    # Stage twiddle tables (each entry is 64 B = 16 identical packed int16 {cos, +sin})
    # Keyed by (half, div2) -> DMEM address of `half` 64-byte twiddle vectors
    stage_tw: dict[tuple[int, bool], int]
    # Radix-4 Stage 2+3 Q14 twiddle table (12 x 64 B = 768 B):
    # for k=0..3, 3 consecutive 64-B broadcast vectors [W_16^(2k), W_16^k, W_16^(3k)]
    r4_w16_tw: int
    # 2D inter-stage twiddle matrices W_N^(r*c) for each N -> DMEM address (N * 4 bytes)
    tw2d: dict[int, int]
    # Bit-reversal byte-offset tables keyed by (R, row_bytes) -> DMEM address (R * 4 bytes)
    bitrev: dict[tuple[int, int], int]


def _pack_tw(k: int, n: int, div2: bool = False) -> int:
    """Pack conj(W_N^k) = cos(2*pi*k/N) + j*sin(2*pi*k/N) as uint32 {lo=I, hi=Q}."""
    sc = 16384.0 if div2 else 32767.0
    ang = 2.0 * math.pi * k / n
    re = int(round(sc * math.cos(ang)))
    im = int(round(sc * math.sin(ang)))
    return (re & 0xFFFF) | ((im & 0xFFFF) << 16)


def _bitrev(x: int, bits: int) -> int:
    r = 0
    for _ in range(bits):
        r = (r << 1) | (x & 1)
        x >>= 1
    return r


def build_fft_tables(
    base_dmem: int = CLEAN_DMEM_TBL_BASE,
    specs: tuple[FftSpec, ...] = FFT_SPECS,
) -> FftTableLayout:
    """
    Generate all mathematical Q15/Q14 twiddle and bit-reversal tables in a single
    32-byte-aligned DMEM blob starting at `base_dmem`.
    """
    buf = bytearray()

    def _align(n: int) -> None:
        rem = len(buf) % n
        if rem:
            buf.extend(b"\x00" * (n - rem))

    def _append_u32s(vals: list[int], align: int = 4) -> int:
        _align(align)
        addr = base_dmem + len(buf)
        buf.extend(struct.pack(f"<{len(vals)}I", *vals))
        return addr

    # 1. Determine which (half, div2) stage twiddle tables are actually needed
    needed_stage_tw: set[tuple[int, bool]] = set()
    needed_bitrev: set[tuple[int, int]] = set()
    for sp in specs:
        v1 = max(1, sp.c // 16)
        v2 = 1 if sp.pad_pass2 else max(1, sp.r // 16)
        needed_bitrev.add((sp.r, v1 * 64))
        needed_bitrev.add((sp.c, v2 * 64))
        if sp.n == 1024:
            # Radix-4 Stage 0+1 + Radix-4 Stage 2+3 + Radix-2 Stage 4 (half=16, div2=True)
            needed_stage_tw.add((16, True))
        elif sp.n == 2048:
            # Pass 1: R4(0+1) + R4(2+3) + R2(half=16, div2) + R2(half=32, div2) fused
            needed_stage_tw.add((16, True))
            needed_stage_tw.add((32, True))
            for st in range(1, sp.c.bit_length() - 1):
                needed_stage_tw.add((1 << st, sp.s2[st]))
        elif sp.n == 512:
            # Pass 1: R2 (v1=1); Pass 2: R4(0+1) + R4(2+3) (v2=2)
            for st in range(1, sp.r.bit_length() - 1):
                needed_stage_tw.add((1 << st, sp.s1[st]))
        else:
            for st in range(1, sp.r.bit_length() - 1):
                needed_stage_tw.add((1 << st, sp.s1[st]))
            for st in range(1, sp.c.bit_length() - 1):
                needed_stage_tw.add((1 << st, sp.s2[st]))

    stage_tw: dict[tuple[int, bool], int] = {}
    for half, div2 in sorted(needed_stage_tw):
        step = half << 1
        words: list[int] = []
        for k in range(half):
            w = _pack_tw(k, step, div2=div2)
            words.extend([w] * 16)  # 64-byte broadcast vector
        stage_tw[(half, div2)] = _append_u32s(words, align=64)

    # 1b. Radix-4 Stage 2+3 Q14 twiddle table (12 x 64 B = 768 B)
    r4_words: list[int] = []
    for k in range(4):
        for mult in (2 * k, k, 3 * k):
            w = _pack_tw(mult, 16, div2=True)
            r4_words.extend([w] * 16)
    r4_w16_tw = _append_u32s(r4_words, align=64)

    # 2. 2D inter-stage twiddles W_N^(r*c) for each FFT spec
    tw2d: dict[int, int] = {}
    for sp in specs:
        words = [_pack_tw(r * c, sp.n, div2=False) for r in range(sp.r) for c in range(sp.c)]
        tw2d[sp.n] = _append_u32s(words, align=64)

    # 3. Bit-reversal byte-offset tables for Stage 0
    bitrev: dict[tuple[int, int], int] = {}
    for r_len, row_bytes in sorted(needed_bitrev):
        bits = r_len.bit_length() - 1
        offs = [_bitrev(i, bits) * row_bytes for i in range(r_len)]
        bitrev[(r_len, row_bytes)] = _append_u32s(offs, align=4)

    _align(32)
    assert base_dmem + len(buf) <= CLEAN_FFT_SCRATCH_A, (
        f"FFT tables ({base_dmem + len(buf):#x}) overlap scratch ({CLEAN_FFT_SCRATCH_A:#x})!"
    )
    return FftTableLayout(
        base_dmem=base_dmem,
        blob=bytes(buf),
        stage_tw=stage_tw,
        r4_w16_tw=r4_w16_tw,
        tw2d=tw2d,
        bitrev=bitrev,
    )


# ---- 1. Clean-Room Bootstrap Loader (`0x73340000`, clean-room loader) ---

def build_clean_bootstrap(
    boot_addr: int = 0x73340000,
    stage_addr: int = 0x73200000,
    entry_pmem: int = 0x000002D0,
) -> tuple[bytes, list[int]]:
    """
    Build a 100% clean-room CEVA-XC bootstrap loader staged at `boot_addr` (0x73340000).

    Sequence:
      1. Disable scalar store saturation (`modg = 0x1B`), switch SP to local DMEM
         (`0x0007EFFC`), enable dual vector units + 64B stride + signed Q15 multiply.
      2. Walk the standard 32-byte section header table starting at `stage_addr` (0x73200000):
           - `type == 0`: terminator -> jump to `entry_pmem` (`0x000002D0`).
           - `type == 1` (PMEM, `dst < 0x100000`): hardware PDMA (`CPM 0x08/0x0C/0x10`)
             + poll `CPM 0x10` bit 29 until idle.
           - `type == 2` (DMEM, `dst < 0x80000`): hardware DDMA IN (`CPM 0x1C/0x20/0x24`,
             ctl `0x1C000000 | size`) + poll `CPM 0x24` bit 29 until idle.
      3. Branch to `entry_pmem` (`SQ.br{t} entry_pmem`).
    """
    asm = ca.CevaAsm(boot_addr)
    asm.nop(2)
    asm.sp_init_dmem()
    asm.vec_init(enable_stride=True, include_modg=True)
    asm.vlbf(1, "vps0")    # >> 15 (Q15)
    asm.vlbf(3, "vmsn0")   # signed vector multiply
    asm.nop(2)

    # a7 = current cursor in SHARERAM container (starts at 0x73200000)
    asm.mov32_d(stage_addr, 7)
    asm.nop(4)

    asm.label("sec_loop")
    asm.mov_d_to_r(4, 7)             # r4 = cursor
    asm.nop(2)
    asm.ldw(4, 1, post_inc=True)     # a1 = sec_type
    asm.ldw(4, 2, post_inc=True)     # a2 = size
    asm.ldw(4, 3, post_inc=True)     # a3 = dst_addr
    asm.add_imm(7, 32, 7)            # a7 = payload_ptr (cursor + 32)
    asm.nop(4)                       # 5-pkt LS0.ld -> cmp_eq
    asm.cmp_eq_zero(1, pr=0)         # pr0 = (type == 0)
    asm.cmp_eq_zero(2, pr=1)         # pr1 = (size == 0)
    asm.cmp_eq_imm4(1, 1, pr=2)      # pr2 = (type == 1: PMEM)
    asm.cmp_eq_imm4(1, 2, pr=3)      # pr3 = (type == 2: DMEM)
    asm.nop(2)
    asm.br("boot_done", cc="pr0")
    asm.nop(1)
    asm.br("sec_loop", cc="pr1")     # zero-sized section: payload_ptr == next header
    asm.nop(1)
    asm.br("try_pmem", cc="pr2")
    asm.nop(1)
    asm.br("try_dmem", cc="pr3")
    asm.nop(1)
    asm.br("sec_next")
    asm.nop(2)

    # PMEM section: require dst_addr < 0x100000 (skip external 0x73340000 if present)
    asm.label("try_pmem")
    asm.shift(3, -20, 5, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br("do_pdma", cc="pr0")
    asm.nop(1)
    asm.br("sec_next")
    asm.nop(2)

    asm.label("do_pdma")
    asm.mov_d_to_r(9, 7)             # g1 = payload_ptr (ext src)
    asm.mov12_r(0x008, "r1")         # CPM 0x08 = PDMA_SRC
    asm.nop(2)
    asm.cpm_out("g1", 1)
    asm.mov_d_to_r(9, 3)             # g1 = dst_addr (PMEM dst)
    asm.mov12_r(0x00C, "r1")         # CPM 0x0C = PDMA_DST
    asm.nop(2)
    asm.cpm_out("g1", 1)
    asm.mov_d_to_r(9, 2)             # g1 = size (starts PDMA!)
    asm.mov12_r(0x010, "r1")         # CPM 0x10 = PDMA_CTL
    asm.nop(2)
    asm.cpm_out("g1", 1)
    asm.nop(12)
    asm.label("pdma_wait")
    asm.cpm_in(1, "g1")
    asm.nop(6)
    asm.tsts_bit(1, 29, "prs0")
    asm.nop(1)
    asm.br_abs("pdma_wait", cc="prs0")
    asm.nop(2)
    asm.br("sec_next")
    asm.nop(2)

    # DMEM section: require dst_addr < 0x80000 (512 KiB local DMEM)
    asm.label("try_dmem")
    asm.shift(3, -19, 5, logical=True)
    asm.nop(4)
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br("do_ddma", cc="pr0")
    asm.nop(1)
    asm.br("sec_next")
    asm.nop(2)

    asm.label("do_ddma")
    asm.mov_d_to_r(9, 7)             # g1 = payload_ptr (ext src)
    asm.mov12_r(0x01C, "r1")         # CPM 0x1C = DDMA_EXT
    asm.nop(2)
    asm.cpm_out("g1", 1)
    asm.mov_d_to_r(9, 3)             # g1 = dst_addr (DMEM dst)
    asm.mov12_r(0x020, "r1")         # CPM 0x20 = DDMA_INT
    asm.nop(2)
    asm.cpm_out("g1", 1)
    asm.mov32_d(0x1C000000, 6)       # DDMA IN control word
    asm.nop(4)
    asm.bor(2, 6)                    # a6 = 0x1C000000 | size
    asm.nop(4)
    asm.mov_d_to_r(9, 6)             # g1 = ctl | size
    asm.mov12_r(0x024, "r1")         # CPM 0x24 = DDMA_CTL
    asm.nop(2)
    asm.cpm_out("g1", 1)
    asm.nop(12)
    asm.label("ddma_wait")
    asm.cpm_in(1, "g1")
    asm.nop(6)
    asm.tsts_bit(1, 29, "prs0")
    asm.nop(1)
    asm.br_abs("ddma_wait", cc="prs0")
    asm.nop(2)

    # Advance cursor past payload to next section header
    asm.label("sec_next")
    asm.add(7, 2, 7)                 # a7 += size
    asm.nop(4)
    asm.br("sec_loop")
    asm.nop(2)

    # Jump into loaded PMEM entry point
    asm.label("boot_done")
    asm.nop(2)
    asm.emit(ca.enc_br_abs(entry_pmem, taken=True))
    asm.nop(4)

    return asm.finalize(align_bytes=32)


# ---- 2. Clean-Room Hardware DDMA & SIMD Vector Kernels ----------------------

def emit_sub_ddma(asm: ca.CevaAsm, is_out: bool, label: str) -> None:
    """
    Leaf 128-bit hardware DDMA subroutine.
      - IN  (`is_out=False`): a0 = ext_shareram, a1 = dmem, a2 = nbytes
      - OUT (`is_out=True`) : a0 = dmem, a1 = ext_shareram, a2 = nbytes
    Uses CPM 0x1C (EXT), 0x20 (INT), 0x24 (CTL = 0x1C000000 IN / 0x5C000000 OUT | nbytes).
    """
    asm.label(label)
    ext_a = 1 if is_out else 0
    int_a = 0 if is_out else 1
    ctl   = 0x5C000000 if is_out else 0x1C000000

    asm.mov_d_to_r(9, ext_a)         # g1 = ext_addr
    asm.mov12_r(0x01C, "r1")         # CPM 0x1C = DDMA_EXT
    asm.nop(2)
    asm.cpm_out("g1", 1)

    asm.mov_d_to_r(9, int_a)         # g1 = int_dmem_addr
    asm.mov12_r(0x020, "r1")         # CPM 0x20 = DDMA_INT
    asm.nop(2)
    asm.cpm_out("g1", 1)

    asm.mov32_d(ctl, 3)
    asm.nop(4)
    asm.bor(2, 3)                    # a3 = ctl | nbytes
    asm.nop(4)
    asm.mov_d_to_r(9, 3)             # g1 = ctl | nbytes
    asm.mov12_r(0x024, "r1")         # CPM 0x24 = DDMA_CTL
    asm.nop(2)
    asm.cpm_out("g1", 1)
    asm.nop(12)                      # wait for DDMA engine to assert busy bit 29

    wlbl = f"{label}_wait"
    asm.label(wlbl)
    asm.cpm_in(1, "g1")              # SC.in{dw,cpm} (r1), g1 (0xB3B8 0xA121)
    asm.nop(6)                       # silicon: SC.in{dw,cpm} latency = 7 packets
    asm.tsts_bit(1, 29, "prs0")
    asm.nop(1)
    asm.br_abs(wlbl, cc="prs0")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_conj(asm: ca.CevaAsm, label: str = "sub_conj") -> None:
    """
    Leaf 16-wide SIMD in-place complex conjugate: buf[k] = {I, -Q}.
    Inputs: a0 = buf_dmem, a2 = N (multiple of 16 >= 16).
    2-vector interleaved fast path (ZERO NOPs, 10 pkts / 32 samples) + 1-vector tail.
    """
    asm.label(label)
    asm.mov_d_to_r(0, 0)             # r0 = src
    asm.mov_d_to_r(1, 0)             # r1 = dst
    asm.mov32_r(0x40, "s0")          # 64 B / step (16 complex samples)
    asm.shift(2, -4, 3, logical=True)  # a3 = N / 16 (total vecs)
    asm.shift(2, -5, 4, logical=True)  # a4 = N / 32 (2-vec pairs)
    asm.mov32_d(0xFFFF0000, 0)       # mask to invert Q halfword only
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.add(4, 4, 5)                 # a5 = 2 * (N / 32)
    asm.nop(1)
    asm.vfill(0, "vi6")              # vi6 = 0xFFFF0000
    asm.mov32_d(0x00010000, 0)       # +1 to Q halfword (-Q = ~Q + 1)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.sub(3, 5, 5)                 # a5 = (N / 16) & 1 (remainder)
    asm.cmp_eq_zero(4, pr=0)         # pr0 = (pairs == 0)
    asm.vfill(0, "vi7")              # vi7 = 0x00010000
    asm.sub_imm(4, 1, 4)             # a4 = pairs - 1
    asm.nop(1)
    asm.br(f"{label}_tail", cc="pr0")
    asm.nop(6)                       # dist sub_imm(4) -> mov_lci0 >= 8
    asm.mov_lci0(4)
    asm.nop(3)

    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.vlddw(0, "vi0", mode="s0", unit=1)                                              # pkt 0
    asm.pkt(ca.enc_vlddw(0, "vi2", mode="s0", unit=1), ca.enc_vb_alu("vxor", "vi0", "vi6", "vi1"))  # pkt 1
    asm.vxor("vi2", "vi6", "vi3")                                                       # pkt 2
    asm.vadd16("vi1", "vi7", "vi4")                                                     # pkt 3 (dist vi1=2)
    asm.pkt(ca.enc_vstdw("vi4", 1, mode="s0"), ca.enc_vb_alu("vadd16", "vi3", "vi7", "vi5"))  # pkt 4
    asm.label(endl)
    asm.vstdw("vi5", 1, mode="s0")                                                      # pkt 5
    asm.nop(2)                       # mandatory loop tail

    asm.label(f"{label}_tail")
    asm.cmp_eq_zero(5, pr=0)
    asm.nop(2)
    asm.br(f"{label}_done", cc="pr0")
    asm.nop(2)
    asm.vlddw(0, "vi0", mode="s0", unit=1)
    asm.vxor("vi0", "vi6", "vi1")
    asm.nop(1)
    asm.vadd16("vi1", "vi7", "vi4")
    asm.vstdw("vi4", 1, mode="s0")

    asm.label(f"{label}_done")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_cmul_conj_3(asm: ca.CevaAsm, label: str = "sub_cmul_conj_3") -> None:
    """
    Leaf 16-wide Q15 SIMD complex conjugate multiply:
      dst[k] = (srcB[k] * conj(srcA[k])) >> 15
    Inputs: a0 = srcA (conjugated), a1 = srcB, a2 = N (multiple of 16 >= 16), a3 = dst.
    Serves BOTH OP_CMUL_CONJ (dst = srcB) AND single-pass OP_CP_PROD (srcB = x_lag, dst = out)!
    4-vector interleaved fast path (ZERO NOPs, 18 pkts / 64 samples = 2.0x speedup) + 1-vec tail.
    """
    asm.label(label)
    asm.vlbf(1, "vps0")              # >> 15
    asm.vlbf(3, "vmsn0")             # signed
    asm.mov_d_to_r(0, 0)             # r0 = srcA
    asm.mov_d_to_r(1, 1)             # r1 = srcB
    asm.mov_d_to_r(2, 3)             # r2 = dst
    asm.mov32_r(0x40, "s0")
    asm.shift(2, -4, 4, logical=True)  # a4 = N / 16 (total vecs)
    asm.shift(2, -6, 5, logical=True)  # a5 = N / 64 (4-vec quads)
    asm.nop(4)
    asm.shift(5, 2, 6, logical=True)   # a6 = 4 * (N / 64)
    asm.cmp_eq_zero(5, pr=0)
    asm.sub_imm(5, 1, 7)               # a7 = quads - 1
    asm.nop(3)
    asm.sub(4, 6, 6)                   # a6 = (N / 16) & 3 (remainder vecs 0..3)
    asm.br(f"{label}_rem", cc="pr0")
    asm.nop(4)                         # dist sub_imm(7) -> mov_lci0 >= 8
    asm.mov_lci0(7)
    asm.nop(3)

    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))   # pkt 0: A0, B0
    asm.pkt(ca.enc_vlddw(0, "vi2", mode="s0", unit=0), ca.enc_vlddw(1, "vi3", mode="s0", unit=1))   # pkt 1: A1, B1
    asm.pkt(ca.enc_va_vmpyxp_conj("vi1", "vi0", "vi8"), ca.enc_vlddw(0, "vi4", mode="s0", unit=0))  # pkt 2: out0, A2
    asm.pkt(ca.enc_va_vmpyxp_conj("vi3", "vi2", "vi9"), ca.enc_vlddw(1, "vi5", mode="s0", unit=0))  # pkt 3: out1, B2
    asm.pkt(ca.enc_vlddw(0, "vi6", mode="s0", unit=0), ca.enc_vlddw(1, "vi7", mode="s0", unit=1))   # pkt 4: A3, B3
    asm.vmpyxp_conj("vi5", "vi4", "vi10")                                                           # pkt 5: out2
    asm.pkt(ca.enc_vstdw("vi8", 2, mode="s0"), ca.enc_va_vmpyxp_conj("vi7", "vi6", "vi11"))         # pkt 6: st0, out3 (dist vi8=4)
    asm.vstdw("vi9",  2, mode="s0")                                                                 # pkt 7: st1 (dist vi9=4)
    asm.nop(1)                                                                                      # pkt 8: dist vi10=4 -> pkt 9
    asm.vstdw("vi10", 2, mode="s0")                                                                 # pkt 9: st2 (dist vi10=4)
    asm.label(endl)
    asm.vstdw("vi11", 2, mode="s0")                                                                 # pkt 10: st3 (dist vi11=4)
    asm.nop(2)

    asm.label(f"{label}_rem")
    asm.nop(4)                       # ensure a6 ready if jumped straight from br
    asm.cmp_eq_zero(6, pr=0)
    asm.nop(2)
    asm.br(f"{label}_done", cc="pr0")
    asm.nop(2)
    asm.sub_imm(6, 1, 6)
    asm.nop(7)
    asm.mov_lci0(6)
    asm.nop(3)
    rendl = f"{label}_rem_end"
    asm.bkrep(rendl)
    asm.vlddw(0, "vi0", mode="s0", unit=1)
    asm.vlddw(1, "vi1", mode="s0", unit=0)
    asm.vmpyxp_conj("vi1", "vi0", "vi4")
    asm.nop(3)
    asm.label(rendl)
    asm.vstdw("vi4", 2, mode="s0")
    asm.nop(2)

    asm.label(f"{label}_done")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_vavg(asm: ca.CevaAsm, label: str = "sub_vavg") -> None:
    """
    Leaf 16-wide SIMD vector average matching stock leaf_17c5c ABI:
      A_new[k] = (A[k] >> 1) + (B[k] >> 1), B_new[k] = A_old[k].
    Inputs: a0 = A_dmem, a1 = B_dmem, a2 = N (multiple of 16 >= 16).
    2-vector interleaved fast path (ZERO NOPs, 16 pkts / 32 samples) + 1-vector tail.
    """
    asm.label(label)
    asm.vlbf(1, "vps0")              # >> 15
    asm.vlbf(3, "vmsn0")             # signed
    asm.mov_d_to_r(0, 0)             # r0 = A read
    asm.mov_d_to_r(1, 1)             # r1 = B read
    asm.mov_d_to_r(2, 0)             # r2 = A write
    asm.mov_d_to_r(3, 1)             # r3 = B write
    asm.mov32_r(0x40, "s0")
    asm.shift(2, -4, 4, logical=True)  # a4 = N / 16
    asm.shift(2, -5, 5, logical=True)  # a5 = N / 32 (pairs)
    asm.mov32_d(0x00004000, 0)       # (16384, 0) -> exact >> 1 per 16-bit lane
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.add(5, 5, 6)                 # a6 = 2 * (N / 32)
    asm.cmp_eq_zero(5, pr=0)
    asm.vfill(0, "vi7")
    asm.sub_imm(5, 1, 5)             # a5 = pairs - 1
    asm.nop(2)
    asm.sub(4, 6, 6)                 # a6 = (N / 16) & 1 (remainder)
    asm.br(f"{label}_tail", cc="pr0")
    asm.nop(5)                       # dist sub_imm(5) -> mov_lci0 >= 8
    asm.mov_lci0(5)
    asm.nop(3)

    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))  # pkt 0: A0, B0
    asm.pkt(ca.enc_vlddw(0, "vi2", mode="s0", unit=0), ca.enc_vlddw(1, "vi3", mode="s0", unit=1))  # pkt 1: A1, B1
    asm.pkt(ca.enc_vstdw("vi0", 3, mode="s0"), ca.enc_va_vmpyxp_conj("vi0", "vi7", "vi4"))         # pkt 2: B_new0, A0>>1
    asm.vmpyxp_conj("vi1", "vi7", "vi5")                                                           # pkt 3: B0>>1
    asm.vmpyxp_conj("vi2", "vi7", "vi6")                                                           # pkt 4: A1>>1
    asm.vmpyxp_conj("vi3", "vi7", "vi8")                                                           # pkt 5: B1>>1
    asm.vstdw("vi2", 3, mode="s0")                                                                 # pkt 6: B_new1
    asm.nop(1)                                                                                     # pkt 7: dist vi5=5 at pkt 8
    asm.vadd16("vi4", "vi5", "vi9")                                                                # pkt 8: A_new0
    asm.vstdw("vi9", 2, mode="s0")                                                                 # pkt 9: store A_new0
    asm.vadd16("vi6", "vi8", "vi10")                                                               # pkt 10: A_new1 (dist vi8=5)
    asm.label(endl)
    asm.vstdw("vi10", 2, mode="s0")                                                                # pkt 11: store A_new1
    asm.nop(2)

    asm.label(f"{label}_tail")
    asm.nop(4)
    asm.cmp_eq_zero(6, pr=0)
    asm.nop(2)
    asm.br(f"{label}_done", cc="pr0")
    asm.nop(2)
    asm.vlddw(0, "vi0", mode="s0", unit=1)
    asm.vlddw(1, "vi1", mode="s0", unit=0)
    asm.vmpyxp_conj("vi0", "vi7", "vi2")
    asm.vmpyxp_conj("vi1", "vi7", "vi3")
    asm.vstdw("vi0", 3, mode="s0")
    asm.nop(3)
    asm.vadd16("vi2", "vi3", "vi4")
    asm.vstdw("vi4", 2, mode="s0")

    asm.label(f"{label}_done")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_power(asm: ca.CevaAsm, label: str = "sub_power") -> None:
    """
    Leaf exact complex energy estimator matching stock leaf_23a7c ABI:
      *(uint32_t *)out = sum_{k=0}^{N-1} (I[k]^2 + Q[k]^2) >> 10.
    Inputs: a0 = in_dmem, a1 = out_u32_ptr, a2 = N (multiple of 2 >= 2).
    VLIW dual-LS + dual-M0/M1 software-pipelined 8x unrolled loop (11 pkts / 8 samples =
    1.375 pkts/sample, ~3x faster than single-issue!) + 2-sample remainder loop.
    """
    asm.label(label)
    asm.mov_d_to_r(0, 0)                  # r0 = in_dmem (first half for fast path)
    asm.mov_d_to_r(1, 1)                  # r1 = out_u32_ptr
    asm.mov32_d(0, 8)                     # a8..a15 = 8 independent accumulators (I^2 in a8..a11, Q^2 in a12..a15)
    asm.mov32_d(0, 9)
    asm.mov32_d(0, 10)
    asm.mov32_d(0, 11)
    asm.mov32_d(0, 12)
    asm.mov32_d(0, 13)
    asm.mov32_d(0, 14)
    asm.mov32_d(0, 15)
    asm.shift(2, -3, 3, logical=True)     # a3 = q8 = N // 8
    asm.shift(2, -1, 4, logical=True)     # a4 = total_pairs = N // 2
    asm.nop(4)
    asm.cmp_eq_zero(3, pr=0)              # pr0 = (q8 == 0)
    asm.cmp_eq_imm4(3, 1, pr=1)           # pr1 = (q8 == 1) -> use tail loop for N < 16
    asm.shift(3, 4, 5, logical=True)      # a5 = q8 * 16 bytes (= half of 8*q8 samples!)
    asm.shift(3, 2, 6, logical=True)      # a6 = 4 * q8 pairs covered by fast path
    asm.br(f"{label}_tail", cc="pr0")
    asm.nop(1)
    asm.br(f"{label}_tail", cc="pr1")
    asm.nop(2)
    # Fast path (q8 >= 2, i.e., N >= 16): r0 reads [0..4*q8-1], r2 reads [4*q8..8*q8-1]!
    asm.mov32_r(DSP_WORK_DMEM, "r3")      # scratch slot to preserve remaining_pairs across fast loop
    asm.add(0, 5, 5)                      # a5 = in + 16 * q8 (second-half start!)
    asm.sub(4, 6, 4)                      # a4 = remaining_pairs = (N % 8) // 2
    asm.sub_imm(3, 2, 3)                  # a3 = q8 - 2 (lci0: loop runs q8 - 1 times, plus epilogue!)
    asm.nop(3)
    asm.mov_d_to_r(2, 5)                  # r2 = in + 16 * q8 (dist a5 = 4)
    asm.stw(4, 3, post_inc=False)         # save remaining_pairs in [DSP_WORK_DMEM]
    asm.nop(2)                            # dist r2 -> ld = 3, sub_imm(3) -> mov_lci0 >= 8
    # Pre-load first 4 samples (a0..a3)
    asm.mov_lci0(3)
    asm.pkt(ca.enc_ldw(0, 0, post_inc=True, unit=0), ca.enc_ldw(2, 1, post_inc=True, unit=1))
    asm.pkt(ca.enc_ldw(0, 2, post_inc=True, unit=0), ca.enc_ldw(2, 3, post_inc=True, unit=1))
    asm.nop(3)                            # dist a0..a3 >= 5, dist mov_lci0 -> bkrep >= 4

    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.pkt(
        ca.enc_ldw(0, 4, post_inc=True, unit=0),
        ca.enc_ldw(2, 5, post_inc=True, unit=1),
        ca.enc_mac(0, False, 0, False, 8, unit=0),
        ca.enc_mac(0, True, 0, True, 12, unit=1),
    )  # pkt 0
    asm.pkt(
        ca.enc_ldw(0, 6, post_inc=True, unit=0),
        ca.enc_ldw(2, 7, post_inc=True, unit=1),
        ca.enc_mac(1, False, 1, False, 9, unit=0),
        ca.enc_mac(1, True, 1, True, 13, unit=1),
    )  # pkt 1
    asm.pkt(ca.enc_mac(2, False, 2, False, 10, unit=0), ca.enc_mac(2, True, 2, True, 14, unit=1))  # pkt 2
    asm.pkt(ca.enc_mac(3, False, 3, False, 11, unit=0), ca.enc_mac(3, True, 3, True, 15, unit=1))  # pkt 3
    asm.nop(1)                                                                                     # pkt 4: dist a4,a5 & a8,a12 = 5
    asm.pkt(
        ca.enc_ldw(0, 0, post_inc=True, unit=0),
        ca.enc_ldw(2, 1, post_inc=True, unit=1),
        ca.enc_mac(4, False, 4, False, 8, unit=0),
        ca.enc_mac(4, True, 4, True, 12, unit=1),
    )  # pkt 5
    asm.pkt(
        ca.enc_ldw(0, 2, post_inc=True, unit=0),
        ca.enc_ldw(2, 3, post_inc=True, unit=1),
        ca.enc_mac(5, False, 5, False, 9, unit=0),
        ca.enc_mac(5, True, 5, True, 13, unit=1),
    )  # pkt 6
    asm.pkt(ca.enc_mac(6, False, 6, False, 10, unit=0), ca.enc_mac(6, True, 6, True, 14, unit=1))  # pkt 7
    asm.label(endl)
    asm.pkt(ca.enc_mac(7, False, 7, False, 11, unit=0), ca.enc_mac(7, True, 7, True, 15, unit=1))  # pkt 8
    asm.nop(2)                                                                                     # tail (pkts 9,10)

    # Epilogue: load final 4 samples (a4..a7) while accumulating a0..a3, then accumulate a4..a7!
    asm.nop(2)  # ensure a0..a3 (loaded at pkt 5,6) and a8..a15 ready (dist >= 5)
    asm.pkt(
        ca.enc_ldw(0, 4, post_inc=True, unit=0),
        ca.enc_ldw(2, 5, post_inc=True, unit=1),
        ca.enc_mac(0, False, 0, False, 8, unit=0),
        ca.enc_mac(0, True, 0, True, 12, unit=1),
    )
    asm.pkt(
        ca.enc_ldw(0, 6, post_inc=True, unit=0),
        ca.enc_ldw(2, 7, post_inc=True, unit=1),
        ca.enc_mac(1, False, 1, False, 9, unit=0),
        ca.enc_mac(1, True, 1, True, 13, unit=1),
    )
    asm.pkt(ca.enc_mac(2, False, 2, False, 10, unit=0), ca.enc_mac(2, True, 2, True, 14, unit=1))
    asm.pkt(ca.enc_mac(3, False, 3, False, 11, unit=0), ca.enc_mac(3, True, 3, True, 15, unit=1))
    asm.nop(1)
    asm.pkt(ca.enc_mac(4, False, 4, False, 8, unit=0),  ca.enc_mac(4, True, 4, True, 12, unit=1))
    asm.pkt(ca.enc_mac(5, False, 5, False, 9, unit=0),  ca.enc_mac(5, True, 5, True, 13, unit=1))
    asm.pkt(ca.enc_mac(6, False, 6, False, 10, unit=0), ca.enc_mac(6, True, 6, True, 14, unit=1))
    asm.pkt(ca.enc_mac(7, False, 7, False, 11, unit=0), ca.enc_mac(7, True, 7, True, 15, unit=1))
    asm.mov_r_r(0, 2)                     # r0 = in + 32*q8 (start of remainder samples)
    asm.ldw_short(3, 4, post_inc=False)   # a4 = remaining_pairs
    asm.nop(4)

    # 2-sample remainder loop (handles N < 16 or N % 8 != 0 cleanly)
    asm.label(f"{label}_tail")
    asm.cmp_eq_zero(4, pr=0)
    asm.nop(2)
    asm.br(f"{label}_reduce", cc="pr0")
    asm.nop(2)
    asm.label(f"{label}_tloop")
    asm.ldw_short(0, 5, post_inc=True)
    asm.ldw_short(0, 6, post_inc=True)
    asm.sub_imm(4, 1, 4)
    asm.nop(3)
    asm.pkt(ca.enc_mac(5, False, 5, False, 8, unit=0), ca.enc_mac(5, True, 5, True, 12, unit=1))
    asm.pkt(ca.enc_mac(6, False, 6, False, 9, unit=0), ca.enc_mac(6, True, 6, True, 13, unit=1))
    asm.cmp_eq_zero(4, pr=0)
    asm.nop(2)
    asm.br(f"{label}_reduce", cc="pr0")
    asm.nop(1)
    asm.br(f"{label}_tloop")
    asm.nop(2)

    asm.label(f"{label}_reduce")
    asm.nop(4)                            # ensure a8..a15 ready (dist >= 5 from last mac)
    asm.pkt(ca.enc_add(8, 9, 8, unit=0),   ca.enc_add(10, 11, 10, unit=1))
    asm.pkt(ca.enc_add(12, 13, 12, unit=0), ca.enc_add(14, 15, 14, unit=1))
    asm.nop(4)
    asm.pkt(ca.enc_add(8, 10, 8, unit=0),  ca.enc_add(12, 14, 12, unit=1))
    asm.nop(4)
    asm.add(8, 12, 8)
    asm.nop(4)
    asm.shift(8, -10, 8, logical=True)    # sum(|z|^2) / 1024
    asm.nop(4)
    asm.stw(8, 1, post_inc=False)
    asm.mov_a_to_a(0, 8)                  # also return in a0
    asm.nop(2)
    asm.ret()
    asm.nop(2)


# ---- 3. Clean-Room Four-Step 16-Wide SIMD FFT Engine ------------------------

def emit_sub_bitrev_stage0(asm: ca.CevaAsm, n_vecs: int, label: str) -> None:
    """
    Leaf Stage-0 column FFT (bit-reversed read from `src` + `W=1` unscaled radix-2
    butterfly -> linear write to `dst`).
    Works for `n_vecs` in {1, 2, 4} (64 B, 128 B, or 256 B per row).

    Inputs:
      a0 = src_base
      a1 = dst_base
      a2 = bitrev_tbl_ptr (R x u32 byte offsets into `src`)
      a3 = n_pairs (R / 2, >= 2)
    """
    assert n_vecs in (1, 2, 4)
    asm.label(label)
    asm.mov_d_to_r(2, 1)             # r2 = dst_base (auto-advances +64 per vector!)
    asm.mov_d_to_r(3, 2)             # r3 = bitrev_tbl_ptr
    asm.mov32_r(0x40, "s0")          # s0 = 64 B (1 vector)
    asm.sub_imm(3, 1, 4)             # a4 = n_pairs - 1
    asm.nop(7)
    asm.mov_lci0(4)
    asm.nop(3)

    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.ldw_short(3, 5, post_inc=True)  # a5 = off_even (pkt 0)
    asm.ldw_short(3, 6, post_inc=True)  # a6 = off_odd  (pkt 1)
    asm.nop(3)                          # pkt 2,3,4
    asm.add(0, 5, 5)                    # pkt 5: a5 = src + off_even
    asm.add(0, 6, 6)                    # pkt 6: a6 = src + off_odd
    asm.nop(3)                          # pkt 7,8,9 -> dist a5 -> SC.mov = 5 >= 4
    asm.mov_d_to_r(0, 5)                # pkt 10: r0 = src_even
    asm.mov_d_to_r(1, 6)                # pkt 11: r1 = src_odd
    asm.nop(2)                          # pkt 12,13 -> dist r1 -> vlddw = 3

    if n_vecs == 1:
        asm.vlddw(0, "vi0", mode="s0", unit=1)
        asm.vlddw(1, "vi1", mode="s0", unit=0)
        asm.vadd16("vi0", "vi1", "vi4")
        asm.vsub16("vi0", "vi1", "vi5")
        asm.vstdw("vi4", 2, mode="s0")
        asm.label(endl)
        asm.vstdw("vi5", 2, mode="s0")
    elif n_vecs == 2:
        asm.vlddw(0, "vi0", mode="s0", unit=1)   # even vec0
        asm.vlddw(1, "vi1", mode="s0", unit=0)   # odd  vec0
        asm.vlddw(0, "vi2", mode="s0", unit=1)   # even vec1
        asm.vlddw(1, "vi3", mode="s0", unit=0)   # odd  vec1
        asm.vadd16("vi0", "vi1", "vi4")          # sum  vec0
        asm.vadd16("vi2", "vi3", "vi5")          # sum  vec1
        asm.vsub16("vi0", "vi1", "vi6")          # diff vec0
        asm.vsub16("vi2", "vi3", "vi7")          # diff vec1
        asm.vstdw("vi4", 2, mode="s0")           # row 2b   vec0
        asm.vstdw("vi5", 2, mode="s0")           # row 2b   vec1
        asm.vstdw("vi6", 2, mode="s0")           # row 2b+1 vec0
        asm.label(endl)
        asm.vstdw("vi7", 2, mode="s0")           # row 2b+1 vec1
    else:  # n_vecs == 4 (row_bytes = 256 B: dst even = r2, dst odd = r2 + 256)
        # Load 4 even + 4 odd vectors, compute & store in 2 halves:
        # Use r4 = r2 + 256 (odd row dst), then at end r2 += 256 so r2 lands on next pair!
        # Wait: even simpler, compute sums first (store to r2+s0 x4), keep diffs in vi4..vi7 and store x4!
        asm.vlddw(0, "vi0", mode="s0", unit=1)   # even v0
        asm.vlddw(1, "vi1", mode="s0", unit=0)   # odd  v0
        asm.vlddw(0, "vi2", mode="s0", unit=1)   # even v1
        asm.vlddw(1, "vi3", mode="s0", unit=0)   # odd  v1
        asm.vadd16("vi0", "vi1", "vi8")          # sum  v0
        asm.vadd16("vi2", "vi3", "vi9")          # sum  v1
        asm.vsub16("vi0", "vi1", "vi4")          # diff v0 (held)
        asm.vsub16("vi2", "vi3", "vi5")          # diff v1 (held)
        asm.vstdw("vi8", 2, mode="s0")           # even row v0
        asm.vstdw("vi9", 2, mode="s0")           # even row v1
        asm.vlddw(0, "vi0", mode="s0", unit=1)   # even v2
        asm.vlddw(1, "vi1", mode="s0", unit=0)   # odd  v2
        asm.vlddw(0, "vi2", mode="s0", unit=1)   # even v3
        asm.vlddw(1, "vi3", mode="s0", unit=0)   # odd  v3
        asm.vadd16("vi0", "vi1", "vi8")          # sum  v2
        asm.vadd16("vi2", "vi3", "vi9")          # sum  v3
        asm.vsub16("vi0", "vi1", "vi6")          # diff v2
        asm.vsub16("vi2", "vi3", "vi7")          # diff v3
        asm.vstdw("vi8", 2, mode="s0")           # even row v2
        asm.vstdw("vi9", 2, mode="s0")           # even row v3
        asm.vstdw("vi4", 2, mode="s0")           # odd  row v0
        asm.vstdw("vi5", 2, mode="s0")           # odd  row v1
        asm.vstdw("vi6", 2, mode="s0")           # odd  row v2
        asm.label(endl)
        asm.vstdw("vi7", 2, mode="s0")           # odd  row v3
    asm.nop(2)                       # mandatory loop tail
    asm.ret()
    asm.nop(2)


def emit_sub_fft_stage(asm: ca.CevaAsm, n_vecs: int, do_div2: bool, label: str) -> None:
    """
    Leaf in-place radix-2 column FFT stage for `n_vecs` in {1, 2, 4} (64/128/256 B/row)
    with `s0 = 64` constant! Outer loop iterates over `n_groups` (1..16); inner `SQ.bkrep`
    streams all `half` butterflies (`k = 0..half-1`) sequentially with pre-broadcast 64-B
    twiddles from `tw_ptr`.

    Inputs:
      a0 = buf_base
      a1 = half        (2, 4, 8, 16, or 32)
      a2 = n_groups    (R / (2 * half), >= 1)
      a3 = half_bytes  (half * n_vecs * 64)
      a4 = step_bytes  (2 * half_bytes)
      a5 = tw_ptr      (DMEM address of `half` 64-B broadcast twiddle vectors; Q14 if div2 else Q15)
    """
    assert n_vecs in (1, 2, 4)
    asm.label(label)
    asm.vlbf(1, "vps0")              # >> 15
    asm.vlbf(3, "vmsn0")             # signed
    asm.mov32_r(0x40, "s0")          # constant 64 B vector step!
    asm.sub_imm(1, 2 if n_vecs == 2 else 1, 8)  # a8 = half-2 (2-vec pipelined) or half-1
    asm.mov_a_to_a(9, 0)             # a9 = cur_group_base = buf_base
    asm.mov_a_to_a(10, 2)            # a10 = groups_remaining = n_groups
    if do_div2:
        asm.vmovi(-1, 0)                 # vc0 = -1 -> VB.vshiftw{8op,ar} exact >> 1!
    asm.nop(5)                       # ensure a8 ready for SQ.mov a8,lci0 (LAT+3) & a9 ready

    glbl = f"{label}_grp"
    endl = f"{label}_end"
    donl = f"{label}_done"

    asm.label(glbl)
    asm.add(9, 3, 11)                # pkt 0: a11 = cur_B = cur_A + half_bytes
    asm.mov_d_to_r(0, 9)             # pkt 1: r0 = A read
    asm.mov_d_to_r(2, 9)             # pkt 2: r2 = A write
    asm.mov_d_to_r(4, 5)             # pkt 3: r4 = tw_ptr
    asm.mov_lci0(8)                  # pkt 4: lci0 = half - 2 (or half - 1)
    asm.add(9, 4, 9)                 # pkt 5: cur_A += step_bytes (for next group)
    asm.mov_d_to_r(1, 11)            # pkt 6: r1 = B read (dist from pkt 0 = 6 >= 4!)
    asm.mov_d_to_r(3, 11)            # pkt 7: r3 = B write
    asm.nop(2)                       # pkt 8,9: dist r3 -> vlddw = 3, mov_lci0 -> bkrep = 6 >= 4!

    def _emit_1vec(is_last: bool) -> None:
        asm.pkt(ca.enc_vlddw(4, "vi10", mode="s0", unit=0), ca.enc_vlddw(0, "vi0", mode="s0", unit=1))
        asm.vlddw(1, "vi1", mode="s0", unit=0)
        if do_div2:
            asm.pkt(ca.enc_va_vmpyxp_conj("vi1", "vi10", "vi4"), ca.enc_vb_vshiftw("vi0", 0, "vi6"))
            asm.nop(4)
            asm.vaddsub16("vi6", "vi4", "vi8", "vi9")
        else:
            asm.vmpyxp_conj("vi1", "vi10", "vi4")
            asm.nop(4)
            asm.vaddsub16("vi0", "vi4", "vi8", "vi9")
        asm.vstdw("vi8", 2, mode="s0")
        if is_last:
            asm.label(endl)
        asm.vstdw("vi9", 3, mode="s0")

    def _emit_2vec(is_last: bool, load_w: bool = True) -> None:
        if load_w:
            asm.pkt(ca.enc_vlddw(4, "vi10", mode="s0", unit=0), ca.enc_vlddw(0, "vi0", mode="s0", unit=1))
        else:
            asm.vlddw(0, "vi0", mode="s0", unit=1)
        if do_div2:
            asm.pkt(ca.enc_vb_vshiftw("vi0", 0, "vi6"), ca.enc_vlddw(1, "vi1", mode="s0", unit=0),
                    ca.enc_vlddw(0, "vi2", mode="s0", unit=1))                                              # A0>>1 || B0 || A1
            asm.pkt(ca.enc_va_vmpyxp_conj("vi1", "vi10", "vi4"), ca.enc_vlddw(1, "vi3", mode="s0", unit=0)) # B0*W/2 || B1
            asm.pkt(ca.enc_va_vmpyxp_conj("vi3", "vi10", "vi5"), ca.enc_vb_vshiftw("vi2", 0, "vi7"))        # B1*W/2 || A1>>1
            asm.nop(3)                                                                                      # dist vi4=5 at next pkt!
            asm.vaddsub16("vi6", "vi4", "vi8", "vi0")
            asm.pkt(ca.enc_vstdw("vi8", 2, mode="s0"), ca.enc_vb_vaddsub16("vi7", "vi5", "vi8", "vi4"))
            asm.vstdw("vi8", 2, mode="s0")
            asm.vstdw("vi0", 3, mode="s0")
            if is_last:
                asm.label(endl)
            asm.vstdw("vi4", 3, mode="s0")
        else:
            asm.pkt(ca.enc_vlddw(1, "vi1", mode="s0", unit=0), ca.enc_vlddw(0, "vi2", mode="s0", unit=1))
            asm.pkt(ca.enc_va_vmpyxp_conj("vi1", "vi10", "vi4"), ca.enc_vlddw(1, "vi3", mode="s0", unit=0))
            asm.vmpyxp_conj("vi3", "vi10", "vi5")
            asm.nop(3)  # dist vi4=5 at next pkt
            asm.vaddsub16("vi0", "vi4", "vi8", "vi0")
            asm.pkt(ca.enc_vstdw("vi8", 2, mode="s0"), ca.enc_vb_vaddsub16("vi2", "vi5", "vi8", "vi4"))
            asm.vstdw("vi8", 2, mode="s0")
            asm.vstdw("vi0", 3, mode="s0")
            if is_last:
                asm.label(endl)
            asm.vstdw("vi4", 3, mode="s0")

    if n_vecs == 1:
        asm.bkrep(endl)
        _emit_1vec(is_last=True)
    elif n_vecs == 2:
        # Software-pipelined 8-pkt/iter 2-vector radix-2 butterfly (half >= 2, zero OOB reads!)
        # Prologue: load & multiply iteration k = 0 -> (vi6=A0', vi7=A1', vi4=B0', vi5=B1')
        asm.pkt(ca.enc_vlddw(4, "vi10", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))
        asm.pkt(ca.enc_va_vmpyxp_conj("vi1", "vi10", "vi4"), ca.enc_vlddw(0, "vi6", mode="s0", unit=0))
        asm.pkt(ca.enc_vlddw(1, "vi3", mode="s0", unit=0), ca.enc_vlddw(0, "vi7", mode="s0", unit=1))
        if do_div2:
            asm.pkt(ca.enc_va_vmpyxp_conj("vi3", "vi10", "vi5"), ca.enc_vb_vshiftw("vi6", 0, "vi6"))
            asm.vshiftw("vi7", 0, "vi7")
            asm.nop(2)                                            # dist vi5 = 5 at loop pkt 2!
        else:
            asm.vmpyxp_conj("vi3", "vi10", "vi5")
            asm.nop(3)                                            # dist vi5 = 5 at loop pkt 2!
        # Steady-state: 8 pkts/iter (for k = 1..half-1, finishes k-1 while starting k!)
        asm.bkrep(endl)
        asm.pkt(ca.enc_vlddw(4, "vi10", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))     # pkt 0: cur W, B0
        asm.vaddsub16("vi6", "vi4", "vi8", "vo0")                                                          # pkt 1: prev U0, V0 (vi4 dist=5)
        asm.pkt(ca.enc_vstdw("vi8", 2, mode="s0"), ca.enc_vb_vaddsub16("vi7", "vi5", "vi9", "vi0"))        # pkt 2: st U0 || prev U1, V1 (vi5 dist=5)
        asm.pkt(ca.enc_vstdw("vo0", 3, mode="s0"), ca.enc_vlddw(1, "vi3", mode="s0", unit=1))              # pkt 3: st V0 || cur B1
        asm.pkt(ca.enc_vstdw("vi0", 3, mode="s0"), ca.enc_va_vmpyxp_conj("vi1", "vi10", "vi4"))            # pkt 4: st V1 || cur B0'
        asm.pkt(ca.enc_va_vmpyxp_conj("vi3", "vi10", "vi5"), ca.enc_vlddw(0, "vi6", mode="s0", unit=0))    # pkt 5: cur B1' || cur A0
        if do_div2:
            asm.pkt(ca.enc_vstdw("vi9", 2, mode="s0"), ca.enc_vb_vshiftw("vi6", 0, "vi6"),
                    ca.enc_vlddw(0, "vi7", mode="s0", unit=1))                                             # pkt 6: st U1 || cur A0' || cur A1
            asm.label(endl)
            asm.vshiftw("vi7", 0, "vi7")                                                                   # pkt 7: cur A1'
        else:
            asm.pkt(ca.enc_vstdw("vi9", 2, mode="s0"), ca.enc_vlddw(0, "vi7", mode="s0", unit=1))          # pkt 6: st U1 || cur A1
            asm.label(endl)
            asm.nop(1)                                                                                     # pkt 7: dist vi4=5 at next pkt 1
        asm.nop(2)                                                # mandatory loop tail (dist vi4=5!)
        # Epilogue: finish final iteration k = half - 1
        asm.vaddsub16("vi6", "vi4", "vi8", "vo0")
        asm.pkt(ca.enc_vstdw("vi8", 2, mode="s0"), ca.enc_vb_vaddsub16("vi7", "vi5", "vi9", "vi0"))
        asm.vstdw("vo0", 3, mode="s0")
        asm.vstdw("vi0", 3, mode="s0")
        asm.vstdw("vi9", 2, mode="s0")
    else:  # n_vecs == 4: two back-to-back 2-vector chunks sharing vi10 = W[k]
        asm.bkrep(endl)
        _emit_2vec(is_last=False, load_w=True)
        _emit_2vec(is_last=True, load_w=False)

    if n_vecs != 2:
        asm.nop(2)                   # mandatory loop tail (already emitted for n_vecs == 2!)
    asm.sub_imm(10, 1, 10)           # groups_remaining -= 1
    asm.nop(4)
    asm.cmp_eq_zero(10, pr=0)
    asm.nop(2)
    asm.br(donl, cc="pr0")
    asm.nop(1)
    asm.br(glbl)
    asm.nop(2)

    asm.label(donl)
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_r4_stage0_v2(asm: ca.CevaAsm, do_div2: bool, label: str) -> None:
    """
    Leaf fused Stage 0 + Stage 1 Radix-4 column FFT (2 vectors = 128 B / row):
    reads 4 bit-reversed rows from `src`, computes a 4-point column DFT (`1/1` if
    `do_div2=False`, `/2` if `do_div2=True`), and writes 4 consecutive rows to `dst`.

    Inputs:
      a0 = src_base
      a1 = dst_base
      a2 = bitrev_tbl_ptr (R x u32 byte offsets into `src`)
      a3 = n_groups       (R / 4, >= 4)
    """
    asm.label(label)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.mov_a_to_a(10, 0)            # a10 = src_base (saved before a0 loads vector consts)
    asm.mov_d_to_r(4, 2)             # r4 = bitrev_tbl_ptr
    asm.mov_d_to_r(5, 1)             # r5 = dst_base (auto-advances +64 B per vector)
    asm.mov32_r(0x40, "s0")
    if do_div2:
        asm.vmovi(-1, 0)             # vc0 = -1 -> VB.vshiftw{8op,ar} exact >> 1!
    # Prologue: preload Group 0 bit-reversed pointers so steady-state overlaps Group g+1 loads with Group g stores!
    asm.ld2dw(4, 5, mode="inc", unit=0)                                        # a5=off0, a6=off1
    asm.ld2dw(4, 7, mode="inc", unit=0)                                        # a7=off2, a8=off3
    asm.sub_imm(3, 2, 9)                                                       # a9 = n_groups - 2 (lci0)
    asm.nop(2)
    asm.pkt(ca.enc_add(10, 5, 5, unit=0), ca.enc_add(10, 6, 6, unit=1))        # a5=row0, a6=row1
    asm.pkt(ca.enc_add(10, 7, 7, unit=0), ca.enc_add(10, 8, 8, unit=1))        # a7=row2, a8=row3
    asm.nop(2)
    asm.mov_d_to_r(0, 5)
    asm.mov_d_to_r(1, 6)
    asm.mov_d_to_r(2, 7)
    asm.mov_d_to_r(3, 8)
    asm.mov_lci0(9)                                                            # dist sub_imm >= 9
    asm.nop(3)                                                                 # dist mov_lci0 -> bkrep = 4

    def _emit_r4_s0_v2_body(preload_next: bool, mark_end: bool) -> None:
        if not do_div2:
            # 18 pkts/group (zero scalar tail: next-group ld2dw/add/mov_a_to_sc 100% hidden!)
            asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))  # pkt 0
            asm.pkt(ca.enc_vlddw(0, "vi2", mode="s0", unit=0), ca.enc_vlddw(1, "vi3", mode="s0", unit=1))  # pkt 1
            asm.pkt(ca.enc_vlddw(2, "vi8", mode="s0", unit=0), ca.enc_vlddw(3, "vi9", mode="s0", unit=1))  # pkt 2
            asm.vaddsub16("vi0", "vi1", "vi4", "vi5")                                                      # pkt 3
            asm.pkt(ca.enc_vlddw(2, "vi10", mode="s0", unit=0), ca.enc_vlddw(3, "vi11", mode="s0", unit=1))  # pkt 4
            if preload_next:
                asm.vaddsub16("vi2", "vi3", "vi6", "vi7")                                                          # pkt 5
                asm.ld2dw(4, 5, mode="inc", unit=0)                                                                # pkt 6: off0,1 (standalone: no VB||LS1.ld2dw!)
                asm.vaddsub16("vi8", "vi9", "vi8", "vi9")                                                          # pkt 7
                asm.ld2dw(4, 7, mode="inc", unit=0)                                                                # pkt 8: off2,3
                asm.vaddsub16("vi10", "vi11", "vi10", "vi11")                                                      # pkt 9
                asm.vaddsub16("vi4", "vi8", "vi4", "vo0")                                                          # pkt 10: Y0_0=vi4, Y2_0=vo0 (vi8 dist=3)
                asm.vswasw("vi5", "vi9", "vi0", "vi1")                                                             # pkt 11: Y1_0=vi0, Y3_0=vi1 (vi9 dist=4!)
                asm.pkt(ca.enc_add(10, 5, 5, unit=0), ca.enc_add(10, 6, 6, unit=1))                                # pkt 12: a5,a6 (ld2dw dist=6!)
                asm.vaddsub16("vi6", "vi10", "vi8", "vi6")                                                         # pkt 13: Y0_1=vi8, Y2_1=vi6 (vi10 dist=4)
                asm.vswasw("vi7", "vi11", "vi2", "vi3")                                                            # pkt 14: Y1_1=vi2, Y3_1=vi3 (vi11 dist=5!)
                asm.pkt(ca.enc_add(10, 7, 7, unit=0), ca.enc_add(10, 8, 8, unit=1))                                # pkt 15: a7,a8 (ld2dw dist=7!)
                asm.vstdw("vi4", 5, mode="s0")                                                                     # pkt 16: st Y0_0
                asm.vstdw("vi8", 5, mode="s0")                                                                     # pkt 17: st Y0_1 (dist=4)
                asm.vstdw("vi0", 5, mode="s0")                                                                     # pkt 18: st Y1_0 (vswasw dist=7!)
                asm.vstdw("vi2", 5, mode="s0")                                                                     # pkt 19: st Y1_1 (vswasw dist=5!)
                asm.pkt(ca.enc_vstdw("vo0", 5, mode="s0"), ca.enc_mov_a_to_sc(5, "r0"))                            # pkt 20: st Y2_0 || r0 (a5 dist=8)
                asm.pkt(ca.enc_vstdw("vi6", 5, mode="s0"), ca.enc_mov_a_to_sc(6, "r1"))                            # pkt 21: st Y2_1 || r1
                asm.pkt(ca.enc_vstdw("vi1", 5, mode="s0"), ca.enc_mov_a_to_sc(7, "r2"))                            # pkt 22: st Y3_0 || r2 (a7 dist=7)
                if mark_end:
                    asm.label(endl)
                asm.pkt(ca.enc_vstdw("vi3", 5, mode="s0"), ca.enc_mov_a_to_sc(8, "r3"))                            # pkt 23: st Y3_1 || r3 (next r3 dist=3!)
            else:
                asm.vaddsub16("vi2", "vi3", "vi6", "vi7")
                asm.vaddsub16("vi8", "vi9", "vi8", "vi9")
                asm.vaddsub16("vi10", "vi11", "vi10", "vi11")
                asm.nop(1)
                asm.vaddsub16("vi4", "vi8", "vi4", "vo0")                                                          # vi8 dist=3
                asm.vswasw("vi5", "vi9", "vi0", "vi1")                                                             # vi9 dist=4!
                asm.vaddsub16("vi6", "vi10", "vi8", "vi6")                                                         # vi10 dist=4
                asm.vswasw("vi7", "vi11", "vi2", "vi3")                                                            # vi11 dist=5!
                asm.vstdw("vi4", 5, mode="s0")
                asm.vstdw("vi8", 5, mode="s0")
                asm.vstdw("vi0", 5, mode="s0")
                asm.vstdw("vi2", 5, mode="s0")
                asm.vstdw("vo0", 5, mode="s0")
                asm.vstdw("vi6", 5, mode="s0")
                asm.vstdw("vi1", 5, mode="s0")
                asm.vstdw("vi3", 5, mode="s0")
        else:
            # 28 pkts/group with VB.vshiftw{8op,ar}(vc0=-1) exact >> 1 & zero scalar tail!
            asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))
            asm.pkt(ca.enc_vlddw(0, "vi2", mode="s0", unit=0), ca.enc_vlddw(1, "vi3", mode="s0", unit=1))
            asm.pkt(ca.enc_vlddw(2, "vi8", mode="s0", unit=0), ca.enc_vlddw(3, "vi9", mode="s0", unit=1))
            asm.vaddsub16("vi0", "vi1", "vi4", "vi5")
            asm.pkt(ca.enc_vlddw(2, "vi0", mode="s0", unit=0), ca.enc_vlddw(3, "vi1", mode="s0", unit=1))
            asm.vaddsub16("vi2", "vi3", "vi6", "vi7")
            asm.vaddsub16("vi8", "vi9", "vi8", "vi9")
            asm.vshiftw("vi4", 0, "vi2")
            asm.vaddsub16("vi0", "vi1", "vi0", "vi1")
            asm.vshiftw("vi5", 0, "vi3")
            asm.vshiftw("vi6", 0, "vi4")
            asm.vshiftw("vi7", 0, "vi5")
            if preload_next:
                asm.vshiftw("vi8", 0, "vi6")                                                                        # pkt 12
                asm.ld2dw(4, 5, mode="inc", unit=0)                                                                 # pkt 13: off0,1 (no VB||LS1.ld2dw!)
                asm.vshiftw("vi9", 0, "vi7")                                                                        # pkt 14
                asm.ld2dw(4, 7, mode="inc", unit=0)                                                                 # pkt 15: off2,3
                asm.vshiftw("vi0", 0, "vi8")                                                                        # pkt 16
                asm.vshiftw("vi1", 0, "vi9")                                                                        # pkt 17
                asm.vaddsub16("vi2", "vi6", "vi0", "vo0")                                                           # pkt 18: Y0_0=vi0, Y2_0=vo0 (vi6 dist=6)
                asm.vswasw("vi3", "vi7", "vi1", "vo1")                                                              # pkt 19: Y1_0=vi1, Y3_0=vo1 (vi7 dist=5!)
                asm.pkt(ca.enc_add(10, 5, 5, unit=0), ca.enc_add(10, 6, 6, unit=1))                                 # pkt 20: a5,a6 (ld2dw dist=7)
                asm.vaddsub16("vi4", "vi8", "vi3", "vi4")                                                           # pkt 21: Y0_1=vi3, Y2_1=vi4 (vi8 dist=5)
                asm.vswasw("vi5", "vi9", "vi2", "vi5")                                                              # pkt 22: Y1_1=vi2, Y3_1=vi5 (vi9 dist=5!)
                asm.pkt(ca.enc_add(10, 7, 7, unit=0), ca.enc_add(10, 8, 8, unit=1))                                 # pkt 23: a7,a8 (ld2dw dist=8)
                asm.vstdw("vi0", 5, mode="s0")                                                                      # pkt 24: st Y0_0
                asm.vstdw("vi3", 5, mode="s0")                                                                      # pkt 25: st Y0_1
                asm.vstdw("vi1", 5, mode="s0")                                                                      # pkt 26: st Y1_0 (vswasw dist=7!)
                asm.vstdw("vi2", 5, mode="s0")                                                                      # pkt 27: st Y1_1 (vswasw dist=5!)
                asm.pkt(ca.enc_vstdw("vo0", 5, mode="s0"), ca.enc_mov_a_to_sc(5, "r0"))                             # pkt 28: st Y2_0 || r0 (a5 dist=8)
                asm.pkt(ca.enc_vstdw("vi4", 5, mode="s0"), ca.enc_mov_a_to_sc(6, "r1"))                             # pkt 29: st Y2_1 || r1
                asm.pkt(ca.enc_vstdw("vo1", 5, mode="s0"), ca.enc_mov_a_to_sc(7, "r2"))                             # pkt 30: st Y3_0 || r2 (a7 dist=7)
                if mark_end:
                    asm.label(endl)
                asm.pkt(ca.enc_vstdw("vi5", 5, mode="s0"), ca.enc_mov_a_to_sc(8, "r3"))                             # pkt 31: st Y3_1 || r3 (next r3 dist=3!)
            else:
                asm.vshiftw("vi8", 0, "vi6")
                asm.vshiftw("vi9", 0, "vi7")
                asm.vshiftw("vi0", 0, "vi8")
                asm.vshiftw("vi1", 0, "vi9")
                asm.vaddsub16("vi2", "vi6", "vi0", "vo0")                                                           # vi6 dist=4
                asm.vswasw("vi3", "vi7", "vi1", "vo1")                                                              # vi7 dist=4!
                asm.vaddsub16("vi4", "vi8", "vi3", "vi4")                                                           # vi8 dist=4
                asm.vswasw("vi5", "vi9", "vi2", "vi5")                                                              # vi9 dist=4!
                asm.vstdw("vi0", 5, mode="s0")
                asm.vstdw("vi3", 5, mode="s0")
                asm.vstdw("vi1", 5, mode="s0")
                asm.vstdw("vi2", 5, mode="s0")
                asm.vstdw("vo0", 5, mode="s0")
                asm.vstdw("vi4", 5, mode="s0")
                asm.vstdw("vo1", 5, mode="s0")
                asm.vstdw("vi5", 5, mode="s0")

    endl = f"{label}_end"
    asm.bkrep(endl)
    _emit_r4_s0_v2_body(preload_next=True, mark_end=True)
    asm.nop(2)                       # mandatory loop tail
    # Final group epilogue (zero out-of-bounds table reads!)
    _emit_r4_s0_v2_body(preload_next=False, mark_end=False)
    asm.ret()
    asm.nop(2)


def emit_sub_r4_stage2_v2(asm: ca.CevaAsm, div4: bool, label: str) -> None:
    """
    Leaf in-place fused Stage 2 + Stage 3 Radix-4 column FFT (2 vectors = 128 B / row):
    processes `n_groups` groups of 16 rows (`k = 0..3`, leg stride = 4 rows = 512 B)
    using Q14 twiddles `[W_16^(2k), W_16^k, W_16^(3k)]` (`div2` if `div4=False`,
    `div4` if `div4=True`).

    Inputs:
      a0 = buf_base
      a1 = n_groups      (1, 2, or 4)
      a2 = r4_w16_tw_ptr (12 x 64 B Q14 broadcast twiddles)
    """
    asm.label(label)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.mov32_r(0x40, "s0")
    asm.mov_a_to_a(12, 0)            # a12 = cur_base
    asm.mov_a_to_a(13, 1)            # a13 = groups_remaining
    asm.mov_a_to_a(14, 2)            # a14 = r4_w16_tw_ptr
    asm.mov32_d(512, 11)             # a11 = 512 B (leg B)
    asm.mov32_d(1024, 6)             # a6  = 1024 B (leg C)
    asm.mov32_d(1536, 7)             # a7  = 1536 B (leg D)
    asm.mov32_d(2048, 8)             # a8  = 2048 B (next group)
    asm.mov32_d(3, 15)               # a15 = 3 (lci0 = 4 iterations k=0..3)
    asm.vmovi(-1, 0)                 # vc0 = -1 -> VB.vshiftw exact >> 1!
    asm.nop(4)

    glbl = f"{label}_grp"
    endl = f"{label}_end"
    donl = f"{label}_done"

    asm.label(glbl)
    # Parallel M0/M1 group pointer setup (10 pkts vs 21 pkts!)
    asm.pkt(ca.enc_add(12, 11, 3, unit=0), ca.enc_add(12, 6, 4, unit=1), ca.enc_mov_a_to_sc(12, "r0"))  # pkt 0: B, C, r0=A_rd
    asm.pkt(ca.enc_add(12, 7, 5, unit=0), ca.enc_mov_a_to_sc(12, "r5"))                                 # pkt 1: D, r5=A_wr
    asm.pkt(ca.enc_add(12, 8, 12, unit=0), ca.enc_mov_a_to_sc(14, "r4"))                                # pkt 2: next_cur, r4=tw_ptr
    asm.mov_lci0(15)                                                                                    # pkt 3: lci0 = 3
    asm.mov_d_to_r(1, 3)                                                                                # pkt 4: r1 = B_rd (a3 dist=4)
    asm.mov_d_to_r(6, 3)                                                                                # pkt 5: r6 = B_wr
    asm.mov_d_to_r(2, 4)                                                                                # pkt 6: r2 = C_rd
    asm.mov_d_to_r(7, 4)                                                                                # pkt 7: r7 = C_wr
    asm.mov_d_to_r(3, 5)                                                                                # pkt 8: r3 = D_rd (read at loop pkt 3 -> dist=5!)
    asm.mov_d_to_r(9, 5)                                                                                # pkt 9: g1 = D_wr (read at loop pkt 7 -> dist=8!)

    asm.bkrep(endl)
    # VLIW Load + Q14 Twiddle + VB.vshiftw (A>>1): ZERO NOPs! 23 pkts/iter (div2), 31 pkts/iter (div4)!
    asm.pkt(ca.enc_vlddw(4, "vi9", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))       # pkt 0: W^(2k), B0
    asm.pkt(ca.enc_va_vmpyxp_conj("vi1", "vi9", "vi4"), ca.enc_vlddw(4, "vi10", mode="s0", unit=0))     # pkt 1: B0', W^k
    asm.pkt(ca.enc_vlddw(4, "vi11", mode="s0", unit=0), ca.enc_vlddw(1, "vi0", mode="s0", unit=1))      # pkt 2: W^(3k), B1
    asm.pkt(ca.enc_va_vmpyxp_conj("vi0", "vi9", "vi5"), ca.enc_vlddw(2, "vi1", mode="s0", unit=0))      # pkt 3: B1', C0
    asm.pkt(ca.enc_va_vmpyxp_conj("vi1", "vi10", "vi6"), ca.enc_vlddw(3, "vi0", mode="s0", unit=0))     # pkt 4: C0', D0
    asm.pkt(ca.enc_va_vmpyxp_conj("vi0", "vi11", "vi8"), ca.enc_vlddw(2, "vi7", mode="s0", unit=0))     # pkt 5: D0', C1
    asm.pkt(ca.enc_va_vmpyxp_conj("vi7", "vi10", "vi7"), ca.enc_vlddw(3, "vi1", mode="s0", unit=0))     # pkt 6: C1', D1
    asm.pkt(ca.enc_va_vmpyxp_conj("vi1", "vi11", "vi1"), ca.enc_vlddw(0, "vi2", mode="s0", unit=0))     # pkt 7: D1', A0
    asm.pkt(ca.enc_vb_vshiftw("vi2", 0, "vi2"), ca.enc_vlddw(0, "vi3", mode="s0", unit=0),
            ca.enc_adds_r(4, 0, 8, force_2cell=True))                                                   # pkt 8: A0', A1, g0=tw_ptr
    asm.pkt(ca.enc_vb_vshiftw("vi3", 0, "vi3"), ca.enc_adds_r(9, 0, 4, force_2cell=True))               # pkt 9: A1', r4=D_wr

    if not div4:
        asm.vaddsub16("vi6", "vi8", "vi6", "vi8")                                                       # pkt 10: t2_0, t3_0 (vi8 dist=5)
        asm.vaddsub16("vi2", "vi4", "vi10", "vi0")                                                      # pkt 11: t0_0, t1_0 (vi2 dist=3)
        asm.vaddsub16("vi7", "vi1", "vi7", "vi1")                                                       # pkt 12: t2_1, t3_1 (vi1 dist=5)
        asm.vaddsub16("vi3", "vi5", "vi3", "vi9")                                                       # pkt 13: t0_1, t1_1 (vi3 dist=4)
        asm.vaddsub16("vi10", "vi6", "vi4", "vo0")                                                      # pkt 14: Y0_0=vi4, Y2_0=vo0 (vi10 dist=3)
        asm.vswasw("vi0", "vi8", "vi2", "vi8")                                                          # pkt 15: Y1_0=vi2, Y3_0=vi8 (vi0 dist=4! 0 NOPs!)
        asm.vaddsub16("vi3", "vi7", "vi0", "vi6")                                                       # pkt 16: Y0_1=vi0, Y2_1=vi6 (vi3 dist=3)
        asm.vswasw("vi9", "vi1", "vi5", "vi1")                                                          # pkt 17: Y1_1=vi5, Y3_1=vi1 (vi9 dist=4! 0 NOPs!)
        asm.vstdw("vi4", 5, mode="s0")                                                                  # pkt 18: st Y0_0 -> A_wr (vaddsub16 dist=4)
        asm.vstdw("vi8", 4, mode="s0")                                                                  # pkt 19: st Y3_0 -> D_wr (vswasw dist=4!)
        asm.vstdw("vi1", 4, mode="s0")                                                                  # pkt 20: st Y3_1 -> D_wr (vswasw dist=3!, r4 done)
        asm.vstdw("vi2", 6, mode="s0")                                                                  # pkt 21: st Y1_0 -> B_wr (vswasw dist=6!)
        asm.vstdw("vi5", 6, mode="s0")                                                                  # pkt 22: st Y1_1 -> B_wr (vswasw dist=5!)
        asm.pkt(ca.enc_vstdw("vi0", 5, mode="s0"), ca.enc_adds_r(4, 0, 9, force_2cell=True))            # pkt 23: st Y0_1 (2-cell) || g1=D_wr (r4 dist=3)
        asm.pkt(ca.enc_vstdw("vo0", 7, mode="s0"), ca.enc_adds_r(8, 0, 4, force_2cell=True))            # pkt 24: st Y2_0 (2-cell) || r4=tw_ptr (next dist=2!)
        asm.label(endl)
        asm.vstdw("vi6", 7, mode="s0")                                                                  # pkt 25: st Y2_1 -> C_wr
    else:
        asm.vaddsub16("vi6", "vi8", "vi6", "vi8")                                                       # pkt 10: t2_0, t3_0
        asm.vaddsub16("vi2", "vi4", "vi10", "vi0")                                                      # pkt 11: t0_0, t1_0
        asm.vaddsub16("vi7", "vi1", "vi7", "vi1")                                                       # pkt 12: t2_1, t3_1
        asm.vaddsub16("vi3", "vi5", "vi3", "vi9")                                                       # pkt 13: t0_1, t1_1
        asm.vshiftw("vi6", 0, "vi6")                                                                    # pkt 14: t2_0/2 (dist=4)
        asm.vshiftw("vi8", 0, "vi8")                                                                    # pkt 15: t3_0/2
        asm.vshiftw("vi10", 0, "vi10")                                                                  # pkt 16: t0_0/2
        asm.vshiftw("vi0", 0, "vi0")                                                                    # pkt 17: t1_0/2
        asm.vshiftw("vi7", 0, "vi7")                                                                    # pkt 18: t2_1/2
        asm.vshiftw("vi1", 0, "vi1")                                                                    # pkt 19: t3_1/2
        asm.vshiftw("vi3", 0, "vi3")                                                                    # pkt 20: t0_1/2
        asm.vshiftw("vi9", 0, "vi9")                                                                    # pkt 21: t1_1/2
        asm.vaddsub16("vi10", "vi6", "vi4", "vo0")                                                      # pkt 22: Y0_0=vi4, Y2_0=vo0
        asm.vswasw("vi0", "vi8", "vi2", "vi8")                                                          # pkt 23: Y1_0=vi2, Y3_0=vi8 (vi0 dist=6!)
        asm.vaddsub16("vi3", "vi7", "vi0", "vi6")                                                       # pkt 24: Y0_1=vi0, Y2_1=vi6
        asm.vswasw("vi9", "vi1", "vi5", "vi1")                                                          # pkt 25: Y1_1=vi5, Y3_1=vi1 (vi9 dist=4! 0 NOPs!)
        asm.vstdw("vi4", 5, mode="s0")                                                                  # pkt 26: st Y0_0 -> A_wr
        asm.vstdw("vi8", 4, mode="s0")                                                                  # pkt 27: st Y3_0 -> D_wr (vswasw dist=4!)
        asm.vstdw("vi1", 4, mode="s0")                                                                  # pkt 28: st Y3_1 -> D_wr (vswasw dist=3!)
        asm.vstdw("vi2", 6, mode="s0")                                                                  # pkt 29: st Y1_0 -> B_wr
        asm.vstdw("vi5", 6, mode="s0")                                                                  # pkt 30: st Y1_1 -> B_wr
        asm.pkt(ca.enc_vstdw("vi0", 5, mode="s0"), ca.enc_adds_r(4, 0, 9, force_2cell=True))            # pkt 31: st Y0_1 (2-cell) || g1=D_wr
        asm.pkt(ca.enc_vstdw("vo0", 7, mode="s0"), ca.enc_adds_r(8, 0, 4, force_2cell=True))            # pkt 32: st Y2_0 (2-cell) || r4=tw_ptr
        asm.label(endl)
        asm.vstdw("vi6", 7, mode="s0")                                                                  # pkt 33: st Y2_1 -> C_wr

    asm.nop(2)                       # mandatory loop tail
    asm.sub_imm(13, 1, 13)           # groups_remaining -= 1
    asm.nop(4)
    asm.cmp_eq_zero(13, pr=0)
    asm.nop(2)
    asm.br(donl, cc="pr0")
    asm.nop(1)
    asm.br(glbl)
    asm.nop(2)

    asm.label(donl)
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_r4_stage0_v4(asm: ca.CevaAsm, do_div2: bool, label: str) -> None:
    """
    Leaf fused Stage 0 + Stage 1 Radix-4 column FFT (4 vectors = 256 B / row):
    reads 4 bit-reversed rows from `src`, computes a 4-point column DFT (`1/1` if
    `do_div2=False`, `/2` if `do_div2=True`), and writes 4 consecutive 256-B rows to `dst`.

    Inputs:
      a0 = src_base
      a1 = dst_base
      a2 = bitrev_tbl_ptr (R x u32 byte offsets into `src`)
      a3 = n_groups       (R / 4, e.g. 4 for 16-pt Pass 2 of OP_OFDM_FFT1024_2ANT)
    """
    asm.label(label)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.mov_a_to_a(10, 0)            # a10 = src_base
    asm.mov_a_to_a(12, 1)            # a12 = dst_cur
    asm.mov_d_to_r(4, 2)             # r4  = bitrev_tbl_ptr
    asm.mov32_d(256, 13)             # a13 = 256 B (row1)
    asm.mov32_d(512, 14)             # a14 = 512 B (row2)
    asm.mov32_d(768, 15)             # a15 = 768 B (row3)
    asm.mov32_d(1024, 11)            # a11 = 1024 B (next group dst)
    asm.mov32_r(0x40, "s0")
    asm.sub_imm(3, 2, 9)             # a9  = n_groups - 2 (lci0; n_groups >= 2)
    if do_div2:
        asm.vmovi(-1, 0)             # vc0 = -1 -> VB.vshiftw{8op,ar} exact >> 1!
    # Prologue: preload Group 0 src & dst pointers so steady-state hides next-group setup completely!
    asm.ld2dw(4, 5, mode="inc", unit=0)                                                               # a5=off0, a6=off1
    asm.ld2dw(4, 7, mode="inc", unit=0)                                                               # a7=off2, a8=off3
    asm.pkt(ca.enc_add(12, 13, 1, unit=0), ca.enc_add(12, 14, 2, unit=1), ca.enc_mov_a_to_sc(12, "r5"))  # row1, row2, r5=row0
    asm.pkt(ca.enc_add(12, 15, 3, unit=0), ca.enc_adds_r(4, 0, 8, force_2cell=True))                  # row3, g0=bitrev_tbl_ptr
    asm.add(12, 11, 12)                                                                               # dst_cur += 1024
    asm.pkt(ca.enc_add(10, 5, 5, unit=0), ca.enc_add(10, 6, 6, unit=1))                               # src0, src1 (dist=5)
    asm.pkt(ca.enc_add(10, 7, 7, unit=0), ca.enc_add(10, 8, 8, unit=1), ca.enc_mov_a_to_sc(1, "r6"))  # src2, src3, r6=row1
    asm.mov_d_to_r(7, 2)                                                                              # r7 = row2
    asm.mov_d_to_r(4, 3)                                                                              # r4 = row3
    asm.mov_lci0(9)                                                                                   # lci0 = n_groups - 2
    asm.mov_d_to_r(0, 5)                                                                              # r0 = src0
    asm.mov_d_to_r(1, 6)                                                                              # r1 = src1
    asm.mov_d_to_r(2, 7)                                                                              # r2 = src2
    asm.mov_d_to_r(3, 8)                                                                              # r3 = src3
    asm.nop(2)                                                                                        # dist r3 -> vlddw >= 3!

    def _emit_r4_s0_v4_body(preload_next: bool, mark_end: bool) -> None:
        for _half in range(2):
            if not do_div2:
                asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))
                asm.pkt(ca.enc_vlddw(0, "vi2", mode="s0", unit=0), ca.enc_vlddw(1, "vi3", mode="s0", unit=1))
                asm.pkt(ca.enc_vlddw(2, "vi8", mode="s0", unit=0), ca.enc_vlddw(3, "vi9", mode="s0", unit=1))
                asm.vaddsub16("vi0", "vi1", "vi4", "vi5")
                asm.pkt(ca.enc_vlddw(2, "vi10", mode="s0", unit=0), ca.enc_vlddw(3, "vi11", mode="s0", unit=1))
                if _half == 0:
                    asm.vaddsub16("vi2", "vi3", "vi6", "vi7")
                    asm.vaddsub16("vi8", "vi9", "vi8", "vi9")
                    asm.vaddsub16("vi10", "vi11", "vi10", "vi11")
                    if preload_next:
                        # Compute next-group dst rows early in _half==0 idle M0/M1 slots!
                        asm.pkt(ca.enc_add(12, 13, 1, unit=0), ca.enc_add(12, 14, 2, unit=1))                 # next row1, row2
                        asm.vaddsub16("vi4", "vi8", "vi4", "vo0")                                             # vi8 dist=3
                        asm.vswasw("vi5", "vi9", "vi0", "vi1")                                                # vi9 dist=4!
                        asm.pkt(ca.enc_add(12, 15, 3, unit=0), ca.enc_add(12, 11, 12, unit=1))                # next row3, dst_cur+=1024 (no 3-way VB||M0||M1!)
                    else:
                        asm.nop(1)
                        asm.vaddsub16("vi4", "vi8", "vi4", "vo0")                                             # vi8 dist=3
                        asm.vswasw("vi5", "vi9", "vi0", "vi1")                                                # vi9 dist=4!
                    asm.vaddsub16("vi6", "vi10", "vi8", "vi6")
                    asm.vswasw("vi7", "vi11", "vi2", "vi3")                                                   # vi11 dist>=5!
                    asm.vstdw("vi4", 5, mode="s0")
                    asm.vstdw("vi8", 5, mode="s0")
                    asm.vstdw("vi0", 6, mode="s0")
                    asm.vstdw("vi2", 6, mode="s0")
                    asm.vstdw("vo0", 7, mode="s0")
                    asm.vstdw("vi6", 7, mode="s0")
                    asm.vstdw("vi1", 4, mode="s0")
                    asm.vstdw("vi3", 4, mode="s0")
                else:
                    # _half == 1: hide next-group ld2dw + src0..3 + dst r4..r7 updates inside stores!
                    if preload_next:
                        asm.vaddsub16("vi2", "vi3", "vi6", "vi7")                                             # pkt 5
                        asm.vaddsub16("vi8", "vi9", "vi8", "vi9")                                             # pkt 6
                        asm.vaddsub16("vi10", "vi11", "vi10", "vi11")                                         # pkt 7
                        asm.nop(1)                                                                            # pkt 8
                        asm.vaddsub16("vi4", "vi8", "vi4", "vo0")                                             # pkt 9: Y0_0=vi4, Y2_0=vo0 (vi8 dist=3)
                        asm.vswasw("vi5", "vi9", "vi0", "vi1")                                                # pkt 10: Y1_0=vi0, Y3_0=vi1 (vi9 dist=4!)
                        asm.vaddsub16("vi6", "vi10", "vi8", "vi6")                                            # pkt 11: Y0_1=vi8, Y2_1=vi6 (vi10 dist=4)
                        asm.vswasw("vi7", "vi11", "vi2", "vi3")                                               # pkt 12: Y1_1=vi2, Y3_1=vi3 (vi11 dist=5!)
                        asm.vstdw("vi4", 5, mode="s0")                                                        # pkt 13: st Y0_0 -> r5
                        asm.vstdw("vi8", 5, mode="s0")                                                        # pkt 14: st Y0_1 -> r5
                        asm.vstdw("vi1", 4, mode="s0")                                                        # pkt 15: st Y3_0 -> r4 (vswasw dist=5!)
                        asm.vstdw("vi3", 4, mode="s0")                                                        # pkt 16: st Y3_1 -> r4 (vswasw dist=4!, r4 done)
                        asm.pkt(ca.enc_vstdw("vi0", 6, mode="s0"), ca.enc_adds_r(8, 0, 4, force_2cell=True))  # pkt 17: st Y1_0 (2-cell) || r4=g0 (bitrev)
                        asm.vstdw("vi2", 6, mode="s0")                                                        # pkt 18: st Y1_1 -> r6
                        asm.pkt(ca.enc_vstdw("vo0", 7, mode="s0"), ca.enc_mov_a_to_sc(1, "r6"))               # pkt 19: st Y2_0 || r6=row1
                        asm.ld2dw(4, 5, mode="inc", unit=0)                                                   # pkt 20: off0,1 (r4 dist=3!)
                        asm.vstdw("vi6", 7, mode="s0")                                                        # pkt 21: st Y2_1 -> r7
                        asm.pkt(ca.enc_ld2dw(4, 7, mode="inc", unit=0), ca.enc_mov_a_to_sc(2, "r7"))          # pkt 22: off2,3 || r7=next row2
                        asm.sub(12, 11, 0)                                                                    # pkt 23: a0 = next row0 (= dst_cur - 1024)
                        asm.pkt(ca.enc_adds_r(4, 0, 8, force_2cell=True))                                     # pkt 24: g0=bitrev (r4 dist=2!)
                        asm.nop(2)                                                                            # pkt 25..26: off2,3 dist=5 before add!
                        asm.pkt(ca.enc_add(10, 5, 5, unit=0), ca.enc_add(10, 6, 6, unit=1), ca.enc_mov_a_to_sc(3, "r4"))
                        asm.pkt(ca.enc_add(10, 7, 7, unit=0), ca.enc_add(10, 8, 8, unit=1))
                        asm.nop(1)
                        asm.mov_d_to_r(5, 0)                                                                  # r5 = next row0 (= dst_cur - 1024)
                        asm.mov_d_to_r(0, 5)
                        asm.mov_d_to_r(1, 6)
                        asm.mov_d_to_r(2, 7)
                        asm.mov_d_to_r(3, 8)
                        if mark_end:
                            asm.label(endl)
                        asm.nop(1)
                    else:
                        asm.vaddsub16("vi2", "vi3", "vi6", "vi7")
                        asm.vaddsub16("vi8", "vi9", "vi8", "vi9")
                        asm.vaddsub16("vi10", "vi11", "vi10", "vi11")
                        asm.nop(1)
                        asm.vaddsub16("vi4", "vi8", "vi4", "vo0")
                        asm.vswasw("vi5", "vi9", "vi0", "vi1")
                        asm.vaddsub16("vi6", "vi10", "vi8", "vi6")
                        asm.vswasw("vi7", "vi11", "vi2", "vi3")
                        asm.vstdw("vi4", 5, mode="s0")
                        asm.vstdw("vi8", 5, mode="s0")
                        asm.vstdw("vi0", 6, mode="s0")
                        asm.vstdw("vi2", 6, mode="s0")
                        asm.vstdw("vo0", 7, mode="s0")
                        asm.vstdw("vi6", 7, mode="s0")
                        asm.vstdw("vi1", 4, mode="s0")
                        asm.vstdw("vi3", 4, mode="s0")
            else:
                # do_div2=True: VB.vshiftw exact >> 1
                asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))
                asm.pkt(ca.enc_vlddw(0, "vi2", mode="s0", unit=0), ca.enc_vlddw(1, "vi3", mode="s0", unit=1))
                asm.pkt(ca.enc_vlddw(2, "vi8", mode="s0", unit=0), ca.enc_vlddw(3, "vi9", mode="s0", unit=1))
                asm.vaddsub16("vi0", "vi1", "vi4", "vi5")
                asm.pkt(ca.enc_vlddw(2, "vi0", mode="s0", unit=0), ca.enc_vlddw(3, "vi1", mode="s0", unit=1))
                asm.vaddsub16("vi2", "vi3", "vi6", "vi7")
                asm.vaddsub16("vi8", "vi9", "vi8", "vi9")
                asm.vshiftw("vi4", 0, "vi2")
                asm.vaddsub16("vi0", "vi1", "vi0", "vi1")
                asm.vshiftw("vi5", 0, "vi3")
                asm.vshiftw("vi6", 0, "vi4")
                asm.vshiftw("vi7", 0, "vi5")
                asm.vshiftw("vi8", 0, "vi6")
                asm.vshiftw("vi9", 0, "vi7")
                asm.vshiftw("vi0", 0, "vi8")
                asm.vshiftw("vi1", 0, "vi9")
                if _half == 0 and preload_next:
                    asm.vaddsub16("vi2", "vi6", "vi0", "vo0")
                    asm.vswasw("vi3", "vi7", "vi1", "vo1")                                                    # vi7 dist=4!
                    asm.pkt(ca.enc_add(12, 13, 1, unit=0), ca.enc_add(12, 14, 2, unit=1))                     # no 3-way VB||M0||M1!
                    asm.vaddsub16("vi4", "vi8", "vi3", "vi4")
                    asm.vswasw("vi5", "vi9", "vi2", "vi5")                                                    # vi9 dist=5!
                    asm.pkt(ca.enc_add(12, 15, 3, unit=0), ca.enc_add(12, 11, 12, unit=1))
                else:
                    asm.vaddsub16("vi2", "vi6", "vi0", "vo0")
                    asm.vswasw("vi3", "vi7", "vi1", "vo1")                                                    # vi7 dist=4!
                    asm.vaddsub16("vi4", "vi8", "vi3", "vi4")
                    asm.vswasw("vi5", "vi9", "vi2", "vi5")                                                    # vi9 dist=4!
                if _half == 1 and preload_next:
                    asm.vstdw("vi0", 5, mode="s0")
                    asm.vstdw("vi3", 5, mode="s0")
                    asm.vstdw("vo1", 4, mode="s0")
                    asm.vstdw("vi5", 4, mode="s0")
                    asm.pkt(ca.enc_vstdw("vo0", 7, mode="s0"), ca.enc_adds_r(8, 0, 4, force_2cell=True))
                    asm.vstdw("vi1", 6, mode="s0")
                    asm.vstdw("vi4", 7, mode="s0")
                    asm.ld2dw(4, 5, mode="inc", unit=0)                                                       # off0,1 (r4 dist=3!)
                    asm.vstdw("vi2", 6, mode="s0")
                    asm.pkt(ca.enc_ld2dw(4, 7, mode="inc", unit=0), ca.enc_mov_a_to_sc(1, "r6"))
                    asm.pkt(ca.enc_mov_a_to_sc(2, "r7"), ca.enc_sub(12, 11, 0))
                    asm.pkt(ca.enc_adds_r(4, 0, 8, force_2cell=True))
                    asm.nop(2)
                    asm.pkt(ca.enc_add(10, 5, 5, unit=0), ca.enc_add(10, 6, 6, unit=1), ca.enc_mov_a_to_sc(3, "r4"))
                    asm.pkt(ca.enc_add(10, 7, 7, unit=0), ca.enc_add(10, 8, 8, unit=1))
                    asm.nop(1)
                    asm.mov_d_to_r(5, 0)
                    asm.mov_d_to_r(0, 5)
                    asm.mov_d_to_r(1, 6)
                    asm.mov_d_to_r(2, 7)
                    asm.mov_d_to_r(3, 8)
                    if mark_end:
                        asm.label(endl)
                    asm.nop(1)
                else:
                    asm.vstdw("vi0", 5, mode="s0")
                    asm.vstdw("vi3", 5, mode="s0")
                    asm.vstdw("vi1", 6, mode="s0")
                    asm.vstdw("vi2", 6, mode="s0")
                    asm.vstdw("vo0", 7, mode="s0")
                    asm.vstdw("vi4", 7, mode="s0")
                    asm.vstdw("vo1", 4, mode="s0")
                    asm.vstdw("vi5", 4, mode="s0")

    endl = f"{label}_end"
    asm.bkrep(endl)
    _emit_r4_s0_v4_body(preload_next=True, mark_end=True)
    asm.nop(2)
    _emit_r4_s0_v4_body(preload_next=False, mark_end=False)
    asm.ret()
    asm.nop(2)


def emit_sub_r4_stage2_v4(asm: ca.CevaAsm, div4: bool, label: str) -> None:
    """
    Leaf in-place fused Stage 2 + Stage 3 Radix-4 column FFT (4 vectors = 256 B / row):
    processes `n_groups` groups of 16 rows (`k = 0..3`, leg stride = 4 rows = 1024 B)
    reusing the exact same Q14 `r4_w16_tw` table (0 extra DMEM!).

    Inputs:
      a0 = buf_base
      a1 = n_groups      (1 for 16-pt Pass 2 of OP_OFDM_FFT1024_2ANT)
      a2 = r4_w16_tw_ptr (12 x 64 B Q14 broadcast twiddles)
    """
    asm.label(label)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.mov32_r(0x40, "s0")
    asm.mov_a_to_a(12, 0)            # a12 = cur_base
    asm.mov_a_to_a(13, 1)            # a13 = groups_remaining
    asm.mov_a_to_a(14, 2)            # a14 = r4_w16_tw_ptr
    asm.mov32_d(1024, 11)            # a11 = 1024 B (leg B)
    asm.mov32_d(2048, 6)             # a6  = 2048 B (leg C)
    asm.mov32_d(3072, 7)             # a7  = 3072 B (leg D)
    asm.mov32_d(4096, 8)             # a8  = 4096 B (next group)
    asm.mov32_d(3, 15)               # a15 = 3 (lci0 = 4 iterations k=0..3)
    asm.vmovi(-1, 0)                 # vc0 = -1 -> VB.vshiftw exact >> 1!
    asm.nop(4)

    glbl = f"{label}_grp"
    endl = f"{label}_end"
    donl = f"{label}_done"

    asm.label(glbl)
    asm.pkt(ca.enc_add(12, 11, 3, unit=0), ca.enc_add(12, 6, 4, unit=1), ca.enc_mov_a_to_sc(12, "r0"))  # pkt 0: B, C, r0=A_rd
    asm.pkt(ca.enc_add(12, 7, 5, unit=0), ca.enc_mov_a_to_sc(12, "r5"))                                 # pkt 1: D, r5=A_wr
    asm.pkt(ca.enc_add(12, 8, 12, unit=0), ca.enc_mov_a_to_sc(14, "r4"))                                # pkt 2: next_cur, r4=tw_ptr
    asm.pkt(ca.enc_mov_a_to_sc(14, "g0"), ca.enc_sq_mov_lci0(15))                                       # pkt 3: g0=tw_ptr, lci0=3
    asm.mov_d_to_r(1, 3)                                                                                # pkt 4: r1 = B_rd (a3 dist=4)
    asm.mov_d_to_r(6, 3)                                                                                # pkt 5: r6 = B_wr
    asm.mov_d_to_r(2, 4)                                                                                # pkt 6: r2 = C_rd
    asm.mov_d_to_r(7, 4)                                                                                # pkt 7: r7 = C_wr
    asm.mov_d_to_r(3, 5)                                                                                # pkt 8: r3 = D_rd
    asm.mov_d_to_r(9, 5)                                                                                # pkt 9: g1 = D_wr

    asm.bkrep(endl)
    for half in range(2):
        asm.pkt(ca.enc_vlddw(4, "vi9", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))       # pkt 0: W^(2k), B0
        asm.pkt(ca.enc_va_vmpyxp_conj("vi1", "vi9", "vi4"), ca.enc_vlddw(4, "vi10", mode="s0", unit=0))     # pkt 1: B0', W^k
        asm.pkt(ca.enc_vlddw(4, "vi11", mode="s0", unit=0), ca.enc_vlddw(1, "vi0", mode="s0", unit=1))      # pkt 2: W^(3k), B1
        asm.pkt(ca.enc_va_vmpyxp_conj("vi0", "vi9", "vi5"), ca.enc_vlddw(2, "vi1", mode="s0", unit=0))      # pkt 3: B1', C0
        asm.pkt(ca.enc_va_vmpyxp_conj("vi1", "vi10", "vi6"), ca.enc_vlddw(3, "vi0", mode="s0", unit=0))     # pkt 4: C0', D0
        asm.pkt(ca.enc_va_vmpyxp_conj("vi0", "vi11", "vi8"), ca.enc_vlddw(2, "vi7", mode="s0", unit=0))     # pkt 5: D0', C1
        asm.pkt(ca.enc_va_vmpyxp_conj("vi7", "vi10", "vi7"), ca.enc_vlddw(3, "vi1", mode="s0", unit=0))     # pkt 6: C1', D1
        asm.pkt(ca.enc_va_vmpyxp_conj("vi1", "vi11", "vi1"), ca.enc_vlddw(0, "vi2", mode="s0", unit=0))     # pkt 7: D1', A0
        if half == 1:
            asm.pkt(ca.enc_vb_vshiftw("vi2", 0, "vi2"), ca.enc_vlddw(0, "vi3", mode="s0", unit=0),
                    ca.enc_adds_r(4, 0, 8, force_2cell=True))                                               # pkt 8: A0', A1, g0=tw_(k+1)
        else:
            asm.pkt(ca.enc_vb_vshiftw("vi2", 0, "vi2"), ca.enc_vlddw(0, "vi3", mode="s0", unit=0))          # pkt 8: keep g0=tw_k for half 1!
        asm.pkt(ca.enc_vb_vshiftw("vi3", 0, "vi3"), ca.enc_adds_r(9, 0, 4, force_2cell=True))               # pkt 9: A1', r4=D_wr

        if not div4:
            asm.vaddsub16("vi6", "vi8", "vi6", "vi8")
            asm.vaddsub16("vi2", "vi4", "vi10", "vi0")
            asm.vaddsub16("vi7", "vi1", "vi7", "vi1")
            asm.vaddsub16("vi3", "vi5", "vi3", "vi9")
            asm.vaddsub16("vi10", "vi6", "vi4", "vo0")
            asm.vswasw("vi0", "vi8", "vi2", "vi8")
            asm.vaddsub16("vi3", "vi7", "vi0", "vi6")
            asm.vswasw("vi9", "vi1", "vi5", "vi1")
            asm.vstdw("vi4", 5, mode="s0")
            asm.vstdw("vi8", 4, mode="s0")
            asm.vstdw("vi1", 4, mode="s0")
            asm.vstdw("vi2", 6, mode="s0")
            asm.vstdw("vi5", 6, mode="s0")
            asm.pkt(ca.enc_vstdw("vi0", 5, mode="s0"), ca.enc_adds_r(4, 0, 9, force_2cell=True))           # g1 = D_wr
            asm.pkt(ca.enc_vstdw("vo0", 7, mode="s0"), ca.enc_adds_r(8, 0, 4, force_2cell=True))           # r4 = tw_k or tw_(k+1) (dist=2!)
            if half == 1:
                asm.label(endl)
            asm.vstdw("vi6", 7, mode="s0")
        else:
            asm.vaddsub16("vi6", "vi8", "vi6", "vi8")
            asm.vaddsub16("vi2", "vi4", "vi10", "vi0")
            asm.vaddsub16("vi7", "vi1", "vi7", "vi1")
            asm.vaddsub16("vi3", "vi5", "vi3", "vi9")
            asm.vshiftw("vi6", 0, "vi6")
            asm.vshiftw("vi8", 0, "vi8")
            asm.vshiftw("vi10", 0, "vi10")
            asm.vshiftw("vi0", 0, "vi0")
            asm.vshiftw("vi7", 0, "vi7")
            asm.vshiftw("vi1", 0, "vi1")
            asm.vshiftw("vi3", 0, "vi3")
            asm.vshiftw("vi9", 0, "vi9")
            asm.vaddsub16("vi10", "vi6", "vi4", "vo0")
            asm.vswasw("vi0", "vi8", "vi2", "vi8")
            asm.vaddsub16("vi3", "vi7", "vi0", "vi6")
            asm.vswasw("vi9", "vi1", "vi5", "vi1")
            asm.vstdw("vi4", 5, mode="s0")
            asm.vstdw("vi8", 4, mode="s0")
            asm.vstdw("vi1", 4, mode="s0")
            asm.vstdw("vi2", 6, mode="s0")
            asm.vstdw("vi5", 6, mode="s0")
            asm.pkt(ca.enc_vstdw("vi0", 5, mode="s0"), ca.enc_adds_r(4, 0, 9, force_2cell=True))
            asm.pkt(ca.enc_vstdw("vo0", 7, mode="s0"), ca.enc_adds_r(8, 0, 4, force_2cell=True))
            if half == 1:
                asm.label(endl)
            asm.vstdw("vi6", 7, mode="s0")

    asm.nop(2)
    asm.sub_imm(13, 1, 13)
    asm.nop(4)
    asm.cmp_eq_zero(13, pr=0)
    asm.nop(2)
    asm.br(donl, cc="pr0")
    asm.nop(1)
    asm.br(glbl)
    asm.nop(2)

    asm.label(donl)
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_stage_tw2d_v2(asm: ca.CevaAsm, label: str = "sub_stage_tw2d_v2") -> None:
    """
    Leaf fused Pass-1 final radix-2 `/2` stage + 2D inter-stage twiddle multiply
    `W_N^(r*c)` (2 vectors = 128 B / row, `n_groups = 1`, software-pipelined 13 pkts/iter!).
    Serves BOTH `fft1024` (`half=16`, `half_bytes=2048`), `fft2048` (`half=32`,
    `half_bytes=4096`), and `OP_OFDM_FFT1024_2ANT` (`half=32`), eliminating a full DMEM pass.

    Inputs:
      a0 = buf_base
      a1 = half         (16 or 32)
      a2 = half_bytes   (half * 128)
      a3 = tw_stage_ptr (Q14 broadcast stage twiddles for `half`)
      a4 = tw2d_ptr     (Q15 2D twiddle matrix `W_N^(r*c)`)
    """
    asm.label(label)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.mov32_r(0x40, "s0")
    asm.pkt(ca.enc_add(0, 2, 5, unit=0), ca.enc_add(4, 2, 6, unit=1))  # a5=buf_B, a6=tw2d_B
    asm.sub_imm(1, 2, 7)             # a7 = half - 2 (lci0 for k=1..half-1!)
    asm.vmovi(-1, 0)                 # vc0 = -1 -> VB.vshiftw exact >> 1!
    asm.mov_d_to_r(0, 0)             # r0 = A_rd
    asm.mov_d_to_r(2, 0)             # r2 = A_wr
    asm.mov_d_to_r(4, 3)             # r4 = tw_stage_ptr
    asm.mov_d_to_r(5, 4)             # r5 = tw2d_A_ptr
    asm.mov_d_to_r(1, 5)             # r1 = B_rd (a5 dist = 7 >= 4)
    asm.mov_d_to_r(3, 5)             # r3 = B_wr
    asm.mov_d_to_r(6, 6)             # r6 = tw2d_B_ptr
    asm.mov_lci0(7)                  # a7 dist = 9 >= 8
    asm.nop(3)                       # dist mov_lci0 -> bkrep = 4

    # Prologue: iteration k = 0 (produces outA0=vi4, outB0=vi8, outA1=vi7, outB1=vi0)
    asm.pkt(ca.enc_vlddw(4, "vi10", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))
    asm.pkt(ca.enc_va_vmpyxp_conj("vi1", "vi10", "vi5"), ca.enc_vlddw(0, "vi2", mode="s0", unit=0))
    asm.pkt(ca.enc_vlddw(1, "vi3", mode="s0", unit=0), ca.enc_vlddw(0, "vi7", mode="s0", unit=1))
    asm.pkt(ca.enc_va_vmpyxp_conj("vi3", "vi10", "vi6"), ca.enc_vb_vshiftw("vi2", 0, "vi2"),
            ca.enc_vlddw(5, "vi9", mode="s0", unit=0))                                                 # B1', A0', TW_A0=vi9
    asm.pkt(ca.enc_vb_vshiftw("vi7", 0, "vi3"), ca.enc_vlddw(6, "vi7", mode="s0", unit=0),
            ca.enc_vlddw(5, "vi10", mode="s0", unit=1))                                                # A1'=vi3, TW_B0=vi7, TW_A1=vi10
    asm.vlddw(6, "vi11", mode="s0", unit=0)                                                            # TW_B1=vi11
    asm.vaddsub16("vi2", "vi5", "vi1", "vi2")
    asm.nop(1)                                                                                         # vi6 dist=5 at next pkt!
    asm.vaddsub16("vi3", "vi6", "vi3", "vi6")
    asm.vmpyxp_conj("vi1", "vi9", "vi4")
    asm.vmpyxp_conj("vi2", "vi7", "vi8")
    asm.vmpyxp_conj("vi3", "vi10", "vi7")
    asm.vmpyxp_conj("vi6", "vi11", "vi0")

    # Steady-state: 13 pkts/iter (ZERO NOPs, stores k-1 while computing k!)
    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.pkt(ca.enc_vlddw(4, "vi10", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))     # pkt 0: W_st, B0
    asm.pkt(ca.enc_va_vmpyxp_conj("vi1", "vi10", "vi5"), ca.enc_vlddw(1, "vi3", mode="s0", unit=0))    # pkt 1: B0', B1
    asm.pkt(ca.enc_vstdw("vi4", 2, mode="s0"), ca.enc_vlddw(0, "vi2", mode="s0", unit=1))              # pkt 2: st prev outA0 || A0
    asm.pkt(ca.enc_vstdw("vi8", 3, mode="s0"), ca.enc_va_vmpyxp_conj("vi3", "vi10", "vi6"),
            ca.enc_vb_vshiftw("vi2", 0, "vi2"))                                                        # pkt 3: st prev outB0 || B1' || A0'
    asm.pkt(ca.enc_vstdw("vi7", 2, mode="s0"), ca.enc_vlddw(0, "vi3", mode="s0", unit=1))              # pkt 4: st prev outA1 || A1
    asm.pkt(ca.enc_vstdw("vi0", 3, mode="s0"), ca.enc_vb_vshiftw("vi3", 0, "vi3"),
            ca.enc_vlddw(5, "vi7", mode="s0", unit=1))                                                 # pkt 5: st prev outB1 || A1' || TW_A0
    asm.vaddsub16("vi2", "vi5", "vi1", "vi2")                                                          # pkt 6: U0, V0 (vi5 dist=5, vi2 dist=3)
    asm.pkt(ca.enc_vlddw(6, "vi9", mode="s0", unit=0), ca.enc_vlddw(5, "vi10", mode="s0", unit=1))     # pkt 7: TW_B0, TW_A1
    asm.vaddsub16("vi3", "vi6", "vi3", "vi6")                                                          # pkt 8: U1, V1 (vi6 dist=5, vi3 dist=3)
    asm.pkt(ca.enc_va_vmpyxp_conj("vi1", "vi7", "vi4"), ca.enc_vlddw(6, "vi11", mode="s0", unit=0))    # pkt 9: outA0 || TW_B1 (vi1 dist=3)
    asm.vmpyxp_conj("vi2", "vi9", "vi8")                                                               # pkt 10: outB0
    asm.vmpyxp_conj("vi3", "vi10", "vi7")                                                              # pkt 11: outA1 (vi3 dist=3)
    asm.label(endl)
    asm.vmpyxp_conj("vi6", "vi11", "vi0")                                                              # pkt 12: outB1 (vi6 dist=4)
    asm.nop(2)                       # mandatory loop tail (dist vi4=5, vi8=4!)
    # Epilogue: store final iteration k = half - 1
    asm.vstdw("vi4", 2, mode="s0")
    asm.vstdw("vi8", 3, mode="s0")
    asm.vstdw("vi7", 2, mode="s0")
    asm.vstdw("vi0", 3, mode="s0")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_twiddle_mul(asm: ca.CevaAsm, label: str = "sub_twiddle_mul") -> None:
    """
    Leaf 16-wide SIMD in-place 2D twiddle multiply:
      buf[v] = vmpyxp_conj(buf[v], tw[v]) >> 15  for v = 0..n_vecs-1.
    Inputs: a0 = buf_base, a1 = tw2d_base, a2 = n_vecs (N / 16, even >= 4).
    2x unrolled (32 complex samples / iter) to hide VA latency cleanly!
    """
    asm.label(label)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.mov_d_to_r(0, 0)             # r0 = buf read
    asm.mov_d_to_r(1, 1)             # r1 = tw read
    asm.mov_d_to_r(2, 0)             # r2 = buf write
    asm.mov32_r(0x40, "s0")
    asm.shift(2, -1, 3, logical=True)  # a3 = n_vecs / 2
    asm.nop(4)
    asm.sub_imm(3, 1, 3)             # a3 = (n_vecs / 2) - 1
    asm.nop(7)
    asm.mov_lci0(3)
    asm.nop(3)

    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))   # X0, W0
    asm.pkt(ca.enc_va_vmpyxp_conj("vi0", "vi1", "vi4"), ca.enc_vlddw(0, "vi2", mode="s0", unit=0))  # X0*W0, X1
    asm.vlddw(1, "vi3", mode="s0", unit=1)                                                           # W1
    asm.vmpyxp_conj("vi2", "vi3", "vi5")                                                             # X1*W1
    asm.nop(1)                                                                                       # dist vi4=4
    asm.vstdw("vi4", 2, mode="s0")
    asm.nop(1)                                                                                       # dist vi5=4
    asm.label(endl)
    asm.vstdw("vi5", 2, mode="s0")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_transpose_4x4(asm: ca.CevaAsm, label: str = "sub_transpose_4x4") -> None:
    """
    Leaf generic 4x4 register-tiled matrix transpose (ZERO NOPs in inner tile:
    42 packets / 16 words = 2.625 pkts/word!).
    Transposes an `R x C` matrix of 32-bit complex words from `src` (row stride
    `src_row_bytes = C*4`) to `dst` (row stride `dst_row_bytes`, allowing 64-B padding
    when `R < 16` for fft64/fft128).

    Inputs:
      a0 = src_base
      a1 = dst_base
      a2 = r_quad         (R / 4, >= 1)
      a3 = c_quad         (C / 4, >= 4)
      a4 = src_row_bytes  (C * 4)
      a5 = dst_row_bytes  (R * 4, or 64 when padded)
    """
    asm.label(label)
    asm.mov32_r(DSP_WORK_DMEM, "r3")
    asm.sub_imm(3, 1, 6)             # a6 = c_quad - 1
    asm.add(5, 5, 7)                 # a7 = 2 * dst_row_bytes
    asm.mov_a_to_a(8, 0)             # a8 = cur_src
    asm.mov_a_to_a(9, 1)             # a9 = cur_dst
    asm.mov_a_to_a(10, 2)            # a10 = strips_remaining = r_quad
    asm.nop(4)                       # dist a6,a7 >= 5
    asm.stw(4, 3, post_inc=True)     # [WORK+0] = src_row_bytes
    asm.stw(5, 3, post_inc=True)     # [WORK+4] = dst_row_bytes
    asm.stw(6, 3, post_inc=True)     # [WORK+8] = c_quad - 1
    asm.add(7, 7, 11)                # a11 = 4 * dst_row_bytes (constant!)
    asm.nop(2)

    slbl = f"{label}_strip"
    endl = f"{label}_tile_end"
    donl = f"{label}_done"

    asm.label(slbl)
    asm.mov32_r(DSP_WORK_DMEM, "r3")
    asm.nop(2)
    asm.ldw_short(3, 0, post_inc=True)   # a0 = src_row_bytes
    asm.ldw_short(3, 1, post_inc=True)   # a1 = dst_row_bytes
    asm.ldw_short(3, 2, post_inc=False)  # a2 = c_quad - 1
    asm.mov_d_to_r(0, 8)                 # r0 = cur_src (row 4*s + 0)
    asm.mov_a_to_a(12, 9)                # a12 = cur_dst (dst row 0)
    asm.nop(3)                           # dist a0,a1 -> M0.add = 5
    asm.add(8, 0, 3)                     # a3 = cur_src + 1*src_row
    asm.add(0, 0, 4)                     # a4 = 2*src_row
    asm.add(12, 1, 13)                   # a13 = cur_dst + 1*dst_row
    asm.add(1, 1, 5)                     # a5 = 2*dst_row
    asm.nop(4)                           # dist a3,a4,a13,a5 = 5, a2 -> mov_lci0 >= 11
    asm.mov_lci0(2)                      # lci0 = c_quad - 1
    asm.mov_d_to_r(1, 3)                 # r1 = cur_src + 1*src_row
    asm.add(8, 4, 6)                     # a6 = cur_src + 2*src_row
    asm.add(3, 4, 7)                     # a7 = cur_src + 3*src_row
    asm.add(12, 5, 14)                   # a14 = cur_dst + 2*dst_row
    asm.add(13, 5, 15)                   # a15 = cur_dst + 3*dst_row
    asm.add(4, 4, 0)                     # a0 = 4*src_row
    asm.add_imm(9, 16, 9)                # cur_dst += 16 (4 words for next strip!)
    asm.mov_d_to_r(4, 12)                # r4 = a12
    asm.mov_d_to_r(5, 13)                # r5 = a13
    asm.mov_d_to_r(2, 6)                 # r2 = cur_src + 2*src_row (dist a6 = 8 >= 4)
    asm.mov_d_to_r(3, 7)                 # r3 = cur_src + 3*src_row (dist a7 = 8 >= 4)
    asm.mov_d_to_r(6, 14)                # r6 = a14
    asm.mov_d_to_r(7, 15)                # r7 = a15
    asm.add(8, 0, 8)                     # cur_src += 4*src_row (dist a0 = 8 >= 5)
    asm.nop(2)                           # dist r7 -> stw >= 3, r3 -> ldw >= 5

    # Inner VLIW 4x4 tile loop (24 pkts / 16 words = 1.50 pkts/word, 1.75x faster!)
    asm.bkrep(endl)
    asm.pkt(
        ca.enc_ldw(0, 0, post_inc=True, unit=0),
        ca.enc_ldw(1, 4, post_inc=True, unit=1),
        ca.enc_add(12, 11, 12, unit=0),
        ca.enc_add(13, 11, 13, unit=1),
    )  # pkt 0
    asm.pkt(
        ca.enc_ldw(0, 1, post_inc=True, unit=0),
        ca.enc_ldw(1, 5, post_inc=True, unit=1),
        ca.enc_add(14, 11, 14, unit=0),
        ca.enc_add(15, 11, 15, unit=1),
    )  # pkt 1
    asm.pkt(ca.enc_ldw(0, 2, post_inc=True, unit=0), ca.enc_ldw(1, 6, post_inc=True, unit=1))  # pkt 2
    asm.pkt(ca.enc_ldw(0, 3, post_inc=True, unit=0), ca.enc_ldw(1, 7, post_inc=True, unit=1))  # pkt 3
    asm.nop(1)                                                                                 # pkt 4: dist a0,a4 = 5
    asm.stw_2cell(0, 4, post_inc=True)                                                         # pkt 5
    asm.pkt(ca.enc_stw_2cell(4, 4, post_inc=True), ca.enc_ldw(2, 0, post_inc=True, unit=1))    # pkt 6
    asm.pkt(ca.enc_stw_2cell(1, 5, post_inc=True), ca.enc_ldw(3, 4, post_inc=True, unit=1))    # pkt 7
    asm.pkt(ca.enc_stw_2cell(5, 5, post_inc=True), ca.enc_ldw(2, 1, post_inc=True, unit=1))    # pkt 8
    asm.pkt(ca.enc_stw_2cell(2, 6, post_inc=True), ca.enc_ldw(3, 5, post_inc=True, unit=1))    # pkt 9
    asm.pkt(ca.enc_stw_2cell(6, 6, post_inc=True), ca.enc_ldw(2, 2, post_inc=True, unit=1))    # pkt 10
    asm.pkt(ca.enc_stw_2cell(3, 7, post_inc=True), ca.enc_ldw(3, 6, post_inc=True, unit=1))    # pkt 11
    asm.pkt(ca.enc_stw_2cell(7, 7, post_inc=True), ca.enc_ldw(2, 3, post_inc=True, unit=1))    # pkt 12
    asm.pkt(ca.enc_stw_2cell(0, 4, post_inc=True), ca.enc_ldw(3, 7, post_inc=True, unit=1))    # pkt 13 (a0 dist=7>=5)
    asm.stw_2cell(4, 4, post_inc=True)                                                         # pkt 14 (a4 dist=7>=5)
    asm.pkt(ca.enc_stw_2cell(1, 5, post_inc=True), ca.enc_mov_a_to_sc(12, "r4"))               # pkt 15 (a1 dist=7>=5)
    asm.stw_2cell(5, 5, post_inc=True)                                                         # pkt 16 (a5 dist=7>=5)
    asm.pkt(ca.enc_stw_2cell(2, 6, post_inc=True), ca.enc_mov_a_to_sc(13, "r5"))               # pkt 17 (a2 dist=7>=5)
    asm.stw_2cell(6, 6, post_inc=True)                                                         # pkt 18 (a6 dist=7>=5)
    asm.pkt(ca.enc_stw_2cell(3, 7, post_inc=True), ca.enc_mov_a_to_sc(14, "r6"))               # pkt 19 (a3 dist=7>=5)
    asm.stw_2cell(7, 7, post_inc=True)                                                         # pkt 20 (a7 dist=7>=5)
    asm.label(endl)
    asm.mov_a_to_sc(15, "r7")                                                                  # pkt 21
    asm.nop(2)                                                                                 # mandatory loop tail

    asm.sub_imm(10, 1, 10)               # strips_remaining -= 1
    asm.nop(4)
    asm.cmp_eq_zero(10, pr=0)
    asm.nop(2)
    asm.br(donl, cc="pr0")
    asm.nop(1)
    asm.br(slbl)
    asm.nop(2)

    asm.label(donl)
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_transpose_vtrans(asm: ca.CevaAsm, label: str = "sub_transpose_vtrans") -> None:
    """
    Leaf 100%-SIMD 16x16 matrix transpose using `VB.vtransdw{4dw,2op}` +
    `LS0.vlddw{8dw,vu0} || LS1.vlddw{8dw,vu1}` + `LS0.vstdw{8dw}` (ZERO scalar scatter!).
    Covers all `R x C` complex int16 matrices with `R >= 16` (multiple of 16) and
    `C >= 16` (multiple of 16): fft256 (16x16), fft512 (32x16), fft1024 (32x32),
    fft2048 (64x32), and OP_OFDM_FFT1024_2ANT (64x32) — ~320 pkts for 32x32 and ~620 pkts
    for 64x32 (~10x faster than original scalar 4x4 transpose!).

    Uses 1024 B of reserved local DMEM below SP (`0x0007E400..0x0007E7FF`) for the two
    8x16 intermediate vector tiles; zero extra caller arguments.

    Inputs:
      a0 = src_base (64B aligned)
      a1 = dst_base (64B aligned)
      a2 = r_16     (R / 16, >= 1)
      a3 = c_16     (C / 16, >= 1)
      a4 = src_row  (C * 4, bytes per row of `src`)
      a5 = dst_row  (R * 4, bytes per row of `dst`)
    """
    TILE_A = 0x0007E400  # 512 B (top 8x16 transposed vectors)
    TILE_B = 0x0007E600  # 512 B (bot 8x16 transposed vectors)

    asm.label(label)
    asm.mov32_r(0x40, "s0")               # s0 = 64 B (vstdw into TILE_A/TILE_B)
    asm.mov32_r(0x20, "s1")               # s1 = 32 B (vu0/vu1 strip load)
    asm.mov32_r(TILE_A, 13)               # g5 = TILE_A
    asm.mov32_r(TILE_B, 14)               # g6 = TILE_B
    asm.add(4, 4, 6)                      # a6 = 2 * src_row
    asm.sub_imm(2, 1, 2)                  # a2 = r_16 - 1 (lci0)
    asm.shift(5, 3, 8, logical=True)      # a8 = dst_row * 8
    asm.shift(5, 4, 9, logical=True)      # a9 = dst_row * 16
    asm.nop(3)
    asm.mov_a_to_sc(6, "s2")              # s2 = 2 * src_row
    asm.mov_a_to_sc(5, "s3")              # s3 = dst_row
    asm.nop(2)

    clbl = f"{label}_col"
    rend = f"{label}_rend"
    donl = f"{label}_done"

    # Outer loop over 16-column strips (C/16 iterations, 1 or 2)
    asm.label(clbl)
    asm.pkt(ca.enc_add(0, 4, 6, unit=0), ca.enc_add(1, 8, 7, unit=1))  # a6 = src+src_row, a7 = dst+8*dst_row
    asm.mov_d_to_r(0, 0)                  # r0 = even rows (0,2,4,6...)
    asm.mov_d_to_r(10, 1)                 # g2 = dst0_cur (rows c+0..c+7)
    asm.mov_lci0(2)                       # lci0 = r_16 - 1
    asm.nop(2)
    asm.mov_d_to_r(1, 6)                  # r1 = odd rows (1,3,5,7...) (dist a6 = 5)
    asm.mov_d_to_r(11, 7)                 # g3 = dst1_cur (rows c+8..c+15)
    asm.nop(2)

    # Hardware zero-overhead inner loop over 16x16 tiles (R/16 iterations: 1, 2, or 4!)
    asm.bkrep(rend)
    # 1. Top 8x16 -> TILE_A (20 pkts)
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s2", unit=0), ca.enc_vlddw(1, "vi1", mode="s2", unit=1))
    asm.pkt(ca.enc_vlddw(0, "vi2", mode="s2", unit=0), ca.enc_vlddw(1, "vi3", mode="s2", unit=1))
    asm.pkt(ca.enc_vlddw(0, "vi4", mode="s2", unit=0), ca.enc_vlddw(1, "vi5", mode="s2", unit=1))
    asm.pkt(ca.enc_vlddw(0, "vi6", mode="s2", unit=0), ca.enc_vlddw(1, "vi7", mode="s2", unit=1))
    asm.adds_r(13, 0, 6)                  # r6 = TILE_A (standalone: zero F8xx/rowstr conflict, dist=9!)
    asm.vtransdw(0, 1, 2, 3, 0, "vi8",  "vi9",  0)
    asm.vtransdw(0, 1, 2, 3, 2, "vi10", "vi11", 0)
    asm.vtransdw(0, 1, 2, 3, 4, "vo0",  "vo1",  0)
    asm.vtransdw(0, 1, 2, 3, 6, "vo2",  "vo3",  0)
    asm.vtransdw(4, 5, 6, 7, 0, "vi8",  "vi9",  1)
    asm.vtransdw(4, 5, 6, 7, 2, "vi10", "vi11", 1)
    asm.vtransdw(4, 5, 6, 7, 4, "vo0",  "vo1",  1)
    asm.vtransdw(4, 5, 6, 7, 6, "vo2",  "vo3",  1)
    asm.vstdw("vi8",  6, mode="s0")
    asm.vstdw("vi9",  6, mode="s0")
    asm.vstdw("vi10", 6, mode="s0")
    asm.vstdw("vi11", 6, mode="s0")
    asm.vstdw("vo0",  6, mode="s0")
    asm.vstdw("vo1",  6, mode="s0")
    asm.vstdw("vo2",  6, mode="s0")
    asm.vstdw("vo3",  6, mode="s0")       # r6 now points directly to TILE_B!
    # 2. Bot 8x16 -> TILE_B (20 pkts; overlap r2/r3/r4/r5 setup & g2/g3 += 64 into vstdw slots!)
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s2", unit=0), ca.enc_vlddw(1, "vi1", mode="s2", unit=1))
    asm.pkt(ca.enc_vlddw(0, "vi2", mode="s2", unit=0), ca.enc_vlddw(1, "vi3", mode="s2", unit=1))
    asm.pkt(ca.enc_vlddw(0, "vi4", mode="s2", unit=0), ca.enc_vlddw(1, "vi5", mode="s2", unit=1))
    asm.pkt(ca.enc_vlddw(0, "vi6", mode="s2", unit=0), ca.enc_vlddw(1, "vi7", mode="s2", unit=1))
    asm.vtransdw(0, 1, 2, 3, 0, "vi8",  "vi9",  0)
    asm.vtransdw(0, 1, 2, 3, 2, "vi10", "vi11", 0)
    asm.vtransdw(0, 1, 2, 3, 4, "vo0",  "vo1",  0)
    asm.vtransdw(0, 1, 2, 3, 6, "vo2",  "vo3",  0)
    asm.vtransdw(4, 5, 6, 7, 0, "vi8",  "vi9",  1)
    asm.vtransdw(4, 5, 6, 7, 2, "vi10", "vi11", 1)
    asm.vtransdw(4, 5, 6, 7, 4, "vo0",  "vo1",  1)
    asm.vtransdw(4, 5, 6, 7, 6, "vo2",  "vo3",  1)
    asm.pkt(ca.enc_vstdw("vi8",  6, mode="s0"), ca.enc_adds_r(10, 0, 4, force_2cell=True))   # r4 = g2
    asm.pkt(ca.enc_vstdw("vi9",  6, mode="s0"), ca.enc_adds_r(11, 0, 5, force_2cell=True))   # r5 = g3
    asm.pkt(ca.enc_vstdw("vi10", 6, mode="s0"), ca.enc_adds_r(10, 32, 10, force_2cell=True)) # g2 += 32
    asm.pkt(ca.enc_vstdw("vi11", 6, mode="s0"), ca.enc_adds_r(11, 32, 11, force_2cell=True)) # g3 += 32
    asm.pkt(ca.enc_vstdw("vo0",  6, mode="s0"), ca.enc_adds_r(13, 0, 2, force_2cell=True))   # r2 = TILE_A (dist=4!)
    asm.pkt(ca.enc_vstdw("vo1",  6, mode="s0"), ca.enc_adds_r(14, 0, 3, force_2cell=True))   # r3 = TILE_B (dist=3!)
    asm.pkt(ca.enc_vstdw("vo2",  6, mode="s0"), ca.enc_adds_r(10, 32, 10, force_2cell=True)) # g2 += 32 (dist=4!)
    asm.pkt(ca.enc_vstdw("vo3",  6, mode="s0"), ca.enc_adds_r(11, 32, 11, force_2cell=True)) # g3 += 32 (dist=4!)
    # 3. Pure-vector vu0||vu1 assembly + direct 64B store to dst (32 pkts for all 16 rows = 1024 B!)
    for j in range(8):
        asm.pkt(ca.enc_vlddw(2, "vi0", mode="s1", unit=0, vu=0), ca.enc_vlddw(3, "vi0", mode="s1", unit=1, vu=1))
        asm.pkt(ca.enc_vlddw(2, "vi4", mode="s1", unit=0, vu=0), ca.enc_vlddw(3, "vi4", mode="s1", unit=1, vu=1))
        asm.vstdw("vi0", 4, mode="s3")
        if j == 7:
            asm.label(rend)
        asm.vstdw("vi4", 5, mode="s3")
    asm.nop(2)                            # mandatory bkrep tail

    # Outer col strip advance: c_rem -= 1; src_col += 64; dst_col += 16 * dst_row
    asm.sub_imm(3, 1, 3)
    asm.add_imm(0, 64, 0)
    asm.add(1, 9, 1)
    asm.nop(2)
    asm.cmp_eq_zero(3, pr=0)
    asm.nop(2)
    asm.br(donl, cc="pr0")
    asm.nop(1)
    asm.br(clbl)
    asm.nop(2)

    asm.label(donl)
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_pack_rows(asm: ca.CevaAsm, words_per_row: int, label: str) -> None:

    """
    Leaf packer for fft64 (`words_per_row=4`) and fft128 (`words_per_row=8`):
    copies the first `words_per_row` 32-bit words of each 64-byte-strided row (16 rows)
    from `a0=src` to contiguous `a1=dst`.
    """
    assert words_per_row in (4, 8)
    asm.label(label)
    asm.mov_d_to_r(0, 0)             # r0 = src (64 B per row)
    asm.mov_d_to_r(1, 1)             # r1 = dst (packed)
    asm.mov32_d(15, 2)               # 16 rows -> lci0 = 15
    asm.nop(6)
    asm.mov_lci0(2)
    asm.nop(3)

    endl = f"{label}_end"
    asm.bkrep(endl)
    if words_per_row == 4:
        asm.ldw_short(0, 4, post_inc=True)
        asm.ldw_short(0, 5, post_inc=True)
        asm.ldw_short(0, 6, post_inc=True)
        asm.ldw_short(0, 7, post_inc=True)
        asm.nop(1)                   # silicon: LS0.ld (r0)+ -> SC.adds r0 needs dist >= 2!
        asm.adds_r(0, 48, 0)         # +16 already from 4 loads + 48 = +64 B!
        asm.stw(4, 1, post_inc=True)
        asm.stw(5, 1, post_inc=True)
        asm.stw(6, 1, post_inc=True)
        asm.label(endl)
        asm.stw(7, 1, post_inc=True)
    else:  # words_per_row == 8
        for k in range(8):
            asm.ldw_short(0, 4 + k, post_inc=True)
        asm.nop(1)                   # silicon: LS0.ld (r0)+ -> SC.adds r0 needs dist >= 2!
        asm.adds_r(0, 32, 0)         # +32 already from 8 loads + 32 = +64 B!
        for k in range(7):
            asm.stw(4 + k, 1, post_inc=True)
        asm.label(endl)
        asm.stw(11, 1, post_inc=True)
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_fourstep_fft_body(
    asm: ca.CevaAsm,
    spec: FftSpec,
    tbls: FftTableLayout,
    in_mbox_addr: int,
    out_mbox_addr: int,
    scr_mbox_addr: int,
) -> None:
    """
    Emit a top-level Four-Step FFT handler body (calls ONLY leaf subroutines, so zero
    LR spills!) reading `in`, `out`, `scratch` from the RPC mailbox (or internal scratch
    for 4-arg FFTs 128/256/512).
    """
    v1 = max(1, spec.c // 16)
    v2 = 1 if spec.pad_pass2 else max(1, spec.r // 16)
    row1_bytes = v1 * 64
    row2_bytes = v2 * 64

    def _load_ptr(mbox_addr: int, dst_a: int) -> None:
        asm.mov32_r(mbox_addr, "r4")
        asm.nop(2)
        asm.ldw(4, dst_a, post_inc=False)

    # Determine scratch buffer address for transpose
    # For pad_pass2 (fft64/128): transpose out -> SCRATCH_A (16 x 64 B = 1024 B),
    # Pass 2 col FFT SCRATCH_A -> SCRATCH_B (1024 B), pack SCRATCH_B -> out!
    # For fft256/512 (needs_scratch_arg=False): transpose out -> SCRATCH_A (1..2 KiB),
    # Pass 2 col FFT SCRATCH_A -> out!
    # For fft1024/2048 (needs_scratch_arg=True): transpose out -> caller scratch (a2),
    # Pass 2 col FFT scratch -> out!

    # ---- Step 1 & Step 2: Pass 1 R-pt column FFT (in -> out) + 2D twiddles ----
    if spec.n in (1024, 2048):
        # Fast Radix-4 (0+1, 1/1) -> Radix-4 (2+3, /2) -> [R2(4, /2) for 2048] -> fused final R2 + 2D twiddles!
        _load_ptr(in_mbox_addr, 0)
        _load_ptr(out_mbox_addr, 1)
        asm.mov32_d(tbls.bitrev[(spec.r, row1_bytes)], 2)
        asm.mov32_d(spec.r // 4, 3)
        asm.nop(4)
        asm.call_label("sub_r4_stage0_v2_nosc")
        asm.nop(2)

        _load_ptr(out_mbox_addr, 0)
        asm.mov32_d(spec.r // 16, 1)
        asm.mov32_d(tbls.r4_w16_tw, 2)
        asm.nop(4)
        asm.call_label("sub_r4_stage2_v2_div2")
        asm.nop(2)

        if spec.n == 2048:
            # Stage 4: half=16, n_groups=2, div2=True
            _load_ptr(out_mbox_addr, 0)
            asm.mov32_d(16, 1)
            asm.mov32_d(2, 2)
            asm.mov32_d(16 * row1_bytes, 3)
            asm.mov32_d(32 * row1_bytes, 4)
            asm.mov32_d(tbls.stage_tw[(16, True)], 5)
            asm.nop(4)
            asm.call_label("sub_stage_v2_div2")
            asm.nop(2)

        # Fused final Pass-1 stage (half = R/2, div2=True) + 2D twiddle multiply!
        final_half = spec.r // 2
        _load_ptr(out_mbox_addr, 0)
        asm.mov32_d(final_half, 1)
        asm.mov32_d(final_half * row1_bytes, 2)
        asm.mov32_d(tbls.stage_tw[(final_half, True)], 3)
        asm.mov32_d(tbls.tw2d[spec.n], 4)
        asm.nop(4)
        asm.call_label("sub_stage_tw2d_v2")
        asm.nop(2)
    else:
        _load_ptr(in_mbox_addr, 0)       # a0 = in
        _load_ptr(out_mbox_addr, 1)      # a1 = out
        asm.mov32_d(tbls.bitrev[(spec.r, row1_bytes)], 2)
        asm.mov32_d(spec.r // 2, 3)
        asm.nop(4)
        asm.call_label(f"sub_stage0_v{v1}")
        asm.nop(2)

        for st in range(1, spec.r.bit_length() - 1):
            half = 1 << st
            n_groups = spec.r // (2 * half)
            div2 = spec.s1[st]
            half_bytes = half * row1_bytes
            _load_ptr(out_mbox_addr, 0)
            asm.mov32_d(half, 1)
            asm.mov32_d(n_groups, 2)
            asm.mov32_d(half_bytes, 3)
            asm.mov32_d(2 * half_bytes, 4)
            asm.mov32_d(tbls.stage_tw[(half, div2)], 5)
            asm.nop(4)
            asm.call_label(f"sub_stage_v{v1}_{'div2' if div2 else 'nosc'}")
            asm.nop(2)

        # 2D inter-stage twiddle multiply W_N^(r*c) in-place on `out`
        _load_ptr(out_mbox_addr, 0)
        asm.mov32_d(tbls.tw2d[spec.n], 1)
        asm.mov32_d(spec.n // 16, 2)
        asm.nop(4)
        asm.call_label("sub_twiddle_mul")
        asm.nop(2)

    # ---- Step 3: Matrix Transpose R x C (`out` -> `scr`) ----
    _load_ptr(out_mbox_addr, 0)
    if spec.pad_pass2 or not spec.needs_scratch_arg:
        asm.mov32_d(CLEAN_FFT_SCRATCH_A, 1)
    else:
        _load_ptr(scr_mbox_addr, 1)
    if not spec.pad_pass2 and spec.r >= 16 and (spec.r % 16 == 0) and spec.c >= 16 and (spec.c % 16 == 0):
        asm.mov32_d(spec.r // 16, 2)
        asm.mov32_d(spec.c // 16, 3)
        asm.mov32_d(spec.c * 4, 4)
        asm.mov32_d(spec.r * 4, 5)
        asm.nop(4)
        asm.call_label("sub_transpose_vtrans")
    else:
        asm.mov32_d(spec.r // 4, 2)
        asm.mov32_d(spec.c // 4, 3)
        asm.mov32_d(spec.c * 4, 4)
        asm.mov32_d(64 if spec.pad_pass2 else spec.r * 4, 5)
        asm.nop(4)
        asm.call_label("sub_transpose_4x4")
    asm.nop(2)

    # ---- Step 4: Pass 2 C-pt column FFT (`scr` -> `dst2`) ----
    if spec.n in (512, 1024):
        # Fast Radix-4 (0+1, /2) -> Radix-4 (2+3, /4) -> [R2(4, /2) for 1024]!
        if not spec.needs_scratch_arg:
            asm.mov32_d(CLEAN_FFT_SCRATCH_A, 0)
        else:
            _load_ptr(scr_mbox_addr, 0)
        _load_ptr(out_mbox_addr, 1)
        asm.mov32_d(tbls.bitrev[(spec.c, row2_bytes)], 2)
        asm.mov32_d(spec.c // 4, 3)
        asm.nop(4)
        asm.call_label("sub_r4_stage0_v2_div2")
        asm.nop(2)

        _load_ptr(out_mbox_addr, 0)
        asm.mov32_d(spec.c // 16, 1)
        asm.mov32_d(tbls.r4_w16_tw, 2)
        asm.nop(4)
        asm.call_label("sub_r4_stage2_v2_div4")
        asm.nop(2)

        if spec.n == 1024:
            _load_ptr(out_mbox_addr, 0)
            asm.mov32_d(16, 1)
            asm.mov32_d(1, 2)
            asm.mov32_d(16 * row2_bytes, 3)
            asm.mov32_d(32 * row2_bytes, 4)
            asm.mov32_d(tbls.stage_tw[(16, True)], 5)
            asm.nop(4)
            asm.call_label("sub_stage_v2_div2")
            asm.nop(2)
    else:
        if spec.pad_pass2:
            asm.mov32_d(CLEAN_FFT_SCRATCH_A, 0)
            asm.mov32_d(CLEAN_FFT_SCRATCH_B, 1)
        elif not spec.needs_scratch_arg:
            asm.mov32_d(CLEAN_FFT_SCRATCH_A, 0)
            _load_ptr(out_mbox_addr, 1)
        else:
            _load_ptr(scr_mbox_addr, 0)
            _load_ptr(out_mbox_addr, 1)
        asm.mov32_d(tbls.bitrev[(spec.c, row2_bytes)], 2)
        asm.mov32_d(spec.c // 2, 3)
        asm.nop(4)
        asm.call_label(f"sub_stage0_v{v2}")
        asm.nop(2)

        for st in range(1, spec.c.bit_length() - 1):
            half = 1 << st
            n_groups = spec.c // (2 * half)
            div2 = spec.s2[st]
            half_bytes = half * row2_bytes
            if spec.pad_pass2:
                asm.mov32_d(CLEAN_FFT_SCRATCH_B, 0)
            else:
                _load_ptr(out_mbox_addr, 0)
            asm.mov32_d(half, 1)
            asm.mov32_d(n_groups, 2)
            asm.mov32_d(half_bytes, 3)
            asm.mov32_d(2 * half_bytes, 4)
            asm.mov32_d(tbls.stage_tw[(half, div2)], 5)
            asm.nop(4)
            asm.call_label(f"sub_stage_v{v2}_{'div2' if div2 else 'nosc'}")
            asm.nop(2)

    # ---- Step 5 (fft64 / fft128 only): pack 4 or 8 words per 64-B row -> `out` ----
    if spec.pad_pass2:
        asm.mov32_d(CLEAN_FFT_SCRATCH_B, 0)
        _load_ptr(out_mbox_addr, 1)
        asm.nop(4)
        asm.call_label(f"sub_pack_{spec.r}")
        asm.nop(2)
