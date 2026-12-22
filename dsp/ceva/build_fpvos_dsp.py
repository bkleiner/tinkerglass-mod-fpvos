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
import json
from pathlib import Path
import random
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
MB_MAGIC, MB_OP, MB_A0, MB_JOBS = 0x100, 0x104, 0x108, 0x11C  # a0..a4 follow each other
OP_RING_BLOCK = 1
OPS = {OP_RING_BLOCK: "op_ring_block"}

# One block of the IQ dump ring: 15,360 samples, each followed by a zero word of the antenna that is off
RING_BLOCK = 122880
RAW, IQ = 0x20000, 0x40000      # DMEM: as fetched; one antenna's samples
N0 = 32768 - 64                 # the first USB buffer has a 64-byte header
N1 = RING_BLOCK // 2 - N0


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

    # a0 = the block in the ring, a1/a2 = where its first N0 and last N1 bytes of samples go
    a.label("op_ring_block")
    load_arg(a, 0, 0)
    a.mov32_d(RAW, 1)
    a.mov32_d(RING_BLOCK, 2)
    dma(a, "dma_in")
    a.call_label("pick_ring")
    a.nop(2)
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
    code, words = a.finalize(align_bytes=32)
    return boot, dsp_container.pack_container([(1, PMEM_BASE, code)]), a, words, boot_words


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
    s.run(start_addr=ENTRY, stop_at={idle}, max_packets=500)
    assert s.read_u32(MB_MAGIC) == MAGIC and s.read_u32(MB_OP) == 0
    rnd = random.Random(1)
    src, d0, d1 = 0x732F0000 + 2 * RING_BLOCK, 0x732C0040, 0x732D0000
    iq = [rnd.getrandbits(32) for _ in range(RING_BLOCK // 8)]
    for k, w in enumerate(iq):
        s.write_u32(src + 8 * k, w)
        s.write_u32(src + 8 * k + 4, 0xDEAD0000 | k)
    for i, v in enumerate((src, d0, d1)):
        s.write_u32(MB_A0 + 4 * i, v)
    s.write_u32(MB_OP, OP_RING_BLOCK)
    p0 = s.pkt
    nxt = s._exec_packet((idle - PMEM_BASE) // 2, idle)
    s.pkt += 1
    s.run(start_addr=PMEM_BASE + 2 * nxt, stop_at={idle}, max_packets=100_000)
    assert s.read_u32(MB_OP) == 0 and s.read_u32(MB_JOBS) == 1
    got = [s.read_u32(d0 + o) for o in range(0, N0, 4)] + [s.read_u32(d1 + o) for o in range(0, N1, 4)]
    assert got == iq, "samples differ"
    assert s.read_u32(d0 + N0) == 0 and s.read_u32(d1 + N1) == 0 and s.read_u32(d0 - 4) == 0
    print(f"ring block: {s.pkt - p0} packets without the DMA")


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
