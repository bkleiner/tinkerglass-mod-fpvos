#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
ceva_sim.py — Clean-room timing-checked CEVA-XC simulator & pipeline hazard
verifier for DJI Sparrow2's Radio DSP.

Executes execution-order 16-bit instruction halfwords emitted by `ceva_asm.py`
(`CevaAsm`), enforcing device-measured non-interlocked pipeline latencies, scalar
`modg` store-saturation rules, `SQ.bkrep` hardware-loop silicon rules, and 16-wide
dual-unit vector/SIMD semantics (`LS0`/`LS1`, `VB`, `VA`).

Usage:
  python sparrow2_sdk/tools/ceva_sim.py selftest
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import struct
import sys
from typing import Callable

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))
import ceva_asm as asm_mod

M32 = 0xFFFFFFFF


class SimError(RuntimeError):
    """Raised on illegal instruction, unsupported encoding, or silicon rule violation."""


class TimingHazard(SimError):
    """Raised when an instruction reads a register before its pipeline latency has elapsed."""


def _s32(v: int) -> int:
    v &= M32
    return v - 0x100000000 if (v & 0x80000000) else v


def _s16(v: int) -> int:
    v &= 0xFFFF
    return v - 0x10000 if (v & 0x8000) else v


def _s8(v: int) -> int:
    v &= 0xFF
    return v - 0x100 if (v & 0x80) else v


@dataclass
class WriteInfo:
    pkt: int
    pc: int
    kind: str


@dataclass
class LoopFrame:
    start_idx: int
    end_idx: int
    remaining: int  # remaining extra iterations after current pass
    tail_idx: int


@dataclass
class HazardRecord:
    pkt: int
    pc: int
    reg: str
    consumer: str
    producer: str
    producer_pc: int
    actual_dist: int
    required_dist: int

    def __str__(self) -> str:
        extra = " [hardware returns 0!]" if self.producer == "vb_alu" and self.consumer == "vb" else ""
        return (
            f"PC={self.pc:#010x} (pkt {self.pkt}): {self.consumer} reads {self.reg} "
            f"{self.actual_dist} pkt(s) after {self.producer} @ {self.producer_pc:#010x} "
            f"(need >= {self.required_dist}){extra}"
        )


def required_distance(producer: str, consumer: str, strict: bool = True) -> int:
    """
    Device-measured packet distance from `producer` to `consumer` (1 = immediately next packet).
    `strict=True` enforces safe rules; `strict=False` enforces observed minimums.
    """
    # Sequencer reads `aN` 3 packets earlier than normal units for `SQ.mov aN,lci0`!
    if consumer == "sq_lci0":
        return required_distance(producer, "generic", strict=strict) + 3
    if producer == "sq_mov_lci0" and consumer == "sq_bkrep":
        return 4
    if producer == "sq_modlci" and consumer == "sq_bkrep":
        return 3

    # Vector paths
    if producer == "vb_alu":
        if consumer == "vstdw":
            return 1
        if consumer == "vb_vswasw":
            # Hardware-verified on Goggles 3 silicon (2026-12-19): VB.vaddsub16 / VB.vshiftw ->
            # VB.vswasw{8op,pm} requires 4 cycles (dist=3 drops FFT1024 SFDR from 67.8 dB to 3.9 dB!).
            return 4
        return 3
    if producer == "vb_vswasw":
        # Hardware-verified: VB.vswasw{8op,pm} has 1 cycle longer writeback latency to
        # LS0.vstdw than VB.vaddsub16 (dist=1 reads the stale pre-vswasw register!).
        if consumer == "vstdw":
            return 3 if strict else 2
        return 3
    if producer == "vb_vxor":
        if consumer == "vstdw":
            return 1
        return 2
    if producer == "va_add":
        return 1 if consumer == "vstdw" else 5
    if producer == "vlddw":
        return 1
    if producer == "va":
        if consumer == "vstdw":
            return 4 if strict else 3
        return 5 if strict else 4
    if producer == "cpm_in":
        return 7 if strict else 6
    if producer == "vb_vmovi":
        return 3
    if producer == "vb_vmova_vc":
        return 2

    # Scalar paths
    if producer == "post_inc":
        if consumer == "sc_adds":
            return 2
        return 1
    if producer == "m_add":
        if consumer == "ls0_st_val":
            return 1
        if consumer == "sc_mov_ar":
            return 4
        return 5
    if producer in ("m_alu", "s_alu"):
        return 5
    if producer == "s_and":
        if consumer == "sc_mov_ar":
            return 3
        return 5
    if producer == "s_mov_imm":
        return 4
    if producer == "ls0_ld":
        return 5 if strict else 4
    if producer == "sc_mov_imm":
        return 3
    if producer == "sc_adds":
        if consumer == "ls0_addr":
            return 2
        return 3
    if producer in ("sc_mov_ar", "sc_mov_rr"):
        if consumer in ("sc_cmpzs", "sc_adds", "sc_mov_rr"):
            return 2
        return 3 if strict else 2
    if producer == "sc_cmpzs":
        return 2 if strict else 1
    if producer == "cmp_eq":
        return 2
    return 1


class CevaSim:
    """
    Instruction-level timing-checked simulator for Sparrow2 CEVA-XC code.
    Operates directly on execution-order 16-bit halfwords (`words`).
    """

    def __init__(
        self,
        words: list[int],
        base_addr: int = 0x00000000,
        dmem: dict[int, int] | None = None,
        strict_timing: bool = True,
        collect_hazards: bool = False,
        allow_loop_tail: bool = False,
        check_vps0: bool = True,
        call_hooks: dict[int, Callable[["CevaSim"], None]] | None = None,
        cpm_regs: dict[int, int] | None = None,
    ) -> None:
        self.words = list(words)
        self.base_addr = base_addr
        self.strict_timing = strict_timing
        self.collect_hazards = collect_hazards
        self.allow_loop_tail = allow_loop_tail
        self.check_vps0 = check_vps0
        self.call_hooks: dict[int, Callable[["CevaSim"], None]] = dict(call_hooks or {})
        self.cpm: dict[int, int] = dict(cpm_regs or {})

        # Byte-addressed sparse memory (word-aligned helpers below)
        self.mem: dict[int, int] = {}
        if dmem:
            for addr, val in dmem.items():
                self.write_u32(addr, val)

        # Architectural state (matches hardware reset state)
        self.sc: list[int] = [0] * 32
        self.a: list[int] = [0] * 16
        self.a_unsigned: list[bool] = [False] * 16
        self.preds: dict[str, bool] = {
            **{f"pr{i}": False for i in range(4)},
            **{f"prs{i}": False for i in range(4)},
            **{f"prg{i}": False for i in range(3)},
        }
        self.lci0: int = 0
        self.modg: int = 0  # 0 at reset -> store saturation ON! 0x1B -> OFF
        self.vux: int = 0
        self.stride0: int = 0
        self.stride1: int = 0
        self.vlbf: dict[str, int] = {
            "vps0": 0,
            "vmsn0": 0,
            "vsatmod": 0,
            "vrndx": 0,
            "vrndv": 0,
        }
        # 16 vector registers (vi0..vi11, vo0..vo3), each 16 x u32 (unit 0 = 0..7, unit 1 = 8..15)
        self.vreg: list[list[int]] = [[0] * 16 for _ in range(16)]
        self.vc: list[int] = [0] * 4
        self.imask: int = 0
        self.ipendt: int = 0
        self.irq_enabled: bool = False

        # Pipeline write scoreboard: reg_key -> WriteInfo
        self._writes: dict[str, WriteInfo] = {}
        self.hazards: list[HazardRecord] = []
        self.pkt: int = 0
        self.halted: bool = False
        self._loops: list[LoopFrame] = []
        self._ret_stack: list[int] = []

    # ---- Memory helpers ----
    def read_u8(self, addr: int) -> int:
        return self.mem.get(addr & M32, 0)

    def write_u8(self, addr: int, val: int) -> None:
        self.mem[addr & M32] = val & 0xFF

    def read_u32(self, addr: int) -> int:
        a = addr & M32
        return (
            self.read_u8(a)
            | (self.read_u8(a + 1) << 8)
            | (self.read_u8(a + 2) << 16)
            | (self.read_u8(a + 3) << 24)
        )

    def write_u32(self, addr: int, val: int) -> None:
        a = addr & M32
        v = val & M32
        self.write_u8(a, v & 0xFF)
        self.write_u8(a + 1, (v >> 8) & 0xFF)
        self.write_u8(a + 2, (v >> 16) & 0xFF)
        self.write_u8(a + 3, (v >> 24) & 0xFF)

    def load_bytes(self, addr: int, data: bytes) -> None:
        a = addr & M32
        for k, b in enumerate(data):
            self.mem[(a + k) & M32] = b

    def dump_bytes(self, addr: int, length: int) -> bytes:
        a = addr & M32
        return bytes(self.mem.get((a + k) & M32, 0) for k in range(length))

    # ---- Scoreboard helpers ----
    def _record_write(self, reg: str, pc: int, kind: str) -> None:
        self._writes[reg] = WriteInfo(pkt=self.pkt, pc=pc, kind=kind)

    def _check_read(self, reg: str, pc: int, consumer: str) -> None:
        info = self._writes.get(reg)
        if info is None:
            return
        dist = self.pkt - info.pkt
        req = required_distance(info.kind, consumer, strict=self.strict_timing)
        if dist < req:
            rec = HazardRecord(
                pkt=self.pkt,
                pc=pc,
                reg=reg,
                consumer=consumer,
                producer=info.kind,
                producer_pc=info.pc,
                actual_dist=dist,
                required_dist=req,
            )
            self.hazards.append(rec)
            if not self.collect_hazards:
                raise TimingHazard(str(rec))

    def _store_acc_word(self, areg: int, addr: int) -> None:
        val = self.a[areg] & M32
        # Model hardware post-reset scalar store saturation when modg != 0x1B:
        # positive unsigned 32-bit values with bit31=1 clamp to 0x7FFFFFFF!
        if self.modg != 0x001B and self.a_unsigned[areg] and (val & 0x80000000):
            val = 0x7FFFFFFF
        self.write_u32(addr, val)

    def _eval_br_pred(self, pred_code: int, pc: int) -> bool:
        if pred_code == 0x1F:
            return True
        name = asm_mod.BR_PRED_NAMES.get(pred_code)
        if name is None:
            raise SimError(f"Unsupported branch predicate {pred_code:#x} at PC={pc:#x}")
        self._check_read(name, pc, "branch")
        return self.preds[name]

    def _eval_sc_pred(self, pred_id: int, pc: int) -> bool:
        name = asm_mod.SC_PRED_NAMES.get(pred_id)
        if name is None:
            raise SimError(f"Unsupported SC predicate {pred_id} at PC={pc:#x}")
        self._check_read(name, pc, "st_pred")
        return self.preds[name]

    def _pc_to_idx(self, addr: int) -> int:
        off = addr - self.base_addr
        if off < 0 or (off & 1) or (off // 2) >= len(self.words):
            raise SimError(f"Branch target {addr:#010x} outside code range [{self.base_addr:#x}..{self.base_addr + len(self.words)*2:#x})")
        return off // 2

    def _check_branch_not_leaving_loop(self, target_idx: int, pc: int) -> None:
        for lf in self._loops:
            if not (lf.start_idx <= target_idx <= lf.end_idx):
                raise SimError(f"Branch at PC={pc:#x} exits active SQ.bkrep loop (untested on silicon)")

    # ---- Execution engine ----
    def run(
        self,
        start_addr: int | None = None,
        max_packets: int = 100_000,
        stop_at: set[int] | None = None,
    ) -> int:
        """
        Execute starting at `start_addr` (default `base_addr`) until `halt`, `BR .`,
        end-of-code, `stop_at` PC, or `max_packets`. Returns total executed packets.
        """
        idx = 0 if start_addr is None else self._pc_to_idx(start_addr)
        n = len(self.words)
        stops = stop_at or set()

        while idx < n and self.pkt < max_packets:
            pc = self.base_addr + idx * 2
            if pc in stops:
                break

            next_idx = self._exec_packet(idx, pc)
            self.pkt += 1

            if self.halted:
                break

            # Hardware loop-back check (innermost active loop at its last instruction)
            if self._loops and idx == self._loops[-1].end_idx:
                lf = self._loops[-1]
                # Execute the two tail packets immediately after the loop end on EVERY pass!
                t_idx = lf.tail_idx
                for slot in range(2):
                    if t_idx >= n:
                        raise SimError(f"SQ.bkrep tail slot {slot} past end of program")
                    if not self.allow_loop_tail and self.words[t_idx] != 0x3CA0:
                        raise SimError(
                            f"SQ.bkrep tail violation at PC={self.base_addr + t_idx*2:#x}: "
                            f"expected NOP (0x3CA0), got {self.words[t_idx]:#06x}"
                        )
                    t_idx = self._exec_packet(t_idx, self.base_addr + t_idx * 2)
                    self.pkt += 1
                if lf.remaining > 0:
                    lf.remaining -= 1
                    idx = lf.start_idx
                else:
                    self._loops.pop()
                    idx = t_idx
                continue

            idx = next_idx

        if self.pkt >= max_packets and not self.halted and (self.base_addr + idx * 2) not in stops:
            raise SimError(f"Simulation exceeded max_packets={max_packets} at PC={self.base_addr + idx * 2:#x}")
        return self.pkt

    def _unpack_vliw_packet(self, i: int, pkt_len: int) -> list[list[int]]:
        """
        Split a multi-issue VLIW packet at `words[i : i + pkt_len]` into a list of
        standalone sub-op word lists so each can be executed via `_exec_one` with
        simultaneous read-before-write semantics.
        """
        pkt = self.words[i : i + pkt_len]
        pos = 0
        has_hdr = (pkt[0] & 0xFF00) == 0x3D00
        if has_hdr:
            n16 = ((pkt[0] >> 3) & 7) + 1
            n32 = pkt[0] & 7
            pos = 1
            end32 = 1 + 2 * n32
        else:
            # Find where 32-bit slots end
            end32 = len(pkt)
            if end32 >= 1 and (pkt[-1] & 0x8000) == 0 and (end32 % 2) == 1:
                end32 -= 1

        pfx: list[int] | None = None
        if pos + 2 <= end32 and (pkt[pos] & 0xFF00) == 0xF800:
            pfx = [pkt[pos], pkt[pos + 1]]
            pos += 2

        mains: list[list[int]] = []
        while pos + 2 <= end32:
            mains.append([pkt[pos] & 0xBFFF, pkt[pos + 1]])
            pos += 2
        tails = list(pkt[pos:])

        ops: list[list[int]] = []
        used_pfx = False
        used_tail = False
        ext_tail = tails[0] if (len(tails) == 1 and (tails[0] & 0xF800) == 0x3800) else None
        for m in mains:
            op0, op1 = m[0], m[1]
            # 64-bit F8xx-prefixed ops
            if pfx is not None and not used_pfx and (
                (op0 == 0xBFF3 and (op1 & 0xFE00) == 0x5200)
                or (op0 == 0xBFED and (op1 & 0xE008) == 0x6008)
                or (op0 & 0xFFFE) in (0xB3B4, 0x8DEC)
                or (op0 & 0xFF80) == 0x9A80
                or (op0 & 0xFF00) == 0x9B00
            ):
                ops.append(pfx + [op0, op1])
                used_pfx = True
                continue
            # 3-word ops consuming a single (or shared 38Ex) 38xx/3Exx tail
            if ext_tail is not None:
                is_38 = (ext_tail & 0xFC00) == 0x3800
                is_3e = (ext_tail & 0xFFFC) == 0x3E00
                if is_38 and op0 == 0xBFF2 and (op1 & 0xF000) == 0xD000 and (ext_tail & 0xFFF0) == 0x38E0:
                    ops.append([op0 | 0x4000, op1, ext_tail])
                    used_tail = True
                    continue
                if is_38 and (op0 & 0xFFF8) == 0x96A8 and (ext_tail & 0xFFF0) == 0x38E0:
                    ops.append([op0 | 0x4000, op1, 0x38E0])
                    used_tail = True
                    continue
                if not used_tail and is_38 and (
                    (op0 in (0xBFE4, 0xBFE5, 0xBFE6) and ext_tail == 0x3808)
                    or ((op0 & 0xDFC0) == 0x8740 and (op1 & 0x7FC7) == 0x4000)
                ):
                    ops.append([op0 | 0x4000, op1, ext_tail])
                    used_tail = True
                    continue
                if not used_tail and is_3e and (op0 & 0xFFFE) == 0x87C0 and (op1 & 0x7E07) == 0x4000:
                    ops.append([op0 | 0x4000, op1, ext_tail])
                    used_tail = True
                    continue
            ops.append([op0, op1])

        if not used_tail:
            for t in tails:
                ops.append([t])
        return ops

    def _exec_packet(self, i: int, pc: int) -> int:
        """Execute a single-issue or multi-issue VLIW packet at `words[i]`."""
        pkt_len = asm_mod.packet_word_len(self.words, i)
        # Fast path: single standalone instruction (no 0x3Dxx header and single op)
        v = self.words[i]
        if (v & 0xFF00) != 0x3D00:
            # Check if single standalone op (most common fast path)
            if pkt_len <= 2:
                return self._exec_one(i, pc)
            if pkt_len == 3 and (self.words[i + 2] & 0xF800) == 0x3800:
                return self._exec_one(i, pc)
            if pkt_len == 4 and (v & 0xFF00) == 0xF800:
                return self._exec_one(i, pc)

        sub_ops = self._unpack_vliw_packet(i, pkt_len)
        if len(sub_ops) == 1:
            saved_words = self.words
            self.words = sub_ops[0]
            try:
                res = self._exec_one(0, pc)
            finally:
                self.words = saved_words
            return i + pkt_len if res == len(sub_ops[0]) else res

        # Hardware-verified Goggles 3 silicon VLIW bundle restrictions (2026-12-19):
        # 1) VB dual-output/vector op bundled with LS1.ld2dw corrupts results on silicon.
        # 2) 3-way VB (vaddsub16/vswasw) || M0 || M1 corrupts results on silicon.
        has_ls1_ld2dw = any(len(w) == 2 and (w[0] & 0xBFFF) == 0xA720 for w in sub_ops)
        has_vb_op = any(
            (len(w) == 4 and (w[2] & 0xBF00) == 0xBF00)
            or (len(w) in (2, 3) and (w[0] & 0xBF00) == 0xBF00)
            for w in sub_ops
        )
        has_vb_dual = any(
            (len(w) == 3 and (w[0] & 0xBFFF) == 0xBFF2 and (w[1] & 0xF000) == 0xD000)
            or (len(w) == 4 and (w[2] & 0xBFFF) == 0xBFF3 and (w[3] & 0xFE00) == 0x5200)
            for w in sub_ops
        )
        if has_ls1_ld2dw and has_vb_op:
            raise SimError(
                f"Silicon-unsafe VLIW bundle at PC={pc:#x}: VB || LS1.ld2dw corrupts output on Goggles 3 hardware"
            )
        if has_vb_dual and len(sub_ops) >= 3:
            n_m = sum(1 for w in sub_ops if len(w) == 2 and (w[0] & 0x9F00) == 0x8000)
            if n_m >= 2:
                raise SimError(
                    f"Silicon-unsafe 3-way VLIW bundle at PC={pc:#x}: VB dual-output || M0 || M1 corrupts output on hardware"
                )

        # Simultaneous read-before-write execution across all sibling slots in the packet!
        snap_a = list(self.a)
        snap_au = list(self.a_unsigned)
        snap_sc = list(self.sc)
        snap_vreg = [list(r) for r in self.vreg]
        snap_vc = list(self.vc)
        snap_preds = dict(self.preds)
        snap_lw = dict(self._writes)
        saved_words = self.words

        delta_a: dict[int, tuple[int, bool]] = {}
        delta_sc: dict[int, int] = {}
        delta_vreg_u0: dict[int, list[int]] = {}
        delta_vreg_u1: dict[int, list[int]] = {}
        delta_vreg_mask: dict[int, int] = {}
        delta_vc: dict[int, int] = {}
        delta_preds: dict[str, bool] = {}
        delta_lw: dict[str, WriteInfo] = {}
        branch_target: int | None = None

        try:
            for op_w in sub_ops:
                self.a = list(snap_a)
                self.a_unsigned = list(snap_au)
                self.sc = list(snap_sc)
                self.vreg = [list(r) for r in snap_vreg]
                self.vc = list(snap_vc)
                self.preds = dict(snap_preds)
                self._writes = dict(snap_lw)
                self._last_vu_mask: dict[int, int] = {}
                self.words = op_w
                res = self._exec_one(0, pc)
                if res != len(op_w):
                    branch_target = res

                # Collect modified registers and new write timestamps
                for k, wi in self._writes.items():
                    if wi is not snap_lw.get(k):
                        if k in delta_lw:
                            # Allow disjoint vu0 (mask 1) || vu1 (mask 2) loads into the same vreg!
                            if k.startswith("v") and k[1:].isdigit():
                                vr = int(k[1:])
                                cm = self._last_vu_mask.get(vr, 3)
                                pm = delta_vreg_mask.get(vr, 3)
                                if (cm & pm) == 0:
                                    delta_vreg_mask[vr] = pm | cm
                                    delta_lw[k] = wi
                                    continue
                            raise SimError(f"VLIW write-after-write conflict on {k} at PC={pc:#x}")
                        if k.startswith("v") and k[1:].isdigit():
                            vr = int(k[1:])
                            delta_vreg_mask[vr] = self._last_vu_mask.get(vr, 3)
                        delta_lw[k] = wi
                for r in range(16):
                    if self.a[r] != snap_a[r] or self.a_unsigned[r] != snap_au[r]:
                        delta_a[r] = (self.a[r], self.a_unsigned[r])
                for r in range(32):
                    if self.sc[r] != snap_sc[r]:
                        delta_sc[r] = self.sc[r]
                for r in range(16):
                    cm = self._last_vu_mask.get(r)
                    if cm == 1:
                        delta_vreg_u0[r] = self.vreg[r][:8]
                    elif cm == 2:
                        delta_vreg_u1[r] = self.vreg[r][8:]
                    elif self.vreg[r] != snap_vreg[r]:
                        delta_vreg_u0[r] = self.vreg[r][:8]
                        delta_vreg_u1[r] = self.vreg[r][8:]
                for r in range(4):
                    if self.vc[r] != snap_vc[r]:
                        delta_vc[r] = self.vc[r]
                for k, pv in self.preds.items():
                    if pv != snap_preds[k]:
                        delta_preds[k] = pv
        finally:
            self.words = saved_words
            self._last_vu_mask = {}

        # Commit atomic post-packet state
        self.a = snap_a
        self.a_unsigned = snap_au
        self.sc = snap_sc
        self.vreg = snap_vreg
        self.vc = snap_vc
        self.preds = snap_preds
        self._writes = snap_lw
        for r, (val, uflag) in delta_a.items():
            self.a[r] = val
            self.a_unsigned[r] = uflag
        for r, val in delta_sc.items():
            self.sc[r] = val
        for r, half in delta_vreg_u0.items():
            self.vreg[r][:8] = half
        for r, half in delta_vreg_u1.items():
            self.vreg[r][8:] = half
        for r, val in delta_vc.items():
            self.vc[r] = val
        for k, pv in delta_preds.items():
            self.preds[k] = pv
        for k, wi in delta_lw.items():
            self._writes[k] = wi

        return branch_target if branch_target is not None else (i + pkt_len)

    def _exec_one(self, i: int, pc: int) -> int:
        words = self.words
        n = len(words)
        rest = n - i
        v = words[i]

        # ---- 64-bit extended (`f8XX YYYY | op0 op1`) ----
        if (v & 0xFF00) == 0xF800 and rest >= 4 and (words[i + 2] & 0xFF00) != 0xF800:
            e0, e1, op0, op1 = words[i], words[i + 1], words[i + 2], words[i + 3]
            ext24 = ((e0 & 0xFF) << 16) | e1

            # SC.mov #imm32, REG
            if (op0 & 0xBFFE) == 0xB3B4:
                val = ((ext24 << 12) | ((op0 & 1) << 11) | (op1 >> 5)) & M32
                reg = op1 & 0x1F
                self.sc[reg] = val
                self._record_write(f"sc{reg}", pc, "sc_mov_imm")
                return i + 4

            # S.mov[{u}] #imm32, aN
            if (op0 & 0xBFFE) == 0x8DEC:
                val = ((ext24 << 11) | ((op0 & 1) << 10) | (((op1 >> 14) & 3) << 8) | (op1 & 0xFF)) & M32
                areg = (op1 >> 8) & 0xF
                self.a[areg] = val
                self.a_unsigned[areg] = bool(op1 & 0x2000)
                self._record_write(f"a{areg}", pc, "s_mov_imm")
                return i + 4

            # SQ.br32 / SQ.call32 (PC-relative)
            if (op0 & 0xBF80) == 0x9A80:
                lo14 = ((op0 & 0x1F) << 9) | ((op1 >> 7) & 0x1FF)
                full = (ext24 << 14) | lo14
                if ext24 & 0x800000:
                    full -= 1 << 38
                tgt = (pc + full * 2) & M32
                sub = (op0 >> 5) & 3
                cc = op1 & 0x1F
                if self._eval_br_pred(cc, pc):
                    if sub == 3:
                        if tgt in self.call_hooks:
                            self.call_hooks[tgt](self)
                            return i + 4
                        self._ret_stack.append(i + 4)
                        return self._pc_to_idx(tgt)
                    if sub == 1:
                        if tgt == pc:
                            self.halted = True
                            return i + 4
                        tidx = self._pc_to_idx(tgt)
                        self._check_branch_not_leaving_loop(tidx, pc)
                        return tidx
                return i + 4

            # SQ.br_abs / SQ.call_abs
            if (op0 & 0xBF00) == 0x9B00:
                addr = ((ext24 << 15) | ((op0 & 0x1F) << 10) | ((op1 >> 7) << 1)) & M32
                sub = (op0 >> 5) & 3
                cc = op1 & 0x1F
                if self._eval_br_pred(cc, pc):
                    if sub == 3:
                        if addr in self.call_hooks:
                            self.call_hooks[addr](self)
                            return i + 4
                        self._ret_stack.append(i + 4)
                        return self._pc_to_idx(addr)
                    if sub in (0, 1):
                        if addr == pc:
                            self.halted = True
                            return i + 4
                        tidx = self._pc_to_idx(addr)
                        self._check_branch_not_leaving_loop(tidx, pc)
                        return tidx
                return i + 4

            # VB.vswasw{8op,pm} va, vb, vd0, vd1
            if (op0 & 0xBFFF) == 0xBFF3 and (op1 & 0xFE00) == 0x5200 and (e1 & 0x3FFF) == 0x3800:
                vd1 = (e0 >> 2) & 0xF
                vd0 = ((e0 & 3) << 2) | ((e1 >> 14) & 3)
                va = (op1 >> 5) & 0xF
                vb = (op1 >> 1) & 0xF
                self._check_read(f"v{va}", pc, "vb_vswasw")
                self._check_read(f"v{vb}", pc, "vb_vswasw")
                av, bv = self.vreg[va], self.vreg[vb]
                out0, out1 = [0] * 16, [0] * 16
                for j in range(16):
                    ar, ai = av[j] & 0xFFFF, (av[j] >> 16) & 0xFFFF
                    br, bi = bv[j] & 0xFFFF, (bv[j] >> 16) & 0xFFFF
                    # vd0 = (ar + bi, ai - br) = a - j*b; vd1 = (ar - bi, ai + br) = a + j*b
                    out0[j] = (((ai - br) & 0xFFFF) << 16) | ((ar + bi) & 0xFFFF)
                    out1[j] = (((ai + br) & 0xFFFF) << 16) | ((ar - bi) & 0xFFFF)
                self.vreg[vd0] = out0
                self.vreg[vd1] = out1
                self._record_write(f"v{vd0}", pc, "vb_vswasw")
                self._record_write(f"v{vd1}", pc, "vb_vswasw")
                return i + 4

            # VB.vtransdw{4dw,2op} s0,s1,s2,s3,#col,d0[off],d1[off]
            if (op0 & 0xBFFF) == 0xBFED and (op1 & 0xE008) == 0x6008:
                d1 = ((e0 & 3) << 2) | ((e1 >> 14) & 3)
                s3 = (e1 >> 11) & 7
                s2 = (e1 >> 4) & 7
                s1 = e1 & 7
                d0 = (op1 >> 9) & 0xF
                s0 = (op1 >> 5) & 0xF
                col = (((op1 >> 4) & 1) << 2) | (op1 & 3)
                off = 4 if (op1 & 4) else 0
                for sr in (s0, s1, s2, s3):
                    self._check_read(f"v{sr}", pc, "vb")
                srcs = [self.vreg[s0], self.vreg[s1], self.vreg[s2], self.vreg[s3]]
                out0 = list(self.vreg[d0])
                out1 = list(self.vreg[d1])
                for u_base in (0, 8):
                    for r in range(4):
                        out0[u_base + off + r] = srcs[r][u_base + col]
                        out1[u_base + off + r] = srcs[r][u_base + col + 1]
                self.vreg[d0] = out0
                self.vreg[d1] = out1
                self._record_write(f"v{d0}", pc, "vb_alu")
                self._record_write(f"v{d1}", pc, "vb_alu")
                return i + 4

        # ---- 3-cell instructions ----
        if rest >= 3:
            w1, w2 = words[i + 1], words[i + 2]

            # VB.vaddsub16{8op} va, vb, vd_sum, vd_dif
            if v == 0xFFF2 and (w1 & 0xF000) == 0xD000 and (w2 & 0xFFF0) == 0x38E0:
                va, vb, ds, dd = (w1 >> 8) & 0xF, (w1 >> 4) & 0xF, w1 & 0xF, w2 & 0xF
                self._check_read(f"v{va}", pc, "vb")
                self._check_read(f"v{vb}", pc, "vb")
                av, bv = self.vreg[va], self.vreg[vb]
                os_, od_ = [0] * 16, [0] * 16
                for j in range(16):
                    x, y = av[j], bv[j]
                    os_[j] = ((((x >> 16) + (y >> 16)) & 0xFFFF) << 16) | (((x & 0xFFFF) + (y & 0xFFFF)) & 0xFFFF)
                    od_[j] = ((((x >> 16) - (y >> 16)) & 0xFFFF) << 16) | (((x & 0xFFFF) - (y & 0xFFFF)) & 0xFFFF)
                self.vreg[ds] = os_
                self.vreg[dd] = od_
                self._record_write(f"v{ds}", pc, "vb_alu")
                self._record_write(f"v{dd}", pc, "vb_alu")
                return i + 3

            # LS0/LS1.vlddw{8dw} (rP)+#imm, viK[0]
            if (v & 0xDFC0) == 0xC740 and (w1 & 0x7FC7) == 0x4000 and (w2 & 0xFC00) == 0x3800:
                vk = (((v >> 3) & 3) << 2) | ((v & 1) << 1) | ((w1 >> 15) & 1)
                ptr = (w1 >> 3) & 7
                hi10 = w2 & 0x3FF
                if hi10 & 0x200:
                    hi10 -= 0x400
                imm = ((hi10 << 2) | ((v >> 1) & 3)) * 16
                self._exec_vlddw(vk, ptr, 0, pc, imm_inc=imm)
                return i + 3

            # VA.vmpyxp{8op[,conj]} viA, viB, viD
            if (v & 0xFFF8) == 0xD6A8 and w2 == 0x38E0 and (w1 & 0x00E0) == 0x0000:
                va = ((v & 7) << 1) | ((w1 >> 15) & 1)
                vb = (w1 >> 8) & 0xF
                vd = w1 & 0xF
                is_conj = bool(w1 & 0x0010)
                self._check_read(f"v{va}", pc, "va")
                self._check_read(f"v{vb}", pc, "va")
                vps0 = self.vlbf["vps0"]
                shift = asm_mod.VPS0_SHIFT_TABLE.get(vps0)
                if shift is None:
                    if self.check_vps0:
                        raise SimError(f"VA.vmpyxp{{8op}} at PC={pc:#x} with vps0={vps0} zeroes all outputs on silicon!")
                    self.vreg[vd] = [0] * 16
                else:
                    res = [0] * 16
                    for j in range(16):
                        wa, wb = self.vreg[va][j], self.vreg[vb][j]
                        ra, ia = _s16(wa), _s16(wa >> 16)
                        rb, ib = _s16(wb), _s16(wb >> 16)
                        if is_conj:
                            re = (ra * rb + ia * ib) >> shift
                            im = (ia * rb - ra * ib) >> shift
                        else:
                            re = (ra * rb - ia * ib) >> shift
                            im = (ra * ib + ia * rb) >> shift
                        res[j] = ((im & 0xFFFF) << 16) | (re & 0xFFFF)
                    self.vreg[vd] = res
                self._record_write(f"v{vd}", pc, "va")
                return i + 3

            # VB ALU with B >= 8 (`FFE4`/`FFE5`/`FFE6` + `3808`)
            if v in (0xFFE4, 0xFFE5, 0xFFE6) and (w1 & 0x001C) == 0x001C and w2 == 0x3808:
                name = asm_mod.VB_ALU_NAMES.get((v & 0xBFFF, w1 & 0xC000))
                if name:
                    va = (w1 >> 5) & 0xF
                    vb = (w1 & 3) | (((w1 >> 13) & 1) << 2) | 8
                    vd = (w1 >> 9) & 0xF
                    self._exec_vb_alu(name, va, vb, vd, pc)
                    return i + 3

            # 3-cell LS0.vstdw{8dw}
            if (v & 0xFFFE) == 0xC7C0 and (w1 & 0x7E07) == 0x4000 and (w2 & 0xFFFC) == 0x3E00:
                ptr = (w1 >> 3) & 7
                mb = w1 & 0x1C0
                if v == 0xC7C1 and (w1 & 0x8000):
                    vk = 12 + (w2 & 3)
                else:
                    vk = ((v & 1) << 3) | (((w1 >> 15) & 1) << 2) | (w2 & 3)
                self._exec_vstdw(vk, ptr, mb, pc)
                return i + 3

        # ---- 1-cell instructions ----
        if v == 0x3CA0:
            return i + 1
        if v == 0x3007:
            self.halted = True
            return i + 1
        if v == 0x3C1F:
            if not self._ret_stack:
                self.halted = True
                return i + 1
            return self._ret_stack.pop()
        if v == 0x3C84:
            self.lci0 = ((self.lci0 << 1) + 1) & 0xFFFF
            self._record_write("lci0", pc, "sq_modlci")
            return i + 1
        if v == 0x5C90 or v == 0x5C10:
            return i + 1

        # 1-cell LS0.st{dw} aY,(rP)[+]
        if (v & 0xFE80) == 0x4800:
            dreg = ((v >> 8) & 1) << 3 | (v & 7)
            preg = (v >> 3) & 7
            self._check_read(f"a{dreg}", pc, "ls0_st_val")
            self._check_read(f"sc{preg}", pc, "ls0_addr")
            self._store_acc_word(dreg, self.sc[preg])
            if v & 0x40:
                self.sc[preg] = (self.sc[preg] + 4) & M32
                self._record_write(f"sc{preg}", pc, "post_inc")
            return i + 1

        # 1-cell LS0.ld{dw} (rP)[+],aD (signed)
        if (v & 0xFE80) == 0x4200:
            dreg = ((v >> 8) & 1) << 3 | (v & 7)
            preg = (v >> 3) & 7
            self._check_read(f"sc{preg}", pc, "ls0_addr")
            self.a[dreg] = self.read_u32(self.sc[preg])
            self.a_unsigned[dreg] = False
            self._record_write(f"a{dreg}", pc, "ls0_ld")
            if v & 0x40:
                self.sc[preg] = (self.sc[preg] + 4) & M32
                self._record_write(f"sc{preg}", pc, "post_inc")
            return i + 1

        # 1-cell LS0.st{dw} rY/gY,(rP)[+]
        if (v & 0xFE80) == 0x5E00:
            is_g = bool(v & 0x0100)
            src = (8 if is_g else 0) + (v & 7)
            preg = (v >> 3) & 7
            self._check_read(f"sc{src}", pc, "ls0_st_val")
            self._check_read(f"sc{preg}", pc, "ls0_addr")
            self.write_u32(self.sc[preg], self.sc[src])
            if v & 0x40:
                self.sc[preg] = (self.sc[preg] + 4) & M32
                self._record_write(f"sc{preg}", pc, "post_inc")
            return i + 1

        # 1-cell SC.mov r/g -> r/g
        if (v & 0xFF00) == 0x0E00:
            src = v & 0xF
            dst = (v >> 4) & 0xF
            self._check_read(f"sc{src}", pc, "sc_mov_rr")
            self.sc[dst] = self.sc[src]
            self._record_write(f"sc{dst}", pc, "sc_mov_rr")
            return i + 1

        # 1-cell SC.mov a -> r/g
        if (v & 0xFF00) == 0x0F00:
            src = v & 0xF
            dst = (v >> 4) & 0xF
            self._check_read(f"a{src}", pc, "sc_mov_ar")
            self.sc[dst] = self.a[src]
            self._record_write(f"sc{dst}", pc, "sc_mov_ar")
            return i + 1

        # 1-cell S.mov aS, aD
        if (v & 0xFF00) == 0x1300:
            src = v & 0xF
            dst = (v >> 4) & 0xF
            self._check_read(f"a{src}", pc, "s_alu")
            self.a[dst] = self.a[src]
            self.a_unsigned[dst] = self.a_unsigned[src]
            self._record_write(f"a{dst}", pc, "s_alu")
            return i + 1

        # 1-cell S.and / S.or / S.xor (dst is second operand!)
        if (v & 0xFF00) in (0x1700, 0x1900, 0x1E00):
            src = v & 0xF
            dst = (v >> 4) & 0xF
            self._check_read(f"a{src}", pc, "s_alu")
            self._check_read(f"a{dst}", pc, "s_alu")
            op = v & 0xFF00
            if op == 0x1700:
                self.a[dst] = (self.a[dst] & self.a[src]) & M32
                kind = "s_and"
            elif op == 0x1900:
                self.a[dst] = (self.a[dst] | self.a[src]) & M32
                kind = "s_alu"
            else:
                self.a[dst] = (self.a[dst] ^ self.a[src]) & M32
                kind = "s_alu"
            self.a_unsigned[dst] = False
            self._record_write(f"a{dst}", pc, kind)
            return i + 1

        # 1-cell S.shift{dw,ar|lg} aN, #imm4, aN
        if (v & 0xFE00) == 0x1A00:
            lg = bool(v & 0x0100)
            imm = (v >> 4) & 0xF
            if imm & 8:
                imm -= 16
            areg = v & 0xF
            self._exec_scalar_shift(areg, imm, areg, lg, pc)
            return i + 1

        # 1-cell SC.cmpzs{eq|neq} rN, PRED
        if (v & 0xFF08) == 0x0900 and ((v >> 4) & 7) in asm_mod.SC_PRED_NAMES:
            neq = bool(v & 0x80)
            reg = v & 7
            pname = asm_mod.SC_PRED_NAMES[(v >> 4) & 7]
            self._check_read(f"sc{reg}", pc, "sc_cmpzs")
            self.preds[pname] = (self.sc[reg] != 0) if neq else (self.sc[reg] == 0)
            self._record_write(pname, pc, "sc_cmpzs")
            return i + 1

        # 1-cell SC.adds rA, #imm3, rD
        if (v & 0xF888) == 0x0000 and v != 0x0000:
            imm = (v >> 8) & 7
            dst = (v >> 4) & 7
            src = v & 7
            self._check_read(f"sc{src}", pc, "sc_adds")
            self.sc[dst] = (self.sc[src] + imm) & M32
            self._record_write(f"sc{dst}", pc, "sc_adds")
            return i + 1

        # ---- 2-cell instructions ----
        if rest >= 2:
            w1 = words[i + 1]
            v_np = v & 0xBFFF

            # S.mov #imm16, modg
            if v_np == 0x8DE2:
                self.modg = w1
                return i + 2

            # SC.lbf vux/stride0/stride1
            if v_np == 0xB3E0 and (v_np, w1) in asm_mod.SC_LBF_REV:
                fld, val = asm_mod.SC_LBF_REV[(v_np, w1)]
                setattr(self, fld, val)
                return i + 2

            # VB.vlbf #imm8, field
            if v_np == 0xBFF5:
                fld = asm_mod.VLBF_NAMES.get(w1 >> 8)
                if fld:
                    self.vlbf[fld] = w1 & 0xFF
                return i + 2

            # SC.mov12 #imm12, REG
            if (v_np & 0xFFFE) == 0xB3B4:
                val = ((v & 1) << 11) | (w1 >> 5)
                reg = w1 & 0x1F
                self.sc[reg] = val
                self._record_write(f"sc{reg}", pc, "sc_mov_imm")
                return i + 2

            # SC.mov aN, SC_REG
            if v_np == 0xB3D8 and (w1 & 0xFC00) == 0:
                src_a = (w1 >> 5) & 0xF
                dst_sc = w1 & 0x1F
                self._check_read(f"a{src_a}", pc, "sc_mov_ar")
                self.sc[dst_sc] = self.a[src_a]
                self._record_write(f"sc{dst_sc}", pc, "sc_mov_ar")
                return i + 2

            # SC.out/in {dw,cpm}
            if v_np == 0xB3B9:
                src = w1 & 0xF
                ptr = (w1 >> 5) & 7
                self._check_read(f"sc{src}", pc, "generic")
                self._check_read(f"sc{ptr}", pc, "generic")
                self.cpm[self.sc[ptr]] = self.sc[src]
                return i + 2
            if v_np == 0xB3B8:
                dst = (((w1 >> 8) & 1) << 3) | (w1 & 7)
                ptr = (w1 >> 5) & 7
                self._check_read(f"sc{ptr}", pc, "generic")
                self.sc[dst] = self.cpm.get(self.sc[ptr], 0) & M32
                self._record_write(f"sc{dst}", pc, "cpm_in")
                return i + 2

            # SC.tsts{bit} gN, #bit, prs0
            if v_np == 0xB3D4 and (w1 & 0xFC18) == 0x0008:
                greg = 8 + (w1 & 7)
                bidx = (w1 >> 5) & 0x1F
                self._check_read(f"sc{greg}", pc, "sc_cmpzs")
                self.preds["prs0"] = bool((self.sc[greg] >> bidx) & 1)
                self._record_write("prs0", pc, "sc_cmpzs")
                return i + 2

            # SC.adds rA/gA, #imm6, rD/gD
            if v_np == 0xB390:
                src = w1 & 0x1F
                dst = (w1 >> 5) & 0x1F
                imm6 = (w1 >> 10) & 0x3F
                self._check_read(f"sc{src}", pc, "sc_adds")
                self.sc[dst] = (self.sc[src] + imm6) & M32
                self._record_write(f"sc{dst}", pc, "sc_adds")
                return i + 2

            # LS0/LS1.ld{dw[,u]} (rP)[+], aD
            if (v_np & 0xDFFF) == 0x8720 and (w1 & 0x6187) == 0x0006:
                dreg = (w1 >> 9) & 0xF
                preg = (w1 >> 3) & 7
                self._check_read(f"sc{preg}", pc, "ls0_addr")
                self.a[dreg] = self.read_u32(self.sc[preg])
                self.a_unsigned[dreg] = bool(w1 & 0x8000)
                self._record_write(f"a{dreg}", pc, "ls0_ld")
                if w1 & 0x40:
                    self.sc[preg] = (self.sc[preg] + 4) & M32
                    self._record_write(f"sc{preg}", pc, "post_inc")
                return i + 2

            # LS0/LS1.ld{2dw} (rP)[+|-|+s0..s3], aK, a(K+1)
            if (v_np & 0xDFFF) == 0x8720 and (w1 & 0xE007) == 0x0002:
                dreg = (w1 >> 9) & 0xF
                preg = (w1 >> 3) & 7
                mcode = (w1 >> 6) & 7
                self._check_read(f"sc{preg}", pc, "ls0_addr")
                if 3 <= mcode <= 6:
                    self._check_read(f"sc{24 + mcode - 3}", pc, "ls0_addr")
                addr = self.sc[preg]
                self.a[dreg] = self.read_u32(addr)
                self.a[dreg + 1] = self.read_u32(addr + 4)
                self.a_unsigned[dreg] = False
                self.a_unsigned[dreg + 1] = False
                self._record_write(f"a{dreg}", pc, "ls0_ld")
                self._record_write(f"a{dreg + 1}", pc, "ls0_ld")
                if mcode == 1:
                    self.sc[preg] = (addr + 8) & M32
                    self._record_write(f"sc{preg}", pc, "post_inc")
                elif mcode == 2:
                    self.sc[preg] = (addr - 8) & M32
                    self._record_write(f"sc{preg}", pc, "post_inc")
                elif 3 <= mcode <= 6:
                    self.sc[preg] = (addr + self.sc[24 + mcode - 3]) & M32
                    self._record_write(f"sc{preg}", pc, "post_inc")
                return i + 2

            # LS0/LS1.st{2dw} aK, a(K+1), (rP)[+|-|+s0..s3]
            if (v_np & 0xDFFF) == 0x8738 and (w1 & 0xE007) == 0x0002:
                dreg = (w1 >> 9) & 0xF
                preg = (w1 >> 3) & 7
                mcode = (w1 >> 6) & 7
                self._check_read(f"a{dreg}", pc, "ls0_st_val")
                self._check_read(f"a{dreg + 1}", pc, "ls0_st_val")
                self._check_read(f"sc{preg}", pc, "ls0_addr")
                if 3 <= mcode <= 6:
                    self._check_read(f"sc{24 + mcode - 3}", pc, "ls0_addr")
                addr = self.sc[preg]
                self._store_acc_word(dreg, addr)
                self._store_acc_word(dreg + 1, addr + 4)
                if mcode == 1:
                    self.sc[preg] = (addr + 8) & M32
                    self._record_write(f"sc{preg}", pc, "post_inc")
                elif mcode == 2:
                    self.sc[preg] = (addr - 8) & M32
                    self._record_write(f"sc{preg}", pc, "post_inc")
                elif 3 <= mcode <= 6:
                    self.sc[preg] = (addr + self.sc[24 + mcode - 3]) & M32
                    self._record_write(f"sc{preg}", pc, "post_inc")
                return i + 2

            # 2-cell LS0/LS1.st{dw} aY,(rP)[+][,?PRED]
            if (v_np & 0xD8FF) == 0x8038 and (w1 & 0x6187) == 0x0006:
                p = (v_np >> 8) & 7
                dreg = (w1 >> 9) & 0xF
                preg = (w1 >> 3) & 7
                take = True if p == 7 else self._eval_sc_pred(p, pc)
                self._check_read(f"a{dreg}", pc, "ls0_st_val")
                self._check_read(f"sc{preg}", pc, "ls0_addr")
                if take:
                    self._store_acc_word(dreg, self.sc[preg])
                    if w1 & 0x40:
                        self.sc[preg] = (self.sc[preg] + 4) & M32
                        self._record_write(f"sc{preg}", pc, "post_inc")
                return i + 2

            # M0/M1.add / M0/M1.sub
            if v_np in (0x89E6, 0x8BE6):
                a = w1 & 0xF
                b = (w1 >> 4) & 0xF
                d = (w1 >> 8) & 0xF
                self._check_read(f"a{a}", pc, "m_alu")
                self._check_read(f"a{b}", pc, "m_alu")
                if w1 & 0x4000:
                    self.a[d] = (self.a[a] + self.a[b]) & M32
                else:
                    self.a[d] = (self.a[a] - self.a[b]) & M32
                self.a_unsigned[d] = False
                self._record_write(f"a{d}", pc, "m_add")
                return i + 2

            # M0.add/sub imm8
            if v_np in (0x89E8, 0x89E9):
                a = w1 & 0xF
                d = (w1 >> 8) & 0xF
                imm8 = (((w1 >> 12) & 0xF) << 4) | ((w1 >> 4) & 0xF)
                self._check_read(f"a{a}", pc, "m_alu")
                if v_np == 0x89E9:
                    self.a[d] = (self.a[a] + imm8) & M32
                else:
                    self.a[d] = (self.a[a] - imm8) & M32
                self.a_unsigned[d] = False
                self._record_write(f"a{d}", pc, "m_add")
                return i + 2

            # M0/M1.mac / M0/M1.mpy / M0.mpy{2b}
            if v_np in (0x89CC, 0x8BCC, 0x89D8, 0x8BD8, 0x89E4):
                a = w1 & 0xF
                b = (w1 >> 4) & 0xF
                d = (w1 >> 8) & 0xF
                is_mac = v_np in (0x89CC, 0x8BCC)
                self._check_read(f"a{a}", pc, "m_alu")
                self._check_read(f"a{b}", pc, "m_alu")
                if is_mac:
                    self._check_read(f"a{d}", pc, "m_alu")
                va = (self.a[a] >> (0 if (w1 & 0x4000) else 16)) & 0xFFFF
                vb = (self.a[b] >> (0 if (w1 & 0x8000) else 16)) & 0xFFFF
                if v_np == 0x89E4:
                    lo = (_s8(va & 0xFF) * _s8(vb & 0xFF)) & 0xFFFF
                    hi = (_s8((va >> 8) & 0xFF) * _s8((vb >> 8) & 0xFF)) & 0xFFFF
                    self.a[d] = (hi << 16) | lo
                else:
                    prod = _s16(va) * _s16(vb)
                    self.a[d] = ((self.a[d] + prod) if is_mac else prod) & M32
                self.a_unsigned[d] = False
                self._record_write(f"a{d}", pc, "m_alu")
                return i + 2

            # M0.abs{dw} / M0.neg
            if v_np == 0x89EA and (w1 & 0xF00F) in (0xC000, 0x6000):
                a = (w1 >> 4) & 0xF
                d = (w1 >> 8) & 0xF
                self._check_read(f"a{a}", pc, "m_alu")
                sv = _s32(self.a[a])
                self.a[d] = (abs(sv) if (w1 & 0xF000) == 0xC000 else -sv) & M32
                self.a_unsigned[d] = False
                self._record_write(f"a{d}", pc, "m_alu")
                return i + 2

            # 2-cell S.shift{dw,ar|lg}
            if v_np == 0x8DCE:
                a = w1 & 0xF
                d = (w1 >> 8) & 0xF
                lg = bool(w1 & 0x8000)
                u7 = (((w1 >> 12) & 7) << 4) | ((w1 >> 4) & 0xF)
                imm = u7 - 128 if (u7 & 0x40) else u7
                self._exec_scalar_shift(a, imm, d, lg, pc)
                return i + 2

            # CMP_EQ aN, #imm4 -> prP
            if v_np == 0x8DC6 and (w1 & 0xFC00) == 0:
                areg = w1 & 0xF
                imm4 = (w1 >> 4) & 0xF
                pr = (w1 >> 8) & 3
                self._check_read(f"a{areg}", pc, "cmp_eq")
                self.preds[f"pr{pr}"] = (self.a[areg] == imm4)
                self._record_write(f"pr{pr}", pc, "cmp_eq")
                return i + 2

            # SQ.mov aN, lci0 (early sequencer read: LAT + 3!)
            if v_np == 0x9E80 and (w1 & 0x03E0) == 0x0080:
                areg = (w1 >> 10) & 0xF
                pred = w1 & 0x1F
                self._check_read(f"a{areg}", pc, "sq_lci0")
                if self._eval_br_pred(pred, pc):
                    self.lci0 = self.a[areg] & 0xFFFF
                    self._record_write("lci0", pc, "sq_mov_lci0")
                return i + 2

            # SQ.bkrep lci0, LABEL
            if (v_np & 0xFFF8) == 0x9C40 and (w1 & 0x007F) == 0x0007:
                self._check_read("lci0", pc, "sq_bkrep")
                disp = (((v_np & 7) << 9) | (w1 >> 7)) * 2
                end_idx = self._pc_to_idx(pc + disp)
                start_idx = i + 2
                if end_idx <= start_idx:
                    raise SimError(f"SQ.bkrep at PC={pc:#x} has 1-instruction body (does not loop on silicon!)")
                last_len = asm_mod.packet_word_len(self.words, end_idx)
                self._loops.append(
                    LoopFrame(
                        start_idx=start_idx,
                        end_idx=end_idx,
                        remaining=self.lci0 & 0xFFFF,
                        tail_idx=end_idx + last_len,
                    )
                )
                return i + 2

            # SQ.dint / SQ.eint / SQ.set / SQ.rst
            if v_np == 0x9C80 and w1 in (0x0000, 0x0001):
                self.irq_enabled = bool(w1)
                return i + 2
            if v_np == 0x9E00 and (w1 & 0xFF00) == 0x0800:
                self.imask |= w1 & 0x3F
                return i + 2
            if v_np == 0x9E00 and (w1 & 0xFF00) == 0x6100:
                self.ipendt &= ~(w1 & 0x0F)
                return i + 2

            # LS0/LS1.vlddw{8dw}
            if (v_np & 0xDFF8) == 0x8760 and (w1 & 0x4004) == 0x4000:
                ptr = (w1 >> 3) & 7
                mb = w1 & 0x1C0
                if (w1 & 3) == 3 and not (v_np & 0x2000):
                    vk = 12 + (((v_np & 1) << 1) | ((w1 >> 15) & 1))
                elif (w1 & 3) == 0:
                    vk = ((v_np & 7) << 1) | ((w1 >> 15) & 1)
                else:
                    raise SimError(f"Unsupported vlddw encoding {v:04x} {w1:04x} at PC={pc:#x}")
                self._exec_vlddw(vk, ptr, mb, pc)
                return i + 2

            # LS0/LS1.vlddw{8dw,vu0|vu1} (0x87F0..0x87F7 / 0xA7F0..0xA7F7)
            if (v_np & 0xDFF8) == 0x87F0 and (w1 & 0x4006) == 0x4000:
                ptr = (w1 >> 3) & 7
                mb = w1 & 0x1C0
                vk = ((v_np & 7) << 1) | ((w1 >> 15) & 1)
                vu = w1 & 1
                self._exec_vlddw(vk, ptr, mb, pc, vu=vu)
                return i + 2

            # 2-cell LS0.vstdw{8dw[,concat]}
            if v_np == 0x87C2 and (w1 & 0xFFCF) == 0x40C0:
                self._exec_vstdw(0, (w1 >> 3) & 7, 0x0C0, pc)
                return i + 2
            if (v_np & 0xFFFE) == 0x87C0 and (w1 & 0x7E07) == 0x4000:
                ptr = (w1 >> 3) & 7
                mb = w1 & 0x1C0
                if v_np == 0x87C1 and (w1 & 0x8000):
                    vk = 12
                else:
                    vk = ((v_np & 1) << 3) | (((w1 >> 15) & 1) << 2)
                self._exec_vstdw(vk, ptr, mb, pc)
                return i + 2

            # 2-cell VB ALU (B < 8)
            if v_np in (0xBFE4, 0xBFE5, 0xBFE6) and (w1 & 0x001C) == 0x001C:
                name = asm_mod.VB_ALU_NAMES.get((v_np, w1 & 0xC000))
                if name:
                    va = (w1 >> 5) & 0xF
                    vb = (w1 & 3) | (((w1 >> 13) & 1) << 2)
                    vd = (w1 >> 9) & 0xF
                    self._exec_vb_alu(name, va, vb, vd, pc)
                    return i + 2

            if v_np == 0xAF82 and (w1 & 0x70) == 0x70:
                self._exec_vb_alu("vsub16" if w1 >> 15 else "vadd16", w1 >> 11 & 0xF, w1 >> 7 & 0xF, w1 & 0xF, pc, "va_add")
                return i + 2

            if v_np in asm_mod.VB_MINMAX_NAMES and (w1 & 0x011F) == 0x001C:
                self._exec_vb_alu(asm_mod.VB_MINMAX_NAMES[v_np], w1 >> 5 & 7, w1 >> 9 & 7, w1 >> 12, pc)
                return i + 2

            # VB.vshiftw{8op,ar|lg} (16-bit halfword lanes)
            if v_np == 0xBFDA and (w1 & 0x801E) == 0x001C:
                va = (w1 >> 5) & 0xF
                vd = (w1 >> 9) & 0xF
                vc = (w1 >> 13) & 3
                lg = bool(w1 & 1)
                self._check_read(f"v{va}", pc, "vb")
                self._check_read(f"vc{vc}", pc, "vb")
                sh = _s32(self.vc[vc])
                res = [0] * 16
                for j in range(16):
                    x = self.vreg[va][j] & M32
                    lo = x & 0xFFFF
                    hi = (x >> 16) & 0xFFFF
                    if sh >= 0:
                        lo_r = (lo << sh) & 0xFFFF if sh < 16 else 0
                        hi_r = (hi << sh) & 0xFFFF if sh < 16 else 0
                    else:
                        r = -sh
                        if lg:
                            lo_r = (lo >> r) & 0xFFFF if r < 16 else 0
                            hi_r = (hi >> r) & 0xFFFF if r < 16 else 0
                        else:
                            lo_r = (_s16(lo) >> min(r, 15)) & 0xFFFF
                            hi_r = (_s16(hi) >> min(r, 15)) & 0xFFFF
                    res[j] = (hi_r << 16) | lo_r
                self.vreg[vd] = res
                self._record_write(f"v{vd}", pc, "vb_alu")
                return i + 2

            # VB.vshift{8op,ar|lg}
            if v_np == 0xBFD9 and (w1 & 0x801E) == 0x801C:
                va = (w1 >> 5) & 0xF
                vd = (w1 >> 9) & 0xF
                vc = (w1 >> 13) & 3
                lg = bool(w1 & 1)
                self._check_read(f"v{va}", pc, "vb")
                self._check_read(f"vc{vc}", pc, "vb")
                sh = _s32(self.vc[vc])
                res = [0] * 16
                for j in range(16):
                    x = self.vreg[va][j] & M32
                    if sh >= 0:
                        res[j] = (x << sh) & M32 if sh < 32 else 0
                    else:
                        r = -sh
                        if lg:
                            res[j] = (x >> r) & M32 if r < 32 else 0
                        else:
                            res[j] = (_s32(x) >> min(r, 31)) & M32
                self.vreg[vd] = res
                self._record_write(f"v{vd}", pc, "vb_alu")
                return i + 2

            # VB.vfill{8op,dw}
            if v_np == 0xBFF3 and (w1 & 0xF81F) == 0x201E:
                vc = (w1 >> 5) & 3
                vd = (w1 >> 7) & 0xF
                self._check_read(f"vc{vc}", pc, "vb")
                self.vreg[vd] = [self.vc[vc] & M32] * 16
                self._record_write(f"v{vd}", pc, "vb_alu")
                return i + 2

            # VB.vmovi / VB.vmova
            if v_np == 0xBFF4:
                if (w1 & 0xFF00) == 0x0000:
                    imm6 = w1 & 0x3F
                    if imm6 & 0x20:
                        imm6 -= 64
                    vc = (w1 >> 6) & 3
                    self.vc[vc] = imm6 & M32
                    self._record_write(f"vc{vc}", pc, "vb_vmovi")
                    return i + 2
                if w1 == 0x6E00:
                    self._check_read("a0", pc, "vb")
                    self.vc[0] = self.a[0] & M32
                    self._record_write("vc0", pc, "vb_vmova_vc")
                    return i + 2
                if w1 == 0x648C:
                    for k in range(4):
                        self._check_read(f"a{k}", pc, "vb")
                        self.vreg[4][k] = self.a[k] & M32
                    self._record_write("v4", pc, "vb_alu")
                    return i + 2
                if w1 == 0x688D:
                    for k in range(4):
                        self._check_read(f"a{8 + k}", pc, "vb")
                        self.vreg[4][8 + k] = self.a[8 + k] & M32
                    self._record_write("v4", pc, "vb_alu")
                    return i + 2

            # Short SQ.brr (e.g., `9AA0 001F` self-halt)
            if (v_np & 0xFF80) == 0x9A80:
                hi = v_np & 0x1F
                if hi & 0x10:
                    hi -= 0x20
                disp = ((hi << 9) | ((w1 >> 7) & 0x1FF)) * 2
                cc = w1 & 0x1F
                if self._eval_br_pred(cc, pc):
                    tgt = (pc + disp) & M32
                    if tgt == pc:
                        self.halted = True
                        return i + 2
                    tidx = self._pc_to_idx(tgt)
                    self._check_branch_not_leaving_loop(tidx, pc)
                    return tidx
                return i + 2

        mnem, _ = asm_mod.decode_one(words, i, pc)
        raise SimError(f"Unsupported instruction at PC={pc:#010x}: {v:#06x} ({mnem.strip()})")

    def _exec_scalar_shift(self, src: int, imm: int, dst: int, logical: bool, pc: int) -> None:
        self._check_read(f"a{src}", pc, "s_alu")
        x = self.a[src] & M32
        if imm >= 0:
            res = (x << imm) & M32 if imm < 32 else 0
        else:
            r = -imm
            if logical:
                res = (x >> r) & M32 if r < 32 else 0
            else:
                res = (_s32(x) >> min(r, 31)) & M32
        self.a[dst] = res
        self.a_unsigned[dst] = False
        self._record_write(f"a{dst}", pc, "s_alu")

    def _exec_vlddw(
        self,
        vk: int,
        ptr: int,
        mode_bits: int,
        pc: int,
        imm_inc: int | None = None,
        vu: int | None = None,
    ) -> None:
        self._check_read(f"sc{ptr}", pc, "ls0_addr")
        s_idx = {0x0C0: 24, 0x100: 25, 0x140: 26, 0x180: 27}.get(mode_bits)
        if s_idx is not None:
            self._check_read(f"sc{s_idx}", pc, "ls0_addr")
        addr = self.sc[ptr]
        u0 = [self.read_u32(addr + 4 * k) for k in range(8)]
        if vu == 0:
            self.vreg[vk] = u0 + list(self.vreg[vk][8:])
            if hasattr(self, "_last_vu_mask"):
                self._last_vu_mask[vk] = 1
        elif vu == 1:
            self.vreg[vk] = list(self.vreg[vk][:8]) + u0
            if hasattr(self, "_last_vu_mask"):
                self._last_vu_mask[vk] = 2
        else:
            if self.stride0 == 0x0C and self.stride1 == 0:
                u1 = [self.read_u32(addr + 32 + 4 * k) for k in range(8)]
            else:
                u1 = list(u0)
            self.vreg[vk] = u0 + u1
        self._record_write(f"v{vk}", pc, "vlddw")
        if imm_inc is not None:
            self.sc[ptr] = (self.sc[ptr] + imm_inc) & M32
            self._record_write(f"sc{ptr}", pc, "post_inc")
        elif mode_bits == 0x40:
            self.sc[ptr] = (self.sc[ptr] + 32) & M32
            self._record_write(f"sc{ptr}", pc, "post_inc")
        elif s_idx is not None:
            self.sc[ptr] = (self.sc[ptr] + self.sc[s_idx]) & M32
            self._record_write(f"sc{ptr}", pc, "post_inc")

    def _exec_vstdw(self, vk: int, ptr: int, mode_bits: int, pc: int) -> None:
        self._check_read(f"v{vk}", pc, "vstdw")
        self._check_read(f"sc{ptr}", pc, "ls0_addr")
        s_idx = {0x0C0: 24, 0x100: 25, 0x140: 26, 0x180: 27}.get(mode_bits)
        if s_idx is not None:
            self._check_read(f"sc{s_idx}", pc, "ls0_addr")
        addr = self.sc[ptr]
        for k in range(16):
            self.write_u32(addr + 4 * k, self.vreg[vk][k])
        if s_idx is not None:
            self.sc[ptr] = (self.sc[ptr] + self.sc[s_idx]) & M32
            self._record_write(f"sc{ptr}", pc, "post_inc")

    def _exec_vb_alu(self, name: str, va: int, vb: int, vd: int, pc: int, how: str = "") -> None:
        self._check_read(f"v{va}", pc, "vb")
        self._check_read(f"v{vb}", pc, "vb")
        a_v, b_v = self.vreg[va], self.vreg[vb]
        out = [0] * 16
        for j in range(16):
            x, y = a_v[j], b_v[j]
            if name == "vadd32":
                out[j] = (x + y) & M32
            elif name == "vsub32":
                out[j] = (x - y) & M32
            elif name == "vadd16":
                lo = ((x & 0xFFFF) + (y & 0xFFFF)) & 0xFFFF
                hi = (((x >> 16) & 0xFFFF) + ((y >> 16) & 0xFFFF)) & 0xFFFF
                out[j] = (hi << 16) | lo
            elif name == "vsub16":
                lo = ((x & 0xFFFF) - (y & 0xFFFF)) & 0xFFFF
                hi = (((x >> 16) & 0xFFFF) - ((y >> 16) & 0xFFFF)) & 0xFFFF
                out[j] = (hi << 16) | lo
            elif name == "vand":
                out[j] = (x & y) & M32
            elif name == "vxor":
                out[j] = (x ^ y) & M32
            elif name in ("vmin32", "vmax32"):
                out[j] = (min if name == "vmin32" else max)(x, y, key=lambda v: v ^ 0x80000000)
            elif name in ("vmin16", "vmax16"):
                of = min if name == "vmin16" else max
                out[j] = of(x >> 16, y >> 16, key=lambda v: v ^ 0x8000) << 16 | of(x & 0xFFFF, y & 0xFFFF, key=lambda v: v ^ 0x8000)
        self.vreg[vd] = out
        self._record_write(f"v{vd}", pc, how or ("vb_vxor" if name == "vxor" or name[:4] in ("vmin", "vmax") else "vb_alu"))


# ---- Comprehensive self-test ------------------------------------------------

def cmd_selftest() -> int:
    # 1. Store saturation ON vs OFF (`modg = 0` vs `modg = 0x1B`)
    a = asm_mod.CevaAsm(0x1000)
    a.mov32_r(0x0040, "r5")
    a.mov32_d(0xCAFEBABE, 1, unsigned=True)
    a.nop(3)
    a.stw(1, 5, post_inc=True)      # modg=0 -> saturates to 0x7FFFFFFF!
    a.modg_nosat()
    a.nop(2)
    a.stw(1, 5, post_inc=True)      # modg=0x1B -> stores 0xCAFEBABE cleanly!
    a.halt()
    _, ws = a.finalize(align_bytes=16)
    sim = CevaSim(ws, base_addr=0x1000)
    sim.run()
    assert sim.read_u32(0x40) == 0x7FFFFFFF, f"Expected reset sat 0x7fffffff, got {sim.read_u32(0x40):#x}"
    assert sim.read_u32(0x44) == 0xCAFEBABE, f"Expected nosat 0xcafebabe, got {sim.read_u32(0x44):#x}"

    # 2. Hardware loop (`SQ.bkrep`) + 16-bit lci0 width + `SQ.modlci` + `LAT+3` hazard detection
    a = asm_mod.CevaAsm(0x1000)
    a.modg_nosat()
    a.mov32_r(0x0100, "r0")
    a.mov32_d(0, 1)                 # sum = 0
    a.mov32_d(0x30003, 2)           # low 16 bits = 3 -> runs 4 passes (0x30000 ignored!)
    a.nop(6)                        # S.mov (4) + SQ early (3) = 7 packets (6 NOPs)
    a.mov_lci0(2)
    a.nop(3)                        # silicon: SQ.mov aN,lci0 -> SQ.bkrep needs >= 4 pkts (3 NOPs)
    a.bkrep("sum_end")
    a.ldw(0, 3, post_inc=True)
    a.nop(4)                        # LS0.ld -> M0.add safe = 5 packets
    a.label("sum_end")
    a.add(1, 3, 1)
    a.nop(2)                        # mandatory 2-NOP loop tail
    a.mov32_r(0x0200, "r1")
    a.nop(2)
    a.stw(1, 1)                     # M0.add -> LS0.st = 1 packet!
    a.halt()
    _, ws = a.finalize(align_bytes=16)
    sim = CevaSim(ws, base_addr=0x1000, dmem={0x100: 10, 0x104: 20, 0x108: 30, 0x10C: 40})
    sim.run()
    assert sim.read_u32(0x200) == 100, f"Loop sum expected 100, got {sim.read_u32(0x200)}"

    # Verify early `SQ.mov aN,lci0` raises TimingHazard
    bad_lci = asm_mod.CevaAsm(0x1000)
    bad_lci.mov32_d(3, 2)
    bad_lci.nop(3)                  # only 4 pkts, need 4+3=7!
    bad_lci.mov_lci0(2)
    bad_lci.halt()
    _, ws_bad = bad_lci.finalize(align_bytes=16)
    try:
        CevaSim(ws_bad, base_addr=0x1000).run()
        raise AssertionError("Expected TimingHazard for early SQ.mov a2,lci0!")
    except TimingHazard:
        pass

    # Verify early `SQ.bkrep` immediately after `SQ.mov aN,lci0` (missing 3 NOPs) raises TimingHazard
    bad_bk = asm_mod.CevaAsm(0x1000)
    bad_bk.mov32_d(3, 2)
    bad_bk.nop(6)
    bad_bk.mov_lci0(2)
    bad_bk.bkrep("bk_end")
    bad_bk.nop(1)
    bad_bk.label("bk_end")
    bad_bk.nop(1)
    bad_bk.nop(2)
    bad_bk.halt()
    _, ws_bk = bad_bk.finalize(align_bytes=16)
    try:
        CevaSim(ws_bk, base_addr=0x1000).run()
        raise AssertionError("Expected TimingHazard for SQ.mov lci0 -> SQ.bkrep < 4 pkts!")
    except TimingHazard:
        pass

    # 3. Scalar shifts, logic, mpy, mac, mpy2b, predicated store
    a = asm_mod.CevaAsm(0x1000)
    a.modg_nosat()
    a.mov32_r(0x0040, "r5")
    a.mov32_d(0x12345678, 1)
    a.mov32_d(0x0F0F0F0F, 2)
    a.nop(4)
    a.bxor(1, 2)                    # a2 ^= a1 -> 0x1D3B5977
    a.nop(4)
    a.stw(2, 5, post_inc=True)
    a.mov32_d(0xFFFD, 0)            # low half = -3
    a.mov32_d(7, 11)
    a.nop(4)
    a.mpy(0, False, 11, False, 12)  # -3 * 7 = -21 (0xFFFFFFEB)
    a.mov32_d(0x1234, 0)
    a.mov32_d(0x5678, 11)
    a.nop(4)
    a.stw(12, 5, post_inc=True)
    a.mpy2b(0, False, 11, False, 13)  # (0x12*0x56)<<16 | (0x34*0x78) = 0x060C1860
    a.mac(0, False, 11, False, 12)  # -21 + 0x1234*0x5678 = 0x0626004B
    a.nop(4)
    a.stw(13, 5, post_inc=True)
    a.stw(12, 5, post_inc=True)
    # Predicated store: r2 == 0 -> prg2 true; r3 == 1 -> prg1 false
    a.mov32_r(0, "r2")
    a.mov32_r(1, "r3")
    a.nop(2)
    a.cmpzs(2, "prg2", neq=False)
    a.cmpzs(3, "prg1", neq=False)
    a.nop(2)
    a.stw_pred(13, 5, "prg1", post_inc=True)  # false: skipped, r5 unchanged!
    a.stw_pred(12, 5, "prg2", post_inc=True)  # true: stored at 0x50!
    a.halt()
    _, ws = a.finalize(align_bytes=16)
    sim = CevaSim(ws, base_addr=0x1000)
    sim.run()
    assert sim.read_u32(0x40) == 0x1D3B5977
    assert sim.read_u32(0x44) == 0xFFFFFFEB
    assert sim.read_u32(0x48) == 0x060C1860
    assert sim.read_u32(0x4C) == 0x0626004B
    assert sim.read_u32(0x50) == 0x0626004B

    # 4. 16-wide Vector/SIMD: unaligned 64B load/store, VB.vadd16 (no carry), VA.vmpyxp{8op,conj}
    # Uses exact packed int16 complex hardware reference inputs/outputs
    x_words = [
        0x01000300, 0x0300FE00, 0x00000400, 0x04000000,
        0xFDD00150, 0x012007F0, 0xFF20FCB0, 0x066000A0,
    ]
    y_words = [
        0x05000200, 0xFC000100, 0x00000400, 0x00000400,
        0x0120FCF0, 0xFF500040, 0xFC1002D0, 0x0090FE60,
    ]
    expect_cmpy = [
        0xFE600160, 0xFF60FE40, 0x00000200, 0x02000000,
        0x00A7FF30, 0x00B70026, 0xFE0FFF44, 0xFEA90052,
    ]
    mem_init = {}
    for k, w in enumerate(x_words + y_words):
        mem_init[0x63100 + 4 * k] = w
    a = asm_mod.CevaAsm(0x1000)
    a.vec_init(enable_stride=False, include_modg=True)
    a.vlbf(8, "vps0")   # >> 11
    a.vlbf(3, "vmsn0")
    a.mov32_r(0x63100, "r0")
    a.mov32_r(0x63120, "r1")
    a.mov32_r(0x0040, "r5")
    a.nop(2)
    a.vlddw(0, "vi1")
    a.vlddw(1, "vi2")
    a.nop(1)
    a.vmpyxp_conj("vi1", "vi2", "vi4")
    a.nop(3)            # VA -> consumer = 4 packets
    a.vstdw("vi4", 5)
    # Also test 64-byte unaligned streaming load/store with stride0=0x0C + s0=0x40 + vadd16
    a.sc_lbf(0x0C, "stride0")
    a.sc_lbf(0x00, "stride1")
    a.mov32_r(0x40, "s0")
    a.mov32_r(0x63104, "r0")   # 4-byte-aligned, NOT 64-byte aligned!
    a.mov32_r(0x0100, "r2")
    a.nop(2)
    a.vlddw(0, "vi0", mode="s0", unit=1)
    a.nop(1)
    a.vadd16("vi0", "vi0", "vi3")
    a.nop(2)            # VB -> VB would need 3, VB -> vstdw needs 1!
    a.vstdw("vi3", 2, mode="s0")
    a.halt()
    _, ws = a.finalize(align_bytes=16)
    sim = CevaSim(ws, base_addr=0x1000, dmem=mem_init)
    sim.run()
    got_cmpy = [sim.read_u32(0x40 + 4 * k) for k in range(8)]
    assert got_cmpy == expect_cmpy, f"VA.vmpyxp mismatch: {[hex(x) for x in got_cmpy]}"
    # Verify unaligned 64B load + vadd16 lane wrap (no cross-lane carry)
    w0 = sim.read_u32(0x63104)  # 0x0300FE00 -> lo=0xFE00, hi=0x0300 -> 2x: lo=0xFC00 (wraps!), hi=0x0600 (NO carry!)
    assert sim.read_u32(0x100) == 0x0600FC00, f"vadd16 carry check failed: {sim.read_u32(0x100):#010x} (from {w0:#010x})"
    assert sim.sc[0] == 0x63144 and sim.sc[2] == 0x0140

    # 5. Verify VB -> VB early read raises TimingHazard (noting hardware returns 0)
    bad_vb = asm_mod.CevaAsm(0x1000)
    bad_vb.vadd32("vi0", "vi1", "vi2")
    bad_vb.nop(1)       # distance 2 < 3!
    bad_vb.vadd32("vi2", "vi1", "vi3")
    bad_vb.halt()
    _, ws_vb = bad_vb.finalize(align_bytes=16)
    try:
        CevaSim(ws_vb, base_addr=0x1000).run()
        raise AssertionError("Expected TimingHazard for VB -> VB distance 2!")
    except TimingHazard as e:
        assert "returns 0" in str(e)

    # 6. Verify vps0 = 6 zero-output trap is caught
    bad_vps = asm_mod.CevaAsm(0x1000)
    bad_vps.vlbf(6, "vps0")
    bad_vps.vmpyxp_conj("vi0", "vi1", "vi2")
    bad_vps.halt()
    _, ws_vps = bad_vps.finalize(align_bytes=16)
    try:
        CevaSim(ws_vps, base_addr=0x1000).run()
        raise AssertionError("Expected SimError for vps0=6 zero-output trap!")
    except SimError:
        pass

    # 7. VLIW multi-issue + VB.vaddsub16 + VB.vswasw + VB.vtransdw + dual LS0/LS1 + M0/M1
    va = asm_mod.CevaAsm(0x1000)
    va.modg_nosat()
    va.vec_init()
    va.mov32_r(0x2000, "r0")
    va.mov32_r(0x2040, "r1")
    va.mov32_r(0x2100, "r2")
    va.mov32_r(0x0040, "s0")
    va.nop(3)
    # Dual vector load in 1 cycle: LS0 -> vi0, LS1 -> vi1
    va.pkt(
        asm_mod.enc_vlddw(0, "vi0", mode="s0", unit=0),
        asm_mod.enc_vlddw(1, "vi1", mode="s0", unit=1),
    )
    # VB.vaddsub16 -> vi2 = vi0+vi1, vi3 = vi0-vi1
    va.vaddsub16("vi0", "vi1", "vi2", "vi3")
    # VB.vswasw -> vi4 = vi0 - j*vi1, vi5 = vi0 + j*vi1 (test vd0<4 in parallel with LS1 load!)
    va.pkt(
        asm_mod.enc_vb_vswasw("vi0", "vi1", "vi0", "vi5"),
        asm_mod.enc_vlddw(0, "vi6", mode="s0", unit=1),
    )
    va.nop(2)
    # Store vi2, vi3, vi0, vi5 (LS0.vstdw || LS1.vlddw)
    va.vstdw("vi2", 2, mode="s0")
    va.vstdw("vi3", 2, mode="s0")
    va.pkt(asm_mod.enc_vstdw("vi0", 2, mode="s0"), asm_mod.enc_vlddw(1, "vi7", mode="s0", unit=1))
    va.vstdw("vi5", 2, mode="s0")
    # Dual scalar load + dual M0/M1 MAC in 1 cycle
    va.mov32_r(0x2000, "r4")
    va.mov32_r(0x2004, "r5")
    va.mov32_d(0, 8)
    va.mov32_d(0, 9)
    va.nop(3)
    va.pkt(
        asm_mod.enc_ldw(4, 0, post_inc=True, unit=0),
        asm_mod.enc_ldw(5, 1, post_inc=True, unit=1),
    )
    va.nop(4)
    va.pkt(
        asm_mod.enc_mac(0, False, 0, False, 8, unit=0),
        asm_mod.enc_mac(0, True, 0, True, 9, unit=1),
    )
    va.nop(4)
    va.add(8, 9, 10)
    va.nop(1)
    va.stw(10, 2, post_inc=False)
    # Dual LS0/LS1 ld{2dw} + st{2dw} with +s1/+s3 stride
    va.mov32_r(0x2000, "r4")
    va.mov32_r(0x2008, "r5")
    va.mov32_r(0x2300, "r6")
    va.mov32_r(0x2308, "r7")
    va.mov32_r(16, "s1")
    va.mov32_r(16, "s3")
    va.nop(3)
    va.pkt(asm_mod.enc_ld2dw(4, 0, mode="s1", unit=0), asm_mod.enc_ld2dw(5, 2, mode="s1", unit=1))
    va.nop(4)
    va.pkt(asm_mod.enc_st2dw(0, 6, mode="s3", unit=0), asm_mod.enc_st2dw(2, 7, mode="s3", unit=1))
    va.halt()
    _, ws_vliw = va.finalize(align_bytes=16)

    vliw_mem: dict[int, int] = {}
    for k in range(16):
        ar, ai = 100 + 10 * k, -50 + 7 * k
        br, bi = 30 - 3 * k, 40 + 5 * k
        vliw_mem[0x2000 + 4 * k] = ((ai & 0xFFFF) << 16) | (ar & 0xFFFF)
        vliw_mem[0x2040 + 4 * k] = ((bi & 0xFFFF) << 16) | (br & 0xFFFF)
    sim_v = CevaSim(ws_vliw, base_addr=0x1000, dmem=vliw_mem)
    sim_v.run()
    for k in range(16):
        ar, ai = 100 + 10 * k, -50 + 7 * k
        br, bi = 30 - 3 * k, 40 + 5 * k
        assert sim_v.read_u32(0x2100 + 4 * k) == ((((ai + bi) & 0xFFFF) << 16) | ((ar + br) & 0xFFFF))
        assert sim_v.read_u32(0x2140 + 4 * k) == ((((ai - bi) & 0xFFFF) << 16) | ((ar - br) & 0xFFFF))
        assert sim_v.read_u32(0x2180 + 4 * k) == ((((ai - br) & 0xFFFF) << 16) | ((ar + bi) & 0xFFFF))
        assert sim_v.read_u32(0x21C0 + 4 * k) == ((((ai + br) & 0xFFFF) << 16) | ((ar - bi) & 0xFFFF))
    assert sim_v.read_u32(0x2200) == 100 * 100 + (-50) * (-50)
    for k in range(4):
        assert sim_v.read_u32(0x2300 + 4 * k) == vliw_mem[0x2000 + 4 * k]

    # 8. Wave-3 primitives: vu0||vu1 half-register merge, vstdw +s3, VB.vshiftw (ar/lg), 3-way 38E0 bundle
    w3 = asm_mod.CevaAsm(0x1000)
    w3.vec_init(enable_stride=True, include_modg=True)
    w3.vlbf(1, "vps0")
    w3.vlbf(3, "vmsn0")
    w3.mov32_r(0x3000, "r0")   # u0 src (32 B)
    w3.mov32_r(0x3020, "r1")   # u1 src (32 B)
    w3.mov32_r(0x3040, "r2")   # Q15 unity vec (64 B)
    w3.mov32_r(0x3100, "r4")   # dst (s3 = 0x80 stride!)
    w3.mov32_r(0x20, "s1")
    w3.mov32_r(0x80, "s3")
    w3.vmovi(-1, 0)            # vc0 = -1 (ar >> 1)
    w3.vmovi(3, 1)             # vc1 = +3 (lg << 3)
    w3.nop(3)
    # Disjoint vu0 || vu1 write to SAME register vi0 in 1 cycle!
    w3.pkt(
        asm_mod.enc_vlddw(0, "vi0", mode="s1", unit=0, vu=0),
        asm_mod.enc_vlddw(1, "vi0", mode="s1", unit=1, vu=1),
    )
    w3.vlddw(2, "vi1", mode="none", unit=0)
    w3.vshiftw("vi0", 0, "vi2", logical=False)   # ar >> 1
    w3.vshiftw("vi0", 1, "vi3", logical=True)    # lg << 3
    w3.nop(2)
    # 3-way shared-0x38E0 bundle: LS0.vstdw || VB.vaddsub16 || VA.vmpyxp_conj
    w3.pkt(
        asm_mod.enc_vstdw("vi0", 4, mode="s3"),                # -> 0x3100 (advances r4 to 0x3180!)
        asm_mod.enc_vb_vaddsub16("vi2", "vi3", "vi5", "vi0"),  # sum=vi5, dif=vi0 (tail 0x38E0)
        asm_mod.enc_va_vmpyxp_conj("vi0", "vi1", "vi6"),       # vi6 = vi0 * conj(unity) (tail 0x38E0)
    )
    w3.vstdw("vi2", 4, mode="s3")                              # -> 0x3180 (advances r4 to 0x3200!)
    w3.vstdw("vi3", 4, mode="s3")                              # -> 0x3200
    w3.vstdw("vi5", 4, mode="s3")                              # -> 0x3280
    w3.vstdw("vi0", 4, mode="s3")                              # -> 0x3300
    w3.vstdw("vi6", 4, mode="s3")                              # -> 0x3380 (dist from VA = 5 >= 4!)
    w3.halt()
    _, ws_w3 = w3.finalize(align_bytes=16)

    w3_mem: dict[int, int] = {}
    for k in range(16):
        lo = (-1000 + 137 * k) & 0xFFFF
        hi = (2500 - 311 * k) & 0xFFFF
        w3_mem[0x3000 + 4 * k] = (hi << 16) | lo
        w3_mem[0x3040 + 4 * k] = 0x00007FFF  # (32767, 0)
    sim_w3 = CevaSim(ws_w3, base_addr=0x1000, dmem=w3_mem)
    sim_w3.run()
    for k in range(16):
        x = w3_mem[0x3000 + 4 * k]
        lo_s, hi_s = _s16(x & 0xFFFF), _s16((x >> 16) & 0xFFFF)
        exp_ar = (((hi_s >> 1) & 0xFFFF) << 16) | ((lo_s >> 1) & 0xFFFF)
        exp_lg = ((((x >> 16) << 3) & 0xFFFF) << 16) | (((x & 0xFFFF) << 3) & 0xFFFF)
        exp_sum = ((((exp_ar >> 16) + (exp_lg >> 16)) & 0xFFFF) << 16) | (((exp_ar & 0xFFFF) + (exp_lg & 0xFFFF)) & 0xFFFF)
        exp_dif = ((((exp_ar >> 16) - (exp_lg >> 16)) & 0xFFFF) << 16) | (((exp_ar & 0xFFFF) - (exp_lg & 0xFFFF)) & 0xFFFF)
        exp_mpy = (((hi_s * 32767 >> 15) & 0xFFFF) << 16) | ((lo_s * 32767 >> 15) & 0xFFFF)
        assert sim_w3.read_u32(0x3100 + 4 * k) == x
        assert sim_w3.read_u32(0x3180 + 4 * k) == exp_ar
        assert sim_w3.read_u32(0x3200 + 4 * k) == exp_lg
        assert sim_w3.read_u32(0x3280 + 4 * k) == exp_sum
        assert sim_w3.read_u32(0x3300 + 4 * k) == exp_dif
        assert sim_w3.read_u32(0x3380 + 4 * k) == exp_mpy

    print("[ok] ceva_sim selftest PASSED (scalar, modg, bkrep, LAT+3, 16-wide SIMD, vmpyxp, VLIW, vu0/vu1, vshiftw, hazards)!")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Clean-room timing-checked CEVA-XC DSP simulator.")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("selftest", help="Run built-in scalar, loop, vector, and hazard self-tests.")
    args = ap.parse_args()
    if args.cmd == "selftest":
        return cmd_selftest()
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
