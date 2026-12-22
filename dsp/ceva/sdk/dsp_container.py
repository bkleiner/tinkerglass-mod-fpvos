#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
dsp_container.py — Sparrow2 CEVA-XC Radio DSP 32-byte section container packer and inspector.

Container format:
  Repeated 32-byte headers followed by `size` payload bytes, terminated by 32 zero bytes:
    u32 type      : 1 = PMEM (code), 2 = DMEM (data), 0 = end
    u32 size      : payload length in bytes
    u32 dst_addr  : local PMEM/DMEM address or SHARERAM address (e.g. 0x73340000 bootstrap)
    u32 rsv[5]    : all zero

Boot sequence:
  1. Stage the clean-room bootstrap at 0x73340000 and the section container in SHARERAM
     (e.g. 0x73350000 inside the quiet SHARERAM window 0x732f0000..0x733bffff).
  2. AP sets DSP_BOOT_VEC (0x500d0004) = 0x73340000, releases resets (0x50013090/94 = 3),
     clears stall (0x500d0008 = 0), and writes kick (0x500d000c = 0x20).
  3. The CEVA-XC bootstrap loads all PMEM/DMEM sections via hardware PDMA/DDMA into local
     PMEM/DMEM and jumps to PMEM 0x000002d0.
"""
from __future__ import annotations

import argparse
import collections
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import struct
import sys

HDR_FMT = "<8I"
HDR_SIZE = 32
TYPE_NAMES = {1: "PMEM", 2: "DMEM"}


@dataclass
class DspSection:
    index: int
    offset: int
    sec_type: int
    size: int
    dst_addr: int
    payload: bytes


def parse_container(data: bytes) -> tuple[list[DspSection], int]:
    sections: list[DspSection] = []
    off = 0
    idx = 0
    while off + HDR_SIZE <= len(data):
        w = struct.unpack_from(HDR_FMT, data, off)
        sec_type, size, dst_addr = w[0], w[1], w[2]
        if sec_type == 0 and size == 0 and dst_addr == 0 and all(x == 0 for x in w[3:]):
            return sections, off
        if sec_type not in (1, 2):
            raise ValueError(
                f"Unexpected section type {sec_type:#x} at offset {off:#x} "
                "(unexpected section header; check container alignment/staging)"
            )
        if any(x != 0 for x in w[3:]):
            raise ValueError(f"Non-zero reserved words at offset {off:#x}: {w[3:]}")
        end = off + HDR_SIZE + size
        if end > len(data):
            raise ValueError(f"Truncated section {idx} at {off:#x}: needs {end}, file has {len(data)}")
        sections.append(DspSection(idx, off, sec_type, size, dst_addr, data[off + HDR_SIZE : end]))
        off = end
        idx += 1
    raise ValueError("Missing 32-byte zero terminator")


def pack_container(sections: list[tuple[int, int, bytes]]) -> bytes:
    out = bytearray()
    for sec_type, dst_addr, payload in sections:
        out.extend(struct.pack(HDR_FMT, sec_type, len(payload), dst_addr, 0, 0, 0, 0, 0))
        out.extend(payload)
    out.extend(b"\x00" * HDR_SIZE)
    return bytes(out)


def cmd_inspect(path: Path, show_opcodes: bool) -> int:
    data = path.read_bytes()
    secs, end_off = parse_container(data)
    pmem_bytes = sum(s.size for s in secs if s.sec_type == 1)
    dmem_bytes = sum(s.size for s in secs if s.sec_type == 2)
    boot_secs = [s for s in secs if s.dst_addr == 0x73340000]

    print(f"File       : {path} ({len(data)} B, sha256={hashlib.sha256(data).hexdigest()[:16]})")
    print(f"Sections   : {len(secs)} (PMEM={pmem_bytes} B, DMEM={dmem_bytes} B)")
    print(f"Terminator : offset 0x{end_off:x} (trailing bytes={len(data) - end_off})")
    if boot_secs:
        b0 = boot_secs[0]
        print(f"Bootstrap  : sec {b0.index} @ dst=0x{b0.dst_addr:08x}, size=0x{b0.size:x} ({b0.size} B)")

    # Group contiguous spans by (type, region)
    spans: list[tuple[int, int, int, int]] = []
    for s in secs:
        if spans and spans[-1][0] == s.sec_type and spans[-1][2] == s.dst_addr:
            t, st, _, cnt = spans[-1]
            spans[-1] = (t, st, s.dst_addr + s.size, cnt + 1)
        else:
            spans.append((s.sec_type, s.dst_addr, s.dst_addr + s.size, 1))

    print("\nContiguous memory spans:")
    for t, st, en, cnt in spans:
        print(f"  {TYPE_NAMES[t]:4s}  0x{st:08x}..0x{en:08x}  ({en - st:7d} B, {cnt:2d} sec)")

    if show_opcodes:
        code = b"".join(s.payload for s in secs if s.sec_type == 1)
        u16s = struct.unpack("<" + "H" * (len(code) // 2), code)
        top = collections.Counter(u16s).most_common(12)
        print("\nTop 16-bit PMEM words (CEVA VLIW fingerprint):")
        print("  " + ", ".join(f"0x{w:04x}:{n}" for w, n in top))
    return 0


def cmd_unpack(path: Path, out_dir: Path) -> int:
    data = path.read_bytes()
    secs, _ = parse_container(data)
    out_dir.mkdir(parents=True, exist_ok=True)
    manifest = []
    for s in secs:
        kind = TYPE_NAMES[s.sec_type].lower()
        fname = f"sec_{s.index:02d}_{kind}_{s.dst_addr:08x}.bin"
        (out_dir / fname).write_bytes(s.payload)
        manifest.append({
            "index": s.index,
            "type": s.sec_type,
            "dst_addr": f"0x{s.dst_addr:08x}",
            "size": s.size,
            "file": fname,
        })
    (out_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(f"[ok] Unpacked {len(secs)} sections -> {out_dir}")
    return 0


def cmd_pack(manifest_path: Path, out_path: Path) -> int:
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    base = manifest_path.parent
    items: list[tuple[int, int, bytes]] = []
    for entry in manifest:
        payload = (base / entry["file"]).read_bytes()
        items.append((int(entry["type"]), int(entry["dst_addr"], 0), payload))
    blob = pack_container(items)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(blob)
    print(f"[ok] Packed {len(items)} sections -> {out_path} ({len(blob)} B, sha256={hashlib.sha256(blob).hexdigest()[:16]})")
    return 0


def cmd_verify_roundtrip(path: Path) -> int:
    orig = path.read_bytes()
    secs, end_off = parse_container(orig)
    rebuilt = pack_container([(s.sec_type, s.dst_addr, s.payload) for s in secs])
    if rebuilt != orig:
        print(f"MISMATCH: orig={len(orig)} B, rebuilt={len(rebuilt)} B (end_off=0x{end_off:x})", file=sys.stderr)
        return 1
    print(f"[ok] Byte-exact round-trip verified for {path.name} ({len(orig)} B, {len(secs)} sections)")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Sparrow2 CEVA DSP container tool.")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p_ins = sub.add_parser("inspect", help="Inspect sections and memory spans.")
    p_ins.add_argument("input", type=Path)
    p_ins.add_argument("--opcodes", action="store_true", help="Print top 16-bit PMEM opcode words.")

    p_unp = sub.add_parser("unpack", help="Unpack all sections + manifest.json.")
    p_unp.add_argument("input", type=Path)
    p_unp.add_argument("out_dir", type=Path)

    p_pk = sub.add_parser("pack", help="Repack manifest.json + section binaries into Sparrow2 DSP container format.")
    p_pk.add_argument("manifest", type=Path)
    p_pk.add_argument("output", type=Path)

    p_rt = sub.add_parser("verify-roundtrip", help="Verify parse -> pack reproduces input byte-for-byte.")
    p_rt.add_argument("input", type=Path)

    args = ap.parse_args()
    if args.cmd == "inspect":
        return cmd_inspect(args.input, args.opcodes)
    if args.cmd == "unpack":
        return cmd_unpack(args.input, args.out_dir)
    if args.cmd == "pack":
        return cmd_pack(args.manifest, args.output)
    if args.cmd == "verify-roundtrip":
        return cmd_verify_roundtrip(args.input)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
