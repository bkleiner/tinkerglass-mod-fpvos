#!/usr/bin/env python3
"""
Error correction on the CEVA-XC4500: the layered min-sum decoder of service/ar8030_ldpc.c for two code words at once.

A 32-bit lane holds the same bit of both words (int16 each), 6 vectors a column of 96. So a turned column begins at a multiple of 4
bytes, which a vector load can do. Each column lies twice in a row, so the turned one is in one piece. It stays as the last row
of a pass turned it, and starts that way, so every pass is the same: tables() has the addresses.

There is no vector compare: a minimum is a sum with a masked difference. Nothing is clamped: a message is at most 3500 and a
column has at most 6, so a sum stays within 127 + 21000.

SPDX-License-Identifier: AGPL-3.0-or-later
"""
from __future__ import annotations

import pathlib
import random
import re
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "sdk"))
import ceva_asm as ca  # noqa: E402

Z, COLS, VECS = 96, 24, 6
COL = 2 * VECS * 64             # bytes a column takes: it lies there twice
CAP = 4000                      # a value counts as this at most
LESS = {"r12": 3, "r34": 2, "r23": 2}   # what a row says counts by 1/2^this less: k_code[].less in ar8030_ldpc.c


def base_matrices() -> dict[str, list[list[int]]]:
    """Rates 1/2, 3/4 and 2/3, from the C decoder."""
    s = (HERE.parents[1] / "service" / "ar8030_ldpc.c").read_text()
    out = {}
    for rate, name in (("r12", "k_base"), ("r34", "k_base34"), ("r23", "k_base23")):
        b = re.search(name + r"\[[^=]*= \{\n(.*?)\n\};", s, re.S).group(1)
        out[rate] = [[int(v) for v in re.findall(r"-?\d+", line)] for line in b.split("\n")]
        assert all(len(r) == COLS for r in out[rate])
    return out


def frames(base: list[list[int]]) -> list[int]:
    """How far each column is turned between passes: as its last row leaves it."""
    return [[r[c] for r in base if r[c] >= 0][-1] for c in range(COLS)]


def tables(base: list[list[int]], llr: int) -> tuple[list[int], list[int]]:
    """Words for the decoder and the check. Decoder, for each row: its edges, where each one's column is read, where it is written.
    Check, for each row: its edges, where each is read."""
    now = frames(base)
    start = list(now)
    dec, chk = [], []
    for r in base:
        cols = [c for c in range(COLS) if r[c] >= 0]
        dec += [len(cols) - 1] + [llr + c * COL + 4 * ((r[c] - now[c]) % Z) for c in cols] + [llr + c * COL for c in cols]
        chk += [len(cols) - 1] + [llr + c * COL + 4 * ((r[c] - start[c]) % Z) for c in cols]
        for c in cols:
            now[c] = r[c]
    assert now == start
    return dec, chk


class NoRegister(Exception):
    pass


class Sched:
    """Straight-line vector code: operations on values, put into packets by the longest way to the end, registers given on the way.
    One VB operation a packet, and two loads or a store and a load; a second operand from vi8 on takes
    an extension word that nothing else can stand beside. Loads and stores through one pointer keep their order."""
    LAT = {"vxor": 2, "ld": 1, "mul": 5}
    SHIFT = {"vshiftw": lambda v, vc, d: ca.enc_vb_vshiftw(v, vc, d), "lshiftw": lambda v, vc, d: ca.enc_vb_vshiftw(v, vc, d, logical=True),
             "lshift": lambda v, vc, d: ca.enc_vb_vshift(v, vc, d, logical=True), "ashift": lambda v, vc, d: ca.enc_vb_vshift(v, vc, d)}

    def __init__(self, regs: list[str]) -> None:
        self.regs, self.ops, self.extra, self.end = regs, [], {}, None

    def _op(self, kind: str, *args, out: bool = True) -> int:
        self.ops.append((kind, args, out))
        return len(self.ops) - 1

    def ld(self, ptr: int) -> int:
        return self._op("ld", ptr)

    def st(self, v: int, ptr: int) -> None:
        self._op("st", v, ptr, out=False)

    def alu(self, op: str, x, y) -> int:
        return self._op(op, x, y)

    def shr(self, x: int, vc: int, how: str = "vshiftw") -> int:
        return self._op(how, x, vc)

    def mul(self, x: int, by: str | int) -> int:
        """x times the conjugate of a constant in vi0..vi11, or of a value."""
        return self._op("mul", x, by)

    def scalar(self, unit: str, enc, after=(), before_end: int = 0) -> int:
        """An encoder (given the LS unit, if it is a load) for "ls", "sc" or "m"; `after`: (operation, packets between)."""
        self.ops.append(("scalar", (unit, enc, tuple(after), before_end), False))
        return len(self.ops) - 1

    def need(self, i: int, after: int, dist: int) -> None:
        self.extra.setdefault(i, []).append((after, dist))

    def run(self, a: ca.CevaAsm, seed: int = 0, keep: int = 5) -> int:
        """`seed` shuffles the order a little, `keep` registers are not for loads: search() finds the best pair."""
        ops, n = list(self.ops), len(self.ops)
        rnd = random.Random(seed)
        val = lambda i: [x for x in (ops[i][1][:1] if ops[i][0] == "st" or ops[i][0] in self.SHIFT else () if ops[i][0] in ("ld", "scalar") else ops[i][1])
                         if isinstance(x, int)]
        users = [[] for _ in range(n)]
        for i in range(n):
            for x in val(i):
                users[x].append(i)
        order, last = {}, {}
        for i, (k, args, _) in enumerate(ops):
            if k in ("ld", "st"):
                p = args[0] if k == "ld" else args[1]
                if p in last:
                    order[i] = last[p]
                last[p] = i
        extra = {i: (list(ops[i][1][2]) if ops[i][0] == "scalar" else []) + self.extra.get(i, []) for i in range(n)}
        lat = lambda i: self.LAT.get(ops[i][0], 3)
        prio = [0] * n
        after = {v: k for k, v in order.items()}
        for i in reversed(range(n)):
            prio[i] = max([prio[u] + lat(i) for u in users[i]] + ([prio[after[i]] + 1] if i in after else []) + [1])
        for i in range(n):                      # what vector code waits for goes first
            if ops[i][0] == "scalar":
                prio[i] = 1000 if not ops[i][1][2] or ops[i][1][3] == 0 else 500
        if seed:
            prio = [p + rnd.uniform(0, 1 + seed % 12) for p in prio]
        when, reg = {}, {}
        free = {r: 0 for r in self.regs}            # register: from which packet on it may be written
        left = [len(u) for u in users]
        t, packets = 0, []
        while len(when) < n:
            ready = sorted((i for i in range(n) if i not in when and all(x in when and when[x] + lat(x) <= t for x in val(i))
                            and (i not in order or when.get(order[i], t) < t)
                            and all(x in when and when[x] + d <= t for x, d in extra[i])), key=lambda i: (-prio[i], i))
            vb = store = loads = wide = sc = m = 0
            pkt = []
            for i in ready:
                k, args, out = ops[i]
                if k == "scalar":
                    unit = args[0]
                    if wide or unit == "ls" and loads + store >= 2 or unit == "sc" and sc or unit == "m" and m:
                        continue
                    when[i] = t
                    loads, sc, m = loads + (unit == "ls"), sc + (unit == "sc"), m + (unit == "m")
                    pkt.append(i)
                    continue
                if k == "ld" and loads + store >= 2 or k == "st" and (store or loads >= 2) or k not in ("ld", "st") and vb:
                    continue
                num = [ca.resolve_vreg(reg[x] if isinstance(x, int) else x) for x in args if not ((k in ("ld", "st") or k in self.SHIFT) and x is not args[0])] \
                    if k != "ld" else []
                if k in ("vadd16", "vadd32", "vand", "vxor") and num[1] >= 8 > num[0]:
                    ops[i] = (k, args[::-1], out)
                    num.reverse()
                long = k in ("vadd16", "vadd32", "vsub16", "vand", "vxor") and num[1] >= 8 or k == "mul"
                if long and pkt or wide and k in ("st", "ld"):
                    continue
                if out:
                    # Loads must leave room for what is under way: the last registers are for the arithmetic
                    can = [r for r, f in free.items() if f <= t and (k not in ("ld", "mul") and not any(ops[u][0] == "mul" for u in users[i]) or not r.startswith("vo"))]
                    if len([r for r, f in free.items() if f <= t]) <= (keep if k == "ld" else 0) or not can:
                        continue
                    stored = any(ops[u][0] == "st" for u in users[i])
                    second = any(ops[u][0] == "vsub16" and ops[u][1][1] == i for u in users[i])
                    r = max(can, key=lambda r: ((ca.resolve_vreg(r) % 4 == 0) == stored, (ca.resolve_vreg(r) < 8) == second, -free[r]))
                    reg[i], free[r] = r, 1 << 30
                when[i] = t
                wide += long
                vb, store, loads = vb + (k not in ("ld", "st")), store + (k == "st"), loads + (k == "ld")
                pkt.append(i)
            for i in pkt:
                for x in val(i):
                    left[x] -= 1
                    if not left[x]:
                        free[reg[x]] = t + 1
            enc, unit = [], 1 if store else 0
            for i in sorted(pkt, key=lambda i: {"st": 0, "ld": 2, "scalar": 3}.get(ops[i][0], 1)):
                k, args, _ = ops[i]
                name = lambda x: reg[x] if isinstance(x, int) else x
                if k == "scalar":
                    enc.append(args[1](unit) if args[0] == "ls" else args[1]())
                    unit += args[0] == "ls"
                elif k == "ld":
                    enc.append(ca.enc_vlddw(args[0], reg[i], mode="s0", unit=unit))
                    unit += 1
                elif k == "st":
                    enc.append(ca.enc_vstdw(reg[args[0]], args[1], mode="s0"))
                elif k in self.SHIFT:
                    enc.append(self.SHIFT[k](reg[args[0]], args[1], reg[i]))
                elif k == "mul":
                    enc.append(ca.enc_va_vmpyxp_conj(reg[args[0]], name(args[1]), reg[i]))
                else:
                    enc.append(ca.enc_vb_alu(k, name(args[0]), name(args[1]), reg[i]))
            packets.append(enc)
            t += 1
            if t > 400:
                raise NoRegister
        # What the scalar operations set for the next pass is ready in time; two empty packets follow a loop's last one
        wait = max([when[i] + ops[i][1][3] - 2 for i in range(n) if ops[i][0] == "scalar" and ops[i][1][3]] + [0])
        packets += [[]] * (wait - t)
        for i, enc in enumerate(packets):
            if i == len(packets) - 1 and self.end:
                a.label(self.end)
            if enc:
                a.pkt(*enc)
            else:
                a.nop(1)
        return len(packets)


FREE = [f"vi{i}" for i in range(12)] + [f"vo{i}" for i in range(4)]
# Scalar registers. r6 = the table, r7 = what the row said; the kernels have r0..r5
A_WORD, A_EDGES, A_TWICE, A_STATE, A_MID, A_VALS, A_DOWN, A_ROWS = 3, 2, 5, 8, 9, 10, 11, 12
mov = lambda src, dst: lambda: ca.enc_mov_a_to_sc(src, dst)
next_word = lambda unit: ca.enc_ldw(6, A_WORD, post_inc=True, unit=unit)
through = lambda s, ptr: [i for i, (k, a, _) in enumerate(s.ops) if k == "ld" and a[0] == ptr or k == "st" and a[1] == ptr]


def kernel_in(a: ca.CevaAsm, *how: int, end: str | None = None) -> int:
    """An edge into its row: column (r0) less what the row said (r1); value, size and sign to (r2); least, next and sign so far
    from (r3) to (A_STATE). vc0 = -15. Sets r0 and r3 for the next edge."""
    s = Sched(FREE)
    s.end = end
    s.scalar("sc", mov(A_STATE, "r5"))
    for _ in range(VECS):
        t = s.alu("vsub16", s.ld(0), s.ld(1))
        g = s.shr(t, 0)
        size = s.alu("vsub16", s.alu("vxor", t, g), g)
        least, nxt, odd = s.ld(3), s.ld(3), s.ld(3)
        d = s.alu("vsub16", size, least)
        d = s.alu("vand", d, s.shr(d, 0))
        up = s.alu("vsub16", size, d)
        e = s.alu("vsub16", up, nxt)
        e = s.alu("vand", e, s.shr(e, 0))
        for v in (t, size, g):
            s.st(v, 2)
        for v in (s.alu("vadd16", least, d), s.alu("vadd16", nxt, e), s.alu("vxor", odd, g)):
            s.st(v, 5)
    s.need(through(s, 5)[0], 0, 3)
    word = s.scalar("ls", next_word)
    s.scalar("sc", mov(A_WORD, "r0"), [(word, 5), (through(s, 0)[-1], 1)], 3)
    s.scalar("sc", mov(A_STATE, "r3"), [(through(s, 3)[-1], 1)], 3)
    return s.run(a, *how)


def kernel_mid(a: ca.CevaAsm, *how: int, end: str | None = None) -> int:
    """Between: least and next times 1 - 1/2^LESS (vc1 = -LESS); (r3) to (r5): least + 1, that of least, the difference, sign. vo3 = ones."""
    s = Sched(FREE[:-1])
    s.end = end
    for _ in range(VECS):
        least, nxt, odd = s.ld(3), s.ld(3), s.ld(3)
        lo = s.alu("vsub16", least, s.shr(least, 1))
        hi = s.alu("vsub16", nxt, s.shr(nxt, 1))
        for v in (s.alu("vadd16", "vo3", least), lo, s.alu("vsub16", hi, lo), odd):
            s.st(v, 5)
    return s.run(a, *how)


def kernel_out(a: ca.CevaAsm, *how: int, end: str | None = None) -> int:
    """And back out: from (r2) and (r3); what the row says to (r1), the column to where A_WORD says, twice. Loads the next word,
    sets r3 for the next edge."""
    s = Sched(FREE)
    s.end = end
    to = s.scalar("sc", mov(A_WORD, "r0"))
    twice = s.scalar("m", lambda: ca.enc_add(A_WORD, A_DOWN, A_TWICE))
    also = s.scalar("sc", mov(A_TWICE, "r4"), [(twice, 5)])
    s.scalar("ls", next_word, [(to, 1), (twice, 1)], 5)
    for _ in range(VECS):
        t, size, g = s.ld(2), s.ld(2), s.ld(2)
        over, lo, more, odd = s.ld(3), s.ld(3), s.ld(3), s.ld(3)
        c = s.alu("vsub16", size, over)
        m = s.alu("vadd16", lo, s.alu("vand", s.shr(c, 0), more))
        ng = s.alu("vxor", g, odd)
        m = s.alu("vsub16", s.alu("vxor", m, ng), ng)
        o = s.alu("vadd16", m, t)
        s.st(m, 1)
        s.st(o, 0)
        s.st(o, 4)
    s.need(through(s, 0)[0], to, 3)
    s.need(through(s, 4)[0], also, 3)
    s.scalar("sc", mov(A_MID, "r3"), [(through(s, 3)[-1], 1)], 3)
    return s.run(a, *how)


HOW = {"in": (29, 4), "mid": (6, 3), "out": (249, 4)}      # search()'s


class Place:
    """Where the decoder's memory is. All in vectors but the tables."""
    def __init__(self, llr: int, work: int) -> None:
        self.llr = llr                          # 24 columns, each twice
        self.said = work                        # 88 edges
        self.vals = self.said + 88 * VECS * 64  # 15 edges: value, size, sign
        self.first = self.vals + 15 * 3 * VECS * 64     # least, next, sign to begin with
        self.state = self.first + 3 * VECS * 64
        self.mid = self.state + 3 * VECS * 64
        self.ones = self.mid + 4 * VECS * 64
        self.sums = self.ones + 64
        self.end = self.sums + 64

    def consts(self) -> dict[int, int]:
        out = {self.first + 4 * k: 0 if k // 16 % 3 == 2 else CAP * 0x10001 for k in range(3 * VECS * 16)}
        out.update({self.ones + 4 * k: 0x10001 for k in range(16)})
        return out


def emit_check(a: ca.CevaAsm, label: str, base: list[list[int]], p: Place) -> None:
    """a0 = how many checks fail: the low half's word, the high half's << 16. Straight through, 7 packets an edge.
    vi6..11: a row's sums, vo0..2: the counts."""
    _, chk = tables(base, p.llr)
    rows, i = [], 0
    while i < len(chk):
        rows.append(chk[i + 1:i + 2 + chk[i]])
        i += 2 + chk[i]
    at = [x for r in rows for x in r]
    a.label(label)
    a.vmovi(-15, 2)
    a.mov32_r(64, "s0")
    a.mov32_r(at[0], 0)
    for k in range(3):
        a.vxor(f"vo{k}", f"vo{k}", f"vo{k}")
    e = 0
    ld = lambda e, v: ca.enc_vlddw(e % 2, v, mode="s0", unit=1)
    nxt = lambda e: a.mov32_r(at[e], e % 2) if e < len(at) else a.nop(1)
    for n, r in enumerate(rows):
        for k in range(VECS):                   # the first edge; the row before is counted
            if n:
                a.pkt(ca.enc_vb_alu("vadd16", f"vo{k % 3}", f"vi{k}", f"vo{k % 3}"), ld(e, f"vi{6 + k}"))
            else:
                a.vlddw(e % 2, f"vi{6 + k}", mode="s0", unit=1)
            if k == 2:
                nxt(e + 1)
        e += 1
        a.vlddw(e % 2, "vi0", mode="s0", unit=1)
        for j in range(1, len(r)):
            for k in range(VECS):
                x = ca.enc_vb_alu("vxor", f"vi{6 + k}", f"vi{k}", f"vi{6 + k}")
                more = k < VECS - 1 or j < len(r) - 1
                a.pkt(x, ld(e + (k == VECS - 1), f"vi{(k + 1) % VECS}")) if more else a.emit(x)
                if k == 2:
                    nxt(e + 1)
            e += 1
        for k in range(VECS):
            a.vshiftw(f"vi{6 + k}", 2, f"vi{k}", logical=True)
    for k in range(VECS):
        a.vadd16(f"vo{k % 3}", f"vi{k}", f"vo{k % 3}")
    a.nop(2)
    a.vadd16("vo0", "vo1", "vi0")
    a.nop(2)
    a.vadd16("vo2", "vi0", "vi0")
    a.mov32_r(p.sums, 1)
    a.nop(2)
    a.vstdw("vi0", 1)
    a.nop(1)
    a.mov32_r(p.sums, 2)
    a.nop(2)
    # 16 words, four sums by turns
    for k in range(4):
        a.ldw(2, k, post_inc=True)
    a.nop(1)
    for k in range(4, 16):
        a.ldw(2, 4 + k % 4, post_inc=True)
        if k % 4 == 3:
            a.nop(1)
        if k % 4 == 3:
            a.nop(3)
            for q in range(4):
                a.add(q, 4 + q, q)
    a.nop(4)
    a.add(0, 1, 0)
    a.add(2, 3, 2)
    a.nop(4)
    a.add(0, 2, 0)
    a.nop(4)
    a.ret()
    a.nop(2)


def emit_pass(a: ca.CevaAsm, label: str, p: Place) -> None:
    """One pass over all rows: r6 = the decoder's table, a12 = its rows, vc1 = -LESS of its code."""
    a.label(label)
    a.mov32_r(64, "s0")
    a.vmovi(-15, 0)
    a.ldw(6, A_WORD, post_inc=True)
    a.mov32_r(p.said, 7)
    a.mov32_d(p.state, A_STATE)
    a.mov32_d(p.mid, A_MID)
    a.mov32_d(p.vals, A_VALS)
    a.mov32_d(COL // 2, A_DOWN)
    a.nop(3)

    a.label(f"{label}_row")                     # A_WORD = its edges - 1
    a.mov_a_to_a(A_EDGES, A_WORD)
    a.mov_lci0(A_WORD)
    a.ldw(6, A_WORD, post_inc=True)
    a.mov32_r(p.first, 3)
    a.mov_a_to_sc(A_VALS, "r2")
    a.mov_r_r(1, 7)
    a.nop(2)
    a.mov_a_to_sc(A_WORD, "r0")
    a.nop(2)
    a.bkrep(f"{label}_in")
    kernel_in(a, *HOW["in"], end=f"{label}_in")
    a.nop(2)
    a.mov32_r(p.ones, 4)
    a.mov_a_to_sc(A_STATE, "r3")
    a.mov_a_to_sc(A_MID, "r5")
    a.nop(2)
    a.vlddw(4, "vo3", mode="s0")
    kernel_mid(a, *HOW["mid"])
    a.mov_lci0(A_EDGES)
    a.mov_a_to_sc(A_VALS, "r2")
    a.mov_r_r(1, 7)
    a.mov_a_to_sc(A_MID, "r3")
    a.nop(2)
    a.bkrep(f"{label}_out")
    kernel_out(a, *HOW["out"], end=f"{label}_out")
    a.nop(2)
    a.sub_imm(A_ROWS, 1, A_ROWS)
    a.mov_r_r(7, 1)
    a.nop(4)
    a.cmp_eq_zero(A_ROWS, pr=0)
    a.nop(3)
    a.br(f"{label}_done", cc="pr0")
    a.nop(4)
    a.br(f"{label}_row")
    a.nop(4)
    a.label(f"{label}_done")
    a.ret()
    a.nop(2)


def search(kernel, tries: int) -> tuple[int, int, int]:
    """(packets, seed, keep) of the shortest."""
    best = (1 << 30, 0, 0)
    for seed in range(tries):
        for keep in range(3, 10):
            try:
                best = min(best, (kernel(ca.CevaAsm(0x10000), seed, keep), seed, keep))
            except NoRegister:
                pass
    return best


def model(base: list[list[int]], llr: list[int], said: dict, less: int) -> list[int]:
    """A pass of the C decoder over one word, its columns not turned."""
    llr = list(llr)
    for r, row in enumerate(base):
        cols = [c for c in range(COLS) if row[c] >= 0]
        for i in range(Z):
            at = [c * Z + (i + row[c]) % Z for c in cols]
            t = [llr[x] - said.get((r, c, i), 0) for x, c in zip(at, cols)]
            size = sorted([min(abs(v), CAP) for v in t] + [CAP, CAP])
            least, nxt = size[0], size[1]
            neg = sum(v < 0 for v in t) & 1
            for x, c, v in zip(at, cols, t):
                m = nxt if abs(v) <= least else least
                m -= m >> less
                m = -m if neg ^ (v < 0) else m
                said[r, c, i] = m
                llr[x] = v + m
                assert abs(llr[x]) < 32768
    return llr


def failing(base: list[list[int]], llr: list[int]) -> int:
    return sum(sum(llr[c * Z + (i + v) % Z] < 0 for c, v in enumerate(row) if v >= 0) & 1 for row in base for i in range(Z))


def verify() -> None:
    import ceva_sim
    import dsp_kernels as kern  # noqa: F401
    rnd = random.Random(5)
    p, table = Place(0x20000, 0x25000), 0x40000
    for rate, base in base_matrices().items():
        a = ca.CevaAsm(0x1000)
        a.vec_init(enable_stride=True, include_modg=True)
        a.sp_init_dmem()
        a.nop(3)
        a.call_label("check")
        a.nop(3)
        a.mov32_r(0x100, 0)
        a.nop(4)
        a.stw(0, 0)
        a.mov32_r(table, 6)
        a.mov32_d(len(base), A_ROWS)
        a.vmovi(-LESS[rate], 1)
        a.nop(4)
        a.label("start")
        a.call_label("pass")
        a.nop(3)
        a.label("stop")
        a.nop(4)
        a.halt()
        emit_check(a, "check", base, p)
        emit_pass(a, "pass", p)
        _, words = a.finalize()
        s = ceva_sim.CevaSim(words, base_addr=0x1000, strict_timing=True)
        for at, v in p.consts().items():
            s.write_u32(at, v)
        for k, v in enumerate(tables(base, p.llr)[0]):
            s.write_u32(table + 4 * k, v)
        # The zero word is a code word; noise that turns a few per cent of the bits
        x = [[max(-127, min(127, round(rnd.gauss(40, sigma)))) for _ in range(COLS * Z)] for sigma in (24, 16)]
        turn = frames(base)
        said = [{}, {}]

        def put() -> None:
            for c in range(COLS):
                for i in range(Z):
                    w = sum((x[k][c * Z + (i + turn[c]) % Z] & 0xFFFF) << 16 * k for k in (0, 1))
                    s.write_u32(p.llr + c * COL + 4 * i, w)
                    s.write_u32(p.llr + c * COL + COL // 2 + 4 * i, w)
        put()
        for k in range(88 * VECS * 16):
            s.write_u32(p.said + 4 * k, 0)
        taken = []
        for n in range(4):
            want = [failing(base, v) for v in x]
            p0 = s.pkt
            s.halted = False
            s.run(start_addr=0x1000, stop_at={a.labels["start"]}, max_packets=100000)
            mid = s.pkt
            got = s.read_u32(0x100)
            assert [got & 0xFFFF, got >> 16] == want, (got, want)
            s.run(start_addr=a.labels["start"], stop_at={a.labels["stop"]}, max_packets=100000)
            taken.append((want, mid - p0, s.pkt - mid))
            x = [model(base, x[k], said[k], LESS[rate]) for k in (0, 1)]
            for c in range(COLS):
                for i in range(2 * Z):
                    w = s.read_u32(p.llr + c * COL + 4 * i)
                    for k in (0, 1):
                        v = w >> 16 * k & 0xFFFF
                        assert v == x[k][c * Z + (i + turn[c]) % Z] & 0xFFFF, (rate, n, c, i, k)
        print(f"{rate}: bit-exact; checks failing, packets for the check, for the pass:", *taken)
        print(f"  code {len(words) * 2} bytes")


if __name__ == "__main__":
    if len(sys.argv) > 1:
        for f in (kernel_in, kernel_mid, kernel_out):
            print(f.__name__, "packets, seed, keep:", search(f, int(sys.argv[1])))
    verify()
