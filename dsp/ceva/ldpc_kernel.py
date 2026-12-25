#!/usr/bin/env python3
"""
Error correction on the CEVA-XC4500: the layered min-sum decoder of service/ar8030_ldpc.c for two code words at once.

A 32-bit lane holds the same bit of both words (int16 each), 6 vectors a column of 96. So a turned column begins at a multiple of 4
bytes, which a vector load can do. Each column lies twice in a row, so the turned one is in one piece. It stays as the last row
of a pass turned it, and starts that way, so every pass is the same: tables() has the addresses.

Nothing is clamped: a message is at most 3500 and a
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
    an extension word that nothing else can stand beside. Loads and stores through one pointer keep their order. `beside`: what the SDK's
    transforms, which run on the goggles, have beside a product may stand there: one load or store on LS0, and a shift."""
    beside = False
    LAT = {"vxor": 2, "ld": 1, "mul": 5}
    SHIFT = {"vshiftw": lambda v, vc, d: ca.enc_vb_vshiftw(v, vc, d), "lshiftw": lambda v, vc, d: ca.enc_vb_vshiftw(v, vc, d, logical=True),
             "lshift": lambda v, vc, d: ca.enc_vb_vshift(v, vc, d, logical=True), "ashift": lambda v, vc, d: ca.enc_vb_vshift(v, vc, d)}

    def __init__(self, regs: list[str]) -> None:
        self.regs, self.ops, self.extra, self.end, self.plain = regs, [], {}, None, set()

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

    def mul(self, x: int, by: str | int, conj: bool = True) -> int:
        """x times the conjugate of a constant in vi0..vi11, or of a value; or times that itself."""
        i = self._op("mul", x, by)
        if not conj:
            self.plain.add(i)
        return i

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
        when, reg, tailed = {}, {}, set()
        free = {r: 0 for r in self.regs}            # register: from which packet on it may be written
        left = [len(u) for u in users]
        t, packets = 0, []
        while len(when) < n:
            ready = sorted((i for i in range(n) if i not in when and all(x in when and when[x] + lat(x) <= t for x in val(i))
                            and (i not in order or when.get(order[i], t) < t)
                            and all(x in when and when[x] + d <= t for x, d in extra[i])), key=lambda i: (-prio[i], i))
            vb = store = loads = wide = sc = m = va = 0
            pkt = []
            for i in ready:
                k, args, out = ops[i]
                if k == "scalar":
                    unit = args[0]
                    if wide or va or unit == "ls" and loads + store >= 2 or unit == "sc" and sc or unit == "m" and m:
                        continue
                    when[i] = t
                    loads, sc, m = loads + (unit == "ls"), sc + (unit == "sc"), m + (unit == "m")
                    pkt.append(i)
                    continue
                if k == "ld" and loads + store >= 2 or k == "st" and (store or loads >= 2) or k not in ("ld", "st") and (va if k == "mul" and self.beside else vb):
                    continue
                shift = k in ("vshiftw", "lshiftw")
                if va and (loads + store if k in ("ld", "st") else not shift):
                    continue
                num = [ca.resolve_vreg(reg[x] if isinstance(x, int) else x) for x in args if not ((k in ("ld", "st") or k in self.SHIFT) and x is not args[0])] \
                    if k != "ld" else []
                if k in ("vadd16", "vadd32", "vand", "vxor") and num[1] >= 8 > num[0]:
                    ops[i] = (k, args[::-1], out)
                    num.reverse()
                long = k in ("vadd16", "vadd32", "vsub16", "vand", "vxor") and num[1] >= 8 or k == "mul"
                if k == "mul" and self.beside:
                    if sc or m or loads + store > 1 or any(ops[x][0] not in ("ld", "st", "vshiftw", "lshiftw") for x in pkt) \
                            or any(ops[x][0] == "st" and ca.resolve_vreg(reg[ops[x][1][0]]) % 4 for x in pkt) or any(x in tailed for x in pkt):
                        continue
                    long = False
                elif long and pkt or wide and k in ("st", "ld") or va and k == "st" and num[0] % 4:
                    continue
                if out:
                    # Loads must leave room for what is under way: the last registers are for the arithmetic
                    can = [r for r, f in free.items() if f <= t and (k not in ("ld", "mul") and not any(ops[u][0] == "mul" for u in users[i]) or not r.startswith("vo"))]
                    if len([r for r, f in free.items() if f <= t]) <= (keep if k == "ld" else 0) or not can:
                        continue
                    stored = any(ops[u][0] == "st" for u in users[i])
                    second = any(ops[u][0] == "vsub16" and ops[u][1][1] == i for u in users[i])
                    r = max(can, key=lambda r: ((ca.resolve_vreg(r) % 4 == 0) == stored, (ca.resolve_vreg(r) < 8) == second, -free[r]))
                    if shift and len(self.SHIFT[k](reg[args[0]], args[1], r)) > 2:
                        if va:
                            continue
                        tailed.add(i)
                    reg[i], free[r] = r, 1 << 30
                when[i] = t
                if k == "mul" and self.beside:
                    va += 1
                    pkt.append(i)
                    continue
                wide += long
                vb, store, loads = vb + (k not in ("ld", "st")), store + (k == "st"), loads + (k == "ld")
                pkt.append(i)
            for i in pkt:
                for x in val(i):
                    left[x] -= 1
                    if not left[x]:
                        free[reg[x]] = t + 1
            enc, unit = [], 1 if store else 0
            for i in sorted(pkt, key=lambda i: {"st": 0, "mul": 1, "ld": 3, "scalar": 4}.get(ops[i][0], 2)):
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
                    enc.append(ca.enc_va_vmpyxp(reg[args[0]], name(args[1]), reg[i], conj=i not in self.plain))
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
ONE, ONES = 15, -1              # vo3 is all ones in a pass; as an operand
# Scalar registers. r6 = the table, r7 = what the row said; the kernels have r0..r5
A_WORD, A_EDGES, A_TWICE, A_STATE, A_MID, A_VALS, A_DOWN, A_ROWS = 3, 2, 5, 8, 9, 10, 11, 12
mov = lambda src, dst: lambda: ca.enc_mov_a_to_sc(src, dst)
next_word = lambda unit: ca.enc_ldw(6, A_WORD, post_inc=True, unit=unit)
through = lambda s, ptr: [i for i, (k, a, _) in enumerate(s.ops) if k == "ld" and a[0] == ptr or k == "st" and a[1] == ptr]


def round_in() -> Round:
    """An edge into its row: column (r0) less what the row said (r1); size and value to (r2); least, next and sign so far from (r3) to
    (r5). A negative value's size is one less (ones' complement): the larger of value and ~value.
    Next is never below least, so the size has its place among the two by a minimum and a maximum. Of the sign only bit 15 counts."""
    ops = [("ld", 0), ("ld", 1), ("less", 0, 1), ("less", ONES, 2), ("vmax16", 2, 3),       # 2 value, 3 ~value, 4 size
           ("ld", 3), ("ld", 3), ("ld", 3),                                                 # least, next, sign
           ("vmin16", 6, 4), ("vmax16", 8, 5), ("vmin16", 5, 4), ("vxor", 7, 2),            # 9: next, 10: least
           ("st", 4, 2), ("st", 2, 2), ("st", 10, 5), ("st", 9, 5), ("st", 11, 5)]

    def scalars(at, m, lead):
        r0 = at[0][1] + 1
        return [(mov(A_WORD, "r0"), "sc", r0, at[0][0] + m - 3), (next_word, "ls", lead, r0 - 5)]
    return Round(ops, 5, scalars, spill=(2,), alone=True, back=(3, 5))


def kernel_mid(a: ca.CevaAsm, *how: int, end: str | None = None) -> int:
    """Between: least and next times 1 - 1/2^LESS (vc1 = -LESS): lo and hi. (r3) to (r5): lo, hi + least, the row's sign.
    Where they were, (r0), goes what the next row begins with; (r4): that for least or next, and for the sign."""
    s = Sched(FREE[:ONE])
    s.end = end
    cap, none = s.ld(4), s.ld(4)
    for _ in range(VECS):
        least, nxt, odd = s.ld(3), s.ld(3), s.ld(3)
        for v, read in ((cap, least), (cap, nxt), (none, odd)):
            s.st(v, 0)
            s.need(len(s.ops) - 1, read, 1)
        lo = s.alu("vsub16", least, s.shr(least, 1))
        hi = s.alu("vsub16", nxt, s.shr(nxt, 1))
        for v in (lo, s.alu("vadd16", hi, least), odd):
            s.st(v, 5)
    return s.run(a, *how)


def round_out() -> Round:
    """And back out: from (r2) and (r3); what the row says to (r1), the column to where A_WORD says, twice. Loads the next word. The row says hi where the size is the least, else lo: the larger of hi + least - size and lo. For another size
    is not below next, so hi + least - size is at most least - next / 2^LESS, which is not above lo."""
    ops = [("ld", 2), ("ld", 2), ("ld", 3), ("ld", 3), ("ld", 3),                           # size, value; lo, hi + least, sign
           ("less", 3, 0), ("vmax16", 5, 2),
           ("vxor", 1, 4), ("vshiftw", 7, 0), ("vxor", 6, 8), ("plus", 1, 9),
           ("st", 9, 1), ("st", 10, 0), ("st", 10, 4)]

    def scalars(at, m, lead):
        r0, r4 = (at[0][1] + 1 - m, at[0][0] - 3), (at[4][1] + 1 - m, at[4][0] - 3)
        return [(lambda: ca.enc_add(A_WORD, A_DOWN, A_TWICE), "m", 0, r4[1] - 5), (mov(A_TWICE, "r4"), "sc", *r4, (0, 5)),
                (mov(A_WORD, "r0"), "sc", *r0),
                (next_word, "ls", lead, m - 5, (0, 1), (2, 1))]
    return Round(ops, 4, scalars, alone=True, back=(3,))


HOW = {"in": 46582, "mid": (31, 3), "out": 14892}      # search()'s
SPILL = 6                       # vectors


class Round:
    """A loop's round of VECS vectors that all go through the same steps, one vector every `every` packets, and the next round begins
    before the last one is through: with one VB operation in every packet nothing waits. `ops`: a vector's, as Sched's:
    ("ld", pointer), ("st", value, pointer), ("vshiftw", value, vc), (alu, value, value); "plus" and "less" are the multiplier unit's, beside the VB one.
    `alone`: the vectors' loads and stores take every place, so the scalar load has a packet of its own, one more a round. `back`: pointers
    whose last access of a round takes them back to where it began (s1). The first `lead` packets of a round
    are the last ones of the loop's body; so they stand once before the loop, and after it they have run once too often: no store may be
    among them but through a pointer in `spill`."""
    LAT = {"vxor": 2, "vmin16": 2, "vmax16": 2, "ld": 1, "plus": 5, "less": 5}
    VA = ("plus", "less")

    def __init__(self, ops: list[tuple], every: int, scalars, spill: tuple = (), alone: bool = False, back: tuple = ()) -> None:
        self.ops, self.every, self.size, self.scalars, self.spill, self.alone, self.back = ops, every, every * VECS, scalars, spill, alone, back
        assert all(sum(o[0] in ("ld", "st") and o[-1] == p for o in ops) == 3 for p in back)

    def users(self) -> list[list[int]]:
        return [[j for j, o in enumerate(self.ops) if o[0] != "ld" and i in (o[1:2] if o[0] in ("st", "vshiftw") else o[1:])] for i in range(len(self.ops))]

    def vector(self, rnd: random.Random) -> list[int] | None:
        """When each operation of a vector goes, or nothing: every one as early as it can but for some chance."""
        ops, d = self.ops, self.every
        vb, va, mem, store = [0] * d, [0] * d, [0] * d, [0] * d
        idle = rnd.choice((0.0, 0.1, 0.25))
        users = self.users()
        lat = lambda x, o: 1 if o[0] == "st" else self.LAT.get(ops[x][0], 3)
        # Longest way to the end first
        far = [0.0] * len(ops)
        for i in reversed(range(len(ops))):
            far[i] = max([far[j] + self.LAT.get(ops[i][0], 3) for j in users[i]] + [0]) + rnd.uniform(0, 4)
        when = [None] * len(ops)
        ptr = [o[1] if o[0] == "ld" else o[2] if o[0] == "st" else None for o in ops]
        late = {p: rnd.randrange(4 * d) if rnd.random() < 0.7 else 0 for p in range(8)}     # a load that waits keeps no register
        pairs = d - sum(o[0] == "st" for o in ops)      # as many packets may hold two loads: every store needs one of its own
        for t in range(8 * d + 24):
            for i in sorted((i for i in range(len(ops)) if when[i] is None), key=lambda i: -far[i]):
                o, s = ops[i], t % d
                args = [x for x in (() if o[0] == "ld" else o[1:2] if o[0] in ("st", "vshiftw") else o[1:]) if x >= 0]
                if any(when[x] is None or when[x] + lat(x, o) > t for x in args) or rnd.random() < idle:
                    continue
                if ptr[i] is None:
                    unit = va if o[0] in self.VA else vb
                    if unit[s]:
                        continue
                    unit[s] = 1
                else:
                    if o[0] == "ld" and t < late[ptr[i]]:
                        continue
                    same = [j for j in range(len(ops)) if ptr[j] == ptr[i]]
                    before = [j for j in same if j < i]
                    if any(when[j] is None or when[j] >= t for j in before) or mem[s] >= 2 or o[0] == "st" and store[s] \
                            or before and t - when[before[0]] >= d:
                        continue
                    # A vector's stores go within `every` packets: the first one waits until the others can follow
                    if o[0] == "st" and any(when[ops[j][1]] is None or when[ops[j][1]] >= t + d - len(same) + k for k, j in enumerate(same)):
                        continue
                    if o[0] == "ld" and mem[s] > store[s]:
                        if not pairs:
                            continue
                        pairs -= 1
                    mem[s] += 1
                    store[s] += o[0] == "st"
                when[i] = t
            if None not in when:
                return when
        return None

    def registers(self, when: list[int], busy: set, rnd: random.Random, tight: bool):
        """A register for every value of the round, `busy`: the packets with something beside the VB operation; and which of those are full."""
        ops, d, m = self.ops, self.every, self.size
        users = self.users()
        taken = {r: set() for r in range(ONE)}
        reg = {}
        values = [(when[i] + v * d, i, v) for v in range(VECS) for i, o in enumerate(ops) if o[0] != "st"]
        hard = {}
        for i, o in enumerate(ops):
            if o[0] not in ("ld", "st", "vshiftw", *self.VA):
                hard.setdefault(o[2], []).append((i, o[1] if o[0] != "vsub16" else None))
                if o[0] != "vsub16":
                    hard.setdefault(o[1], []).append((i, o[2]))
        for t, i, v in sorted(values):
            span = {x % m for x in range(t, max(when[j] for j in users[i]) + v * d + 1)}
            # Both operands of a minimum or maximum are below 8
            low = any(ops[j][0] in ca.VB_MINMAX or (when[j] + v * d) % m in busy and (other is None or reg.get((other, v), 0) >= 8) for j, other in hard.get(i, ()))
            can = [r for r in range(8 if low else 12 if ops[i][0] == "ld" else ONE) if not taken[r] & span]
            if not can:
                return None
            stored = any(ops[j][0] == "st" for j in users[i])
            # The one whose gap this fills best; those below 8 are for who needs them
            gap = lambda r: next((k for k in range(m) if (t - 1 - k) % m in taken[r]), m)
            r = min(can, key=lambda r: ((not low and r < 8, gap(r)) if tight else ((r % 4 == 0) != stored, not low and r < 8), rnd.random()))
            taken[r] |= span
            reg[i, v] = r
        return reg

    def plan(self, seed: int):
        """(lead, packets of the body, packets of the lead), or nothing."""
        rnd = random.Random(seed)
        when = self.vector(rnd)
        if not when:
            return None
        ops, d, m = self.ops, self.every, self.size
        lead = max(max(when) + 1 - d, 0)
        if any(o[0] == "st" and o[2] not in self.spill and w < lead for o, w in zip(ops, when)):
            return None
        at = lambda p: [when[i] + v * d for v in range(VECS) for i, o in enumerate(ops) if o[0] == "ld" and o[1] == p or o[0] == "st" and o[2] == p]
        slots = [[] for _ in range(m)]          # (kind, operation, vector)
        for v in range(VECS):
            for i, o in enumerate(ops):
                slots[(when[i] + v * d) % m].append((i, v))
        extra, own = {}, None                   # own: the packet the scalar load goes before
        done = []                               # a scalar one may have to wait for those before it
        for enc, unit, lo, hi, *wait in self.scalars({p: (min(at(p)), max(at(p))) for p in range(8) if at(p)}, m, lead):
            for t in range(max([lo, 0] + [done[k] + n for k, n in wait]), min(hi, m + lead - 1) + 1):
                if unit == "ls" and self.alone:
                    own = (enc, t)
                    done.append(t)
                    break
                here = slots[t % m]
                # A word's load beside a VB operation goes wrong in LS1 (seen on the goggles): LS0, so no store there
                if t % m not in extra and (unit != "ls" or not any(ops[i][0] == "st" for i, _ in here) and sum(ops[i][0] == "ld" for i, _ in here) < 2) \
                        and not any(ops[i][0] in self.VA for i, _ in here):
                    extra[t % m] = (enc, unit, t)
                    done.append(t)
                    break
            else:
                return None
        busy = {s for s in range(m) if s in extra or any(ops[i][0] in ("ld", "st", *self.VA) for i, _ in slots[s])}
        reg = next(filter(None, (self.registers(when, busy, rnd, k > 3) for k in range(16))), None)
        if not reg:
            return None

        def packet(s: int, only_first: bool) -> list | None:
            now = extra.get(s)
            now = now if now and not (only_first and now[2] >= lead) else None
            enc, unit = [], 1 if now and now[1] == "ls" else 0
            rank = {"st": 0, "plus": 1, "less": 1, "ld": 3}
            for i, v in sorted(slots[s], key=lambda x: rank.get(ops[x[0]][0], 2)):
                if only_first and when[i] + v * d >= lead:
                    continue
                o = ops[i]
                last = v == VECS - 1 and o[0] in ("ld", "st") and o[-1] in self.back and not any(j > i and x[0] == o[0] and x[-1] == o[-1] for j, x in enumerate(ops))
                mode = "s1" if last else "s0"
                n = lambda x: ca_name(ONE if x == ONES else reg[x, v])
                if o[0] == "st":
                    enc.append(ca.enc_vstdw(n(o[1]), o[2], mode=mode))
                    unit = 1
                elif o[0] == "ld":
                    enc.append(ca.enc_vlddw(o[1], n(i), mode=mode, unit=unit))
                    unit += 1
                elif o[0] == "vshiftw":
                    enc.append(ca.enc_vb_vshiftw(n(o[1]), o[2], n(i)))
                elif o[0] in self.VA:
                    enc.append(ca.enc_va_add16(n(o[1]), n(o[2]), n(i), minus=o[0] == "less"))
                else:
                    x, y = o[1], o[2]
                    if o[0] != "vsub16" and reg[y, v] >= 8 > reg[x, v]:
                        x, y = y, x
                    enc.append((ca.enc_vb_minmax if o[0] in ca.VB_MINMAX else ca.enc_vb_alu)(o[0], n(x), n(y), n(i)))
            if now:
                enc.append(now[0](0) if now[1] == "ls" else now[0]())
            return enc
        order = [(lead + k) % m for k in range(m)]
        body, begin = [packet(s, False) for s in order], [packet(s, True) for s in range(lead)]
        if own:
            body.insert(own[1] - lead, [own[0](0)])
        # Nine words went with a VA operation, a VB one, a store of any register and a load
        if any(sum(map(len, e)) > 8 + any(w[0] == 0xAF82 for w in e) for e in body + begin):
            return None
        return lead, begin, body

    def emit(self, a: ca.CevaAsm, seed: int, end: str) -> None:
        """Before it: the count in lci0, the pointers. r5 is where the stores go."""
        lead, begin, body = self.plan(seed)
        when = self.vector(random.Random(seed))
        assert sum(when[i] + v * self.every < lead for v in range(VECS) for i, o in enumerate(self.ops) if o[0] == "st") <= SPILL
        put = lambda e: a.pkt(*e) if e else a.nop(1)
        for e in begin:
            put(e)
        a.bkrep(end)
        for e in body[:-1]:
            put(e)
        a.label(end)
        put(body[-1])
        a.nop(2)


ca_name = lambda r: f"vi{r}" if r < 12 else f"vo{r - 12}"


class Place:
    """Where the decoder's memory is. All in vectors but the tables."""
    def __init__(self, llr: int, work: int) -> None:
        self.llr = llr                          # 24 columns, each twice
        self.said = work                        # 88 edges
        self.vals = self.said + 88 * VECS * 64  # 15 edges: size, value, sign; and what a round begun too often leaves
        self.first = self.vals + 15 * 3 * VECS * 64 + SPILL * 64     # least, next, sign to begin with
        self.state = self.first + 3 * VECS * 64
        self.mid = self.state + 3 * VECS * 64
        self.sums = self.mid + 3 * VECS * 64
        self.end = self.sums + 64

    def consts(self) -> dict[int, int]:
        return {self.first + 4 * k: 0 if k // 16 % 3 == 2 else CAP * 0x10001 for k in range(3 * VECS * 16)}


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
    a.mov32_r(-(3 * VECS - 1) * 64 & 0xFFFFFFFF, "s1")
    a.vmovi(-1, 0)
    a.ldw(6, A_WORD, post_inc=True)
    a.mov32_r(p.said, 7)
    a.nop(1)
    a.emit(ca.enc_vb_vfill(0, "vi0"))
    a.vmovi(-15, 0)
    a.mov32_d(p.state, A_STATE)
    a.mov32_d(p.mid, A_MID)
    a.mov32_d(p.vals, A_VALS)
    a.mov32_d(COL // 2, A_DOWN)
    a.vshiftw("vi0", 0, FREE[ONE])
    # What the first row begins with; every row leaves it for the next
    a.mov32_r(p.first, 3)
    a.mov_a_to_sc(A_STATE, "r5")
    a.nop(4)
    a.vlddw(3, "vi0", mode="s0")
    for k in range(3 * VECS):
        st = ca.enc_vstdw(f"vi{k % 2}", 5, mode="s0")
        a.pkt(st, ca.enc_vlddw(3, f"vi{(k + 1) % 2}", mode="s0", unit=1)) if k < 3 * VECS - 1 else a.emit(st)

    a.label(f"{label}_row")                     # A_WORD = its edges - 1
    a.mov_a_to_a(A_EDGES, A_WORD)
    a.mov_lci0(A_WORD)
    a.ldw(6, A_WORD, post_inc=True)
    a.mov_a_to_sc(A_STATE, "r3")
    a.mov_a_to_sc(A_VALS, "r2")
    a.mov_r_r(1, 7)
    a.mov_a_to_sc(A_STATE, "r5")
    a.nop(1)
    a.mov_a_to_sc(A_WORD, "r0")
    a.nop(2)
    round_in().emit(a, HOW["in"], f"{label}_in")
    a.mov_a_to_sc(A_STATE, "r3")
    a.mov_a_to_sc(A_MID, "r5")
    a.mov_a_to_sc(A_STATE, "r0")
    a.mov32_r(p.first + 64, 4)
    a.nop(2)
    kernel_mid(a, *HOW["mid"])
    a.mov_lci0(A_EDGES)
    a.mov_a_to_sc(A_VALS, "r2")
    a.mov_r_r(1, 7)
    a.mov_a_to_sc(A_MID, "r3")
    a.nop(2)
    round_out().emit(a, HOW["out"], f"{label}_out")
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


def small(job: tuple) -> tuple:
    which, seeds = job
    best = (1 << 30, 0, 0)
    for seed in seeds:
        plan = which().plan(seed)
        if plan:
            best = min(best, (2 * sum(sum(map(len, e)) or 1 for e in plan[1] + plan[2]) + 2 * plan[0], plan[0], seed))
    return best


def search_round(which, tries: int) -> tuple[int, int, int]:
    """(bytes and 2 for a packet of the lead, lead, seed) of the smallest: all take the same packets a round."""
    from concurrent.futures import ProcessPoolExecutor
    with ProcessPoolExecutor(12) as pool:
        return min(pool.map(small, [(which, range(k, tries, 48)) for k in range(48)]))


def model(base: list[list[int]], llr: list[int], said: dict, less: int) -> list[int]:
    """A pass of the C decoder over one word, its columns not turned."""
    llr = list(llr)
    for r, row in enumerate(base):
        cols = [c for c in range(COLS) if row[c] >= 0]
        for i in range(Z):
            at = [c * Z + (i + row[c]) % Z for c in cols]
            t = [llr[x] - said.get((r, c, i), 0) for x, c in zip(at, cols)]
            size = sorted([min(v ^ v >> 15, CAP) for v in t] + [CAP, CAP])      # ones' complement
            least, nxt = size[0], size[1]
            neg = sum(v < 0 for v in t) & 1
            for x, c, v in zip(at, cols, t):
                m = nxt if v ^ v >> 15 <= least else least
                m -= m >> less
                m = ~m if neg ^ (v < 0) else m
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
        print("kernel_mid: packets, seed, keep:", search(kernel_mid, min(int(sys.argv[1]), 500)))
        for f in (round_in, round_out):
            print(f.__name__ + ": bytes, lead, seed:", search_round(f, int(sys.argv[1])))
    verify()
