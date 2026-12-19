#!/usr/bin/env python3
"""ceva_sim_test.py — Assemble & cycle-accurately simulate Sparrow2 CEVA-XC DSP kernels.

Requires E420Z/Dji-N3-G3-ceva-x-dsp-sdk-asm-dsm on PYTHONPATH or passed via --sdk=PATH.
Verifies:
  1. dsp/ceva/fpvos_dsp_phy.s == assets/fpvos_dsp_probe.bin (exact binary + OP 1..4 sim)
  2. dsp/ceva/fpvos_fft512_proto.s (complete 512-pt radix-2 DIT FFT: 0 hazards, 0 QPSK errs)
  3. dsp/ceva/fpvos_fir35_96_proto.s (512-bit SIMD 35/96 Q15 polyphase decimator: 0 hazards)

SPDX-License-Identifier: AGPL-3.0-or-later
"""
import argparse
import cmath
import math
import os
import subprocess
import sys
import tempfile

VPS0_SHIFT = {
    0: 16, 1: 15, 2: 15, 3: 14, 4: 13, 5: 12, 6: 17, 7: None,
    8: 11, 9: 10, 10: 9, 11: 8, 12: 7, 13: 6, 14: 5, 15: 4,
    **{k: 48 - k for k in range(16, 31)},  # 0x10..0x1e -> >> 32..18 (verified from stock sub_240d0)
}


def s16(v):
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def pack_c16(re, im):
    return ((im & 0xFFFF) << 16) | (re & 0xFFFF)


def asr_floor(v, shift):
    return v >> shift


def bessel_i0(x):
    s = 1.0
    term = 1.0
    for k in range(1, 40):
        v = x / (2.0 * k)
        term *= v * v
        s += term
    return s


def make_resampler_taps(up, down, taps_per_phase):
    total = up * taps_per_phase
    if (total & 1) == 0:
        total += 1
    half = total // 2
    fc = 0.90 / max(up, down)
    beta = 7.5
    i0b = bessel_i0(beta)
    proto = []
    for i in range(total):
        m = float(i - half)
        a = math.pi * fc * m
        sinc = 1.0 if m == 0.0 else math.sin(a) / a
        u = 2.0 * i / (total - 1) - 1.0
        arg = max(0.0, 1.0 - u * u)
        win = bessel_i0(beta * math.sqrt(arg)) / i0b
        proto.append(fc * sinc * win)
    tot_sum = sum(proto)
    phases = []
    for p in range(up):
        psum = sum(proto[k * up + p] for k in range(taps_per_phase) if k * up + p < total)
        scale = (32768.0 / psum) if psum > 1e-12 else (32768.0 * up / tot_sum)
        taps = []
        for k in range(taps_per_phase):
            idx = k * up + p
            v = proto[idx] * scale if idx < total else 0.0
            q = max(-32768, min(32767, int(round(v))))
            taps.append(q)
        phases.append(taps)
    return phases, half


def make_sim_class(cevax_sim):
    XBase = cevax_sim.X
    XErr = cevax_sim.XErr
    M32 = cevax_sim.M32

    class CevaVecSim(XBase):
        """Extends cevax.sim.X with hardware-verified vector & CPM DDMA semantics (VECTOR.md)."""

        def __init__(self, mem, check=True):
            super().__init__(mem, check=check)
            self.vps0 = 8
            self.vc = {}
            self.cpm = {}
            self.vkind = {}

        def _vget(self, vr, consumer_kind="vb"):
            if self.check:
                ready = self.ready.get(vr, 0)
                if self.vkind.get(vr) == "va" and consumer_kind == "vst":
                    # VA.vmpyxp -> LS0.vstdw requires distance 4 (VECTOR.md)
                    need = ready - 1
                else:
                    need = ready
                if need > self.t:
                    raise XErr(
                        f"vector hazard: read of {vr} ({consumer_kind}) at packet {self.t}, "
                        f"needs {need} (line {self.i}: {self.cur})"
                    )
            return self.vreg[vr]

        def _vset(self, vr, words, lat, kind):
            self.vreg[vr] = [w & M32 for w in words]
            self.ready[vr] = self.t + lat
            self.vkind[vr] = kind

        def do(self, op, a, pred):
            if op in ("SC.lbf", "VB.vlbf"):
                if op == "VB.vlbf" and a[1] == "vps0":
                    self.vps0 = int(a[0][1:], 0)
                return
            if op == "S.mov" and a[1] == "modg":
                return
            if op == "S.cmp{eq}":
                z = (self._get(a[0]) & M32) == (int(a[1][1:], 0) & M32)
                self.p[a[2]] = z
                self.ready[a[2]] = self.t + 2
                return
            if op == "VB.vmova{1op}":
                self.vc[a[1]] = self._get(a[0]) & M32
                self.ready[a[1]] = self.t + 2
                return
            if op == "VB.vfill{8op,dw}":
                if self.check and self.ready.get(a[0], 0) > self.t:
                    raise XErr(f"read of {a[0]} too early at {self.t}")
                val = self.vc.get(a[0], 0)
                vr = a[1].split("[")[0]
                self._vset(vr, [val] * 16, 3, "vb")
                return
            if op == "VA.vmpyxp{8op,conj}":
                va = self._vget(a[0].split("[")[0], "va")
                vb = self._vget(a[1].split("[")[0], "va")
                vd = a[2].split("[")[0]
                sh = VPS0_SHIFT.get(self.vps0)
                if sh is None:
                    res = [0] * 16
                else:
                    res = []
                    for x, y in zip(va, vb):
                        ra, ia = s16(x), s16(x >> 16)
                        rb, ib = s16(y), s16(y >> 16)
                        re = asr_floor(ra * rb + ia * ib, sh)
                        im = asr_floor(ia * rb - ra * ib, sh)
                        res.append(pack_c16(re, im))
                # Distance 5 to VB (vadd16/vsub16), distance 4 to LS0.vstdw
                self._vset(vd, res, 5, "va")
                return
            if op in ("VB.vadd16{8op}", "VB.vsub16{8op}"):
                va = self._vget(a[0].split("[")[0], "vb")
                vb = self._vget(a[1].split("[")[0], "vb")
                vd = a[2].split("[")[0]
                is_sub = "vsub16" in op
                res = []
                for x, y in zip(va, vb):
                    ra, ia = s16(x), s16(x >> 16)
                    rb, ib = s16(y), s16(y >> 16)
                    re = (ra - rb) if is_sub else (ra + rb)
                    im = (ia - ib) if is_sub else (ia + ib)
                    res.append(pack_c16(re, im))
                # Distance 3 to VB, distance 1 to LS0.vstdw (handled below)
                self._vset(vd, res, 3, "vb")
                return
            if op == "LS0.vlddw{8dw}":
                ptr_expr = a[0]
                inc_s0 = ptr_expr.endswith("+s0")
                rn = ptr_expr.split("(")[1].split(")")[0]
                p = self._get(rn)
                if p & 3:
                    raise XErr(f"unaligned 4B vector load at 0x{p:X}")
                vd = a[1].split("[")[0]
                words = [self.load(p + 4 * i) for i in range(16)]
                self._vset(vd, words, 1, "vld")
                if inc_s0:
                    self._set(rn, p + self._get("s0"), "vinc")
                return
            if op == "LS0.vstdw{8dw}":
                ptr_expr = a[1]
                inc_s0 = ptr_expr.endswith("+s0")
                rn = ptr_expr.split("(")[1].split(")")[0]
                p = self._get(rn)
                if p & 63:
                    raise XErr(f"unaligned 64B vector store at 0x{p:X}")
                vs = a[0].split("[")[0]
                if self.vkind.get(vs) == "vb":
                    # VB -> LS0.vstdw works at distance 1 (VECTOR.md)
                    if self.check and self.ready.get(vs, 0) - 2 > self.t:
                        raise XErr(f"VB->vstdw hazard on {vs} at {self.t}")
                    words = self.vreg[vs]
                else:
                    words = self._vget(vs, "vst")
                for i, w in enumerate(words):
                    self.mem[(p + 4 * i) & M32] = w & M32
                if inc_s0:
                    self._set(rn, p + self._get("s0"), "vinc")
                return
            if op == "SC.out{dw,cpm}":
                val = self._get(a[0])
                rn = a[1].strip("()")
                reg = self._get(rn)
                self.cpm[reg] = val
                if reg == 0x24:
                    ext = self.cpm.get(0x1C, 0)
                    loc = self.cpm.get(0x20, 0)
                    nbytes = val & 0x00FFFFFF
                    is_out = (val & 0x40000000) != 0
                    for off in range(0, nbytes, 4):
                        if is_out:
                            self.mem[(ext + off) & M32] = self.load(loc + off)
                        else:
                            self.mem[(loc + off) & M32] = self.load(ext + off)
                return
            if op == "SC.in{dw,cpm}":
                rn = a[0].strip("()")
                reg = self._get(rn)
                # Bit 29 = 0 (DMA idle immediately in functional sim)
                val = 0 if reg == 0x24 else self.cpm.get(reg, 0)
                self._set(a[1], val, "ld")
                return
            if op == "SC.tsts{bit}":
                val = self._get(a[0])
                bit = int(a[1][1:], 0)
                self.p[a[2]] = bool((val >> bit) & 1)
                self.ready[a[2]] = self.t + 2
                return
            if op in ("SQ.dint", "SQ.eint"):
                return
            super().do(op, a, pred)

    return CevaVecSim


def assemble_check(sdk_dir, src_path, expected_bin=None, layout="line"):
    with tempfile.NamedTemporaryFile(suffix=".bin", delete=False) as tf:
        out_bin = tf.name
    try:
        res = subprocess.run(
            [sys.executable, os.path.join(sdk_dir, "cevasm.py"), src_path, "--layout", layout, "--base", "0x2c000", "-o", out_bin],
            capture_output=True, text=True, check=True,
        )
        data = open(out_bin, "rb").read()
        if expected_bin is not None:
            want = open(expected_bin, "rb").read()
            assert data == want, f"assembled {src_path} ({len(data)} B) != {expected_bin} ({len(want)} B)"
        return len(data)
    finally:
        if os.path.exists(out_bin):
            os.unlink(out_bin)


def test_fft512_proto(SimClass, repo_dir, sdk_dir):
    src = os.path.join(repo_dir, "dsp/ceva/fpvos_fft512_proto.s")
    nb = assemble_check(sdk_dir, src, layout="pack")
    lines = open(src).read().splitlines()

    mem = {}
    # 1. Pre-populate bit-reversal table (0x76000) and twiddle tables (0x75000 scalar, 0x75040 SIMD)
    for i in range(512):
        rev = int(f"{i:09b}"[::-1], 2)
        mem[0x76000 + 4 * i] = 0x74000 + 4 * rev

    tw_s = 0x75000
    for half in (1, 2, 4, 8):
        ln = 2 * half
        for j in range(half):
            ang = 2.0 * math.pi * j / ln  # pre-conjugated W* = exp(+j*2*pi*j/len)
            wr = int(round(32767.0 * math.cos(ang)))
            wi = int(round(32767.0 * math.sin(ang)))
            mem[tw_s] = pack_c16(wr, wi)
            tw_s += 4

    tw_v = 0x75040
    for half in (16, 32, 64, 128, 256):
        ln = 2 * half
        for j in range(half):
            ang = 2.0 * math.pi * j / ln
            wr = int(round(32767.0 * math.cos(ang)))
            wi = int(round(32767.0 * math.sin(ang)))
            mem[tw_v] = pack_c16(wr, wi)
            tw_v += 4

    # 2. Synthesize a 432-tone AR8030 QPSK OFDM symbol in frequency domain -> time domain
    rng = 0xCAFEBABE
    def nxt():
        nonlocal rng
        rng = (rng ^ ((rng << 13) & 0xFFFFFFFF)) & 0xFFFFFFFF
        rng = (rng ^ (rng >> 17)) & 0xFFFFFFFF
        rng = (rng ^ ((rng << 5) & 0xFFFFFFFF)) & 0xFFFFFFFF
        return rng

    X_tx = [0j] * 512
    for i in range(432):
        tone = (i - 216) if i < 216 else (i - 215)
        b = (tone + 512) & 511
        re = 1.0 if (nxt() & 1) else -1.0
        im = 1.0 if (nxt() & 1) else -1.0
        X_tx[b] = complex(re, im) * 16000.0 / math.sqrt(2.0)

    # Inverse DFT to time domain
    x_td = []
    for n in range(512):
        s = sum(X_tx[k] * cmath.exp(2j * math.pi * k * n / 512.0) for k in range(512)) / 512.0
        x_td.append(s)
    peak = max(max(abs(v.real), abs(v.imag)) for v in x_td)
    gain = 18000.0 / peak
    x_q = []
    for n, v in enumerate(x_td):
        qr = int(round(v.real * gain))
        qi = int(round(v.imag * gain))
        x_q.append(complex(qr, qi))
        mem[0x74000 + 4 * n] = pack_c16(qr, qi)

    # 3. Run cycle-accurate simulation with strict hazard checking
    sim = SimClass(mem, check=True)
    sim.run(lines, layout="pack")

    # 4. Compare output 0x74800..0x74fff against exact float DFT / 512
    sig_p = 0.0
    err_p = 0.0
    bit_errs = 0
    for k in range(512):
        w = sim.mem[0x74800 + 4 * k]
        got = complex(s16(w), s16(w >> 16))
        ref = sum(x_q[n] * cmath.exp(-2j * math.pi * k * n / 512.0) for n in range(512)) / 512.0
        sig_p += abs(ref) ** 2
        err_p += abs(got - ref) ** 2
        if abs(X_tx[k]) > 0.0:
            if (got.real >= 0) != (X_tx[k].real >= 0):
                bit_errs += 1
            if (got.imag >= 0) != (X_tx[k].imag >= 0):
                bit_errs += 1

    snr_db = 10.0 * math.log10(sig_p / max(err_p, 1e-12))
    est_us = sim.packets / 800.0
    print(f"ceva_sim_test: fpvos_fft512_proto.s OK ({nb} B, {sim.packets} pkts ~{est_us:.1f} us vs 97.1 us sym @ 800 MHz, "
          f"SNR={snr_db:.2f} dB, QPSK errs={bit_errs}/864)")
    assert bit_errs == 0, f"FFT QPSK errors: {bit_errs}"
    assert snr_db > 40.0, f"FFT SNR too low: {snr_db:.2f} dB"
    assert est_us < 97.14, f"FFT not real-time: {est_us:.1f} us >= 97.14 us"


def test_fir35_96_proto(SimClass, repo_dir, sdk_dir):
    src = os.path.join(repo_dir, "dsp/ceva/fpvos_fir35_96_proto.s")
    nb = assemble_check(sdk_dir, src, layout="pack")
    lines = open(src).read().splitlines()

    up, down, nt = 35, 96, 16
    phases, half = make_resampler_taps(up, down, nt)

    # Build execution-ordered polyphase schedule for p = 0..34
    mem = {}
    t0 = half
    prev_base = t0 // up
    pad_lead = 15
    for p in range(up):
        tm = p * down + half
        base_k = tm // up
        ph = tm - base_k * up
        # Reversed taps h[ph][15..0] packed as (0 << 16) | (tap & 0xFFFF)
        for k in range(nt):
            tap = phases[ph][nt - 1 - k]
            mem[0x75000 + p * 64 + k * 4] = pack_c16(tap, 0)
        tm_next = (p + 1) * down + half
        base_next = tm_next // up
        mem[0x75900 + p * 4] = (base_next - base_k) * 4

    # 10 blocks -> 350 output samples @ 5.6 MS/s from ~960 input samples @ 15.36 MS/s
    num_blocks = 10
    n_out = num_blocks * up
    n_in = num_blocks * down + 32
    mem[0x76040] = num_blocks

    # Input complex test signal: two in-band tones (+310 kHz and -720 kHz) @ 15.36 MS/s
    x_in = []
    for n in range(n_in):
        p1 = 2.0 * math.pi * 310000.0 * n / 15.36e6
        p2 = -2.0 * math.pi * 720000.0 * n / 15.36e6
        xr = int(round(6000.0 * math.cos(p1) + 4500.0 * math.cos(p2)))
        xi = int(round(6000.0 * math.sin(p1) + 4500.0 * math.sin(p2)))
        x_in.append((xr, xi))

    # Place input with `pad_lead` leading zeros so r0 starts at 0x74000 corresponding to base_k0 - 15
    # Offset so index 0 of X_in[0] sits at byte address 0x74000 + (15 - prev_base)*4
    offset_samps = pad_lead - prev_base
    assert offset_samps >= 0
    for i in range(offset_samps):
        mem[0x74000 + 4 * i] = 0
    for n, (xr, xi) in enumerate(x_in):
        mem[0x74000 + 4 * (offset_samps + n)] = pack_c16(xr, xi)

    sim = SimClass(mem, check=True)
    sim.run(lines, layout="pack")

    # Compare all 350 outputs against exact Q15 C11 reference ar8030_resample_ci16_to_cf
    max_err = 0.0
    sig_p = 0.0
    err_p = 0.0
    for m in range(n_out):
        tm = m * down + half
        base_k = tm // up
        ph = tm - base_k * up
        acc_i = 0
        acc_q = 0
        for k in range(nt):
            idx = base_k - k
            if 0 <= idx < n_in:
                acc_i += x_in[idx][0] * phases[ph][k]
                acc_q += x_in[idx][1] * phases[ph][k]
        ref = complex(acc_i / 32768.0, acc_q / 32768.0)
        w = sim.mem[0x76100 + 4 * m]
        got = complex(s16(w), s16(w >> 16))
        e = abs(got - ref)
        if e > max_err:
            max_err = e
        sig_p += abs(ref) ** 2
        err_p += e * e

    snr_db = 10.0 * math.log10(sig_p / max(err_p, 1e-12))
    est_us = sim.packets / 800.0
    burst_us = n_out / 5.6
    print(f"ceva_sim_test: fpvos_fir35_96_proto.s OK ({nb} B, {n_out} smp in {sim.packets} pkts "
          f"~{est_us:.1f} us vs {burst_us:.1f} us RT, max_err={max_err:.2f} LSB, SNR={snr_db:.2f} dB)")
    assert max_err < 10.0, f"FIR max error too high: {max_err}"
    assert snr_db > 60.0, f"FIR SNR too low: {snr_db:.2f} dB"
    assert est_us < burst_us, f"FIR not real-time: {est_us:.1f} us >= {burst_us:.1f} us"


def test_dsp_phy_ops(SimClass, repo_dir, sdk_dir):
    src = os.path.join(repo_dir, "dsp/ceva/fpvos_dsp_phy.s")
    bin_path = os.path.join(repo_dir, "assets/fpvos_dsp_probe.bin")
    nb = assemble_check(sdk_dir, src, expected_bin=bin_path)
    lines = open(src).read().splitlines()
    # Replace final exit jump back to stock Task 0 with halt for standalone sim termination
    sim_lines = [("halt" if l.strip().startswith("SQ.brr{t,ext}") else l) for l in lines]

    X_BASE = 0x733F8100
    Y_BASE = 0x733F9100
    Z_BASE = 0x733FA100
    MBOX = 0x733F8000

    # Prepare 64 complex int16 samples (256 B = 4 vectors) in X and Y
    vec_x = []
    vec_y = []
    for i in range(64):
        xr = (i * 193 - 6000) & 0xFFFF
        xi = (-i * 151 + 4800) & 0xFFFF
        phi = -2.0 * math.pi * 480062.5 * i / 15.36e6
        yr = int(round(12000.0 * math.cos(phi))) & 0xFFFF
        yi = int(round(12000.0 * math.sin(phi))) & 0xFFFF
        vec_x.append((xi << 16) | xr)
        vec_y.append((yi << 16) | yr)

    jobs = [
        (1, 1, X_BASE, Y_BASE, Z_BASE, 256),   # OP 1: CMPY >> 11
        (2, 2, X_BASE, Y_BASE, Z_BASE, 256),   # OP 2: NCO_Q15 >> 15
        (3, 3, X_BASE, Y_BASE, Z_BASE, 256),   # OP 3: DOT_ACC >> 11 (64 B out)
        (4, 4, X_BASE, Y_BASE, Z_BASE, 256),   # OP 4: ADD16
        (5, 0xFF, 0, 0, 0, 0),                 # OP 0xFF: clean exit
    ]
    results = {}

    class PhySim(SimClass):
        def __init__(self, mem):
            super().__init__(mem, check=True)
            self.job_idx = 0

        def do(self, op, a, pred):
            if op in ("SQ.dint", "SQ.eint"):
                return
            super().do(op, a, pred)
            # Trigger next mailbox request once boot init is complete (heartbeat >= 1)
            if op == "LS0.st{dw}" and self.mem.get(MBOX + 0x30, 0) >= 1:
                cur_ack = self.mem.get(MBOX + 0x28, 0)
                cur_req = self.mem.get(MBOX + 0x10, 0)
                if cur_req == cur_ack and self.job_idx < len(jobs):
                    if cur_ack > 0 and cur_ack not in results:
                        # Snapshot Z output right after previous job acks
                        out_words = 16 if jobs[self.job_idx - 1][1] == 3 else 64
                        results[cur_ack] = [self.mem.get(Z_BASE + 4 * k, 0) for k in range(out_words)]
                    seq, rop, sa, sb, dst, rlen = jobs[self.job_idx]
                    self.job_idx += 1
                    self.mem[MBOX + 0x14] = rop
                    self.mem[MBOX + 0x18] = sa
                    self.mem[MBOX + 0x1C] = sb
                    self.mem[MBOX + 0x20] = dst
                    self.mem[MBOX + 0x24] = rlen
                    self.mem[MBOX + 0x10] = seq

    mem = {}
    for i in range(64):
        mem[X_BASE + 4 * i] = vec_x[i]
        mem[Y_BASE + 4 * i] = vec_y[i]

    sim = PhySim(mem)
    sim.run(sim_lines, layout="line")

    # Verify boot self-test (16 x 0x55AA1234 at 0x733F8040)
    for i in range(16):
        assert sim.mem[MBOX + 0x40 + 4 * i] == 0x55AA1234
    assert sim.mem[MBOX + 0x04] == 0x00020100
    assert sim.mem[MBOX + 0x28] == 5 and sim.mem[MBOX + 0x2C] == 0

    def ref_cmpy(x, y, sh):
        ra, ia = s16(x), s16(x >> 16)
        rb, ib = s16(y), s16(y >> 16)
        return pack_c16(asr_floor(ra * rb + ia * ib, sh), asr_floor(ia * rb - ra * ib, sh))

    # OP 1: CMPY >> 11
    for i in range(64):
        assert results[1][i] == ref_cmpy(vec_x[i], vec_y[i], 11)
    # OP 2: NCO_Q15 >> 15
    for i in range(64):
        assert results[2][i] == ref_cmpy(vec_x[i], vec_y[i], 15)
    # OP 3: DOT_ACC >> 11 (4 vectors reduced into 16 lanes)
    for lane in range(16):
        ar, ai = 0, 0
        for k in range(4):
            p = ref_cmpy(vec_x[k * 16 + lane], vec_y[k * 16 + lane], 11)
            ar = (ar + s16(p)) & 0xFFFF
            ai = (ai + s16(p >> 16)) & 0xFFFF
        assert results[3][lane] == ((ai << 16) | ar)
    # OP 4: ADD16
    for i in range(64):
        re = (s16(vec_x[i]) + s16(vec_y[i])) & 0xFFFF
        im = (s16(vec_x[i] >> 16) + s16(vec_y[i] >> 16)) & 0xFFFF
        assert results[4][i] == ((im << 16) | re)

    print(f"ceva_sim_test: fpvos_dsp_phy.s == assets/fpvos_dsp_probe.bin ({nb} B EXACT MATCH, "
          f"boot+OP1..4+EXIT 0 hazards, {sim.packets} pkts)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sdk", default="/Users/bkleiner/src/github.com/E420Z/Dji-N3-G3-ceva-x-dsp-sdk-asm-dsm")
    args = ap.parse_args()

    sys.path.insert(0, args.sdk)
    import cevax.sim as cevax_sim

    SimClass = make_sim_class(cevax_sim)
    repo_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

    # 1. Exact binary + OP 1..4 verification of production DSP worker fpvos_dsp_phy.s
    test_dsp_phy_ops(SimClass, repo_dir, args.sdk)

    # 2. Prototype 512-pt Radix-2 DIT FFT
    test_fft512_proto(SimClass, repo_dir, args.sdk)

    # 3. Prototype 35/96 Q15 Polyphase FIR Decimator
    test_fir35_96_proto(SimClass, repo_dir, args.sdk)

    print("ceva_sim_test: all CEVA-XC DSP assembly & simulation tests passed")


if __name__ == "__main__":
    main()
