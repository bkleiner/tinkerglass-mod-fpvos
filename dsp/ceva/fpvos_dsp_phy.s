// fpvos_dsp_phy.s — Persistent Sparrow2 CEVA-XC DSP VPU+DDMA baseband worker (zv902 01.00.1600)
//
// Assembled with E420Z/Dji-N3-G3-ceva-x-dsp-sdk-asm-dsm:
//   python3 cevasm.py dsp/ceva/fpvos_dsp_phy.s --layout line --base 0x2c000 -o assets/fpvos_dsp_probe.bin
//
// Loaded volatilely at PMEM 0x0002c000 via L1OS Task 0 entry patch (0x733f0d9c).
//
// SHARERAM Mailbox at 0x733f8000..0x733f807f (outside stock RXDFE pool & L1OS):
//   +0x00: magic        = 0x31565046 ('FPV1')
//   +0x04: version      = 0x00020100 (v2.1 persistent VPU + CPM DDMA baseband worker)
//   +0x08: pmem_entry   = 0x0002c000
//   +0x0c: stock_task0  = 0x00003e92
//   +0x10: req_seq      (AP writes non-zero != ack_seq to submit a job)
//   +0x14: req_op
//            1    = VA.vmpyxp{8op,conj} batch, vps0=8 (>>11): Z[i] = (X[i] * conj(Y[i])) >> 11
//                   (set src_b == src_a for instantaneous |X|^2 energy; dst receives `len` bytes)
//            2    = Q15 complex NCO mixer, vps0=1 (>>15): Z[i] = (X[i] * conj(Y[i])) >> 15
//                   (pass pre-conjugated Q15 NCO exp(-j*w*n) in Y to shift X by +w; dst receives `len` bytes)
//            3    = Vectorized complex dot / CP autocorrelation accumulator, vps0=8 (>>11):
//                   Z[0..15] = sum_{k=0..len/64-1} (X[16*k+lane] * conj(Y[16*k+lane])) >> 11
//                   (dst receives 64 bytes = 16 complex int16 partial sums)
//            4    = Vectorized 16-bit complex lane add: Z[i] = X[i] + Y[i] (dst receives `len` bytes)
//            0xFF = exit cleanly back to stock L1OS Task 0 (0x00003e92)
//   +0x18: req_src_a    (SHARERAM addr of X, 64B-aligned)
//   +0x1c: req_src_b    (SHARERAM addr of Y, 64B-aligned)
//   +0x20: req_dst      (SHARERAM addr of Z output, 64B-aligned)
//   +0x24: req_len      (bytes: multiple of 64, 64..4096 -> 16..1024 complex int16 samples)
//   +0x28: ack_seq      (DSP writes req_seq once DDMA OUT finishes)
//   +0x2c: ack_status   (0 = OK, 1 = unknown op, 2 = bad len)
//   +0x30: heartbeat    (incremented every poll loop iteration)
//   +0x40..+0x7f: 64 B boot-time VPU+DDMA self-test (16 x 0x55aa1234)
//
// Local DMEM scratch buffers (in quiet 0x64000..0x67fff window):
//   0x64000..0x64fff : X input  (4 KiB = 1024 complex int16 samples)
//   0x65000..0x65fff : Y input  (4 KiB = 1024 complex int16 samples)
//   0x66000..0x66fff : Z output (4 KiB = 1024 complex int16 samples)
//   0x67000..0x6703f : 64 B boot-time VPU self-test buffer
//
// SPDX-License-Identifier: AGPL-3.0-or-later

// ---- 1. Core & 512-bit Dual-Unit Vector Setup ----
S.mov #0x1B,modg
SC.lbf #0x1,vux
VB.vlbf #0x0F,vsatmod
VB.vlbf #0x0,vrndx
VB.vlbf #0x0,vrndv
VB.vlbf #0x8,vps0
VB.vlbf #0x3,vmsn0
SC.lbf #0x0C,stride0
SC.lbf #0x0,stride1

// ---- 2. Initialize SHARERAM Mailbox (0x733f8000..0x733f803c) ----
SC.mov #0x733F8000,r5
S.mov #0x31565046,a0
nop
nop
nop
LS0.st{dw} a0,(r5)+
S.mov #0x00020100,a0
nop
nop
nop
LS0.st{dw} a0,(r5)+
S.mov #0x0002C000,a0
nop
nop
nop
LS0.st{dw} a0,(r5)+
S.mov #0x00003E92,a0
nop
nop
nop
LS0.st{dw} a0,(r5)+
S.mov #0x0,a0
nop
nop
nop
LS0.st{dw} a0,(r5)+
LS0.st{dw} a0,(r5)+
LS0.st{dw} a0,(r5)+
LS0.st{dw} a0,(r5)+
LS0.st{dw} a0,(r5)+
LS0.st{dw} a0,(r5)+
LS0.st{dw} a0,(r5)+
LS0.st{dw} a0,(r5)+
LS0.st{dw} a0,(r5)+
LS0.st{dw} a0,(r5)+
LS0.st{dw} a0,(r5)+
LS0.st{dw} a0,(r5)+

// ---- 3. Boot-time 512-bit VPU + CPM Data DMA Self-Test (16 x 0x55aa1234 -> 0x733f8040) ----
S.mov #0x55AA1234,a0
nop
nop
VB.vmova{1op} a0,vc0
nop
nop
VB.vfill{8op,dw} vc0,vi4[0]
SC.mov #0x1C,r2
SC.mov #0x20,r3
SC.mov #0x24,r6
SC.mov #0x67000,r7
nop
nop
LS0.vstdw{8dw} vi4[0],(r7)
SC.out{dw,cpm} r7,(r3)
SC.mov #0x733F8040,r7
nop
nop
SC.out{dw,cpm} r7,(r2)
SC.mov #0x5C000040,r7
nop
nop
SC.out{dw,cpm} r7,(r6)
nop
nop
nop
nop
nop
nop
nop
nop
nop
nop
nop
nop
nop
nop
nop
nop
boot_dma_wait:
SC.in{dw,cpm} (r6),g1
nop
nop
nop
nop
nop
nop
nop
SC.tsts{bit} g1,#0x1D,prs0
nop
SQ.br{nt} boot_dma_wait,?prs0
nop
nop

// ---- 4. Persistent Mailbox Worker Loop ----
// Persistent scalar state: a9 = ack_seq (starts 0), a10 = heartbeat (starts 0), s0 = 0x40
S.mov #0x0,a9
S.mov #0x0,a10
SC.mov #0x40,s0

poll_loop:
S.mov #0x1,a0
SC.mov #0x733F8030,r5
nop
nop
nop
M0.add a10,a0,a10
nop
nop
nop
nop
LS0.st{dw} a10,(r5)

SC.mov #0x733F8010,r4
nop
nop
LS0.ld{dw} (r4)+,a1
nop
nop
nop
nop
M0.sub a1,a9,a2
nop
nop
nop
nop
S.cmp{eq} a2,#0x0,pr0
nop
SQ.br{t} poll_loop,?pr0
nop
nop

// Load request fields: a3=op, a4=src_a, a5=src_b, a6=dst, a7=len
LS0.ld{dw} (r4)+,a3
LS0.ld{dw} (r4)+,a4
LS0.ld{dw} (r4)+,a5
LS0.ld{dw} (r4)+,a6
LS0.ld{dw} (r4)+,a7
nop
nop
nop
nop

// Check op == 0xFF -> hand off back to stock Task 0 (0x00003e92)
S.mov #0xFF,a0
nop
nop
nop
M0.sub a3,a0,a2
nop
nop
nop
nop
S.cmp{eq} a2,#0x0,pr0
nop
SQ.br{t} exit_stock,?pr0
nop
nop

// Validate op in {1, 2, 3, 4} before running shared DDMA IN
S.mov #0x1,a0
nop
nop
nop
M0.sub a3,a0,a2
nop
nop
nop
nop
S.cmp{eq} a2,#0x0,pr0
nop
SQ.br{t} valid_op,?pr0
nop
nop

S.mov #0x2,a0
nop
nop
nop
M0.sub a3,a0,a2
nop
nop
nop
nop
S.cmp{eq} a2,#0x0,pr0
nop
SQ.br{t} valid_op,?pr0
nop
nop

S.mov #0x3,a0
nop
nop
nop
M0.sub a3,a0,a2
nop
nop
nop
nop
S.cmp{eq} a2,#0x0,pr0
nop
SQ.br{t} valid_op,?pr0
nop
nop

S.mov #0x4,a0
nop
nop
nop
M0.sub a3,a0,a2
nop
nop
nop
nop
S.cmp{eq} a2,#0x0,pr0
nop
SQ.br{t} valid_op,?pr0
nop
nop

S.mov #0x1,a8
nop
nop
nop
SQ.br{t} finish_req
nop
nop

valid_op:
// Critical section (~18 us): mask L1OS IRQs and restore VPU/CPM regs in case L1OS ISR touched them
SQ.dint
nop
nop
S.mov #0x1B,modg
SC.lbf #0x1,vux
VB.vlbf #0x0F,vsatmod
VB.vlbf #0x0,vrndx
VB.vlbf #0x0,vrndv
VB.vlbf #0x3,vmsn0
SC.lbf #0x0C,stride0
SC.lbf #0x0,stride1
SC.mov #0x1C,r2
SC.mov #0x20,r3
SC.mov #0x24,r6
SC.mov #0x40,s0
// Validate len > 0 (shift right 6 -> vector count in a11; if 0 -> status=2)
S.shift{dw,lg} a7,#-6,a11
nop
nop
nop
nop
S.cmp{eq} a11,#0x0,pr0
nop
SQ.br{t} bad_len,?pr0
nop
nop

// Shared DDMA IN: g2 = 0x1C000000 | len (r2=0x1C, r3=0x20, r6=0x24 persistent)
S.mov #0x1C000000,a0
nop
nop
nop
S.or a7,a0
nop
nop
nop
nop
SC.mov a0,g2

// DDMA IN X: external src_a (a4) -> internal 0x79000
SC.mov a4,r7
nop
nop
SC.out{dw,cpm} r7,(r2)
SC.mov #0x64000,r7
nop
nop
SC.out{dw,cpm} r7,(r3)
nop
nop
SC.out{dw,cpm} g2,(r6)
S.mov #0x0,a13
S.mov #0x1,a14
S.mov #0x3E8,a0
nop
nop
nop
nop
nop
nop
SQ.mov a0,lci0
nop
nop
SQ.bkrep lci0,dma_in_a_dly
nop
dma_in_a_dly:
M0.add a13,a14,a13
nop
nop
dma_in_a_wait:
SC.in{dw,cpm} (r6),g1
nop
nop
nop
nop
nop
nop
nop
SC.tsts{bit} g1,#0x1D,prs0
nop
SQ.br{nt} dma_in_a_wait,?prs0
nop
nop

// Skip DDMA IN Y when src_b == src_a (self-energy / autocorrelation): point r1 = r0 = 0x79000
SC.mov #0x64000,r1
M0.sub a5,a4,a2
nop
nop
nop
nop
S.cmp{eq} a2,#0x0,pr0
nop
SQ.br{t} dma_in_done,?pr0
nop
nop

// DDMA IN Y: external src_b (a5) -> internal 0x7A000
SC.mov a5,r7
nop
nop
SC.out{dw,cpm} r7,(r2)
SC.mov #0x65000,r7
nop
nop
SC.out{dw,cpm} r7,(r3)
nop
nop
SC.out{dw,cpm} g2,(r6)
S.mov #0x0,a13
S.mov #0x1,a14
S.mov #0x3E8,a0
nop
nop
nop
nop
nop
nop
SQ.mov a0,lci0
nop
nop
SQ.bkrep lci0,dma_in_b_dly
nop
dma_in_b_dly:
M0.add a13,a14,a13
nop
nop
dma_in_b_wait:
SC.in{dw,cpm} (r6),g1
nop
nop
nop
nop
nop
nop
nop
SC.tsts{bit} g1,#0x1D,prs0
nop
SQ.br{nt} dma_in_b_wait,?prs0
nop
nop
SC.mov #0x65000,r1

dma_in_done:
// Common loop setup: lci0 = a11 - 1, r0 = X, r1 = Y (0x79000 or 0x7A000), r5 = Z, a12 = out_len
S.mov #0x1,a0
nop
nop
nop
M0.sub a11,a0,a2
SC.mov #0x64000,r0
SC.mov #0x66000,r5
S.mov a7,a12
nop
nop
nop
nop
SQ.mov a2,lci0
nop
nop

// Dispatch op 1..4
S.mov #0x1,a0
nop
nop
nop
M0.sub a3,a0,a2
nop
nop
nop
nop
S.cmp{eq} a2,#0x0,pr0
nop
SQ.br{t} op_cmpy_s11,?pr0
nop
nop

S.mov #0x2,a0
nop
nop
nop
M0.sub a3,a0,a2
nop
nop
nop
nop
S.cmp{eq} a2,#0x0,pr0
nop
SQ.br{t} op_nco_q15,?pr0
nop
nop

S.mov #0x3,a0
nop
nop
nop
M0.sub a3,a0,a2
nop
nop
nop
nop
S.cmp{eq} a2,#0x0,pr0
nop
SQ.br{t} op_dot_acc,?pr0
nop
nop

// ---- OP 4: 16-bit Complex Lane Add (Z = X + Y) ----
SQ.bkrep lci0,add16_end
LS0.vlddw{8dw} (r0)+s0,vi1[0]
LS0.vlddw{8dw} (r1)+s0,vi2[0]
nop
VB.vadd16{8op} vi1[0],vi2[0],vi4[0]
nop
add16_end:
LS0.vstdw{8dw} vi4[0],(r5)+s0
nop
nop
SQ.br{t} dma_out_start

// ---- OP 1: VA.vmpyxp{8op,conj} batch, vps0=8 (>> 11) ----
op_cmpy_s11:
VB.vlbf #0x8,vps0
nop
nop
SQ.bkrep lci0,cmpy11_end
LS0.vlddw{8dw} (r0)+s0,vi1[0]
LS0.vlddw{8dw} (r1)+s0,vi2[0]
VA.vmpyxp{8op,conj} vi1[0],vi2[0],vi4[0]
nop
nop
nop
cmpy11_end:
LS0.vstdw{8dw} vi4[0],(r5)+s0
nop
nop
SQ.br{t} dma_out_start

// ---- OP 2: Q15 Complex NCO Mixer, vps0=1 (>> 15) ----
op_nco_q15:
VB.vlbf #0x1,vps0
nop
nop
SQ.bkrep lci0,nco15_end
LS0.vlddw{8dw} (r0)+s0,vi1[0]
LS0.vlddw{8dw} (r1)+s0,vi2[0]
VA.vmpyxp{8op,conj} vi1[0],vi2[0],vi4[0]
nop
nop
nop
nco15_end:
LS0.vstdw{8dw} vi4[0],(r5)+s0
nop
nop
VB.vlbf #0x8,vps0
SQ.br{t} dma_out_start

// ---- OP 3: Complex Dot / CP Autocorrelation Accumulator, vps0=8 (>> 11) ----
// Accumulates 16 complex int16 lanes across len/64 vectors in vi4[0], outputs 64 bytes.
op_dot_acc:
VB.vlbf #0x8,vps0
S.mov #0x0,a0
nop
nop
VB.vmova{1op} a0,vc0
nop
nop
VB.vfill{8op,dw} vc0,vi4[0]
nop
nop
SQ.bkrep lci0,dot_end
LS0.vlddw{8dw} (r0)+s0,vi1[0]
LS0.vlddw{8dw} (r1)+s0,vi2[0]
VA.vmpyxp{8op,conj} vi1[0],vi2[0],vi3[0]
nop
nop
nop
nop
VB.vadd16{8op} vi4[0],vi3[0],vi4[0]
nop
dot_end:
nop
nop
nop
LS0.vstdw{8dw} vi4[0],(r5)
S.mov #0x40,a12
nop
nop

// ---- Shared DDMA OUT: internal 0x7B000 -> external dst (a6), length = a12 ----
dma_out_start:
S.mov #0x5C000000,a0
nop
nop
nop
S.or a12,a0
nop
nop
nop
nop
SC.mov a0,g2
SC.mov #0x66000,r7
nop
nop
SC.out{dw,cpm} r7,(r3)
SC.mov a6,r7
nop
nop
SC.out{dw,cpm} r7,(r2)
nop
nop
SC.out{dw,cpm} g2,(r6)
S.mov #0x0,a13
S.mov #0x1,a14
S.mov #0x3E8,a0
nop
nop
nop
nop
nop
nop
SQ.mov a0,lci0
nop
nop
SQ.bkrep lci0,dma_out_dly
nop
dma_out_dly:
M0.add a13,a14,a13
nop
nop
dma_out_wait:
SC.in{dw,cpm} (r6),g1
nop
nop
nop
nop
nop
nop
nop
SC.tsts{bit} g1,#0x1D,prs0
nop
SQ.br{nt} dma_out_wait,?prs0
nop
nop

S.mov #0x0,a8
nop
nop
nop
SQ.br{t} finish_req
nop
nop

bad_len:
S.mov #0x2,a8
nop
nop
nop

finish_req:
SQ.eint
nop
nop
S.mov a1,a9
SC.mov #0x733F802C,r5
nop
nop
LS0.st{dw} a8,(r5)
SC.mov #0x733F8028,r5
nop
nop
LS0.st{dw} a9,(r5)
SQ.br{t} poll_loop
nop
nop

exit_stock:
S.mov a1,a9
S.mov #0x0,a8
SC.mov #0x733F802C,r5
nop
nop
nop
LS0.st{dw} a8,(r5)
SC.mov #0x733F8028,r5
nop
nop
LS0.st{dw} a9,(r5)
SQ.brr{t,ext} 0x00003E92
nop
nop
