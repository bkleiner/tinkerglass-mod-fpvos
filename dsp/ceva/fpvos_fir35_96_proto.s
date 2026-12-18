// fpvos_fir35_96_proto.s — Real-Time 512-bit SIMD 35/96 Q15 Polyphase FIR Decimator
//                          (Sparrow2 15.36 MS/s -> AR8030 5.6 MS/s, pack layout)
//
// Assembled with E420Z/Dji-N3-G3-ceva-x-dsp-sdk-asm-dsm:
//   python3 cevasm.py dsp/ceva/fpvos_fir35_96_proto.s --layout pack --base 0x2c000 -o /tmp/fpvos_fir35_96.bin
//
// Local DMEM layout (below 0x7d000 DTCM stack):
//   0x74000..0x74fff : X_in[]       complex int16 input @ 15.36 MS/s (15 leading pad samples)
//   0x75000..0x758bf : T[35][16]    execution-ordered reversed Q15 real taps (h_q15 << 0, 64B-aligned)
//   0x75900..0x7598b : STEP[35]     per-phase input byte advance (8 or 12 bytes, sum = 384 B = 96 samples)
//   0x76000..0x7603f : SCRATCH[16]  64-byte SIMD product line for vector + 4-way scalar reduction
//   0x76040          : NUM_BLOCKS   uint32 number of 35-output / 96-input polyphase cycles to run
//   0x76100..0x76fff : Y_out[]      complex int16 output @ 5.6 MS/s (35 * NUM_BLOCKS samples)
//
// Method:
//   For each output sample m (phase p = 0..34):
//     1. LS0.vlddw{8dw} (r0),vi1[0] loads 16 contiguous complex input samples at 4-byte-aligned r0
//        (hardware-verified vec_ld_offset: no 64-byte alignment required with stride0=0x0C, stride1=0).
//     2. LS0.vlddw{8dw} (r1)+s0,vi2[0] loads all 16 reversed Q15 taps for phase p.
//     3. VA.vmpyxp{8op,conj} vi1[0],vi2[0],vi4[0] with vps0=3 (>> 14) multiplies all 16 complex
//        taps simultaneously with 1 extra fractional guard bit.
//     4. Two 512-bit VB.vadd16 folds (16 -> 8 -> 4 lanes) using unaligned loads from SCRATCH+32
//        and SCRATCH+16 halve the reduction work with zero overflow (max lane sum |h| <= 0.53).
//     5. Fully unrolled 4-word 32-bit scalar accumulation with interleaved shifts + half-LSB Q14->Q15
//        rounding produces bit-exact Q15 output with zero inner loop overhead.
//     6. r0 += STEP[p] (8 or 12 bytes) advances cleanly with zero division instructions.
//
// SPDX-License-Identifier: AGPL-3.0-or-later

// ---- 1. Core & 512-bit Vector Setup (vps0=3 -> >> 14 for +1 guard bit) ----
S.mov #0x1B,modg
SC.lbf #0x1,vux
VB.vlbf #0x0F,vsatmod
VB.vlbf #0x0,vrndx
VB.vlbf #0x0,vrndv
VB.vlbf #0x3,vps0
VB.vlbf #0x3,vmsn0
SC.lbf #0x0C,stride0
SC.lbf #0x0,stride1
SC.mov #0x40,s0

// Persistent constants & pointers:
//   a14 = 1 (decrement / rounding constant)
//   a15 = 0x0000FFFF low-16 packing mask
//   a10 = current input byte pointer (starts at 0x74000)
//   a11 = remaining 35-output blocks (loaded from 0x76040)
//   r3  = 64B scratch base (0x76000)
//   r4  = scratch + 32 (0x76020, lanes 8..15 -> 0..7 fold)
//   r7  = scratch + 16 (0x76010, lanes 4..7 -> 0..3 fold)
//   r5  = output write pointer (0x76100)
SC.mov #0x76040,r4
S.mov #1,a14
S.mov #0x0000FFFF,a15
LS0.ld{dw} (r4),a11
S.mov #0x74000,a10
SC.mov #0x74000,r0
SC.mov #0x76000,r3
SC.mov #0x76020,r4
SC.mov #0x76010,r7
SC.mov #0x76100,r5
S.cmp{eq} a11,#0x0,pr0
nop
SQ.br{t} fir_done,?pr0

// ---- 2. Outer Block Loop (96 input samples -> 35 output samples per block) ----
block_loop:
SC.mov #0x75000,r1
SC.mov #0x75900,r2
S.mov #35,a12
nop
nop
nop

// ---- 3. Inner 35-Phase Polyphase Loop ----
phase_loop:
LS0.vlddw{8dw} (r0),vi1[0]
LS0.vlddw{8dw} (r1)+s0,vi2[0]
VA.vmpyxp{8op,conj} vi1[0],vi2[0],vi4[0]
LS0.ld{dw} (r2)+,a6
SC.mov #0x76000,r6
M0.sub a12,a14,a12
LS0.vstdw{8dw} vi4[0],(r3)
LS0.vlddw{8dw} (r4),vi5[0]
VB.vadd16{8op} vi4[0],vi5[0],vi4[0]
LS0.vstdw{8dw} vi4[0],(r3)
LS0.vlddw{8dw} (r7),vi5[0]
VB.vadd16{8op} vi4[0],vi5[0],vi4[0]
LS0.vstdw{8dw} vi4[0],(r3)

// Unrolled 4-word 32-bit scalar reduction (re in a4/a5/a7/a8, im in a0/a1/a2/a3)
LS0.ld{dw} (r6)+,a0
LS0.ld{dw} (r6)+,a1
LS0.ld{dw} (r6)+,a2
LS0.ld{dw} (r6)+,a3
M0.add a10,a6,a10
S.shift{dw,ar} a0,#16,a4
S.shift{dw,ar} a1,#16,a5
S.shift{dw,ar} a2,#16,a7
S.shift{dw,ar} a3,#16,a8
S.shift{dw,ar} a0,#-16,a0
S.shift{dw,ar} a4,#-16,a4
S.shift{dw,ar} a5,#-16,a5
S.shift{dw,ar} a7,#-16,a7
S.shift{dw,ar} a8,#-16,a8
S.shift{dw,ar} a1,#-16,a1
S.shift{dw,ar} a2,#-16,a2
S.shift{dw,ar} a3,#-16,a3

// Tree sum + half-LSB Q14->Q15 rounding (+1 then >> 1) while preloading r0 = a10
M0.add a4,a5,a4
M0.add a7,a8,a7
M0.add a0,a1,a0
SC.mov a10,r0
M0.add a2,a3,a2
M0.add a4,a14,a4
nop
M0.add a0,a14,a0
nop
nop
M0.add a4,a7,a4
nop
M0.add a0,a2,a0
nop
nop
S.shift{dw,ar} a4,#-1,a4
nop
S.shift{dw,ar} a0,#-1,a0
nop
nop
S.and a15,a4
nop
S.shift{dw,lg} a0,#16,a0
S.cmp{eq} a12,#0x0,pr0
nop
nop
nop
S.or a0,a4
nop
LS0.st{dw} a4,(r5)+
SQ.br{nt} phase_done,?pr0
SQ.br{t} phase_loop
phase_done:

// Next 35-output block
M0.sub a11,a14,a11
nop
nop
nop
nop
S.cmp{eq} a11,#0x0,pr0
nop
SQ.br{nt} fir_done,?pr0
SQ.br{t} block_loop

fir_done:
halt
