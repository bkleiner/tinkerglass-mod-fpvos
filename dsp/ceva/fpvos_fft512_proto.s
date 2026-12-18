// fpvos_fft512_proto.s — Real-Time 512-pt Radix-2 DIT Complex FFT on Sparrow2 CEVA-XC DSP (pack layout)
//
// Assembled with E420Z/Dji-N3-G3-ceva-x-dsp-sdk-asm-dsm:
//   python3 cevasm.py dsp/ceva/fpvos_fft512_proto.s --layout pack --base 0x2c000 -o /tmp/fpvos_fft512.bin
//
// Local DMEM layout (below 0x7d000 DTCM stack):
//   0x74000..0x747ff : X_in[0..511]  input 512 complex int16 (re in low16, im in high16)
//   0x74800..0x74fff : X[0..511]     output 512 complex int16 = FFT(X_in) / 512 (zero-overflow)
//   0x75000..0x7503b : 15 pre-conjugated Q15 scalar twiddles for stages 0..3 (half = 1,2,4,8)
//   0x75040..0x757ff : 496 pre-conjugated Q15 SIMD twiddles for stages 4..8 (half = 16..256, 64B-aligned)
//   0x76000..0x767ff : 512 bit-reversal source addresses (0x74000 + 4 * bitrev9(i))
//
// Scaling & overflow guarantee:
//   Every radix-2 butterfly computes:
//     u' = floor(u / 2) + floor((b * conj(W*)) / 2^16)
//     b' = floor(u / 2) - floor((b * conj(W*)) / 2^16)
//   where W* = round(32767 * exp(+j * 2*pi * j / len)), so b * conj(W*) = b * exp(-j * 2*pi * j / len).
//   Pass 0 runs 4-way unrolled bit-reversal gather; stages 0..3 run interleaved scalar M0.mac;
//   stages 4..8 run 512-bit SIMD (16 butterflies/iter via VA.vmpyxp{8op,conj} vps0=0 + VB.vadd16/vsub16).
//
// SPDX-License-Identifier: AGPL-3.0-or-later

// ---- 1. Core & 512-bit Vector Setup (vps0=0 -> >>16 constant across all SIMD stages) ----
S.mov #0x1B,modg
SC.lbf #0x1,vux
VB.vlbf #0x0F,vsatmod
VB.vlbf #0x0,vrndx
VB.vlbf #0x0,vrndv
VB.vlbf #0x0,vps0
VB.vlbf #0x3,vmsn0
SC.lbf #0x0C,stride0
SC.lbf #0x0,stride1
SC.mov #0x40,s0

// Persistent constants & Pass 0 setup:
//   vi0[0] = 16 x (32767 + 0j) for floor(u / 2)
//   a15    = 0x0000FFFF low-halfword packing mask
//   a14    = 1 persistent decrement constant
S.mov #0x00007FFF,a0
S.mov #127,a1
S.mov #0x0000FFFF,a15
S.mov #1,a14
VB.vmova{1op} a0,vc0
SC.mov #0x76000,r0
SC.mov #0x74800,r1
VB.vfill{8op,dw} vc0,vi0[0]
SQ.mov a1,lci0

// ---- 2. Pass 0: 4-Way Unrolled Bit-Reversal Gather (0x74000 -> 0x74800, 128 x 4 samples) ----
SQ.bkrep lci0,bitrev_end
LS0.ld{dw} (r0)+,a1
LS0.ld{dw} (r0)+,a2
LS0.ld{dw} (r0)+,a3
LS0.ld{dw} (r0)+,a4
nop
SC.mov a1,r2
SC.mov a2,r3
SC.mov a3,r4
SC.mov a4,r5
nop
LS0.ld{dw} (r2),a5
LS0.ld{dw} (r3),a6
LS0.ld{dw} (r4),a7
LS0.ld{dw} (r5),a8
nop
LS0.st{dw} a5,(r1)+
LS0.st{dw} a6,(r1)+
LS0.st{dw} a7,(r1)+
bitrev_end:
LS0.st{dw} a8,(r1)+
nop
nop

// ---- 3. Pass 1a: Dedicated Stage 0 (half = 1, W = 1+0j, 256 contiguous pairs) ----
// Saves ~16,000 packets vs generic twiddle butterfly + outer group loop.
S.mov #255,a0
SC.mov #0x74800,r0
SC.mov #0x74800,r1
nop
nop
nop
nop
nop
SQ.mov a0,lci0

SQ.bkrep lci0,s0_bfly_end
LS0.ld{dw} (r0)+,a1
LS0.ld{dw} (r0)+,a2
nop
nop
nop
S.shift{dw,ar} a1,#16,a3
S.shift{dw,ar} a2,#16,a4
S.shift{dw,ar} a1,#-17,a5
S.shift{dw,ar} a2,#-17,a6
nop
S.shift{dw,ar} a3,#-17,a3
S.shift{dw,ar} a4,#-17,a4
nop
nop
nop
M0.add a5,a6,a8
M0.add a3,a4,a7
M0.sub a5,a6,a5
M0.sub a3,a4,a3
nop
S.shift{dw,lg} a8,#16,a8
S.and a15,a7
S.shift{dw,lg} a5,#16,a5
S.and a15,a3
nop
nop
S.or a8,a7
nop
S.or a5,a3
LS0.st{dw} a7,(r1)+
s0_bfly_end:
LS0.st{dw} a3,(r1)+
nop
nop

// ---- 4. Pass 1b: Scalar DIT Stages 1..3 (half = 2, 4, 8 -> half_bytes = 8, 16, 32) ----
// Persistent across scalar stages:
//   a10 = half_bytes (8, 16, 32)
//   a11 = groups     (128, 64, 32)
//   a12 = tw_base    (0x75004, +8, +24)
S.mov #8,a10
S.mov #128,a11
S.mov #0x75004,a12
nop
nop
nop

scalar_stage_init:
S.shift{dw,lg} a10,#-2,a0
S.mov #0x74800,a9
S.mov a11,a13
nop
nop
M0.sub a0,#1,a14
nop
nop
nop
nop
nop
nop
nop

s_grp_loop:
M0.add a9,a10,a0
SC.mov a9,r0
SC.mov a9,r3
SC.mov a12,r2
SQ.mov a14,lci0
SC.mov a0,r1
SC.mov a0,r4
nop
nop
nop
nop

SQ.bkrep lci0,s_bfly_end
LS0.ld{dw} (r0)+,a1
LS0.ld{dw} (r1)+,a2
LS0.ld{dw} (r2)+,a3
S.mov #0,a4
S.mov #0,a5
S.shift{dw,ar} a1,#16,a6
S.shift{dw,ar} a1,#-17,a7
M0.mac a2l,a3l,a4
M0.mac a2h,a3l,a5
S.mov #0,a0
S.shift{dw,ar} a6,#-17,a6
nop
M0.mac a2h,a3h,a4
M0.mac a2l,a3h,a0
nop
nop
nop
S.shift{dw,ar} a4,#-16,a4
M0.sub a5,a0,a5
nop
nop
nop
M0.add a6,a4,a8
S.shift{dw,ar} a5,#-16,a5
M0.sub a6,a4,a4
nop
nop
S.and a15,a8
M0.add a7,a5,a0
S.and a15,a4
M0.sub a7,a5,a5
nop
nop
S.shift{dw,lg} a0,#16,a0
nop
S.shift{dw,lg} a5,#16,a5
nop
nop
S.or a0,a8
nop
S.or a5,a4
LS0.st{dw} a8,(r3)+
s_bfly_end:
LS0.st{dw} a4,(r4)+
nop
nop

// Advance group_base a9 += 2 * half_bytes; decrement groups a13
M0.add a9,a10,a9
M0.sub a13,#1,a13
nop
nop
nop
M0.add a9,a10,a9
S.cmp{eq} a13,#0x0,pr0
nop
nop
nop
nop
SQ.br{nt} s_grp_done,?pr0
SQ.br{t} s_grp_loop
s_grp_done:

// Next scalar stage: tw_base += half_bytes, half_bytes <<= 1, groups >>= 1; stop at half_bytes == 64
M0.add a12,a10,a12
S.shift{dw,lg} a10,#1,a10
S.shift{dw,lg} a11,#-1,a11
S.mov #64,a0
nop
nop
nop
M0.sub a10,a0,a0
nop
nop
nop
nop
S.cmp{eq} a0,#0x0,pr0
nop
SQ.br{nt} s_stages_done,?pr0
SQ.br{t} scalar_stage_init
s_stages_done:

// ---- 4. Pass 2: 512-bit SIMD DIT Stages 4..8 (half = 16, 32, 64, 128, 256) ----
//   a10 = half_bytes (64, 128, 256, 512, 1024)
//   a11 = groups     (16, 8, 4, 2, 1)
//   a12 = tw_base    (0x75040, +64, +192, +448, +960)
S.mov #64,a10
S.mov #16,a11
S.mov #0x75040,a12
nop
nop
nop

v_stage_loop:
S.shift{dw,lg} a10,#-6,a0
S.mov #0x74800,a9
S.mov a11,a13
nop
nop
M0.sub a0,#1,a14
nop
nop
nop
nop
nop
nop
nop

v_grp_loop:
M0.add a9,a10,a0
SC.mov a9,r0
SC.mov a9,r3
SC.mov a12,r2
SQ.mov a14,lci0
SC.mov a0,r1
SC.mov a0,r4
nop
nop
nop
nop

SQ.bkrep lci0,v_bfly_end
LS0.vlddw{8dw} (r0)+s0,vi1[0]
LS0.vlddw{8dw} (r1)+s0,vi2[0]
LS0.vlddw{8dw} (r2)+s0,vi3[0]
VA.vmpyxp{8op,conj} vi1[0],vi0[0],vi5[0]
VA.vmpyxp{8op,conj} vi2[0],vi3[0],vi6[0]
nop
nop
nop
nop
VB.vadd16{8op} vi5[0],vi6[0],vi4[0]
VB.vsub16{8op} vi5[0],vi6[0],vi8[0]
LS0.vstdw{8dw} vi4[0],(r3)+s0
v_bfly_end:
LS0.vstdw{8dw} vi8[0],(r4)+s0
nop
nop

// Advance group_base a9 += 2 * half_bytes; decrement groups a13
M0.add a9,a10,a9
M0.sub a13,#1,a13
nop
nop
nop
M0.add a9,a10,a9
S.cmp{eq} a13,#0x0,pr0
nop
nop
nop
nop
SQ.br{nt} v_grp_done,?pr0
SQ.br{t} v_grp_loop
v_grp_done:

// Next SIMD stage: tw_base += half_bytes, half_bytes <<= 1, groups >>= 1; stop at half_bytes == 2048
M0.add a12,a10,a12
S.shift{dw,lg} a10,#1,a10
S.shift{dw,lg} a11,#-1,a11
S.mov #2048,a0
nop
nop
nop
M0.sub a10,a0,a0
nop
nop
nop
nop
S.cmp{eq} a0,#0x0,pr0
nop
SQ.br{nt} v_stages_done,?pr0
SQ.br{t} v_stage_loop
v_stages_done:

halt
