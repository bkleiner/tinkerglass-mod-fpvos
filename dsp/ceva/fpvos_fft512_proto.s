// fpvos_fft512_proto.s — Prototype 512-pt Radix-2 DIT Complex FFT on Sparrow2 CEVA-XC DSP
//
// Assembled with E420Z/Dji-N3-G3-ceva-x-dsp-sdk-asm-dsm:
//   python3 cevasm.py dsp/ceva/fpvos_fft512_proto.s --layout line --base 0x2c000 -o /tmp/fpvos_fft512.bin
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
//   Stages 0..3 (half = 1..8) run in local scalar M0.mac; stages 4..8 (half = 16..256) run in
//   512-bit dual-unit SIMD (16 butterflies per loop iteration via VA.vmpyxp{8op,conj} vps0=0 + VB.vadd16/vsub16).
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

// vi0[0] = 16 x (32767 + 0j) so VA.vmpyxp{8op,conj}(u, vi0) with vps0=0 computes floor(u / 2)
S.mov #0x00007FFF,a0
VB.vmova{1op} a0,vc0
VB.vfill{8op,dw} vc0,vi0[0]

// a15 = 0x0000FFFF low-halfword packing mask
S.mov #0x0000FFFF,a15

// ---- 2. Pass 0: Bit-Reversal Gather (0x74000 -> 0x74800, 512 samples) ----
SC.mov #0x76000,r0
SC.mov #0x74800,r1
S.mov #511,a0
SQ.mov a0,lci0
SQ.bkrep lci0,bitrev_end
LS0.ld{dw} (r0)+,a1
SC.mov a1,r2
LS0.ld{dw} (r2),a2
bitrev_end:
LS0.st{dw} a2,(r1)+
nop
nop

// ---- 3. Pass 1: Scalar DIT Stages 0..3 (half = 1, 2, 4, 8 -> half_bytes = 4, 8, 16, 32) ----
// Persistent across scalar stages:
//   a10 = half_bytes (4, 8, 16, 32)
//   a11 = groups     (256, 128, 64, 32)
//   a12 = tw_base    (0x75000, +4, +12, +28)
S.mov #4,a10
S.mov #256,a11
S.mov #0x75000,a12

scalar_stage_init:
S.mov #0x74800,a9
S.mov a11,a13

s_grp_loop:
// Inner butterfly loop count: half_samples = half_bytes >> 2, lci0 = half_samples - 1
S.shift{dw,lg} a10,#-2,a0
S.mov #1,a1
M0.sub a0,a1,a14

SC.mov a9,r0
SC.mov a9,r3
M0.add a9,a10,a0
SC.mov a0,r1
SC.mov a0,r4
SC.mov a12,r2
SQ.mov a14,lci0

SQ.bkrep lci0,s_bfly_end
LS0.ld{dw} (r0)+,a1
LS0.ld{dw} (r1)+,a2
LS0.ld{dw} (r2)+,a3

// v_re = (b_re * w_re + b_im * w_im) >> 16
S.mov #0,a4
M0.mac a2l,a3l,a4
M0.mac a2h,a3h,a4
S.shift{dw,ar} a4,#-16,a4

// v_im = (b_im * w_re - b_re * w_im) >> 16
S.mov #0,a5
M0.mac a2h,a3l,a5
S.mov #0,a6
M0.mac a2l,a3h,a6
M0.sub a5,a6,a5
S.shift{dw,ar} a5,#-16,a5

// u_h_re = sign_ext16(u) >> 1; u_h_im = high16(u) >> 1
S.shift{dw,ar} a1,#16,a6
S.shift{dw,ar} a6,#-17,a6
S.shift{dw,ar} a1,#-17,a7

// u' = (u_h_re + v_re) | ((u_h_im + v_im) << 16)
M0.add a6,a4,a8
M0.add a7,a5,a0
S.and a15,a8
S.shift{dw,lg} a0,#16,a0
S.or a0,a8
LS0.st{dw} a8,(r3)+

// b' = (u_h_re - v_re) | ((u_h_im - v_im) << 16)
M0.sub a6,a4,a8
M0.sub a7,a5,a0
S.and a15,a8
S.shift{dw,lg} a0,#16,a0
S.or a0,a8
s_bfly_end:
LS0.st{dw} a8,(r4)+
nop
nop

// Advance group_base a9 += 2 * half_bytes; decrement groups a13
M0.add a9,a10,a9
M0.add a9,a10,a9
S.mov #1,a0
M0.sub a13,a0,a13
S.cmp{eq} a13,#0x0,pr0
SQ.br{nt} s_grp_done,?pr0
SQ.br{t} s_grp_loop
s_grp_done:

// Next scalar stage: tw_base += half_bytes, half_bytes <<= 1, groups >>= 1; stop at half_bytes == 64
M0.add a12,a10,a12
S.shift{dw,lg} a10,#1,a10
S.shift{dw,lg} a11,#-1,a11
S.mov #64,a0
M0.sub a10,a0,a0
S.cmp{eq} a0,#0x0,pr0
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

v_stage_loop:
S.mov #0x74800,a9
S.mov a11,a13

// Vector iterations per group: nvecs = half_bytes >> 6; lci0 = nvecs - 1
S.shift{dw,lg} a10,#-6,a0
S.mov #1,a1
M0.sub a0,a1,a14

v_grp_loop:
SC.mov a9,r0
SC.mov a9,r3
M0.add a9,a10,a0
SC.mov a0,r1
SC.mov a0,r4
SC.mov a12,r2
SQ.mov a14,lci0

SQ.bkrep lci0,v_bfly_end
LS0.vlddw{8dw} (r0)+s0,vi1[0]
LS0.vlddw{8dw} (r1)+s0,vi2[0]
LS0.vlddw{8dw} (r2)+s0,vi3[0]
VA.vmpyxp{8op,conj} vi1[0],vi0[0],vi5[0]
VA.vmpyxp{8op,conj} vi2[0],vi3[0],vi6[0]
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
M0.add a9,a10,a9
S.mov #1,a0
M0.sub a13,a0,a13
S.cmp{eq} a13,#0x0,pr0
SQ.br{nt} v_grp_done,?pr0
SQ.br{t} v_grp_loop
v_grp_done:

// Next SIMD stage: tw_base += half_bytes, half_bytes <<= 1, groups >>= 1; stop at half_bytes == 2048
M0.add a12,a10,a12
S.shift{dw,lg} a10,#1,a10
S.shift{dw,lg} a11,#-1,a11
S.mov #2048,a0
M0.sub a10,a0,a0
S.cmp{eq} a0,#0x0,pr0
SQ.br{nt} v_stages_done,?pr0
SQ.br{t} v_stage_loop
v_stages_done:

halt
