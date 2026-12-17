; fpvos_dsp_probe.s — First clean-room CEVA-XC DSP kernel for Sparrow2 (zv902 01.00.1600)
;
; Loaded volatilely into free PMEM at 0x0002c000 (above za530_pro stock 0x00000..0x2b980)
; by splicing a type=1 record at the end of the 0x73200000 record chain and redirecting
; L1OS Task 0 entry (SHARERAM 0x733f0d9c: stock 0x00003e92 -> 0x0002c000).
;
; Proves both scalar CEVA-XC execution and 512-bit VPU SIMD execution by writing:
;   0x73341000: 'FPV1' (0x31565046)
;   0x73341004: 0x00010000 (ABI v1.0)
;   0x73341008: 0x0002c000 (our PMEM entry)
;   0x7334100c: 0x00003e92 (stock Task 0 resume PC)
;   0x73341040..0x7334107f: 64 bytes (16 x 0x55aa1234) via vsplat.a0 + vst.512
; (Placed at 0x73341000, in the free 256 KiB SHARERAM gap past the 0x520 B boot stub
; at 0x73340000 and completely outside the 0x73200000..0x732fffff RXDFE sample ring.)
; Then jumps cleanly to stock L1OS Task 0 (0x00003e92).
;
; SPDX-License-Identifier: AGPL-3.0-or-later

.equ SHM_MAILBOX,  0x733f8000
.equ SHM_VPU_OUT,  0x733f8040
.equ DMEM_SCRATCH, 0x0007c000   ; 64 B local DMEM scratch (below 0x7d000 DTCM stack)
.equ FPV1_MAGIC,   0x31565046   ; 'FPV1'
.equ FPV1_VERSION, 0x00010000
.equ OUR_ENTRY,    0x0002c000
.equ STOCK_TASK0,  0x00003e92
.equ VPU_PATTERN,  0x55aa1234
.equ DDMA_OUT_64B, 0x5c000040   ; CPM 0x24: internal->external (bit 30 set) | 64 bytes

.org 0x2c000
.safe_nops 4

fpvos_dsp_probe_entry:
    push r6
    push r7
    push a0
    push a1

    ; Disable scalar store saturation and enable the 512-bit vector unit
    vpu 0x8de2 0x001b           ; S.mov #0x1B,modg
    vpu 0xb3e0 0x001c           ; SC.lbf #0x1,vux

    ; Stamp scalar proof mailbox at 0x733f8000..0x733f800f
    mov #SHM_MAILBOX, r6
    mov #FPV1_MAGIC, a0
    st.dw a0, (r6)+
    mov #FPV1_VERSION, a0
    st.dw a0, (r6)+
    mov #OUR_ENTRY, a0
    st.dw a0, (r6)+
    mov #STOCK_TASK0, a0
    st.dw a0, (r6)+

    ; Prove 512-bit VPU SIMD execution into local DMEM (0x7c000..0x7c03f)
    vpu 0xbff5 0xc20f           ; VB.vlbf #0x0F,vsatmod
    vpu 0xbff5 0xca00           ; VB.vlbf #0x0,vrndx
    vpu 0xbff5 0x9e00           ; VB.vlbf #0x0,vrndv
    mov #VPU_PATTERN, a0
    vsplat.a0                   ; VB.vmova{1op} a0,vc0
    vpu 0xbff3 0x221e           ; VB.vfill{8op,dw} vc0,vi4[0]
    mov #DMEM_SCRATCH, r7
    vpu 0x87c0 0xc038           ; LS0.vstdw{8dw} vi4[0],(r7) -> local DMEM 0x7c000

    ; Flush 64 B local DMEM 0x7c000 -> external SHARERAM 0x733f8040 via CPM Data DMA
    mov #0x20, r6
    vpu 0xb3b9 0xa0c7           ; SC.out{dw,cpm} r7,(r6)   (CPM 0x20 = internal addr)
    mov #SHM_VPU_OUT, r7
    mov #0x1c, r6
    vpu 0xb3b9 0xa0c7           ; SC.out{dw,cpm} r7,(r6)   (CPM 0x1C = external addr)
    mov #DDMA_OUT_64B, r7
    mov #0x24, r6
    vpu 0xb3b9 0xa0c7           ; SC.out{dw,cpm} r7,(r6)   (CPM 0x24 = start 64 B DDMA out)

    ; Core-internal wait for 64 B DDMA (~20 ns @ 3.3 GB/s; .safe_nops 4 turns each nop into 5)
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
    nop
    nop
    nop
    nop

    pop a1
    pop a0
    pop r7
    pop r6

    ; Hand off seamlessly to stock L1OS Task 0
    brr.long STOCK_TASK0
.align 32
