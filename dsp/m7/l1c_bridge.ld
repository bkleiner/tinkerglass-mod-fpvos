/*
 * l1c_bridge.ld — Volatile Sparrow2 L1C Cortex-M7 hook linker script (zv902 01.00.1600).
 *
 * Linked at 0x73069000 (empty tail of stock L1C2 inside L1C MPU Region 8, RWX).
 * Zero .data/.bss: all telemetry & control state lives in non-cacheable SHARERAM
 * at 0x733f8100 (shared with AP MPU Region 12).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
ENTRY(fpvos_l1c_ipc_hook)

MEMORY
{
    L1C_HOOK (rwx) : ORIGIN = 0x73069000, LENGTH = 4K
}

SECTIONS
{
    .text : {
        KEEP(*(.text.entry))
        *(.text .text.*)
        *(.rodata .rodata.*)
    } > L1C_HOOK

    /DISCARD/ : {
        *(.ARM.exidx*)
        *(.ARM.extab*)
        *(.comment)
        *(.note*)
    }
}
