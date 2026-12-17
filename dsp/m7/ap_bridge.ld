/*
 * ap_bridge.ld — Volatile Sparrow2 AP Cortex-M7 hook linker script (zv902 01.00.1600).
 *
 * Code & rodata live in free AP ITCM (0x00051000, 24 KiB max).
 * BSS lives in already-RW former LK SRAM (0x61180000).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
ENTRY(fpvos_ap_entry)

MEMORY
{
    HOOK_ITCM (rx) : ORIGIN = 0x00051000, LENGTH = 24K
    HOOK_RAM  (rw) : ORIGIN = 0x61180000, LENGTH = 64K
}

SECTIONS
{
    .text : {
        KEEP(*(.text.entry))
        *(.text .text.*)
        *(.rodata .rodata.*)
    } > HOOK_ITCM

    .bss (NOLOAD) : {
        __bss_start = .;
        *(.bss .bss.*)
        *(COMMON)
        __bss_end = .;
    } > HOOK_RAM

    /DISCARD/ : {
        *(.ARM.exidx*)
        *(.ARM.extab*)
        *(.comment)
        *(.note*)
    }
}
