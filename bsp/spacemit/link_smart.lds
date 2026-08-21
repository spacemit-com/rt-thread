/*
 * Copyright (c) 2022-2025, Spacemit
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 linker script for RT-Thread Smart (MMU enabled).
 *
 * Virtual memory (Sv39 kernel space):
 *   0xFFFFFFC000200000 : Kernel virtual base (2MB offset in high space)
 *
 * The physical load address is determined by the bootloader (OpenSBI).
 * PV_OFFSET is computed dynamically at boot by rt_hw_mem_setup_early().
 */

INCLUDE "link_stacksize.lds"

OUTPUT_ARCH("riscv")

__VIRT_BASE = 0xFFFFFFC000000000;

MEMORY
{
    SRAM : ORIGIN = __VIRT_BASE, LENGTH = 512M
}

ENTRY(_start)

SECTIONS
{
    . = __VIRT_BASE;

    __text_start = .;
    .start :
    {
        *(.start)
    } > SRAM

    . = ALIGN(8);

    .text :
    {
        *(.text)
        *(.text.*)
        *(.rodata)
        *(.rodata*)
        *(.gnu.linkonce.t*)

        . = ALIGN(8);
        __fsymtab_start = .;
        KEEP(*(FSymTab))
        __fsymtab_end = .;

        . = ALIGN(8);
        __vsymtab_start = .;
        KEEP(*(VSymTab))
        __vsymtab_end = .;

        . = ALIGN(8);
        __rt_init_start = .;
        KEEP(*(SORT(.rti_fn*)))
        __rt_init_end = .;

        . = ALIGN(8);
        PROVIDE(__rt_ofw_data_start = .);
        KEEP(*(SORT(.rt_ofw_data.*)))
        PROVIDE(__rt_ofw_data_end = .);

        . = ALIGN(8);
        __rt_utest_tc_tab_start = .;
        KEEP(*(UtestTcTab))
        __rt_utest_tc_tab_end = .;

        . = ALIGN(8);
        _etext = .;
    } > SRAM

    .eh_frame_hdr :
    {
        *(.eh_frame_hdr)
        *(.eh_frame_entry)
    } > SRAM
    .eh_frame : ONLY_IF_RO { KEEP(*(.eh_frame)) } > SRAM

    . = ALIGN(8);
    __text_end = .;

    .data :
    {
        *(.data)
        *(.data.*)
        *(.data1)
        *(.data1.*)

        . = ALIGN(8);
        PROVIDE(__global_pointer$ = . + 0x800);

        *(.sdata)
        *(.sdata.*)
    } > SRAM

    . = ALIGN(8);
    .ctors :
    {
        PROVIDE(__ctors_start__ = .);
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array))
        PROVIDE(__ctors_end__ = .);
    } > SRAM

    .dtors :
    {
        PROVIDE(__dtors_start__ = .);
        KEEP(*(SORT(.fini_array.*)))
        KEEP(*(.fini_array))
        PROVIDE(__dtors_end__ = .);
    } > SRAM

    /* stack for dual core */
    .stack :
    {
        . = ALIGN(64);
        __stack_start__ = .;
        /* Dynamically allocate stack areas according to RT_CPUS_NR */
        . += (__STACKSIZE__ * RT_CPUS_NR);
        __stack_end__ = .;
    } > SRAM

    .sbss :
    {
        __bss_start = .;
        *(.sbss)
        *(.sbss.*)
        *(.dynsbss)
        *(.scommon)
    } > SRAM

    .percpu (NOLOAD) :
    {
        /* 2MB Align for MMU early map */
        . = ALIGN(0x200000);
        PROVIDE(__percpu_start = .);

        *(.percpu)

        /* 2MB Align for MMU early map */
        . = ALIGN(0x200000);

        PROVIDE(__percpu_end = .);

        /* Clone the area */
        . = __percpu_end + (__percpu_end - __percpu_start) * (RT_CPUS_NR - 1);
        PROVIDE(__percpu_real_end = .);
    } > SRAM

    .bss :
    {
        *(.bss)
        *(.bss.*)
        *(.dynbss)
        *(COMMON)
	. = ALIGN(4096);
        __bss_end = .;
    } > SRAM

    _end = .;

    .stab          0 : { *(.stab) }
    .stabstr       0 : { *(.stabstr) }
    .debug          0 : { *(.debug) }
    .line           0 : { *(.line) }
    .debug_aranges  0 : { *(.debug_aranges) }
    .debug_pubnames 0 : { *(.debug_pubnames) }
    .debug_info     0 : { *(.debug_info .gnu.linkonce.wi.*) }
    .debug_abbrev   0 : { *(.debug_abbrev) }
    .debug_line     0 : { *(.debug_line) }
    .debug_frame    0 : { *(.debug_frame) }
    .debug_str      0 : { *(.debug_str) }
    .debug_loc      0 : { *(.debug_loc) }
    .debug_macinfo  0 : { *(.debug_macinfo) }
}
