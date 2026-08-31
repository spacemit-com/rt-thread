/*
 * Copyright (c) 2022-2025, Spacemit
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Embed the K3 device tree blob into the kernel image.
 * Symbols are visible as virtual addresses after MMU is enabled.
 */

    .section .rodata
    .balign 8
    .global k3_dtb_start
k3_dtb_start:
    .incbin "board/k3/k3-rtthread.dtb"
    .global k3_dtb_end
k3_dtb_end:
