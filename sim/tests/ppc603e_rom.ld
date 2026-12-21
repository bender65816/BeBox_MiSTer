/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (c) 2026 bender */
ENTRY(_reset_entry)

SECTIONS
{
    . = 0xfff00000;
    .rom_hdr : {
        QUAD(0x0000000000000000);
    }
    . = 0xfff00100;
    .text : {
        *(.text.reset)
        *(.text*)
        *(.rodata*)
        *(.data*)
    }
}
