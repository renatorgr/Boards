/* fault.ld - the memory of the pretend Cortex-M7 (fault.cpp). Changes: the README changelog and the git log.
   SPDX-License-Identifier: GPL-3.0-or-later (file COPYING)
   mps2-an500: 4 MB at 0 for the code; RAM as the Teensy has it: variables, the 32 bytes at _ebss, the stack coming down to them */
MEMORY { CODE (rx) : ORIGIN = 0, LENGTH = 1M  RAM (rw) : ORIGIN = 0x20000000, LENGTH = 32K  RAM2 (rw) : ORIGIN = 0x20100000, LENGTH = 64K }
SECTIONS
{
    .text : { KEEP(*(.vectors)) *(.text*) *(.rodata*) } > CODE
    .ARM.exidx : { *(.ARM.exidx*) } > CODE
    .data : { *(.data*) } > RAM
    .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(32); _ebss = .; } > RAM
    .dma (NOLOAD) : { *(.dmabuffers) } > RAM2
    _estack = ORIGIN(RAM) + LENGTH(RAM);
}
