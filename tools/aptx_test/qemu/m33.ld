/* mps2-an505 under QEMU (secure state): 4 MB code at 0x10000000, 4 MB SRAM at 0x38000000. */
MEMORY { ROM (rx) : ORIGIN = 0x10000000, LENGTH = 4M  RAM (rwx) : ORIGIN = 0x38000000, LENGTH = 4M }
SECTIONS {
  .text : { KEEP(*(.vectors)) *(.text*) *(.time_critical*) *(.rodata*) } > ROM
  .data : { __data_start = .; *(.data*) __data_end = .; } > RAM AT > ROM
  __data_load = LOADADDR(.data);
  .bss (NOLOAD) : { __bss_start__ = .; *(.bss*) *(COMMON) __bss_end__ = .; } > RAM
  __stack_top = ORIGIN(RAM) + LENGTH(RAM);
}
