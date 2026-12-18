/* The IOS device processor's 64 KiB of block RAM: code, data and the stack from the top down. */
OUTPUT_ARCH(riscv)
ENTRY(_start)
MEMORY { ram (rwx) : ORIGIN = 0x00000000, LENGTH = 64K }
SECTIONS {
  .text : { KEEP(*(.text.start)) *(.text .text.*) *(.rodata .rodata.* .srodata .srodata.*) } > ram
  .data : { *(.data .data.* .sdata .sdata.*) } > ram
  . = ALIGN(4);
  __bss_start = .;
  .bss : { *(.bss .bss.* .sbss .sbss.*) *(COMMON) } > ram
  . = ALIGN(4);
  __bss_end = .;
  ASSERT(. <= 0xe000, "the program leaves no room for its stack")
  __stack_top = 0x10000;
  /DISCARD/ : { *(.comment) *(.note*) *(.eh_frame*) *(.riscv.attributes) }
}
