/* Code at CODE, data and the stack at RAM (given with --defsym). */
ENTRY(reset)
SECTIONS
{
  .text CODE : { KEEP(*(.vectors)) *(.text*) *(.rodata*) . = ALIGN(4); }
  .gateway : { . = ALIGN(32); gateway_start = .; *(.gateway) . = ALIGN(32); gateway_end = .; }
  data_load = .;
  .data RAM : AT(data_load) { data_start = .; *(.data*) . = ALIGN(4); data_end = .; }
  .bss (NOLOAD) : { *(.bss* COMMON) . = ALIGN(4); bss_end = .; }
  stack_top = RAM + 0x4000;
  /* What Non-secure code uses (trustzone.c), where it sees it. */
  .ns 0x00200000 : AT(0x10200000) { KEEP(*(.ns_vectors)) *(.ns_text) }
  .ns_bss 0x28200000 (NOLOAD) : { *(.ns_bss) }
  /DISCARD/ : { *(.ARM.*) *(.comment) *(.note*) }
}
