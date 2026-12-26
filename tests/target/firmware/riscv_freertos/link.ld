ENTRY(_start)
MEMORY { RAM (rwx) : ORIGIN = 0x80000000, LENGTH = 256K }
SECTIONS {
  .text : { KEEP(*(.init)) *(.text*) *(.rodata*) *(.srodata*) } > RAM
  .data : { . = ALIGN(8); *(.data*) __global_pointer$ = . + 0x800; *(.sdata*) } > RAM
  .bss (NOLOAD) : { . = ALIGN(8); _bss_start = .; *(.sbss*) *(.bss*) *(COMMON) . = ALIGN(8); _bss_end = .; } > RAM
  . = ALIGN(16); . += 0x1000; _stack_top = .;
}
