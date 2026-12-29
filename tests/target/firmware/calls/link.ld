SECTIONS {
  . = ORIGIN_OF_CODE;
  .text : { KEEP(*(.init)) *(.text*) *(.rodata*) *(.srodata*) }
  . = ORIGIN_OF_DATA;
  .bss : { *(.sbss*) *(.bss*) *(COMMON) }
  _stack_top = ORIGIN_OF_DATA + 0x2000;
}
