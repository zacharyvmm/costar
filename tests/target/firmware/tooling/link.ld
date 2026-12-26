MEMORY {
  flash (rx) : ORIGIN = 0x20010000, LENGTH = 64K
  ram (rwx) : ORIGIN = 0x80000000, LENGTH = 16K
}
ENTRY(_start)
SECTIONS {
  .text : { *(.init) *(.text*) *(.rodata*) *(.srodata*) } > flash
  .data : ALIGN(4) {
    _data_start = .;
    *(.data*)
    . = ALIGN(4);
    __global_pointer$ = .;
    *(.sdata*)
    *(.sbss*) *(.bss*) *(COMMON)
    . = ALIGN(4);
    _data_end = .;
  } > ram AT > flash
  _data_load = LOADADDR(.data);
  _stack_top = ORIGIN(ram) + LENGTH(ram);
}
