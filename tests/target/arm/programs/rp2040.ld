/* Flash of an RP2040: the second stage, then the program; code that runs while
   the flash can't be read is copied to RAM with .data. */
ENTRY(reset)
SECTIONS
{
  .boot2 0x10000000 : { KEEP(*(.boot2)) . = 0x100; }
  .text 0x10000100 : { KEEP(*(.vectors)) *(.text*) *(.rodata*) . = ALIGN(4); }
  data_load = .;
  .data 0x20000000 : AT(data_load) { data_start = .; *(.data* .ram_code) . = ALIGN(4); data_end = .; }
  .bss (NOLOAD) : { *(.bss* COMMON) . = ALIGN(4); bss_end = .; }
  .kept (NOLOAD) : { *(.kept) }
  /DISCARD/ : { *(.ARM.*) *(.comment) *(.note*) }
}
