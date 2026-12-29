MEMORY { rom : ORIGIN = 0, LENGTH = 16K }
SECTIONS {
  .rom : {
    KEEP(*(.vectors))
    *(.text*)
    *(.rodata*)
    /* What this ROM would keep in RAM, it can't have. */
    *(.data*) *(.bss*)
  } > rom
  /DISCARD/ : { *(.ARM.*) *(.comment) *(.note*) }
}
ENTRY(start)
