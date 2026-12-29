ENTRY(test_start)
SECTIONS {
    . = 0;
    .text : { KEEP(*(.vectors)) *(.text*) *(.rodata*) }
    /* Keep test state above the descending stack at 0x20010000. */
    .bss 0x20010000 (NOLOAD) : { *(.bss*) *(COMMON) }
}
