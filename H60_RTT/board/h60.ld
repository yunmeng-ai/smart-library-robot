ENTRY(Reset_Handler)
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 512K
    SRAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}
SECTIONS
{
    .text : {
        KEEP(*(.isr_vector))
        *(.text .text.* .rodata .rodata.* .glue_7 .glue_7t)
        . = ALIGN(4);
        __fsymtab_start = .;
        KEEP(*(FSymTab))
        __fsymtab_end = .;
        __vsymtab_start = .;
        KEEP(*(VSymTab))
        __vsymtab_end = .;
        . = ALIGN(4);
        __rt_init_start = .;
        KEEP(*(SORT(.rti_fn*)))
        __rt_init_end = .;
    } > FLASH
    .ARM.extab : { *(.ARM.extab*) } > FLASH
    .ARM.exidx : {
        __exidx_start = .;
        *(.ARM.exidx*)
        __exidx_end = .;
    } > FLASH
    .data : {
        . = ALIGN(4);
        _sdata = .;
        *(.data .data.*)
        . = ALIGN(4);
        _edata = .;
    } > SRAM AT > FLASH
    _sidata = LOADADDR(.data);
    .stack (NOLOAD) : {
        . = ALIGN(8);
        _sstack = .;
        . += 4096;
        _estack = .;
    } > SRAM
    .bss (NOLOAD) : {
        . = ALIGN(8);
        _sbss = .;
        *(.bss .bss.* COMMON)
        . = ALIGN(8);
        _ebss = .;
        _end = .;
    } > SRAM
    ASSERT((_estack & 7) == 0, "MSP alignment")
    ASSERT((_sidata & 3) == 0, "data load alignment")
    ASSERT(_end + 16384 <= ORIGIN(SRAM) + LENGTH(SRAM), "insufficient heap")
    ASSERT(__fsymtab_end > __fsymtab_start, "MSH commands missing")
}
