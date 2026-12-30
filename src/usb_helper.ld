ENTRY(_start)

SECTIONS
{
    . = 0xE0000000;
    .text : {
        *(.text.start)
        *(.text*)
        *(.rodata*)
        *(.data*)
    }
    .bss (NOLOAD) : {
        *(.bss*)
        *(COMMON)
    }
    /DISCARD/ : {
        *(.ARM.exidx*)
        *(.ARM.attributes*)
        *(.comment*)
    }
}
