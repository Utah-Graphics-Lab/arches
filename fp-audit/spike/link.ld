/* Spike's RAM starts at 0x80000000. begin_signature/end_signature mark the
   results array that `spike +signature=FILE` writes out at exit. */
OUTPUT_ARCH(riscv)
ENTRY(_start)
SECTIONS
{
    . = 0x80000000;
    .text.init : { *(.text.init) }
    .text      : { *(.text*) }
    . = ALIGN(0x1000);
    .tohost    : { *(.tohost) }
    . = ALIGN(16);
    .data      : {
        begin_signature = .;
        *(.data.sig)
        end_signature = .;
        *(.data*) *(.sdata*) *(.rodata*) *(.srodata*)
    }
    .bss       : { *(.bss*) *(.sbss*) *(COMMON) }
    . = ALIGN(16);
    . += 0x4000;
    _stack_top = .;
}
