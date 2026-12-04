# Minimal bare-metal start-up for Spike (no operating system, no C library).
    .section .text.init
    .globl _start
_start:
    la    sp, _stack_top
    li    t0, 0x6000          # mstatus.FS = 3 (dirty): turn the floating-point unit on
    csrs  mstatus, t0
    csrw  fcsr, zero          # rounding mode = RNE, all flags clear
    call  main
    # tell Spike to exit: tohost = (exit_code << 1) | 1
    slli  a0, a0, 1
    ori   a0, a0, 1
    la    t0, tohost
    sd    a0, 0(t0)
1:  j     1b
