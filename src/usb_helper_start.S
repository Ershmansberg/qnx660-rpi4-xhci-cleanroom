    .syntax unified
    .arch armv7-a
    .arch_extension virt
    .arm

    .section .text.start, "ax", %progbits
    .global _start
    .type _start, %function

_start:
    mrs     r0, cpsr
    and     r0, r0, #0x1f
    cmp     r0, #0x1a
    bne     .Lsvc_path

    mov     r0, #0
    mcr     p15, 4, r0, c1, c1, 0
    isb

    mrs     r0, cpsr
    bic     r0, r0, #0x1f
    orr     r0, r0, #0xd3
    msr     spsr_hyp, r0
    adr     r0, .Lsvc_path
    msr     elr_hyp, r0
    eret

.Lsvc_path:
    cpsid   aif
    mrs     r0, cpsr
    bic     r0, r0, #0x1f
    orr     r0, r0, #0xd3
    msr     cpsr_c, r0

    adr     r10, _start

    ldr     r0, =0x0004444f
    mcr     p15, 0, r0, c10, c2, 0
    ldr     r0, =0x00484c4b
    mcr     p15, 0, r0, c10, c2, 1

    add     r1, r10, #0x1c0000
    mov     r2, #0
    mcrr    p15, 0, r1, r2, c2
    add     r1, r10, #0x1c4000
    mcrr    p15, 1, r1, r2, c2

    ldr     r0, =0xb1023100
    mcr     p15, 0, r0, c2, c0, 2
    isb

    mov     r0, #0
    mcr     p15, 0, r0, c8, c7, 0
    mcr     p15, 0, r0, c7, c5, 0
    dsb
    isb

    mrc     p15, 0, r0, c1, c0, 0
    bic     r0, r0, #0x00000002
    bic     r0, r0, #0x00000004
    bic     r0, r0, #0x00001000
    orr     r0, r0, #0x00000001
    mcr     p15, 0, r0, c1, c0, 0
    dsb
    isb

    ldr     sp, =0xE01B0000
    ldr     r0, =helper_entry
    bx      r0

    .ltorg
    .size _start, .-_start
