; crt0.s - Minimal startup code for clean firmware
;
; Simple startup: clear RAM, set stack, jump to main
;
; ISR vectors jump to SDCC-generated ISR functions (e.g. _int0_isr)
; If no ISR is defined, the weak symbol will just reti

    .module crt0
    .globl  _main

    ; ISR function symbols
    .globl  _int0_isr
    .globl  _int1_isr
    .globl  _prog_tlp
    .globl  _prog_clock
    .globl  _prog_cfg
    .globl  _prog_sleep
    .globl  _pci_setup

    ; XSEG bounds, defined by the linker
    .globl  s_XSEG
    .globl  l_XSEG

; Interrupt vectors in absolute area
    .area   VECTOR  (ABS,CODE)

; Reset vector (address 0x0000)
    .org    0x0000
__reset:
    ljmp    __sdcc_program_startup

; External interrupt 0 vector (address 0x0003)
    .org    0x0003
__ext0_vector:
    ljmp    _int0_isr

; External interrupt 1 vector (address 0x0013)
    .org    0x0013
__ext1_vector:
    ljmp    _int1_isr

; what a program calls, after the vectors
    .org    0x0016
    ljmp    _prog_tlp
    ljmp    _prog_clock
    ljmp    _prog_cfg
    ljmp    _prog_sleep
    ljmp    _pci_setup

; Startup code in relocatable area
    .area   HOME    (CODE)
__sdcc_program_startup:
    ; Clear all internal RAM (IDATA 0x00-0xFF)
    mov     r0, #0xff
    clr     a
clear_ram_loop:
    mov     @r0, a
    djnz    r0, clear_ram_loop

    ; the stack is 0x40-0xFF and a program runs on it.  0x3D-0x3F (after the firmware's direct RAM) are the pointers of the
    ; program's external stack, P2 its page of XDATA (movx @r0): the firmware uses neither
    mov     sp, #0x3f
    mov     0xA0, #0x5C

    ; Clear the firmware's XDATA variables (large model)
    mov     r0, #l_XSEG
    mov     a, r0
    orl     a, #(l_XSEG >> 8)
    jz      clear_xseg_done
    mov     r1, #((l_XSEG + 255) >> 8)
    mov     dptr, #s_XSEG
    clr     a
clear_xseg_loop:
    movx    @dptr, a
    inc     dptr
    djnz    r0, clear_xseg_loop
    djnz    r1, clear_xseg_loop
clear_xseg_done:

    ; Initialize DPX = 0 (bank 0)
    mov     0x96, #0x00

    ; Jump to main
    ljmp    _main

    .area   GSINIT  (CODE)
    .area   GSFINAL (CODE)
    .area   HOME    (CODE)
