// Vector table and start-up of DSP1 for the ADSP-21371 (vectors: PGR table B-2; SYSCTL.IIVT:
// HWR appendix A). The vectors jump to the direct interrupt entries of the project's
// interrupts.s, which expect a pushed status stack; IRQ and core timer interrupts push it by
// themselves (PGR "Status Stack").
#define VEC(irp)     JUMP __dispatcher_##irp (DB); PUSH STS; NOP; NOP;
#define VEC_IRQ(irp) JUMP __dispatcher_##irp; NOP; NOP; NOP;
    .section .ivt;
    .global __sharc_ivt;
__sharc_ivt:
    NOP; NOP; NOP; NOP;
    NOP; JUMP _start; NOP; NOP;
    VEC(IICDI) VEC(SOVFI) VEC_IRQ(TMZHI) VEC(SPERRI) VEC(BKPI)
    RTI; RTI; RTI; RTI;
    VEC_IRQ(IRQ2I) VEC_IRQ(IRQ1I) VEC_IRQ(IRQ0I)
    VEC(P0I) VEC(P1I) VEC(P2I) VEC(P3I) VEC(P4I) VEC(P5I) VEC(P6I) VEC(P7I) VEC(P8I) VEC(P9I)
    VEC(P10I) VEC(P11I) VEC(P12I) VEC(P13I) VEC(P14I) VEC(P15I) VEC(P16I) VEC(P17I) VEC(P18I)
    VEC(CB7I) VEC(CB15I) VEC_IRQ(TMZLI)
    VEC(FIXI) VEC(FLTOI) VEC(FLTUI) VEC(FLTII) VEC(EMULI)
    VEC(SFT0I) VEC(SFT1I) VEC(SFT2I) VEC(SFT3I)

    .section .text;
    .global _start;
_start:
    MODE1 = 0x01010000;         // CBUFEN, RND32
    MMASK = 0x00E0A4FF;         // docs/abi.md: handlers start in SISD, primary registers
    NOP;
    .abi_exempt all, "start-up: the constant M registers and zero L registers";
    M5 = 0; M6 = 1; M7 = -1; M13 = 0; M14 = 1; M15 = -1;
    L0 = 0; L1 = 0; L2 = 0; L3 = 0; L4 = 0; L5 = 0; L6 = 0; L7 = 0;
    L8 = 0; L9 = 0; L10 = 0; L11 = 0; L12 = 0; L13 = 0; L14 = 0; L15 = 0;
    I7 = __stack_end;
    MODIFY(I7, -1);
    I6 = I7;
    .abi_exempt_end;
    R0 = DM(0x30024);           // SYSCTL.IIVT: vectors in internal RAM
    R0 = BSET R0 BY 2;
    DM(0x30024) = R0;
    NOP;
    // The boot stream fills the .bss sections with zeros (HWR 17-19, ZERO_INIT blocks).
    CJUMP _main (DB);
    DM(I7, M7) = R2;
    DM(I7, M7) = PC;
halt:
    IDLE;
    JUMP halt;
