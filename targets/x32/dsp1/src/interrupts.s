/*
  OpenX32 - The OpenSource Operating System for the Behringer X32 Audio Mixing Console
  Copyright 2025-2026 OpenMixerProject
  https://github.com/OpenMixerProject/OpenX32

  This program is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License
  version 3 as published by the Free Software Foundation.

  Direct interrupt entries for DSP1
  =================================
  The interrupt vector table (app_IVT.s) jumps to __dispatcher_xxx for every interrupt.
  As this file defines all these symbols, the linker does not take the dispatchers of the
  runtime library. They have two disadvantages:
  - they remove all hardware loops from the loop stack and restore them afterwards. If the
    interrupt hits the end of a loop, the loop can end one pass too early.
  - they need about 500 cycles per interrupt and more than 1200 instructions.

  The handlers are C functions with "#pragma interrupt_complete": the compiler saves
  exactly the registers a handler uses and returns with RTI.

  app_IVT.s has already saved the status with PUSH STS and used ASTAT for the interrupt
  number: POP STS restores the original state, the handler saves it again on its own.

  Do not use adi_int_InstallHandler() in DSP1, it would link the complete dispatcher again.
  To use a further interrupt: remove its line from the list "unused" below, add a
  DIRECT_INTERRUPT() and enable the interrupt in main() (IMASK or LIRPTL).
*/

#define DIRECT_INTERRUPT(irp, handler)	\
	.GLOBAL __dispatcher_##irp;			\
	.EXTERN handler;					\
	__dispatcher_##irp:					\
		POP STS;						\
		NOP;							\
		JUMP handler;					\
	.__dispatcher_##irp##.end:

#define UNUSED(irp)						\
	.GLOBAL __dispatcher_##irp;			\
	__dispatcher_##irp:

.SECTION/PM/DOUBLE32 seg_int_code;

DIRECT_INTERRUPT(P0I, _misc0ISR)		// DAI high priority: first edge of the TDM framesync
DIRECT_INTERRUPT(P1I, _spiISR)			// SPI
DIRECT_INTERRUPT(P11I, _audioRxISR)		// SPORT7: new audio data

// unused interrupts with status saved by app_IVT.s (they are masked and should never happen)
UNUSED(IICDI)
UNUSED(SOVFI)
UNUSED(SPERRI)
UNUSED(BKPI)
UNUSED(P2I)
UNUSED(P3I)
UNUSED(P5I)
UNUSED(P6I)
UNUSED(P7I)
UNUSED(P8I)
UNUSED(P9I)
UNUSED(P10I)
UNUSED(P4I)
UNUSED(P12I)
UNUSED(P13I)
UNUSED(P14I)
UNUSED(P15I)
UNUSED(P16I)
UNUSED(P17I)
UNUSED(P18I)
UNUSED(CB7I)
UNUSED(CB15I)
UNUSED(FIXI)
UNUSED(FLTOI)
UNUSED(FLTUI)
UNUSED(FLTII)
UNUSED(EMULI)
UNUSED(SFT0I)
UNUSED(SFT1I)
UNUSED(SFT2I)
UNUSED(SFT3I)
	POP STS;
	NOP;
	RTI;

// unused interrupts with status saved by the hardware
UNUSED(TMZHI)
UNUSED(IRQ2I)
UNUSED(IRQ1I)
UNUSED(IRQ0I)
UNUSED(TMZLI)
	NOP;
	RTI;
