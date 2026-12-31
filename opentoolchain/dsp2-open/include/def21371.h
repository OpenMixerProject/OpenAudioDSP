/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef DSP2_OPEN_DEF21371_H
#define DSP2_OPEN_DEF21371_H
#include "../../dsp1-open/include/def21371.h"

/* ADSP-2137x Hardware Reference rev 2.2, Appendix A register listing,
 * tables A-29, A-41, A-42, A-47 and A-63. Addresses count 32-bit words. */
#define pIISP5A    ((volatile unsigned *)0x848)
#define pTXSP6A    ((volatile unsigned *)0x4860)
#define OPMODE     (1u << 11)
#define L_FIRST    (1u << 16)
#define SPIFE      (1u << 7)
#define DAI_PIN_PULLUP 0x247D
#define pPCG_CTLA0 ((volatile unsigned *)0x24C0)
#define pPCG_CTLA1 ((volatile unsigned *)0x24C1)
#define pPCG_CTLB0 ((volatile unsigned *)0x24C2)
#define pPCG_CTLB1 ((volatile unsigned *)0x24C3)
#define pPCG_PW    ((volatile unsigned *)0x24C4)
#define pPCG_SYNC  ((volatile unsigned *)0x24C5)
#define ENFSA      (1u << 30)
#define ENCLKA     (1u << 31)
#define ENCLKB     (1u << 31)
#define FSASOURCE  (1u << 30)
#define CLKASOURCE (1u << 31)
#define CLKBSOURCE (1u << 31)
#define pDITCTL    ((volatile unsigned *)0x24A0)
#define DIT_EN       1u
#define DIT_SMODEIN0 (1u << 6)
#define DIT_AUTO     (1u << 9)
/* PGR, IMASK: peripheral interrupts start at bit 11. */
#define P4I (1u << 15)
#endif
