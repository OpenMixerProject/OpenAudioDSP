/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef DSP2_OPEN_SYSREG_H
#define DSP2_OPEN_SYSREG_H
#ifdef __cplusplus
/* Open cfront built-in indices (sharc.h), not register addresses. */
extern "C" void __builtin_sysreg_bit_set(int, unsigned);
extern "C" void __builtin_sysreg_bit_clr(int, unsigned);
#define sysreg_MODE1 0
#define sysreg_IMASK 2
#define sysreg_FLAGS 14
#define sysreg_bit_set __builtin_sysreg_bit_set
#define sysreg_bit_clr __builtin_sysreg_bit_clr
#else
#include "../../dsp1-open/include/sysreg.h"
#endif
#endif
