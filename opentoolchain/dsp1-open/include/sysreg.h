#ifndef SYSREG_OPEN_H
#define SYSREG_OPEN_H
#include <sharc.h>
#define sysreg_IMASK SYSREG_IMASK
#define sysreg_LIRPTL SYSREG_LIRPTL
#define sysreg_MODE1 SYSREG_MODE1
#define sysreg_FLAGS SYSREG_FLAGS
#define sysreg_bit_set(r, m) __builtin_sysreg_bit_set((r), (m))
#define sysreg_bit_clr(r, m) __builtin_sysreg_bit_clr((r), (m))
#define sysreg_bit_tgl(r, m) __builtin_sysreg_bit_tgl((r), (m))
#endif
