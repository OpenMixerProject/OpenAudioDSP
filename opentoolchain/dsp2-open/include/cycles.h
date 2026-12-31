/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef DSP2_OPEN_CYCLES_H
#define DSP2_OPEN_CYCLES_H
#include "../../dsp1-open/include/cycle_count.h"

typedef struct { cycle_t start, _cycles; } cycle_stats_t;
#define CYCLES_RESET(s) ((s)._cycles = 0u)
#define CYCLES_INIT(s) CYCLES_RESET(s)
#define CYCLES_START(s) START_CYCLE_COUNT((s).start)
#define CYCLES_STOP(s) STOP_CYCLE_COUNT((s)._cycles, (s).start)
#endif
