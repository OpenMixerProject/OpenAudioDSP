/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef DSP2_OPEN_FILTER_H
#define DSP2_OPEN_FILTER_H
#ifndef __cplusplus
#include <sharc.h>
#endif
#include <sharc_dsp.h>

/* DSP2 stores each pair as [z1A,z1B,z2A,z2B]. The neutral kernel uses
 * [z1A,z2A,z1B,z2B]. The same swap restores the layout after processing. */
static inline void dsp2_swap_delays(float *state, int sections)
{
    for (int s = 0; s + 1 < sections; s += 2) {
        float tmp = state[2*s + 1];
        state[2*s + 1] = state[2*s + 2];
        state[2*s + 2] = tmp;
    }
}

static inline void biquad_trans(float *samples, const float __pm *taps,
                                float *state, int n, int sections)
{
    if (n <= 0) return;
    dsp2_swap_delays(state, sections);
    sharc_biquad_trans_pm_f(samples, taps, state, n, sections);
    dsp2_swap_delays(state, sections);
}
#endif
