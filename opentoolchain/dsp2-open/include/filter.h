/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef DSP2_OPEN_FILTER_H
#define DSP2_OPEN_FILTER_H
#ifndef __cplusplus
#include <sharc.h>
#endif
#include <sharc_dsp.h>

/* DSP2 stores each pair as [z1A,z1B,z2A,z2B], followed by [z1,z2]
 * for an odd final section. Pass this layout directly to the kernel. */
#ifdef __cplusplus
extern "C"
#endif
void sharc_biquad_paired_pm_f(float *, const float __pm *, float *, int, int);

static inline void biquad_trans(float *samples, const float __pm *taps,
                                float *state, int n, int sections)
{
    if (n <= 0) return;
    sharc_biquad_paired_pm_f(samples, taps, state, n, sections);
}
#endif
