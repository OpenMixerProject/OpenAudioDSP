/* SPDX-License-Identifier: GPL-3.0-only
 * EQ orchestration extracted from OpenX32, Copyright 2025 OpenMixerProject.
 */
#include "openaudiodsp/eq.h"

#include <filter.h>
#include <stddef.h>

#pragma optimize_for_speed

// The assembler kernel needs the ADSP-213xx and an even number of bands.
// Other configurations use the function of the ADI library (same coefficients, states and results).
#if defined(__ADSP21000__) && !defined(EQ_USE_LIBRARY)
#define EQ_USE_ASM 1
#else
#define EQ_USE_ASM 0
#endif

#if EQ_USE_ASM

extern void biquadKernel(const int* arguments); // see kernels.s

#endif

void eqProcessBatch(
    float samples[][OPENAUDIODSP_EQ_BLOCK_SAMPLES],
    const bool enabled[], const float pm coefficients[], float states[],
    int channelCount, int bandCount) {
    #if EQ_USE_ASM
    if ((enabled != NULL) && (channelCount > 0) && ((bandCount % 2) == 0)) {
        int arguments[10];
        arguments[0] = (int)&samples[0][0];
        arguments[1] = (int)enabled;
        arguments[2] = (int)coefficients;
        arguments[3] = (int)states;
        arguments[4] = 2 * bandCount;
        arguments[5] = 5 * bandCount;
        arguments[6] = OPENAUDIODSP_EQ_BLOCK_SAMPLES;
        arguments[7] = OPENAUDIODSP_EQ_BLOCK_SAMPLES - 1;
        arguments[8] = bandCount / 2;
        arguments[9] = channelCount;
        biquadKernel(arguments);
        return;
    }
    #endif

    for (int channel = 0; channel < channelCount; channel++) {
        if (enabled == NULL || enabled[channel]) {
            biquad_trans(samples[channel], coefficients + channel * 5 * bandCount,
                         states + channel * 2 * bandCount,
                         OPENAUDIODSP_EQ_BLOCK_SAMPLES, bandCount);
        }
    }
}
