/* SPDX-License-Identifier: GPL-3.0-only
 * Mix matrix (mix busses / main sums), Copyright 2025-2026 OpenMixerProject.
 */
#include "openaudiodsp/mixmatrix.h"

#include <string.h>

#pragma optimize_for_speed

#define N OPENAUDIODSP_MIXMATRIX_BLOCK_SAMPLES

// all sources are POST_FADER
void mixMatrixMainProcess(float output[][N], float input[][N],
                      const float pm gains[], const bool outputActive[],
                      int outputCount, int inputCount) {
    for (int o = 0; o < outputCount; o++) {
        float* restrict out = output[o];

        if ((outputActive != NULL) && !outputActive[o]) {
            // nothing is sent to this output: just clear it
            memset(out, 0, sizeof(output[o]));
            continue;
        }

        // gain row of this output: gain[i] = gain from input i to output o
        const float pm* restrict gain = &gains[o * inputCount];

        for (int s = 0; s < N; s++) {
            // column s of the input block: input[0][s], input[1][s], ...
            // consecutive inputs are N floats apart in memory
            const float* restrict x = &input[0][s];
            float sum = 0.0f;

            // one multiply-accumulate per input: gain via PM bus, sample via DM bus
            for (int i = 0; i < inputCount; i++) {
                sum += gain[i] * x[i * N];
            }
            out[s] = sum;
        }
    }
}
