/* SPDX-License-Identifier: GPL-3.0-only
 * Mix matrix (mix busses / main sums), Copyright 2025-2026 OpenMixerProject.
 */
#include "openaudiodsp/mixmatrix.h"

#include <string.h>

#pragma optimize_for_speed

#define N OPENAUDIODSP_MIXMATRIX_BLOCK_SAMPLES

// Every source has its own pointer, so each send can use an individual tappoint
// (mixMatrixMainProcess() below always uses POST_FADER for all sources).
//
// The pointers are constant during a block. Loading them inside the innermost loop would
// cost an additional memory access and pipeline stalls for every single sample. Therefore
// the loops are swapped compared to mixMatrixMainProcess(): the inner loop runs over the
// consecutive samples of a source (SIMD), and every pointer is loaded only once per block.
/*
void mixMatrixBusProcess(int outputCount, float output[][N],
                    int inputCount, const float* input[][inputCount],
                    const float pm gains[], const bool outputActive[]) {
    for (int o = 0; o < outputCount; o++) {
        float* restrict out = output[o];
        memset(out, 0, sizeof(output[o]));

        if ((outputActive != NULL) && !outputActive[o]) {
            continue;
        }

        const float pm* restrict gain = &gains[o * inputCount];

        for (int i = 0; i < inputCount; i++) {
            const float* restrict src = input[o][i];  // eigener Tap-Point je Kanal
            const float g = gain[i];

            #pragma loop_count(N, N, 2)
            #pragma vector_for
            for (int s = 0; s < N; s++) {
                out[s] += g * src[s];
            }
        }
    }
}
*/

void mixMatrixBusProcess(int outputCount, float output[][N],
					int inputCount, const float* sources[],
					const float pm gains[], const bool outputActive[]) {
    for (int o = 0; o < outputCount; o++) {
        float* restrict out = output[o];

        if ((outputActive != NULL) && !outputActive[o]) {
            // nothing is sent to this output: just clear it
            memset(out, 0, sizeof(output[o]));
            continue;
        }

        // pointer row and gain row of this output
        const float** src = &sources[o * inputCount];
        const float pm* gain = &gains[o * inputCount];

        #pragma loop_count(N, N, 2)
        #pragma vector_for
        for (int s = 0; s < N; s++) {
            out[s] = 0.0f;
        }

        // four sources per pass: out[] is loaded and stored only once for four sources
        for (int i = 0; i < inputCount; i += 4) {
            const float* restrict x0 = src[i + 0];
            const float* restrict x1 = src[i + 1];
            const float* restrict x2 = src[i + 2];
            const float* restrict x3 = src[i + 3];
            const float g0 = gain[i + 0];
            const float g1 = gain[i + 1];
            const float g2 = gain[i + 2];
            const float g3 = gain[i + 3];

            #pragma loop_count(N, N, 2)
            #pragma vector_for
            for (int s = 0; s < N; s++) {
                out[s] = out[s] + g0 * x0[s] + g1 * x1[s] + g2 * x2[s] + g3 * x3[s];
            }
        }
    }
}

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
