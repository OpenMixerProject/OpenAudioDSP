/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef OPENAUDIODSP_MIXMATRIX_H
#define OPENAUDIODSP_MIXMATRIX_H

#include <stdbool.h>

#include "openaudiodsp/block_size.h"

#define OPENAUDIODSP_MIXMATRIX_BLOCK_SAMPLES OPENAUDIODSP_BLOCK_SAMPLES

#ifdef __cplusplus
extern "C" {
#endif

/* Mix matrix: every output is a weighted sum of all inputs (a mix bus).
 *
 * mixMatrixMainProcess(): all inputs are consecutive rows of one block.
 *
 *   output[o][s] = sum over i of gains[o * inputCount + i] * input[i][s]
 *
 * This is a matrix multiplication of the gain matrix [outputCount x inputCount]
 * with the input block [inputCount x N]. Each output sample is computed as one
 * dot product over all inputs, so the sum stays in a register instead of being
 * loaded and stored again for every input channel.
 *
 * On the SHARC the gains are read over the PM bus and the samples over the
 * DM bus, so both operands of the multiply-accumulate are fetched in the same
 * cycle. Keep the gains in a 'pm' array (section seg_pmda) for this.
 *
 * outputActive is optional (NULL = all outputs active). An inactive output is
 * set to silence without any multiplications, e.g. a mix bus without sends.
 * input and output must not overlap; inputCount and outputCount must be >= 0.
 * Requires the SHARC compiler for the 'pm' keyword (host builds: -Dpm=).
 * The summation order over the inputs is 0, 1, 2, ... (same as a loop that
 * accumulates one input channel after the other). */

/* mixMatrixBusProcess(): same sum, but every input of every output has its own pointer,
 * e.g. to select an individual tappoint for each send:
 *
 *   output[o][s] = sum over i of gains[o * inputCount + i] * sources[o * inputCount + i][s]
 *
 * inputCount must be a multiple of 4. Every source must point to N samples that are
 * aligned to 2 floats (SIMD) and must not overlap with output. No pointer may be NULL. */
void mixMatrixBusProcess(int outputCount, float output[][OPENAUDIODSP_MIXMATRIX_BLOCK_SAMPLES],
		int inputCount, const float* sources[],
		const float pm gains[], const bool outputActive[]);

void mixMatrixMainProcess(float output[][OPENAUDIODSP_MIXMATRIX_BLOCK_SAMPLES],
		float input[][OPENAUDIODSP_MIXMATRIX_BLOCK_SAMPLES],
		const float pm gains[], const bool outputActive[],
		int outputCount, int inputCount);

#ifdef __cplusplus
}
#endif

#endif
