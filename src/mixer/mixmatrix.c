/* SPDX-License-Identifier: GPL-3.0-only
 * Mix matrix (mix busses / main sums), Copyright 2025-2026 OpenMixerProject.
 */
#include "openaudiodsp/mixmatrix.h"

#include <string.h>

#pragma optimize_for_speed

#define N OPENAUDIODSP_MIXMATRIX_BLOCK_SAMPLES

// The assembler kernels are written for the ADSP-213xx and blocks of 8 samples.
// Every other configuration (host tests, 16 samples) uses the C versions, that calculate the same sums.
#if defined(__ADSP21000__) && (N == 8) && !defined(MIXMATRIX_USE_C)
#define MIXMATRIX_USE_ASM 1
#else
#define MIXMATRIX_USE_ASM 0
#endif

#if MIXMATRIX_USE_ASM

extern void sumRowsKernel(float* out, const float* rows, const float pm* gain, int pairsOfSources); // see kernels.s
extern void sumPointersKernel(float* out, const float* const* sources, const float pm* gain, int pairsOfSources);
#define sumRows sumRowsKernel
#define sumPointers sumPointersKernel

#else

static void sumRows(float* restrict out, const float* rows, const float pm* gain, int pairsOfSources)
{
	#pragma loop_count(N, N, 2)
	for (int s = 0; s < N; s++) {
		float sum = 0.0f;
		for (int i = 0; i < (2 * pairsOfSources); i++) {
			sum += gain[i] * rows[i * N + s];
		}
		out[s] = sum;
	}
}

static void sumPointers(float* restrict out, const float* const* sources, const float pm* gain, int pairsOfSources)
{
	#pragma loop_count(N, N, 2)
	#pragma vector_for
	for (int s = 0; s < N; s++) {
		out[s] = 0.0f;
	}

	// two sources per pass: out[] is loaded and stored only once for both
	for (int i = 0; i < (2 * pairsOfSources); i += 2) {
		const float* restrict x0 = sources[i];
		const float* restrict x1 = sources[i + 1];
		const float g0 = gain[i];
		const float g1 = gain[i + 1];

		#pragma loop_count(N, N, 2)
		#pragma vector_for
		for (int s = 0; s < N; s++) {
			out[s] = out[s] + g0 * x0[s] + g1 * x1[s];
		}
	}
}

#endif

static inline void clearRow(float* out)
{
	#pragma loop_count(N, N, 2)
	#pragma vector_for
	for (int s = 0; s < N; s++) {
		out[s] = 0.0f;
	}
}

void mixMatrixBusProcess(int outputCount, float output[][N],
		int inputCount, const float* sources[],
		const float pm gains[], const bool outputActive[])
{
	for (int o = 0; o < outputCount; o++) {
		if (((outputActive != NULL) && !outputActive[o]) || (inputCount < 2)) {
			clearRow(output[o]); // nothing is sent to this output
		} else {
			sumPointers(output[o], &sources[o * inputCount], &gains[o * inputCount], inputCount / 2);
		}
	}
}

void mixMatrixMainProcess(float output[][N], float input[][N],
		const float pm gains[], const bool outputActive[],
		int outputCount, int inputCount)
{
	for (int o = 0; o < outputCount; o++) {
		if (((outputActive != NULL) && !outputActive[o]) || (inputCount < 2)) {
			clearRow(output[o]); // nothing is sent to this output
		} else {
			sumRows(output[o], &input[0][0], &gains[o * inputCount], inputCount / 2);
		}
	}
}
