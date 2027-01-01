/*
  OpenX32 - The OpenSource Operating System for the Behringer X32 Audio Mixing Console
  Copyright 2025-2026 OpenMixerProject
  https://github.com/OpenMixerProject/OpenX32

  This program is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License
  version 3 as published by the Free Software Foundation.

  Room of the binaural mixer: a diffuse stereo reverb.

    in -> highpass -> 4 allpass filters (density) -> 8 delay lines with feedback -> left / right

  The outputs of the 8 delay lines are mixed by a Hadamard matrix (keeps the energy) and fed back
  with a damping that depends on the length of the line, so all lines have the same reverb time.
  High frequencies decay faster. Left and right are different sums of the lines (uncorrelated).

  All delay lines are in the external SDRAM. Every block reads and writes contiguous parts of the
  lines, single random accesses would be much slower. The pointers are volatile, because the
  compiler must not use SIMD accesses for the external memory.
*/

#include "reverb.h"

#pragma file_attr("prefersMem=internal")

#define LINES				8
#define LINE_LENGTH			4096	// power of two
#define ALLPASSES			4
#define ALLPASS_LENGTH		1024	// power of two
#define ALLPASS_GAIN		0.6f
#define HF_TIME_FACTOR		0.4f	// reverb time at the highest frequency compared to the low frequencies

typedef volatile float* sdram_ptr;
static sdram_ptr const lineMem = (sdram_ptr)SDRAM_AUDIO_START;
static sdram_ptr const allpassMem = (sdram_ptr)(SDRAM_AUDIO_START + LINES * LINE_LENGTH);

// prime numbers, so the echoes of the lines do not coincide (30 ... 75 ms)
static const int lineDelay[LINES] = {1433, 1637, 1871, 2113, 2411, 2741, 3121, 3557};
static const int allpassDelay[ALLPASSES] = {149, 211, 359, 563};

static float lineGain[LINES];	// feedback including the 1/sqrt(8) of the matrix
static float lineDamp[LINES];	// coefficient of the lowpass
static float lineState[LINES];
static float work[LINES][SAMPLES_IN_BUFFER];
static float hpState;
static float outputLevel;		// smoothed
static float outputTarget;
static int position;			// next sample to write (all lines)

#pragma optimize_for_space
void reverbSetParameters(float level, float time) {
	// also false for NaN
	if (!((level >= 0.0f) && (level <= 2.0f) && (time >= 0.2f) && (time <= 10.0f))) return;

	float energy = 0.0f;
	for (int i = 0; i < LINES; i++) {
		// gain of one pass: -60 dB after "time"
		float exponent = -6.9077553f * (float)lineDelay[i] / (time * (float)SAMPLERATE_MAX);
		float gain = expf(exponent);
		float ratio = expf(exponent * (1.0f / HF_TIME_FACTOR - 1.0f)); // additional damping at fs/2
		lineDamp[i] = (1.0f - ratio) / (1.0f + ratio);
		lineGain[i] = gain * 0.35355339f;
		energy += gain * gain * (1.0f / (float)LINES);
	}
	// Energy of one output for a continuous signal: energy / (8 * (1 - energy)). Compensate it,
	// so the loudness does not depend on the reverb time
	outputTarget = level * sqrtf((float)LINES * (1.0f - energy) / energy);
}

#pragma optimize_for_space
void reverbInit(void) {
	for (int i = 0; i < (LINES * LINE_LENGTH); i++) {
		lineMem[i] = 0.0f;
	}
	for (int i = 0; i < (ALLPASSES * ALLPASS_LENGTH); i++) {
		allpassMem[i] = 0.0f;
	}
	for (int i = 0; i < LINES; i++) {
		lineState[i] = 0.0f;
	}
	hpState = 0.0f;
	position = 0;
	outputLevel = 0.0f;
	reverbSetParameters(0.0f, 1.2f);
}

#pragma optimize_for_speed
void reverbProcess(const float* in, float* outLeft, float* outRight) {
	float x[SAMPLES_IN_BUFFER];

	// highpass 100 Hz: no rumbling
	float low = hpState;
	#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER)
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		low += 0.013f * (in[s] - low);
		x[s] = in[s] - low;
	}
	hpState = low;

	#pragma loop_count(ALLPASSES, ALLPASSES)
	for (int i = 0; i < ALLPASSES; i++) {
		sdram_ptr mem = allpassMem + i * ALLPASS_LENGTH;
		int read = position - allpassDelay[i];
		float delayed[SAMPLES_IN_BUFFER];
		#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			delayed[s] = mem[(read + s) & (ALLPASS_LENGTH - 1)];
		}
		sdram_ptr write = mem + (position & (ALLPASS_LENGTH - 1));
		#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			float v = x[s] - ALLPASS_GAIN * delayed[s];
			x[s] = delayed[s] + ALLPASS_GAIN * v;
			write[s] = v;
		}
	}

	// read the delay lines, damping of high frequencies
	#pragma loop_count(LINES, LINES)
	for (int i = 0; i < LINES; i++) {
		sdram_ptr mem = lineMem + i * LINE_LENGTH;
		int read = position - lineDelay[i];
		float state = lineState[i];
		float damp = lineDamp[i];
		#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			float value = mem[(read + s) & (LINE_LENGTH - 1)];
			state = value + damp * (state - value);
			work[i][s] = state * lineGain[i];
		}
		lineState[i] = state;
	}

	float level = outputLevel;
	float levelStep = (outputTarget - level) * (0.01f / (float)SAMPLES_IN_BUFFER); // time constant 17 ms
	#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER)
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		float a0 = work[0][s] + work[1][s], a1 = work[0][s] - work[1][s];
		float a2 = work[2][s] + work[3][s], a3 = work[2][s] - work[3][s];
		float a4 = work[4][s] + work[5][s], a5 = work[4][s] - work[5][s];
		float a6 = work[6][s] + work[7][s], a7 = work[6][s] - work[7][s];
		float b0 = a0 + a2, b1 = a1 + a3, b2 = a0 - a2, b3 = a1 - a3;
		float b4 = a4 + a6, b5 = a5 + a7, b6 = a4 - a6, b7 = a5 - a7;

		// the rows of the matrix are orthogonal: uncorrelated signals for both ears
		level += levelStep;
		outLeft[s] += level * (b1 + b5);
		outRight[s] += level * (b2 + b6);

		float input = x[s] * 0.35355339f;
		work[0][s] = input + b0 + b4;
		work[1][s] = input + b1 + b5;
		work[2][s] = input + b2 + b6;
		work[3][s] = input + b3 + b7;
		work[4][s] = input + b0 - b4;
		work[5][s] = input + b1 - b5;
		work[6][s] = input + b2 - b6;
		work[7][s] = input + b3 - b7;
	}
	outputLevel = level;

	#pragma loop_count(LINES, LINES)
	for (int i = 0; i < LINES; i++) {
		sdram_ptr write = lineMem + i * LINE_LENGTH + position;
		#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			write[s] = work[i][s];
		}
	}
	position = (position + SAMPLES_IN_BUFFER) & (LINE_LENGTH - 1);
}
