/*
    ____                  __   ______ ___
   / __ \                 \ \ / /___ \__ \
  | |  | |_ __   ___ _ __  \ V /  __) | ) |
  | |  | | '_ \ / _ \ '_ \  > <  |__ < / /
  | |__| | |_) |  __/ | | |/ . \ ___) / /_
   \____/| .__/ \___|_| |_/_/ \_\____/____|
         | |
         |_|

  OpenX32 - The OpenSource Operating System for the Behringer X32 Audio Mixing Console
  Copyright 2025-2026 OpenMixerProject
  https://github.com/OpenMixerProject/OpenX32

  This program is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License
  version 3 as published by the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  This file implements a high-quality Feedback-Delay-Network (FDN) Reverb with multiple diffusors
  Reverb is based on work of Geraint Luff (Smithaudio) who published his work on his blog
  (https://signalsmith-audio.co.uk/writing/2021/lets-write-a-reverb) as well as on GitHub
  (https://github.com/Signalsmith-Audio/reverb-example-code) Thank You!
*/


#include "fxReverb.h"

#pragma file_attr("prefersMem=internal") // let the linker know, that all variables should be placed into the internal ram

// Program-memory: everything except process() runs only at startup or on parameter-changes.
// So we let the compiler optimize these functions for size and only process() for speed.
#pragma optimize_for_space

#if FX_REVERB_ALTERNATIVE_POW == 1
	// Fast power-of-10 approximation, with RMS error of 1.77%.
	// This approximation developed by Nicol Schraudolph (Neural Computation vol 11, 1999).
	// Adapted for 32-bit floats by Lippold Haken of Haken Audio, April 2010.
	// Set float variable's bits to integer expression.
	// f=b^f is approximated by
	//   (int)f = f*0x00800000*log(b)/log(2) + 0x3F800000-60801*8
	// f=10^f is approximated by
	//   (int)f = f*27866352.6 + 1064866808.0
	inline void Pow10(float *f) { *(int *)f = *f * 27866352.6f + 1064866808.0f; };
#endif

#if FX_REVERB_ALTERNATIVE_RND == 1
	// Random number generator that sounds pleasant in audio algorithms.
	// The argument and return value is a 30-bit (positive nonzero) integer.
	// This is Duttaro's 30-bit pseudorandom number generator, p.124 J.AES, vol 50 no 3 March 2002;
	// I found this 30-bit pseudorandom number generator sounds far superior to the 31-bit
	// pseudorandom number generator presented in the same article.
	// To make result a signed fixed-point value, do not shift left into the sign bit;
	// instead, subtract 0x20000000 then multiply by a scale factor.
	#define NextRand(rr) (((((rr >> 16) ^ (rr >> 15) ^ (rr >> 1) ^ rr) & 1) << 29) | (rr >> 1))
	int rr;
#endif

#if FX_REVERB_ALTERNATIVE_RND == 0
	static float randomInRange(float low, float high) {
		float unitRand = fabsf((float)rand() * (1.0f / 2147483648.0f)); // 2^31 = 2147483648.0f (multiplication instead of division, identical result)
		return low + unitRand * (high - low);
	}
#else
	static float randomInRangeAlt(int* rr, float low, float high) {
		*rr = NextRand(*rr);
		float unitRand = (float)*rr * (1.0f / 1073741824.0f); // 2^30 = 1073741824
		return low + unitRand * (high - low);
	}
#endif

// ratio of the feedback delay-lines: 2^(c/N) -> delay-times are distributed exponentially between delay and delay*2
#if FX_REVERB_INT_CHAN == 8
	// constant table instead of powf() at runtime
	static const float reverbDelayRatio[8] = {
		1.0f, 1.0905077326652577f, 1.1892071150027210f, 1.2968395546510096f,
		1.4142135623730951f, 1.5422108254079407f, 1.6817928305074290f, 1.8340080864093424f
	};
	#define FX_REVERB_DELAY_RATIO(c) (reverbDelayRatio[c])
#else
	#define FX_REVERB_DELAY_RATIO(c) (powf(2.0f, (float)(c) / (float)FX_REVERB_INT_CHAN))
#endif

/*
// regular implementation of Householder-Matrix
void householderMatrix(float* bufIn, float* bufOut) {
	// calculate sum over all input-channels
	float sum = 0;
	for (int c = 0; c < FX_REVERB_INT_CHAN; c++) {
		sum += bufIn[c];
	}

	// add the scaled sum to each channel of the delay-path
	sum = sum * (-2.0f / (float)FX_REVERB_INT_CHAN);
	vecsaddf(&bufIn[0], sum, &bufOut[0], FX_REVERB_INT_CHAN);
}
*/

/*
// regular implementation of Hadamard-matrix
void hadamardRecursiveUnscaled(float* buf, int size) {
	if (size <= 1) return; // limit the recursion until we reached a single channel
	int hSize = size / 2;

	// calculate two (unscaled) Hadamards of half the size
	hadamardRecursiveUnscaled(buf, hSize);
	hadamardRecursiveUnscaled(buf + hSize, hSize);

	// combine the two halves
	// buf[firstHalf] = buf[firstHalf] + buf[secondHalf]
	// buf[secondHalf] = buf[firstHalf] - buf[secondHalf]
	memcpy(&_fxBufTemp[0], &buf[0], hSize * sizeof(float)); // store first half of data into temporary storage
	vecvaddf(&buf[0], &buf[hSize], &buf[0], hSize);
	vecvsubf(&_fxBufTemp[0], &buf[hSize], &buf[hSize], hSize);
}

void hadamardMatrix(float* buf) {
	hadamardRecursiveUnscaled(buf, FX_REVERB_INT_CHAN);

	// scale the result
	vecsmltf(&buf[0], FX_REVERB_HADAMARD_SCALING, &buf[0], FX_REVERB_INT_CHAN);

}
*/

// SIMD-optimized iterative Hadamard-Transformation using Fast Walsh-Hadamard Transform
// The scaling uses an individual gain per channel: +/-FX_REVERB_HADAMARD_SCALING
// -> the random polarity-flip of the diffusor is included in the scaling (no extra loop, no branches)
#if FX_REVERB_INT_CHAN == 8
	static inline void hadamardMatrix(float* __restrict buf, const float* __restrict gain) {
		// Step 1: preload data into register
		float r0 = buf[0];
		float r1 = buf[1];
		float r2 = buf[2];
		float r3 = buf[3];
		float r4 = buf[4];
		float r5 = buf[5];
		float r6 = buf[6];
		float r7 = buf[7];

		float temp; // temporary register for exchange-operations

		// Step 2: pairs (0,1), (2,3), (4,5), (6,7)
		temp = r0; r0 = temp + r1; r1 = temp - r1;
		temp = r2; r2 = temp + r3; r3 = temp - r3;
		temp = r4; r4 = temp + r5; r5 = temp - r5;
		temp = r6; r6 = temp + r7; r7 = temp - r7;

		// Step 3: pairs (0,2), (1,3), (4,6), (5,7)
		temp = r0; r0 = temp + r2; r2 = temp - r2;
		temp = r1; r1 = temp + r3; r3 = temp - r3;
		temp = r4; r4 = temp + r6; r6 = temp - r6;
		temp = r5; r5 = temp + r7; r7 = temp - r7;

		// Step 4: pairs (0,4), (1,5), (2,6), (3,7)
		temp = r0; r0 = temp + r4; r4 = temp - r4;
		temp = r1; r1 = temp + r5; r5 = temp - r5;
		temp = r2; r2 = temp + r6; r6 = temp - r6;
		temp = r3; r3 = temp + r7; r7 = temp - r7;

		// Scaling (incl. polarity) and Write-Back
		buf[0] = r0 * gain[0];
		buf[1] = r1 * gain[1];
		buf[2] = r2 * gain[2];
		buf[3] = r3 * gain[3];
		buf[4] = r4 * gain[4];
		buf[5] = r5 * gain[5];
		buf[6] = r6 * gain[6];
		buf[7] = r7 * gain[7];
	}
#else
	static inline void hadamardMatrix(float* __restrict buf, const float* __restrict gain) {
		// Iterative Butterfly-Structure (Fast Walsh-Hadamard Transform)
		// stepsize increases in each loop: 1,2,4,8,...
		for (int h = 1; h < FX_REVERB_INT_CHAN; h <<= 1) {
			for (int i = 0; i < FX_REVERB_INT_CHAN; i += (h << 1)) {
				for (int j = i; j < i + h; j++) {
					float x = buf[j];
					float y = buf[j + h];
					buf[j]     = x + y;
					buf[j + h] = x - y;
				}
			}
		}

		// scaling incl. polarity
		for(int i = 0; i < FX_REVERB_INT_CHAN; i++) {
			buf[i] *= gain[i];
		}
	}
#endif

//#pragma section("seg_block2_code")
fxReverb::fxReverb(int fxSlot, float* bufIn[], float* bufOut[], int channelMode) : fx(fxSlot, bufIn, bufOut, channelMode) {
	// constructor
	// code of constructor of baseclass is called first. So add here only effect-specific things

	// get the pointers to the sample-buffers
	_bufIn[0] = bufIn[0];
	_bufIn[1] = bufIn[1];
	_bufOut[0] = bufOut[0];
	_bufOut[1] = bufOut[1];

	_extMem = (float*)(_memoryAddress);

	// map memory-pointers to desired address in external RAM (please let me know if you know a better option)
	// initialize delay-lines in external memory
	//
	// Diffusion-step d covers a delay-range of roomsize / 2^(d+1): d0 = 50%, d1 = 25%, d2 = 12.5%, d3 = 6.25%
	// Channel c of a step only uses delays within [range * c/N ... range * (c+1)/N], so every
	// diffusor-line is sized to its own maximum delay (+1 sample for the head-position).
	// The first diffusion-step gets only two different signals (inL on even and inR on odd channels),
	// so all its channels share two input-lines (left/right) and read them with individual tail-offsets.
	// All sizes are calculated with integer-shifts (ceil(x / 2^shift)) -> no float-library needed here.
	float* inputLine[2];
	int inputLineLength = ((FX_REVERB_BUFFER_SIZE + 1) >> 1) + 1;
	for (int i = 0; i < 2; i++) {
		inputLine[i] = (float*)(_memoryAddress);
		_memoryAddress += (inputLineLength * sizeof(float));
	}

	for (int d = 0; d < FX_REVERB_DIFFUSION_STEPS; d++) {
		int shift = d + 1 + FX_REVERB_INT_CHAN_LOG2;

		for (int c = 0; c < FX_REVERB_INT_CHAN; c++) {
			sDiffusor& diffusor = _diffusor[d][c];
			diffusor.head = 0;
			if (d == 0) {
				diffusor.memory = inputLine[c & 1]; // even channels -> left, odd channels -> right
				diffusor.memoryLength = inputLineLength;
			}else{
				diffusor.memory = (float*)(_memoryAddress);
				diffusor.memoryLength = ((FX_REVERB_BUFFER_SIZE * (c + 1) + (1 << shift) - 1) >> shift) + 1;
				_memoryAddress += (diffusor.memoryLength * sizeof(float));
			}
		}
	}
	for (int c = 0; c < FX_REVERB_INT_CHAN; c++) {
		// first channel takes roomsize elements
		// second channel takes roomsize * 1.09 elements
		// ...
		// last channel takes roomsize * 1.83 elements
		_delay[c].memory = (float*)(_memoryAddress);
		_delay[c].memoryLength = (int)((float)FX_REVERB_BUFFER_SIZE * FX_REVERB_DELAY_RATIO(c)) + 1;
		_delay[c].head = 0;
		_delay[c].lowPassDelayState = 0.0f;
		_memoryAddress += (_delay[c].memoryLength * sizeof(float));
	}

	// size of the available SDRAM. Will be cleared in startup-process lateron.
	_extMemSize = (int)((float*)(_memoryAddress) - _extMem);
	_extMemClearPos = 0;

	//setParameters(150.0f, 3.0f, 14000.0f, 1.0f, 0.25f); // roomSizeMs, rt60 (time to fall to -60dB), feedback lowpass frequency, dry, wet
	float defaultParameter[6] = {0.595662143529010460509f, 0.64696691629948498570967f, 1.0f, 0.25f, 150.0f, 7200};
	rxData(defaultParameter, 6);
}

fxReverb::~fxReverb() {
    // destructor
	#pragma loop_count(SAMPLES_IN_BUFFER)
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		_bufOut[0][s] = 0;
		_bufOut[1][s] = 0;
	}
}

#if FX_REVERB_SET_PARAMETERS == 1
// human-friendly parameter-settings, but more expensive for the DSP
void fxReverb::setParameters(float roomSizeMs, float rt60, float feedbackLowPassFreq, float dry, float wet) {
	float loopsPerRt60 = rt60 / (roomSizeMs * 1.5f * 0.001f);
	float dbPerCycle = -60.0f / loopsPerRt60;
	#if FX_REVERB_ALTERNATIVE_POW == 0
		// builtin-function
		_feedbackDecayGain = helperFcn_db2lin(dbPerCycle); //powf(10, dbPerCycle * 0.05f); // decay = 10^(dBperCycle/20)  ->  -1.5dB/cycle = x0.85
	#else
		// pow10-approximation
		float tmp = dbPerCycle * 0.05f;
		Pow10(&tmp);
		_feedbackDecayGain = tmp; // -1.5dB/cycle = x0.85
	#endif
	_delayLowPassCoeff = (2.0f * M_PI * feedbackLowPassFreq) / (_sampleRate + 2.0f * M_PI * feedbackLowPassFreq); // alpha = (2 * pi * f_c) / (f_s + 2 * pi * f_c)
	_dry = dry;
	_wet = wet;

	calcDiffusors(roomSizeMs);
	calcFeedbackDelays(roomSizeMs * _sampleRate * 0.001f);
}
#endif

void fxReverb::rxData(float data[], int len) {
	// data received from x32ctrl
	// data[0] = feedbackDecayGain, data[1] = lowPassCoeff, data[2] = dry, data[3] = wet, data[4] = roomSizeMs, data[5] = feedback-delay in samples
	if (len != 6) return;

	_feedbackDecayGain = data[0];
	_delayLowPassCoeff = data[1];
	_dry = data[2];
	_wet = data[3];

	calcDiffusors(data[4]);
	calcFeedbackDelays(data[5]);
}

// calculate random tail-offsets and polarities of the diffusors
void fxReverb::calcDiffusors(float roomSizeMs) {
	const float invChan = 1.0f / (float)FX_REVERB_INT_CHAN; // power of 2 -> multiplication gives identical result to division

	float diffusionMs = roomSizeMs;
	for (int d = 0; d < FX_REVERB_DIFFUSION_STEPS; d++) {
		diffusionMs *= 0.5f; // first element has 50% of desired roomSize, next 25%, next 12.5% and so on
		float diffusionDelaySamplesRange = diffusionMs * _sampleRate * 0.001f;

		for (int c = 0; c < FX_REVERB_INT_CHAN; c++) {
			sDiffusor& diffusor = _diffusor[d][c];
			float rangeLow = diffusionDelaySamplesRange * (float)c * invChan;
			float rangeHigh = diffusionDelaySamplesRange * (float)(c + 1) * invChan;
			#if FX_REVERB_ALTERNATIVE_RND == 0
				int tailOffset = randomInRange(rangeLow, rangeHigh);
			#else
				int tailOffset = randomInRangeAlt(&rr, rangeLow, rangeHigh);
			#endif

			// the delay-lines are sized individually, so make sure we never read outside of the line
			// (only relevant if roomSize exceeds FX_REVERB_DELAY_MS_MAX)
			if (tailOffset < 0) {
				tailOffset = 0;
			}else if (tailOffset > (diffusor.memoryLength - 1)) {
				tailOffset = diffusor.memoryLength - 1;
			}
			diffusor.delayLineTailOffset = tailOffset;

			// random polarity-flip is included into the hadamard-scaling
			_diffusorGain[d][c] = (rand() % 2) ? -FX_REVERB_HADAMARD_SCALING : FX_REVERB_HADAMARD_SCALING;
		}
	}
}

// calculate the delay for multichannel-feedback
// distribute delay times exponentially between delay and delay*2
void fxReverb::calcFeedbackDelays(float delaySamplesBase) {
	for (int c = 0; c < FX_REVERB_INT_CHAN; c++) {
		int tailOffset = FX_REVERB_DELAY_RATIO(c) * delaySamplesBase;

		// make sure we never read outside of the delay-line
		if (tailOffset < 1) {
			tailOffset = 1;
		}else if (tailOffset > (_delay[c].memoryLength - 1)) {
			tailOffset = _delay[c].memoryLength - 1;
		}
		_delay[c].tailOffset = tailOffset;
	}
}

// the realtime-part is optimized for speed again
#pragma optimize_for_speed

void fxReverb::process() {
	if (_startup) {
		// clear the used SD-RAM
		int end = _extMemClearPos + 1024;
		if (end > _extMemSize) end = _extMemSize;
		for (int k = _extMemClearPos; k < end; k++) _extMem[k] = 0.0f;
		_extMemClearPos = end;

		for (int ch = 0; ch < 2; ch++) {
			for (int i = 0; i < SAMPLES_IN_BUFFER; i++) _bufOut[ch][i] = 0.0f;
		}

		if (_extMemClearPos >= _extMemSize) {
			// buffer is empty -> clear read/write-positions and start effect
			_extMemClearPos = 0;
			_startup = false;
		}
		return;
	}

	#pragma loop_count(SAMPLES_IN_BUFFER)
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		// Step 1: generate multi-channel fx-input (inL -> _fxBuf[0,2,4,6], inR -> _fxBuf[1,3,5,7])
		// =================================
		float inL = _bufIn[0][s];
		float inR = _bufIn[1][s];
		for (int c = 0; c < FX_REVERB_INT_CHAN; c += 2) {
			_fxBuf[c] = inL;
			_fxBuf[c + 1] = inR;
		}


		// Step 2: diffusion-process (_fxBuf[] -> diffusionDelay[] -> _fxBuf[])
		// =================================
		// In the first diffusion-step all even/odd channels share one input-line, so they write the
		// identical sample to the same address. This keeps a single, compact loop for all steps.
		#pragma loop_count(FX_REVERB_DIFFUSION_STEPS)
		for (int d = 0; d < FX_REVERB_DIFFUSION_STEPS; d++) {
			// Step 2.1: Write and read data to/from delay-line
			#pragma loop_count(FX_REVERB_INT_CHAN)
			for (int c = 0; c < FX_REVERB_INT_CHAN; c++) {
	        	// pointer to Delay-Line. Mitigates [d][i]-indirection within inner loop
				sDiffusor& diffusor = _diffusor[d][c];
				int head = diffusor.head;

				diffusor.memory[head] = _fxBuf[c];

				int tail = head - diffusor.delayLineTailOffset;
				if (tail < 0) {
					tail += diffusor.memoryLength;
				}
				_fxBuf[c] = diffusor.memory[tail];

				head++;
				if (head == diffusor.memoryLength) {
					head = 0;
				}
				diffusor.head = head;
			}

			// Step 2.2: mix with Hadamard Matrix (incl. random polarity-flip)
			hadamardMatrix(_fxBuf, _diffusorGain[d]);
		}



		// Step 3: feedbackProcess (_fxBuf[] + delay[] * decay -> delay[] -> _fxBufOutput[])
		// =================================
		// Step 3.1: read delayed data from delay-line and calculate sum for the householder-matrix
		float sum = 0.0f;
		#pragma loop_count(FX_REVERB_INT_CHAN)
		for (int c = 0; c < FX_REVERB_INT_CHAN; c++) {
			int tail = _delay[c].head - _delay[c].tailOffset;
			if (tail < 0) {
				tail += _delay[c].memoryLength;
			}
			float x = _delay[c].memory[tail];
			_fxBufOutput[c] = x;
			sum += x;
		}

		// Step 3.2: householder-matrix, low-pass and write feedback-data to delay-line
		// householder: feedback[c] = output[c] - 2/N * sum(output)
		float householder = sum * (-2.0f / (float)FX_REVERB_INT_CHAN);
		#pragma loop_count(FX_REVERB_INT_CHAN)
		for (int c = 0; c < FX_REVERB_INT_CHAN; c++) {
			sDelay& delay = _delay[c];

			// low-pass-filter on the feedback-line: output = zoutput + coeff * (input - zoutput)
			float state = delay.lowPassDelayState;
			float filtered = state + _delayLowPassCoeff * ((_fxBufOutput[c] + householder) - state);
			delay.lowPassDelayState = filtered;

			// SHARC is able to calculate MAC (Multiply-Accumulate)
			int head = delay.head;
			delay.memory[head] = (_fxBuf[c] + filtered * _feedbackDecayGain);

			head++;
			if (head == delay.memoryLength) {
				head = 0;
			}
			delay.head = head;
		}



		// Step 4: generate output-signal
		// =================================
		#if FX_REVERB_AVERAGE_OUTPUT == 1
			// mix all channels back to stereo
			float sumL = 0.0f;
			float sumR = 0.0f;
			for (int c = 0; c < FX_REVERB_INT_CHAN; c += 2) {
				sumL += _fxBufOutput[c];
				sumR += _fxBufOutput[c + 1];
			}

			float scaledWet = _wet * (2.0f / (float)FX_REVERB_INT_CHAN);
			_bufOut[0][s] = (inL * _dry) + (sumL * scaledWet);
			_bufOut[1][s] = (inR * _dry) + (sumR * scaledWet);
		#else
			// take fxOutput 1/2 as left/right-channel directly
			_bufOut[0][s] = (inL * _dry) + (_fxBufOutput[0] * _wet);
			_bufOut[1][s] = (inR * _dry) + (_fxBufOutput[1] * _wet);
		#endif
	}
}
