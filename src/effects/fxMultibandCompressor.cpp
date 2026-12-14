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

  This file implements a 5-band multiband-compressor. The bands are split by
  a tree of Linkwitz-Riley-crossovers (LR24) with optional allpass-compensation
  (FX_MBC_ALLPASS), so that the sum of all bands is flat when no compression
  is active. Every band has its own compressor (threshold, ratio, attack, hold,
  release, makeup).
*/

#include "fxMultibandCompressor.h"

#pragma file_attr("prefersMem=internal") // let the linker know, that all variables should be placed into the internal ram
#pragma optimize_for_space // program-memory is very limited: prefer small code over speed (no unrolling, no SIMD-duplicates)

#define ONE_OVER_SQRT2			0.70710678118654752440f

fxMultibandCompressor::fxMultibandCompressor(int fxSlot, float* bufIn[], float* bufOut[], int channelMode) : fx(fxSlot, bufIn, bufOut, channelMode) {
	// constructor
	// code of constructor of baseclass is called first. So add here only effect-specific things

	// get the pointers to the sample-buffers
	_bufIn[0] = bufIn[0];
	_bufIn[1] = bufIn[1];
	_bufOut[0] = bufOut[0];
	_bufOut[1] = bufOut[1];

	_dualMono = true;

	// clear everything. Memory from "new" is NOT zeroed and garbage in the
	// states of an IIR-filter leads to noise, NaN or an unstable filter.
	// This also sets holdTimer = 0 for all bands
	memset(&_xover[0], 0, sizeof(_xover));
	memset(&_compressor[0][0], 0, sizeof(_compressor));

	// set default effect parameters
	// the following calculations are expensive for the DSP, but they are done only once here.
	// Later on, the i.MX25 sends precalculated values via rxData()
	for (int ch = 0; ch < 2; ch++) {
		setFrequencies(ch, 80.0f, 350.0f, 1500.0f, 7500.0f); // frequency f0...f3

		for (int b = 0; b < FX_MBC_BANDS; b++) {
			//            ch band thresh ratio attack  hold   release makeup
			setParameters(ch, b,  -5.0f, 1.5f, 10.0f, 100.0f, 40.0f, 0.0f);

			_compressor[ch][b].envelope = 1.0f; // no gain-reduction
			_compressor[ch][b].gainApplied = _compressor[ch][b].value_makeup;
		}
	}

	_startup = false;
}

fxMultibandCompressor::~fxMultibandCompressor() {
	// destructor
}

// stores LP- and HP-coefficients (5 coefficients each) of crossover k
// as two identical interleaved sections: a0 a0 a1 a1 a2 a2 -b1 -b1 -b2 -b2
void fxMultibandCompressor::setCrossover(int channel, int k, float lp[], float hp[]) {
	if ((channel < 0) || (channel > 1)) return;

	sCrossover* x = &_xover[channel];
	for (int i = 0; i < 5; i++) {
		x->lpCoeffs[k][(i * 2)] = lp[i];
		x->lpCoeffs[k][(i * 2) + 1] = lp[i];
		x->hpCoeffs[k][(i * 2)] = hp[i];
		x->hpCoeffs[k][(i * 2) + 1] = hp[i];
	}

#if FX_MBC_ALLPASS
	// allpass for phase-compensation (not needed for the first crossover)
	// A LR24-crossover (LP + HP) sums up to a 2nd-order allpass with the same poles
	// as the 12dB/oct Butterworth-section: the zeros are the reversed denominator.
	// The sign-convention of the pole-coefficients is detected via the DC-gain
	// of the low-pass (must be 1.0):
	//   y += p1*y1 + p2*y2  ->  a0+a1+a2 + p1+p2 = 1
	//   y -= p1*y1 + p2*y2  ->  a0+a1+a2 - p1-p2 = 1
	if (k > 0) {
		float sumNum = lp[0] + lp[1] + lp[2];
		float sumPole = lp[3] + lp[4];
		float sign = (fabsf(sumNum + sumPole - 1.0f) <= fabsf(sumNum - sumPole - 1.0f)) ? -1.0f : 1.0f;
		x->apCoeffs[k][0] = sign * lp[4];
		x->apCoeffs[k][1] = sign * lp[3];
		x->apCoeffs[k][2] = 1.0f;
		x->apCoeffs[k][3] = lp[3];
		x->apCoeffs[k][4] = lp[4];
	}
#endif
}

void fxMultibandCompressor::setFrequencies(int channel, float f0, float f1, float f2, float f3) {
	// _____  f0  _____  f1  _____  f2  _____  f3  _____
	//      \    /     \    /     \    /     \    /
	//   b0  \  /  b1   \  /   b2  \  /  b3   \  /   b4
	//        \/         \/         \/         \/
	//        /\         /\         /\         /\   (no backslash at end of line,
	//       /  \       /  \       /  \       /  \  otherwise the next line becomes a comment)

	float freq[FX_MBC_XOVERS] = {f0, f1, f2, f3};
	float lp[5];
	float hp[5];

	for (int k = 0; k < FX_MBC_XOVERS; k++) {
		// LR24 = two identical 12dB/oct Butterworth-sections
		helperFcn_calcBiquadCoeffs(6, freq[k], ONE_OVER_SQRT2, 1.0f, &lp[0], dsp.samplerate); // low-pass (high-cut)
		helperFcn_calcBiquadCoeffs(7, freq[k], ONE_OVER_SQRT2, 1.0f, &hp[0], dsp.samplerate); // high-pass (low-cut)
		setCrossover(channel, k, &lp[0], &hp[0]);
	}
}

// common part of setParameters() and rxData()
void fxMultibandCompressor::storeParameters(int channel, int band, float threshold, float ratio, float coeffAttack, float holdTicks, float coeffRelease, float makeupLin) {
	if ((channel < 0) || (channel > 1)) return;
	if ((band < 0) || (band >= FX_MBC_BANDS)) return; // never write outside of _compressor[][]

	sCompressor* comp = &_compressor[channel][band];
	comp->value_threshold = threshold;							// dB
	comp->value_ratio = (ratio < 1.0f) ? 1.0f : ratio;			// prevent division by zero and inverted behaviour
	comp->value_coeff_attack = coeffAttack;						// coefficient 0..1
	comp->value_hold_ticks = holdTicks;							// blocks
	comp->value_coeff_release = coeffRelease;					// coefficient 0..1
	comp->value_makeup = makeupLin;								// linear
	comp->thresholdLin = helperFcn_db2lin(threshold);
}

// human-friendly parameter-settings, but more expensive for the DSP
void fxMultibandCompressor::setParameters(int channel, int band, float threshold, float ratio, float attack, float hold, float release, float makeup) {
	// TODO: put these calculations into i.MX25 to move calculation away from DSP

	// the compressor will be calculated only every "SAMPLES_IN_BUFFER" samples, so we have to take care of this
	// 48000Hz / 16 = 3 kHz -> every 333 microseconds
	float fs = dsp.samplerate / (float)SAMPLES_IN_BUFFER;

	if (attack < 0.1f) attack = 0.1f;	// prevent division by zero
	if (release < 0.1f) release = 0.1f;
	if (hold < 0.0f) hold = 0.0f;

	// 10%..90% rise-time in ms: ln(90%) - ln(10%) = 2.197224577
	storeParameters(channel, band, threshold, ratio,
		1.0f - expf(-2197.22457734f / (fs * attack)),
		hold * fs / 1000.0f,
		1.0f - expf(-2197.22457734f / (fs * release)),
		helperFcn_db2lin(makeup));
}

void fxMultibandCompressor::rxData(float data[], int len) {
	// data received from x32ctrl
	if (len == 8) {
		// get new parameters (already converted to coefficients by the i.MX25)
		// channel, band, threshold [dB], ratio, attack [coeff], hold [blocks], release [coeff], makeup [linear]
		// OMC calculates attack, hold and release for blocks of samples
		storeParameters((int)data[0], (int)data[1], data[2], data[3], data[4], data[5], data[6], data[7]);
	}

	if (len == 41) {
		// get new set of crossover-coefficients (5 coefficients per 12dB/oct-section)
		// data[0]                = channel
		// data[1 + k*10 ... 5]   = low-pass  at frequency fk
		// data[6 + k*10 ... 10]  = high-pass at frequency fk
		// This is the same order as the previous protocol:
		// [band1: LP f0] [band2: HP f0, LP f1] [band3: HP f1, LP f2] [band4: HP f2, LP f3] [band5: HP f3]
		for (int k = 0; k < FX_MBC_XOVERS; k++) {
			setCrossover((int)data[0], k, &data[1 + (k * 10)], &data[6 + (k * 10)]);
		}
	}
}

// applies a cascade of biquad-sections on buf
void fxMultibandCompressor::filter(float buf[], float coeffs[], float states[], int sections) {
	// coefficients must be placed in program-memory (pm)
	// as our effects are implemented as classes which places the variables in the heap in the data-memory (dm)
	// we have to copy the coefficients into a global buffer in pm
	memcpy(&peqCoeffs[0], coeffs, sections * 5 * sizeof(float));
	biquad_trans(buf, &peqCoeffs[0], states, SAMPLES_IN_BUFFER, sections);
}

float fxMultibandCompressor::blockPeak(float buf[]) {
	// use the peak of all samples of this block. Using only one sample
	// of the block would miss most of the signal in the upper bands
	float peak = 0.0f;
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		float v = fabsf(buf[s]);
		if (v > peak) peak = v;
	}
	return peak;
}

void fxMultibandCompressor::applyGain(float buf[], float gainStart, float gainEnd) {
	// ramp the gain linearly over the block to prevent zipper-noise
	float step = (gainEnd - gainStart) * (1.0f / (float)SAMPLES_IN_BUFFER);
	float g = gainStart;
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		g += step;
		buf[s] *= g;
	}
}

void fxMultibandCompressor::process() {
	// this function is called every "SAMPLES_IN_BUFFER"-samples

	// Step 1: copy the input into the high-pass-chain.
	// _bufIn and _bufOut may point to the same memory (in-place processing),
	// so _bufIn must not be read after we started writing to _bufOut
	memcpy(&_hiBuf[0][0], &_bufIn[0][0], SAMPLES_IN_BUFFER * sizeof(float));
	memcpy(&_hiBuf[1][0], &_bufIn[1][0], SAMPLES_IN_BUFFER * sizeof(float));

	// dual mono: one compressor per channel
	// stereo:    compressor of channel 0 controls both channels (louder channel wins)
	int nComp = _dualMono ? 2 : 1;

	for (int b = 0; b < FX_MBC_BANDS; b++) {
		// Step 2: split off the current band
		float* band[2];
		for (int i_ch = 0; i_ch < 2; i_ch++) {
			if (b < FX_MBC_XOVERS) {
				// band = LP(fb) of the remaining high-pass-chain, remaining chain = HP(fb)
				band[i_ch] = &_bandBuf[i_ch][0];
				memcpy(band[i_ch], &_hiBuf[i_ch][0], SAMPLES_IN_BUFFER * sizeof(float));
				filter(band[i_ch], &_xover[i_ch].lpCoeffs[b][0], &_xover[i_ch].lpStates[b][0], 2);
				filter(&_hiBuf[i_ch][0], &_xover[i_ch].hpCoeffs[b][0], &_xover[i_ch].hpStates[b][0], 2);
			}else{
				// last band is the rest of the high-pass-chain
				band[i_ch] = &_hiBuf[i_ch][0];
			}
		}

		// Step 3: compress current band
		for (int c = 0; c < nComp; c++) {
			sCompressor* comp = &_compressor[c][b];

			// level-detection
			float peak = blockPeak(band[c]);
			if (nComp == 1) {
				float peakR = blockPeak(band[1]);
				if (peakR > peak) peak = peakR;
			}
			float level = peak * INT32_TO_FLOAT_NORM; // normalize between -1 and +1

			// gain-computer: below threshold we skip the expensive log()/pow()
			float targetGain = 1.0f;
			if (level > comp->thresholdLin) {
				float targetGainDb = (comp->value_threshold - helperFcn_lin2db(level)) * (1.0f - (1.0f / comp->value_ratio));
				targetGain = helperFcn_db2lin(targetGainDb);
			}

			// attack / hold / release (linear gain-domain)
			if (targetGain < comp->envelope) {
				// Attack
				comp->envelope += comp->value_coeff_attack * (targetGain - comp->envelope);
				comp->holdTimer = (int)comp->value_hold_ticks;
			}else if (comp->holdTimer > 0) {
				// Hold
				comp->holdTimer--;
			}else{
				// Release
				comp->envelope += comp->value_coeff_release * (targetGain - comp->envelope);
			}

			// apply gain: dual mono -> only channel c, stereo -> channel 0 and 1
			float gainEnd = comp->envelope * comp->value_makeup;
			for (int i_ch = c; i_ch < 2; i_ch += nComp) {
				applyGain(band[i_ch], comp->gainApplied, gainEnd);
			}
			comp->gainApplied = gainEnd;
		}

		// Step 4: sum up the bands
		for (int i_ch = 0; i_ch < 2; i_ch++) {
			float* out = &_bufOut[i_ch][0];
			float* in = band[i_ch];
			if (b == 0) {
				memcpy(out, in, SAMPLES_IN_BUFFER * sizeof(float));
			}else{
#if FX_MBC_ALLPASS
				// out = AP3( AP2( AP1( band0 ) + band1 ) + band2 ) + band3 + band4
				if (b < FX_MBC_XOVERS) {
					filter(out, &_xover[i_ch].apCoeffs[b][0], &_xover[i_ch].apStates[b][0], 1);
				}
#endif
				for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
					out[s] += in[s];
				}
			}
		}
	}
}
