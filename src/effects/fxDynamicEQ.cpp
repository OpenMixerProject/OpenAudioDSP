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

  This file implements a dynamic EQ
*/

#include "fxDynamicEQ.h"

#pragma file_attr("prefersMem=internal") // let the linker know, that all variables should be placed into the internal ram

#pragma optimize_for_space // runs only at startup or on parameter-changes

fxDynamicEQ::fxDynamicEQ(int fxSlot, float* bufIn[], float* bufOut[], int channelMode) : fx(fxSlot, bufIn, bufOut, channelMode) {
	// constructor
	// code of constructor of baseclass is called first. So add here only effect-specific things

	// get the pointers to the sample-buffers
	_bufIn[0] = bufIn[0];
	_bufIn[1] = bufIn[1];
	_bufOut[0] = bufOut[0];
	_bufOut[1] = bufOut[1];

	// clear all filter-states. Memory from "new" is NOT zeroed and garbage in the
	// states of an IIR-filter leads to noise, NaN or an unstable filter
	memset(&_biquadStates[0][0], 0, sizeof(_biquadStates));
	memset(&_ctrlBuf[0], 0, sizeof(_ctrlBuf));

	// set default parameters
	//		                     static  maxDyn
	//           band type freq   Gain    Gain   Q    Tresh  Ratio Attack Release
	//setParameters(0, 1, 1000.0f, 0.0f, -5.0f, 1.0f, -20.0f, 2.0f, 50.0f, 300.0f);
	for (int band = 0; band < FX_DYNAMICEQ_BANDS; band++) {
		_deq[band].type = 1; // Peak-Filter
		_deq[band].typeCtrl = 4; // Band-Pass-Filter
		_deq[band].maxDynamicGain = -10; // -10dB
		_deq[band].Q = 1; // Q=1
		_deq[band].threshold = -20; // -20dB
		_deq[band].ratio = 2; // ratio: 1:2
		_deq[band].attack = 0.006644493744965f; // 50ms
		_deq[band].release = 0.0011104940557206f; // 300ms

		if (band == 0) {
			_deq[band].frequency = 300; // 300Hz
			_deq[band].staticGain = 0; // 0dB
		}
		if (band == 1) {
			_deq[band].frequency = 1000; // 1kHz
			_deq[band].staticGain = 0; // 0dB
		}
		if (band == 2) {
			_deq[band].frequency = 5000; // 5kHz
			_deq[band].staticGain = 0; // 0dB
		}

		// background-variables
		_deq[band].envelope = 0.0f; // 0dB dynamic gain
		_deq[band].appliedGainDb = 0.0f;
		_deq[band].coeffsDirty = 1; // force calculation of main-coefficients in first process()
		memset(&_deq[band].biquadStatesCtrl[0][0], 0, sizeof(_deq[band].biquadStatesCtrl));

		helperFcn_calcBiquadCoeffs(_deq[band].typeCtrl, _deq[band].frequency, 0.3, 1.0f, &_deq[band].biquadCoeffsCtrl[0], dsp.samplerate); // use a broad Q here
		helperFcn_calcBiquadCoeffs(_deq[band].type, _deq[band].frequency, _deq[band].Q, _deq[band].staticGain, &_deq[band].biquadCoeffsMain[0], dsp.samplerate);
	}

	_startup = false;
}

fxDynamicEQ::~fxDynamicEQ() {
    // destructor
}

// human-friendly parameter-settings, but more expensive for the DSP
void fxDynamicEQ::setParameters(int band, int type, float frequency, float staticGain, float maxDynamicGain, float Q, float threshold, float ratio, float attack, float release) {
	if ((band < 0) || (band >= FX_DYNAMICEQ_BANDS)) return;

	_deq[band].type = type;

	// set control-type
	switch(type) {
		case 1: // Peak-Filter
			// here the control-filter has to be a band-pass
			_deq[band].typeCtrl = 4;
			break;
		case 2: // Low-Shelf
			// here the control-filter has to be a low-pass
			_deq[band].typeCtrl = 6;
			break;
		case 3: // High-Shelf
			// here the control-filter has to be a high-pass
			_deq[band].typeCtrl = 7;
			break;
	}

	_deq[band].frequency = frequency;
	_deq[band].staticGain = staticGain;
    _deq[band].maxDynamicGain = maxDynamicGain;
	_deq[band].Q = Q;
    _deq[band].threshold = threshold;
    _deq[band].ratio = (ratio < 1.0f) ? 1.0f : ratio; // prevent division by zero and inverted behaviour

    // attack and release are performed only every "SAMPLES_IN_BUFFER"-samples
    // so we have to calculate the real samplerate which is
	// so the calling-interval is SAMPLERATE / SAMPLES_IN_BUFFER
	// 48000Hz / 16 = 3 kHz -> every 333 microseconds
    float fs = (dsp.samplerate/(float)SAMPLES_IN_BUFFER);
    if (attack < 0.1f) attack = 0.1f;   // prevent division by zero
    if (release < 0.1f) release = 0.1f;
    _deq[band].attack = 1.0f - expf(-1000.0f / (fs * attack)); // convert ms to coeff
    _deq[band].release = 1.0f - expf(-1000.0f / (fs * release)); // convert ms to coeff

	// update the biquad-coefficients for the control-signal
	helperFcn_calcBiquadCoeffs(_deq[band].typeCtrl, _deq[band].frequency, _deq[band].Q, 1.0f, &_deq[band].biquadCoeffsCtrl[0], dsp.samplerate);

	// main-coefficients have to be recalculated (static gain, frequency, Q or type may have changed)
	_deq[band].coeffsDirty = 1;
}

void fxDynamicEQ::rxData(float data[], int len) {
	// data received from x32ctrl
	if (len != 11) return;

	int band = (int)data[0];
	if ((band < 0) || (band >= FX_DYNAMICEQ_BANDS)) return; // never write outside of _deq[]

	_deq[band].type = (int)data[1];
	_deq[band].typeCtrl = (int)data[2];
	_deq[band].frequency = data[3];
	_deq[band].staticGain = data[4];
    _deq[band].maxDynamicGain = data[5];
	_deq[band].Q = data[6];
    _deq[band].threshold = data[7];
    _deq[band].ratio = (data[8] < 1.0f) ? 1.0f : data[8];
    _deq[band].attack = data[9];
    _deq[band].release = data[10];

	// update the biquad-coefficients for the control-signal
	helperFcn_calcBiquadCoeffs(_deq[band].typeCtrl, _deq[band].frequency, _deq[band].Q, 1.0f, &_deq[band].biquadCoeffsCtrl[0], dsp.samplerate);

	// main-coefficients have to be recalculated
	_deq[band].coeffsDirty = 1;
}

#pragma optimize_for_speed
void fxDynamicEQ::process() {
	// this function is called every "SAMPLES_IN_BUFFER"-samples
	// so the calling-interval is SAMPLERATE / SAMPLES_IN_BUFFER
	// 48000Hz / 16 = 3 kHz -> every 333 microseconds

	#pragma loop_count(FX_DYNAMICEQ_BANDS)
	for (int band = 0; band < FX_DYNAMICEQ_BANDS; band++) {
		sDynamicEQ* deq = &_deq[band];

		// Step 1: level detection
		// ==============================================================
		// Step 1.1: apply control-filter on a COPY of the input-signal
		// and take the peak-value of all samples of this block.
		// The input-buffer must not be touched here, as _bufIn and _bufOut
		// may point to the same memory (in-place processing)
		float ctrlPeak[2];
		for (int i_ch = 0; i_ch < 2; i_ch++) {
			memcpy(&_ctrlBuf[0], &_bufIn[i_ch][0], SAMPLES_IN_BUFFER * sizeof(float));

			memcpy(&peqCoeffs[0], &deq->biquadCoeffsCtrl[0], 5 * sizeof(float));
			biquad_trans(&_ctrlBuf[0], &peqCoeffs[0], &deq->biquadStatesCtrl[i_ch][0], SAMPLES_IN_BUFFER, 1);

			float peak = 0.0f;
			#pragma loop_count(SAMPLES_IN_BUFFER)
			for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
				float v = fabsf(_ctrlBuf[s]);
				if (v > peak) peak = v;
			}
			ctrlPeak[i_ch] = peak;
		}

		// Step 1.2: stereo-link (use the louder channel) and convert to dB
		float ctrlSignal = ctrlPeak[0];
		if (ctrlPeak[1] > ctrlSignal) {
			ctrlSignal = ctrlPeak[1];
		}
		ctrlSignal *= INT32_TO_FLOAT_NORM; // normalize control-signal between -1 and +1
		if (ctrlSignal < FX_DYNAMICEQ_MIN_LEVEL) {
			ctrlSignal = FX_DYNAMICEQ_MIN_LEVEL; // prevent log(0) = -inf
		}
		float ctrlSignal_dB = helperFcn_lin2db(ctrlSignal);

		// Step 2: gain-computer (everything in dB)
		// ==============================================================
		float targetGainDb = 0.0f; // below threshold: no dynamic gain
		if (ctrlSignal_dB > deq->threshold) {
			// calculate the overshoot
			float overshoot_dB = ctrlSignal_dB - deq->threshold;
			float delta_dB = overshoot_dB * (1.0f - (1.0f / deq->ratio));

			if (deq->maxDynamicGain < 0.0f) {
				// reduction-mode / compression-mode
				targetGainDb = -delta_dB;
				if (targetGainDb < deq->maxDynamicGain) {
					targetGainDb = deq->maxDynamicGain; // limit to maximum allowed negative dynamic gain
				}
			}else{
				// boost-mode / expander-mode
				targetGainDb = delta_dB;
				if (targetGainDb > deq->maxDynamicGain) {
					targetGainDb = deq->maxDynamicGain; // limit to maximum allowed positive dynamic gain
				}
			}
		}

		// Step 2.1: smooth the gain with attack/release (envelope is in dB)
		// attack = gain moves away from 0dB, release = gain moves back to 0dB
		int isAttack;
		if (deq->maxDynamicGain < 0.0f) {
			isAttack = (targetGainDb < deq->envelope);
		}else{
			isAttack = (targetGainDb > deq->envelope);
		}
		if (isAttack) {
			deq->envelope += deq->attack * (targetGainDb - deq->envelope);
		}else{
			deq->envelope += deq->release * (targetGainDb - deq->envelope);
		}

		// Step 2.2: recalculate main-coefficients only if the gain changed noticeably
		float totalGainDb = deq->staticGain + deq->envelope;
		if (deq->coeffsDirty || (fabsf(totalGainDb - deq->appliedGainDb) > FX_DYNAMICEQ_GAIN_STEP_DB)) {
			helperFcn_calcBiquadCoeffs(deq->type, deq->frequency, deq->Q, totalGainDb, &deq->biquadCoeffsMain[0], dsp.samplerate);
			deq->appliedGainDb = totalGainDb;
			deq->coeffsDirty = 0;
		}
	}

	// Step 3: assemble coefficients and apply biquad-filter on all samples
	// peqCoeffs[] was used as scratch for the control-filter above,
	// so it has to be filled again in every call
	// ==============================================================
	#if FX_DYNAMICEQ_BANDS == 1
		memcpy(&peqCoeffs[0], &_deq[0].biquadCoeffsMain[0], 5 * sizeof(float));
	#elif (FX_DYNAMICEQ_BANDS == 2) || (FX_DYNAMICEQ_BANDS == 3)
		// first two sections are interleaved for SIMD
		for (int i = 0; i < 5; i++) {
			peqCoeffs[i * 2] = _deq[0].biquadCoeffsMain[i];
			peqCoeffs[(i * 2) + 1] = _deq[1].biquadCoeffsMain[i];
		}
		#if FX_DYNAMICEQ_BANDS == 3
			// last element is not interleaved
			memcpy(&peqCoeffs[10], &_deq[2].biquadCoeffsMain[0], 5 * sizeof(float));
		#endif
	#else
		#error "FX_DYNAMICEQ_BANDS must be 1, 2 or 3"
	#endif

	for (int i_ch = 0; i_ch < 2; i_ch++) {
		if (_bufOut[i_ch] != _bufIn[i_ch]) {
			memcpy(&_bufOut[i_ch][0], &_bufIn[i_ch][0], SAMPLES_IN_BUFFER * sizeof(float));
		}
		biquad_trans(&_bufOut[i_ch][0], &peqCoeffs[0], &_biquadStates[i_ch][0], SAMPLES_IN_BUFFER, FX_DYNAMICEQ_BANDS);
	}
}
