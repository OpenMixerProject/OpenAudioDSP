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

  This file implements a 31-band 1/3-octave TrueEQ (stereo or dual-mono)

  In a regular graphic EQ the filters of neighbouring bands overlap and their gains add up: several
  faders at +9dB result in a boost of around 15dB. A TrueEQ takes this interaction into account and
  calculates individual gains for the filters, so that the resulting curve matches the faders.

  Signal-flow (per channel):
    in -- [31 peak-filters in series] -- *master -- out

  Filter:
    H(s) = (s^2 + N*s + 1) / (s^2 + D*s + 1) with gain N/D at the center-frequency
    With T = tan(pi*f/fs) the magnitude of band i at the frequency of band k is just

      |H|^2 = (u + N^2) / (u + D^2)   with   u = (T_k/T_i - T_i/T_k)^2

    The bandwidth depends on the gain: every filter has FX_TRUEEQ_INTERACTION * gain[dB] at the
    neighbour-bands. So boost and cut are symmetric and the interaction is nearly proportional to the gain.

  Calculation of the filter-gains (solver):
    The curve of the whole EQ is known at all 31 center-frequencies (_solverPower). One band after the
    other is corrected by the remaining error at its own frequency and the curve is updated with the
    changed filter (nonlinear Gauss-Seidel-iteration). As the real response is used, there is no
    linearization-error. Only one band is calculated per audio-block to keep the DSP-load low and
    constant. New settings are received in the meantime and will be used for the next calculation.
*/

#include "fxTrueEQ.h"

#if FX_USE_TRUEEQ == 1

#pragma file_attr("prefersMem=internal") // let the linker know, that all variables should be placed into the internal ram

// only the realtime-part has to be fast, save program-memory for the rest
#pragma optimize_for_space

fxTrueEQ::fxTrueEQ(int fxSlot, float* bufIn[], float* bufOut[], int channelMode) : fx(fxSlot, bufIn, bufOut, channelMode) {
	// constructor
	// code of constructor of baseclass is called first. So add here only effect-specific things

	// get the pointers to the sample-buffers
	_bufIn[0] = bufIn[0];
	_bufIn[1] = bufIn[1];
	_bufOut[0] = bufOut[0];
	_bufOut[1] = bufOut[1];

	_sampleRate = dsp.samplerate;
	_mode = FX_TRUEEQ_MODE_STEREO;
	_rampBlocks = (int)((_sampleRate * FX_TRUEEQ_RAMP_MS) / (1000.0f * SAMPLES_IN_BUFFER)) + 1;

	// exact 1/3-octave center-frequencies: 10^1.3 = 20Hz, 10^1.4 = 25Hz, ... 10^4.3 = 20kHz
	for (int i = 0; i < FX_TRUEEQ_BANDS; i++) {
		float frequency = powf(10.0f, 1.3f + (0.1f * i));
		_T[i] = tanf(M_PI * frequency / _sampleRate);
		_Tinv[i] = 1.0f / _T[i];
	}
	for (int i = 0; i < FX_TRUEEQ_BANDS; i++) {
		// The bilinear transform increases the distance of the bands near fs/2: use the mean value of both neighbours
		int lo = (i > 0) ? (i - 1) : 0;
		int hi = (i < (FX_TRUEEQ_BANDS - 1)) ? (i + 1) : i;
		float d = (_T[hi] * _Tinv[lo]) - (_T[lo] * _Tinv[hi]);
		if ((hi - lo) == 2) {
			// distance over two bands -> distance of a single band: 2*sinh(x) -> 2*sinh(x/2)
			d = sqrtf(sqrtf((d * d) + 4.0f) - 2.0f);
		}
		_uNeighbour[i] = d * d;
	}

	// Memory from "new" is NOT zeroed. Start with a flat curve: mix = 0 -> filters have no effect
	memset(&_ch[0], 0, sizeof(_ch));
	for (int i_ch = 0; i_ch < 2; i_ch++) {
		sTrueEqChannel* c = &_ch[i_ch];
		c->master = 1.0f;
		c->dirty = false;
		for (int i = 0; i < FX_TRUEEQ_BANDS; i++) {
			// bandwidth for very small gains
			float D = sqrtf(_uNeighbour[i] * (FX_TRUEEQ_INTERACTION / (1.0f - FX_TRUEEQ_INTERACTION)));
			c->a1[i] = 1.0f / (1.0f + (_T[i] * (_T[i] + D)));
		}
	}

	_solverActive = false;
	_startup = false;
}

fxTrueEQ::~fxTrueEQ() {
	// destructor
}

void fxTrueEQ::setParameters(int mode, int channel, float masterDb, const float fadersDb[]) {
	if ((mode != FX_TRUEEQ_MODE_STEREO) && (mode != FX_TRUEEQ_MODE_DUALMONO)) return;

	int chFirst = 0;
	int chLast = 1; // stereo: store settings for both channels. So both start with the same curve when switching to dual-mono
	if (mode == FX_TRUEEQ_MODE_DUALMONO) {
		if ((channel < 0) || (channel > 1)) return;
		chFirst = channel;
		chLast = channel;

		// stereo-settings that are not calculated yet must not get lost for the other channel
		if ((_mode == FX_TRUEEQ_MODE_STEREO) && _ch[0].dirty) _ch[1].dirty = true;
	}
	_mode = mode;

	for (int i_ch = chFirst; i_ch <= chLast; i_ch++) {
		sTrueEqChannel* c = &_ch[i_ch];
		c->masterDb = fclipf(masterDb, FX_TRUEEQ_GAIN_DB_MAX);
		for (int i = 0; i < FX_TRUEEQ_BANDS; i++) {
			c->faderDb[i] = fclipf(fadersDb[i], FX_TRUEEQ_GAIN_DB_MAX);
		}
	}

	if (mode == FX_TRUEEQ_MODE_STEREO) {
		// calculate only once, result is used for both channels
		_ch[0].dirty = true;
		_ch[1].dirty = false;
	} else {
		_ch[channel].dirty = true;
	}
}

void fxTrueEQ::rxData(float data[], int len) {
	// data received from x32ctrl
	if (len != FX_TRUEEQ_MSG_LEN) return;

	// discard corrupted messages: a single NaN would remain in the calculation forever
	for (int i = 0; i < FX_TRUEEQ_MSG_LEN; i++) {
		if (!(fabsf(data[i]) < 1000.0f)) return;
	}

	// data[0] - 0=Stereo, 1=Dual-Mono
	// data[1] - 0=Left/A, 1=Right/B (only for Dual-Mono)
	// data[2] - Master in dB, +/-15dB
	// data[3..33] - Fader 20Hz ... Fader 20kHz, +/-15dB
	setParameters((int)data[0], (int)data[1], data[2], &data[FX_TRUEEQ_MSG_HEADER]);
}

void fxTrueEQ::solverStart(int channel) {
	sTrueEqChannel* c = &_ch[channel];
	c->dirty = false;

	_solverChannel = channel;
	_solverStereo = (_mode == FX_TRUEEQ_MODE_STEREO);
	_solverMasterDb = c->masterDb;
	memcpy(&_solverFaderDb[0], &c->faderDb[0], sizeof(_solverFaderDb));
	memcpy(&_solverBandDb[0], &c->bandDb[0], sizeof(_solverBandDb));

	// start with a flat curve. Filters will be added in sweep 0
	for (int i = 0; i < FX_TRUEEQ_BANDS; i++) {
		_solverPower[i] = 1.0f;
		_solverN2[i] = 1.0f;
		_solverD2[i] = 1.0f;
	}

	_solverSweep = 0;
	_solverBand = 0;
	_solverError = 0.0f;
	_solverActive = true;
}

// start ramps from the current filter-settings to the calculated ones
void fxTrueEQ::solverApply(sTrueEqChannel* c) {
	float inv = 1.0f / (float)_rampBlocks;
	for (int i = 0; i < FX_TRUEEQ_BANDS; i++) {
		c->bandDb[i] = _solverBandDb[i];
		c->a1Step[i] = (_solverA1[i] - c->a1[i]) * inv;
		c->mixStep[i] = (_solverMix[i] - c->mix[i]) * inv;
	}
	c->masterStep = (helperFcn_db2lin(_solverMasterDb) - c->master) * inv;
	c->rampBlocks = _rampBlocks;
}

// the realtime-part is optimized for speed again
#pragma optimize_for_speed

// calculates a single band
void fxTrueEQ::solverStep() {
	const int i = _solverBand;
	float gainDb = _solverBandDb[i];

	// Step 1: correct gain of this filter by the remaining error (sweep 0 only collects the start-values)
	if (_solverSweep > 0) {
		float error = _solverFaderDb[i] - (10.0f * log10f(_solverPower[i]));
		float newGainDb = fclipf(gainDb + error, FX_TRUEEQ_BAND_DB_MAX);
		error = fabsf(newGainDb - gainDb);
		if (error > _solverError) _solverError = error;
		gainDb = newGainDb;
		_solverBandDb[i] = gainDb;
	}

	// Step 2: calculate filter
	float G = 1.0f;
	float D2;
	if (fabsf(gainDb) < 0.01f) {
		// limit for G -> 1 (prevents 0/0), filter is flat
		D2 = _uNeighbour[i] * (FX_TRUEEQ_INTERACTION / (1.0f - FX_TRUEEQ_INTERACTION));
	} else {
		G = helperFcn_db2lin(gainDb);
		float GB = helperFcn_db2lin(gainDb * FX_TRUEEQ_INTERACTION);
		float GB2 = GB * GB;
		D2 = _uNeighbour[i] * (GB2 - 1.0f) / ((G * G) - GB2);
	}
	float N2 = G * G * D2;
	float D = sqrtf(D2);
	_solverA1[i] = 1.0f / (1.0f + (_T[i] * (_T[i] + D)));
	_solverMix[i] = (G - 1.0f) * D;

	// Step 3: replace the old filter by the new one in the curve
	const float N2old = _solverN2[i];
	const float D2old = _solverD2[i];
	const float Ti = _T[i];
	const float TiInv = _Tinv[i];
	#pragma loop_count(FX_TRUEEQ_BANDS)
	for (int k = 0; k < FX_TRUEEQ_BANDS; k++) {
		float d = (_T[k] * TiInv) - (Ti * _Tinv[k]);
		float u = d * d;
		_solverPower[k] *= ((u + N2) * (u + D2old)) / ((u + D2) * (u + N2old));
	}
	_solverN2[i] = N2;
	_solverD2[i] = D2;

	// Step 4: next band
	_solverBand++;
	if (_solverBand < FX_TRUEEQ_BANDS) return;
	_solverBand = 0;

	if ((_solverSweep > 0) && ((_solverError < FX_TRUEEQ_TOLERANCE_DB) || (_solverSweep >= FX_TRUEEQ_MAX_SWEEPS))) {
		solverApply(&_ch[_solverChannel]);
		if (_solverStereo) solverApply(&_ch[1]); // stereo is always calculated with channel 0
		_solverActive = false;
		return;
	}
	_solverSweep++;
	_solverError = 0.0f;
}

void fxTrueEQ::processChannel(sTrueEqChannel* c, const float* in, float* out) {
	float x[SAMPLES_IN_BUFFER];

	float master = c->master;
	// During a ramp a1 is changed once per block, mix and master (they act directly on the signal) with every sample.
	// a1 can be interpolated linear as each value between two stable filters is a stable filter again
	float ramp = 0.0f;
	if (c->rampBlocks > 0) {
		c->rampBlocks--;
		ramp = 1.0f;
	}
	const float rampSample = ramp * (1.0f / (float)SAMPLES_IN_BUFFER);
	const float masterStep = c->masterStep * rampSample;

	#pragma loop_count(SAMPLES_IN_BUFFER)
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		master += masterStep;
		x[s] = in[s] * master;
	}
	c->master = master;

	// State-variable-filters (trapezoidal integration) instead of biquads: the coefficients of a 32-bit
	// direct-form-biquad are too inaccurate for narrow filters at 20Hz, and these filters can be modulated.
	// bp = band-pass s/(s^2 + D*s + 1), out = in + (N - D) * bp
	#pragma loop_count(FX_TRUEEQ_BANDS)
	for (int i = 0; i < FX_TRUEEQ_BANDS; i++) {
		const float a1 = c->a1[i] + (c->a1Step[i] * ramp);
		const float a2 = a1 * _T[i];
		const float T2 = 2.0f * _T[i];
		const float mixStep = c->mixStep[i] * rampSample;
		float mix = c->mix[i];
		float s1 = c->state[i][0];
		float s2 = c->state[i][1];

		#pragma loop_count(SAMPLES_IN_BUFFER)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			float v = x[s];
			float bp = (a1 * s1) + (a2 * (v - s2));
			s1 = (bp + bp) - s1;
			s2 += T2 * bp;
			mix += mixStep;
			x[s] = v + (mix * bp);
		}

		c->a1[i] = a1;
		c->mix[i] = mix;
		c->state[i][0] = s1;
		c->state[i][1] = s2;
	}

	memcpy(out, &x[0], SAMPLES_IN_BUFFER * sizeof(float));
}

void fxTrueEQ::process() {
	// this function is called every "SAMPLES_IN_BUFFER"-samples

	// Step 1: calculate new filter-settings in the background
	if (_solverActive) {
		solverStep();
	} else if (_ch[0].dirty) {
		solverStart(0);
	} else if (_ch[1].dirty) {
		solverStart(1);
	}

	// Step 2: audio
	processChannel(&_ch[0], _bufIn[0], _bufOut[0]);
	processChannel(&_ch[1], _bufIn[1], _bufOut[1]);
}

#endif
