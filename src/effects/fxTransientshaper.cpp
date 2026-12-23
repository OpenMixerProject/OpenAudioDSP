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

  This file implements a transient shaper with settings for attack and sustain.

  Signal flow (per channel or stereo-linked):

    in --+--------------------------- look-ahead delay ----------- x gain (ramp) --> out
         |                                                                       ^
         +-- block-peak -- peak-hold --+-- envFast (atk tFast, rel tMed) --+     |
                                       +-- envMed  (atk tMed,  rel tMed) --+-- gain-computer
                                       +-- envSus  (atk tFast, rel tSlow) -+   (log-domain, limited)

  - attack:  envFast / envMed  is > 1 only on attack-fronts  -> gain = ratio^(attack - 1)
  - sustain: envSus  / envFast is > 1 only during the decay  -> gain = ratio^(sustain - 1)
  For ratios near 1 this is identical to the former linear formula
  1 + (ratio - 1) * (amount - 1), but the gain can never become zero or negative
  (phase-inversion) and does not explode after silence.

  The peak-hold (sliding maximum over FX_TRANSIENTSHAPER_HOLD_MS) removes the ripple of
  low frequencies, so steady signals are not modulated (no distortion, no level-shift).
  The envelopes and the gain are calculated once per block of SAMPLES_IN_BUFFER samples
  (only 2x logf() + 1x expf() per block) and the gain is ramped linearly over the block.
  The look-ahead-delay compensates the reaction-time of the detector.
*/

#include "fxTransientshaper.h"

#pragma file_attr("prefersMem=internal") // let the linker know, that all variables should be placed into the internal ram
#pragma optimize_for_space // program-memory is very limited: prefer small code over speed

#define FX_TS_LN_MAX_GAIN			(FX_TRANSIENTSHAPER_MAX_GAIN_DB * 0.11512925465f)	// dB -> ln(gain): ln(10)/20
#define FX_TS_CLEAR_PER_BLOCK		256		// samples per channel cleared per call of process() during startup

fxTransientshaper::fxTransientshaper(int fxSlot, float* bufIn[], float* bufOut[], int channelMode) : fx(fxSlot, bufIn, bufOut, channelMode) {
	// constructor
	// code of constructor of baseclass is called first. So add here only effect-specific things

	// get the pointers to the sample-buffers
	_bufIn[0] = bufIn[0];
	_bufIn[1] = bufIn[1];
	_bufOut[0] = bufOut[0];
	_bufOut[1] = bufOut[1];

	// initialize delay-lines in external memory (they are cleared in process() during startup)
	_delayLine[0] = (float*)(_memoryAddress);
	_memoryAddress += (FX_TRANSIENTSHAPER_BUFFER_SIZE * sizeof(float));
	_delayLine[1] = (float*)(_memoryAddress);
	_memoryAddress += (FX_TRANSIENTSHAPER_BUFFER_SIZE * sizeof(float));

	// internal variables
	_delayLineHead = 0;
	_clearPos = 0;
	_startup = true;
	for (int ch = 0; ch < 2; ch++) {
		_det[ch].fast = 0.0f;
		_det[ch].med = 0.0f;
		_det[ch].sus = 0.0f;
		for (int i = 0; i < FX_TRANSIENTSHAPER_HOLD_BLOCKS_MAX; i++) {
			_det[ch].peakHist[i] = 0.0f;
		}
		_gainApplied[ch] = 1.0f;
	}

	_holdBlocks = (int)(FX_TRANSIENTSHAPER_HOLD_MS * dsp.samplerate / (1000.0f * (float)SAMPLES_IN_BUFFER) + 0.5f);
	if (_holdBlocks < 1) _holdBlocks = 1;
	if (_holdBlocks > FX_TRANSIENTSHAPER_HOLD_BLOCKS_MAX) _holdBlocks = FX_TRANSIENTSHAPER_HOLD_BLOCKS_MAX;
	_holdPos = 0;

	// level-floor: the samples are not normalized (see INT32_TO_FLOAT_NORM).
	// Adding this floor to all envelopes lets the ratios go smoothly to 1.0 for very
	// quiet signals, so noise and reverb-tails are not pumped and there is no DIV/0
	_floor = helperFcn_db2lin(FX_TRANSIENTSHAPER_FLOOR_DB) / INT32_TO_FLOAT_NORM;

	// set default effect parameters
	// the following calculations are expensive for the DSP, but they are done only once here.
	// Later on, the i.MX25 sends precalculated values via rxData()
	//            tFast  tMed   tSlow   attack sustain delayMs
	setParameters(1.0f,  15.0f, 150.0f, 3.0f,  1.0f,   1.0f);	// high attack
	//setParameters(0.5f, 15.0f, 150.0f, 1.0f,  3.0f,   1.0f);	// high sustain
	setOptions(true, 0.0f);
}

fxTransientshaper::~fxTransientshaper() {
    // destructor
}

// common part of setParameters() and rxData(): all values are checked here,
// so that wrong data can never lead to memory-access outside of the delay-line
void fxTransientshaper::storeParameters(float kFast, float kMed, float kSlow, float attack, float sustain, int delaySamples) {
	if (kFast <= 0.0f) kFast = 1.0f; else if (kFast > 1.0f) kFast = 1.0f;
	if (kMed <= 0.0f) kMed = 1.0f; else if (kMed > 1.0f) kMed = 1.0f;
	if (kSlow <= 0.0f) kSlow = 1.0f; else if (kSlow > 1.0f) kSlow = 1.0f;
	if (attack < 0.0f) attack = 0.0f; else if (attack > 5.0f) attack = 5.0f;
	if (sustain < 0.0f) sustain = 0.0f; else if (sustain > 5.0f) sustain = 5.0f;
	if (delaySamples < 0) delaySamples = 0;
	if (delaySamples > (FX_TRANSIENTSHAPER_BUFFER_SIZE - SAMPLES_IN_BUFFER)) delaySamples = FX_TRANSIENTSHAPER_BUFFER_SIZE - SAMPLES_IN_BUFFER;

	_kFast = kFast;
	_kMed = kMed;
	_kSlow = kSlow;
	_attack = attack;
	_sustain = sustain;
	_delayLineTailOffset = delaySamples;
}

// human-friendly parameter-settings, but more expensive for the DSP
// times in ms (time-constants), attack/sustain: 1 = neutral, <1 = less, >1 = more
void fxTransientshaper::setParameters(float timeFast, float timeMed, float timeSlow, float attack, float sustain, float delayMs) {
	// TODO: put these calculations into i.MX25 to move calculation away from DSP

	// the envelopes are calculated only every "SAMPLES_IN_BUFFER" samples, so we have to take care of this
	float fs = dsp.samplerate / (float)SAMPLES_IN_BUFFER;
	float t[3] = {timeFast, timeMed, timeSlow};
	float k[3];
	for (int i = 0; i < 3; i++) {
		k[i] = (t[i] <= 0.0f) ? 1.0f : (1.0f - expf(-1000.0f / (fs * t[i])));
	}

	storeParameters(k[0], k[1], k[2], attack, sustain, (int)(delayMs * dsp.samplerate * 0.001f + 0.5f));
}

void fxTransientshaper::setOptions(bool stereoLink, float outputGainDb) {
	_stereoLink = stereoLink;
	_outputGain = helperFcn_db2lin(outputGainDb);
}

void fxTransientshaper::rxData(float data[], int len) {
	// data received from x32ctrl
	if ((len != 6) && (len != 8)) return;

	// data[0..2]: kFast, kMed, kSlow as per-sample-coefficients (unchanged protocol).
	// The detector runs at block-rate, so convert: k_block = 1 - (1 - k)^SAMPLES_IN_BUFFER
	float k[3];
	for (int i = 0; i < 3; i++) {
		float kSample = data[i];
		if ((kSample <= 0.0f) || (kSample > 0.999999f)) kSample = 0.999999f; // logf(0) is not defined
		k[i] = 1.0f - expf((float)SAMPLES_IN_BUFFER * logf(1.0f - kSample));
	}
	// data[3] = attack, data[4] = sustain, data[5] = delay in samples
	storeParameters(k[0], k[1], k[2], data[3], data[4], (int)(data[5] + 0.5f));

	if (len == 8) {
		// optional: data[6] = stereo-link (0/1), data[7] = output-gain (linear)
		_stereoLink = (data[6] > 0.5f);
		_outputGain = (data[7] > 0.0f) ? data[7] : 1.0f;
	}
}

// updates the envelopes of one detector with the peak of the current block
// and returns the new gain (linear)
float fxTransientshaper::calcGain(sTransientDetector* det, float peak) {
	// peak-hold: maximum of the block-peaks of the last hold-time.
	// Rises immediately on a transient, but stays constant on steady signals
	det->peakHist[_holdPos] = peak;
	for (int i = 0; i < _holdBlocks; i++) {
		if (det->peakHist[i] > peak) peak = det->peakHist[i];
	}

	// peak-followers with separate attack- and release-coefficients
	det->fast += ((peak > det->fast) ? _kFast : _kMed) * (peak - det->fast);
	det->med  += _kMed * (peak - det->med);
	det->sus  += ((peak > det->sus) ? _kFast : _kSlow) * (peak - det->sus);

	// gain-computer in the log-domain:
	//   gain = (fast/med)^(attack-1) * (sus/fast)^(sustain-1)
	// both ratios are >= 1 by construction of the envelopes
	float fast = det->fast + _floor;
	float lnGain = 0.0f;
	if (_attack != 1.0f) {
		lnGain += (_attack - 1.0f) * logf(fast / (det->med + _floor));
	}
	if (_sustain != 1.0f) {
		lnGain += (_sustain - 1.0f) * logf((det->sus + _floor) / fast);
	}

	// limit the gain-change to prevent clipping and extreme pumping
	if (lnGain > FX_TS_LN_MAX_GAIN) lnGain = FX_TS_LN_MAX_GAIN;
	if (lnGain < -FX_TS_LN_MAX_GAIN) lnGain = -FX_TS_LN_MAX_GAIN;

	return expf(lnGain) * _outputGain;
}

void fxTransientshaper::process() {
	// this function is called every "SAMPLES_IN_BUFFER"-samples

	if (_startup) {
		// clear the delay-lines in external memory in small steps and output silence meanwhile
		for (int i = 0; (i < FX_TS_CLEAR_PER_BLOCK) && (_clearPos < FX_TRANSIENTSHAPER_BUFFER_SIZE); i++) {
			_delayLine[0][_clearPos] = 0.0f;
			_delayLine[1][_clearPos] = 0.0f;
			_clearPos++;
		}
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			_bufOut[0][s] = 0.0f;
			_bufOut[1][s] = 0.0f;
		}
		if (_clearPos >= FX_TRANSIENTSHAPER_BUFFER_SIZE) {
			_delayLineHead = 0;
			_startup = false;
		}
		return;
	}

	// Step 1: peak of the current block for each channel.
	// The peak of the whole block catches every transient and reduces the
	// ripple of the envelopes on low frequencies (less distortion)
	float peak[2] = {0.0f, 0.0f};
	for (int i_ch = 0; i_ch < 2; i_ch++) {
		float* in = _bufIn[i_ch];
		float p = 0.0f;
		#pragma loop_count(SAMPLES_IN_BUFFER)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			float v = fabsf(in[s]);
			if (v > p) p = v;
		}
		peak[i_ch] = p;
	}

	// Step 2: envelopes and gain
	float gainEnd[2];
	if (_stereoLink) {
		// one detector for both channels (louder channel wins): keeps the stereo-image stable
		gainEnd[0] = calcGain(&_det[0], (peak[0] > peak[1]) ? peak[0] : peak[1]);
		gainEnd[1] = gainEnd[0];
	}else{
		// dual mono
		gainEnd[0] = calcGain(&_det[0], peak[0]);
		gainEnd[1] = calcGain(&_det[1], peak[1]);
	}

	if (++_holdPos >= _holdBlocks) _holdPos = 0;

	// Step 3: write input into the look-ahead-delay-line, read delayed signal
	// and apply the gain as linear ramp to prevent zipper-noise.
	// Writing before reading allows a delay of 0 samples.
	// _bufIn and _bufOut may point to the same memory: every sample is read before it is written
	int tail = _delayLineHead - _delayLineTailOffset;
	if (tail < 0) tail += FX_TRANSIENTSHAPER_BUFFER_SIZE;

	for (int i_ch = 0; i_ch < 2; i_ch++) {
		float* in = _bufIn[i_ch];
		float* out = _bufOut[i_ch];
		float* dl = _delayLine[i_ch];
		int h = _delayLineHead;
		int t = tail;
		float g = _gainApplied[i_ch];
		float step = (gainEnd[i_ch] - g) * (1.0f / (float)SAMPLES_IN_BUFFER);

		#pragma loop_count(SAMPLES_IN_BUFFER)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			dl[h] = in[s];
			g += step;
			out[s] = dl[t] * g;

			if (++h >= FX_TRANSIENTSHAPER_BUFFER_SIZE) h = 0;
			if (++t >= FX_TRANSIENTSHAPER_BUFFER_SIZE) t = 0;
		}

		_gainApplied[i_ch] = gainEnd[i_ch];
	}

	_delayLineHead += SAMPLES_IN_BUFFER;
	if (_delayLineHead >= FX_TRANSIENTSHAPER_BUFFER_SIZE) _delayLineHead -= FX_TRANSIENTSHAPER_BUFFER_SIZE;
}
