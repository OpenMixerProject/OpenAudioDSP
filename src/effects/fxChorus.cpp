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

  This file implements a nice chorus with plenty of options to tune the effect
*/

#include "fxChorus.h"

#pragma file_attr("prefersMem=internal") // let the linker know, that all variables should be placed into the internal ram

fxChorus::fxChorus(int fxSlot, float* bufIn[], float* bufOut[], int channelMode) : fx(fxSlot, bufIn, bufOut, channelMode) {
	// constructor
	// code of constructor of baseclass is called first. So add here only effect-specific things

	// get the pointers to the sample-buffers
	_bufIn[0] = bufIn[0];
	_bufIn[1] = bufIn[1];
	_bufOut[0] = bufOut[0];
	_bufOut[1] = bufOut[1];

	// calculate the maximum amount of space we need in the external RAM for the maximum samplerate we are supporting
	_delayLineLengthMaxMs = 50;
	_delayLineBufferSize = ((SAMPLERATE_MAX * _delayLineLengthMaxMs) / 1000);

	// set default effect parameters
	//setParameters(10, 10, 15, 20, 1.5, 1.6, 0, 0, 0.5); // depthA, depthB, delayA, delayB, freqA, freqB, phaseA, phaseB, mix
	_depthA = 10;
	_depthB = 10;
	_delayLineBaseLengthA = 720;
	_delayLineBaseLengthB = 960;
	_lfoReA = 0.0707372016677029f; // phase 1.5
	_lfoImA = 0.9974949866040544f;
	_lfoReB = -0.0291995223012888f; // phase 1.6
	_lfoImB = 0.9995736030415051f;
	_startReA = _lfoReA;
	_startImA = _lfoImA;
	_startReB = _lfoReB;
	_startImB = _lfoImB;
	_lfoStepCosA = 1.0f; // no modulation until OMC sends the LFO frequency
	_lfoStepSinA = 0.0f;
	_lfoStepCosB = 1.0f;
	_lfoStepSinB = 0.0f;
	_mix = 0.5;


	// initialize delay-lines in external memory
	_delayLineA = (float*)(_memoryAddress);
	_memoryAddress += (_delayLineBufferSize * sizeof(float));
	_delayLineB = (float*)(_memoryAddress);
	_memoryAddress += (_delayLineBufferSize * sizeof(float));

	// set internal parameters
	_delayLineHeadA = 0;
	_delayLineHeadB = 0;
}

fxChorus::~fxChorus() {
    // destructor
}

// human-friendly parameter-settings, but more expensive for the DSP
void fxChorus::setParameters(float depthA, float depthB, float delayA, float delayB, float freqA, float freqB, float phaseA, float phaseB, float mix) {
	// depth of effect
	_depthA = depthA;
	_depthB = depthB;

	// general delay
	_delayLineBaseLengthA = (int)(delayA * _sampleRate * 0.001f); // general delay = 15ms
	_delayLineBaseLengthB = (int)(delayB * _sampleRate * 0.001f); // general delay = 20ms

	// phase between both channels
	_lfoReA = cosf(phaseA);
	_lfoImA = sinf(phaseA);
	_lfoReB = cosf(phaseB);
	_lfoImB = sinf(phaseB);

	// modulation-frequency of chorus
	_lfoStepCosA = cosf((2.0f * M_PI * freqA) / _sampleRate);
	_lfoStepSinA = sinf((2.0f * M_PI * freqA) / _sampleRate);
	_lfoStepCosB = cosf((2.0f * M_PI * freqB) / _sampleRate);
	_lfoStepSinB = sinf((2.0f * M_PI * freqB) / _sampleRate);

	// dry <-> wet mix-factor
	_mix = mix;
}

// use precalculated values from i.MX25
void fxChorus::rxData(float data[], int len) {
	// data received from x32ctrl
	if (len != 13) return;

	_depthA = data[0];
	_depthB = data[1];
	_delayLineBaseLengthA = (int)data[2];
	_delayLineBaseLengthB = (int)data[3];
	// only jump to the start phase if it really changed. OMC sends the whole set on every
	// parameter change, and resetting the running LFO each time gave an audible click
	if ((data[4] != _startReA) || (data[5] != _startImA)) {
		_startReA = data[4]; // cos(phaseA)
		_startImA = data[5]; // sin(phaseA)
		_lfoReA = _startReA;
		_lfoImA = _startImA;
	}
	if ((data[6] != _startReB) || (data[7] != _startImB)) {
		_startReB = data[6]; // cos(phaseB)
		_startImB = data[7]; // sin(phaseB)
		_lfoReB = _startReB;
		_lfoImB = _startImB;
	}
	_lfoStepCosA = data[8];
	_lfoStepSinA = data[9];
	_lfoStepCosB = data[10];
	_lfoStepSinB = data[11];
	_mix = data[12];
}

void fxChorus::process() {
	if (_startup) {
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			_bufOut[0][s] = 0;
			_bufOut[1][s] = 0;

			_delayLineA[_delayLineHeadA] = 0;
			_delayLineB[_delayLineHeadA] = 0;
			_delayLineHeadA++;
			if (_delayLineHeadA >= _delayLineBufferSize) {
				_delayLineHeadA = 0;
				_delayLineHeadB = 0;
				_startup = false;
			}
		}

		return;
	}

	float reA = _lfoReA;
	float imA = _lfoImA;
	float reB = _lfoReB;
	float imB = _lfoImB;
	const float stepCosA = _lfoStepCosA;
	const float stepSinA = _lfoStepSinA;
	const float stepCosB = _lfoStepCosB;
	const float stepSinB = _lfoStepSinB;

	#pragma loop_count(SAMPLES_IN_BUFFER)
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
	    float inL = _bufIn[0][s];
	    float inR = _bufIn[1][s];

	    // write sample into delay-line
	    _delayLineA[_delayLineHeadA] = inL;
	    _delayLineB[_delayLineHeadB] = inR;

	    // Step 1: get LFO value
	    float modA = imA;
	    float modB = imB;

	    // Step 2: calculate delay as float
	    float delaySamplesA = _delayLineBaseLengthA + (_depthA * modA);
	    float delaySamplesB = _delayLineBaseLengthB + (_depthB * modB);

	    // Step 3: calculate read-position still as float
	    float readPosA = (float)_delayLineHeadA - delaySamplesA;
	    float readPosB = (float)_delayLineHeadB - delaySamplesB;
	    if (readPosA < 0) readPosA += _delayLineBufferSize;
	    if (readPosB < 0) readPosB += _delayLineBufferSize;

	    // Step 4: perform linear interpolation
	    int idxA1 = (int)readPosA;
	    int idxA2 = (idxA1 + 1 >= _delayLineBufferSize) ? 0 : idxA1 + 1;
	    float fracA = readPosA - (float)idxA1; // fractional part (0.0 ... 1.0)
	    int idxB1 = (int)readPosB;
	    int idxB2 = (idxB1 + 1 >= _delayLineBufferSize) ? 0 : idxB1 + 1;
	    float fracB = readPosB - (float)idxB1;

	    // calculate value between the real samples: Sample1 + frac * (Sample2 - Sample1)
	    float chorusL = _delayLineA[idxA1] + fracA * (_delayLineA[idxA2] - _delayLineA[idxA1]);
	    float chorusR = _delayLineB[idxB1] + fracB * (_delayLineB[idxB2] - _delayLineB[idxB1]);

	    // Step 5: Mixing & Output
	    float dryGain = 1.0f - _mix;
	    float wetGain = _mix;
	    _bufOut[0][s] = fclipf((dryGain * inL) + (wetGain * chorusL), 2147483647.0f);
	    _bufOut[1][s] = fclipf((dryGain * inR) + (wetGain * chorusR), 2147483647.0f);

	    // Step 6: update Pointer & Phase
	    _delayLineHeadA = (_delayLineHeadA + 1 >= _delayLineBufferSize) ? 0 : _delayLineHeadA + 1;
	    _delayLineHeadB = (_delayLineHeadB + 1 >= _delayLineBufferSize) ? 0 : _delayLineHeadB + 1;

	    // rotate both LFO phasors by one step
	    float reNextA = (reA * stepCosA) - (imA * stepSinA);
	    imA = (imA * stepCosA) + (reA * stepSinA);
	    reA = reNextA;

	    float reNextB = (reB * stepCosB) - (imB * stepSinB);
	    imB = (imB * stepCosB) + (reB * stepSinB);
	    reB = reNextB;
	}

	// keep the LFO amplitude at 1, rounding would let it drift away over time
	float gainA = 1.5f - 0.5f * ((reA * reA) + (imA * imA));
	float gainB = 1.5f - 0.5f * ((reB * reB) + (imB * imB));
	_lfoReA = reA * gainA;
	_lfoImA = imA * gainA;
	_lfoReB = reB * gainB;
	_lfoImB = imB * gainB;
}
