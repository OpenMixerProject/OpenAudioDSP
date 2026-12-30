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
  Copyright 2026 OpenMixerProject
  https://github.com/OpenMixerProject/OpenX32

  This program is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License
  version 3 as published by the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.
*/

#include "roomKernel.h"
#include "roomTaps.h"

#pragma file_attr("prefersMem=internal") // let the linker know, that all variables should be placed into the internal ram
#pragma optimize_for_space

#define ROOM_SMOOTHING		0.05f	// per block: time-constant 3.3ms
#define ROOM_EARLY_LOWPASS	0.6f	// 1 - exp(-2 * pi * 7kHz / 48kHz): absorption of walls and air
#define ROOM_LATE_IN		0.5f	// every input feeds 4 lines
#define ROOM_LATE_OUT		0.5f	// late has about the energy of the input at the default-settings

static const int roomAllpassDelay[2][2] = {{467, 229}, {419, 263}}; // 4.8 ... 9.7ms, different for left and right
static const int roomLineDelay[ROOM_LINES] = {887, 1013, 1151, 1303, 1483, 1669, 1873, 2111}; // at size 1.0

// Polarities of the FDN: left feeds the even and right the odd lines.
// Both outputs use all lines and are orthogonal to each other, so they are decorrelated.
static const float roomLineIn[ROOM_LINES] = {ROOM_LATE_IN, ROOM_LATE_IN, -ROOM_LATE_IN, ROOM_LATE_IN, ROOM_LATE_IN, -ROOM_LATE_IN, -ROOM_LATE_IN, -ROOM_LATE_IN};
static const float roomLineOut[2][ROOM_LINES] = {
	{ROOM_LATE_OUT, ROOM_LATE_OUT, ROOM_LATE_OUT, -ROOM_LATE_OUT, -ROOM_LATE_OUT, ROOM_LATE_OUT, -ROOM_LATE_OUT, -ROOM_LATE_OUT},
	{ROOM_LATE_OUT, -ROOM_LATE_OUT, ROOM_LATE_OUT, ROOM_LATE_OUT, -ROOM_LATE_OUT, -ROOM_LATE_OUT, -ROOM_LATE_OUT, ROOM_LATE_OUT}
};

void roomKernel::initLine(sRoomLine* line, int delayMax) {
	line->memory = _memory;
	line->length = (delayMax + ROOM_BLOCK - 1) & ~(ROOM_BLOCK - 1);
	line->pos = 0;
	line->delay = delayMax;
	_memory += line->length + ROOM_BLOCK;
}

int roomKernel::init(float* memory) {
	_memory = memory;
	for (int ch = 0; ch < 2; ch++) {
		// the current block is written before reading, so one additional block is necessary
		initLine(&_input[ch], (int)((float)ROOM_TAP_DELAY_MAX * ROOM_SIZE_MAX) + ROOM_PREDELAY_MAX + 1 + ROOM_BLOCK);
		initLine(&_allpass[ch][0], roomAllpassDelay[ch][0]);
		initLine(&_allpass[ch][1], roomAllpassDelay[ch][1]);
		_stateIn[ch][0] = 0.0f;
		_stateIn[ch][1] = 0.0f;
		_stateEarly[ch] = 0.0f;
	}
	for (int c = 0; c < ROOM_LINES; c++) {
		initLine(&_line[c], (int)((float)roomLineDelay[c] * ROOM_SIZE_MAX) + 1);
		_stateLine[c][0] = 0.0f;
		_stateLine[c][1] = 0.0f;
	}
	// everything is silent until the first call of setParameters()
	for (int i = 0; i <= ROOM_PARAMS; i++) {
		_target[i] = 0.0f;
		_param[i] = 0.0f;
	}
	_size = 1.0f;
	_predelay = 0.0f;
	_target[ROOM_P_SIZE + 1] = _size;
	_fade = 0;
	updateDelays();

	return (int)(_memory - memory);
}

void roomKernel::setParameters(const float data[]) {
	for (int i = 0; i < ROOM_PARAMS; i++) {
		float min = 0.0f;
		float max = 1.0f;
		if (i == ROOM_P_SIZE) {
			min = ROOM_SIZE_MIN;
			max = ROOM_SIZE_MAX;
		}else if (i == ROOM_P_PREDELAY) {
			max = ROOM_PREDELAY_MAX;
		}else if (i == ROOM_P_DIFFUSION) {
			max = ROOM_DIFFUSION_MAX;
		}else if (i >= ROOM_P_GAIN_LOW) {
			max = ROOM_GAIN_MAX;
		}

		float value = min; // is also used for NaN
		if (data[i] > min) value = data[i];
		if (value > max) value = max;
		_target[i + 1] = value;
	}
	// the FDN uses the gain of the highs relative to the mids, see process()
	for (int c = 0; c < ROOM_LINES; c++) {
		float mid = _target[ROOM_P_GAIN_MID + 1 + c];
		float* high = &_target[ROOM_P_GAIN_HIGH + 1 + c];
		*high = (*high < mid) ? (*high / mid) : 1.0f;
	}
}

// only called while the wet signal is silent
void roomKernel::updateDelays() {
	// the input-lines are read after the current block was written, so all delays are one block longer
	_predelaySamples = (int)(_predelay + 0.5f) + ROOM_BLOCK;
	for (int t = 0; t < ROOM_TAPS; t++) {
		_tapDelay[t] = (int)(roomTapDelay[t] * _size + _predelay + 0.5f) + ROOM_BLOCK;
	}
	for (int c = 0; c < ROOM_LINES; c++) {
		_line[c].delay = (int)((float)roomLineDelay[c] * _size + 0.5f);
	}
}

// the realtime-part is optimized for speed
#pragma optimize_for_speed

// SHARC SIMD accesses to SDRAM transfer only the PEx word. Keep every copy scalar.
static void sdramCopy(float* __restrict dst, const float* __restrict src) {
	#pragma no_vectorization
	for (int s = 0; s < ROOM_BLOCK; s++) {
		dst[s] = src[s];
	}
}

static void lineRead(const sRoomLine* line, int delay, float* dst) {
	int start = line->pos - delay;
	if (start < 0) start += line->length;
	sdramCopy(dst, &line->memory[start]);
}

static void lineWrite(sRoomLine* line, const float* src) {
	int pos = line->pos;
	sdramCopy(&line->memory[pos], src);
	if (pos == 0) sdramCopy(&line->memory[line->length], src);
	pos += ROOM_BLOCK;
	if (pos == line->length) pos = 0;
	line->pos = pos;
}

void roomKernel::process(const float* inL, const float* inR, float* outL, float* outR) {
	const float* in[2] = {inL, inR};

	// Step 1: approach the desired parameters. Delays are only switched while the wet signal is silent
	// =================================
	for (int i = 0; i <= ROOM_PARAMS; i++) {
		_param[i] += ROOM_SMOOTHING * (_target[i] - _param[i]);
	}
	const float* param = &_param[1];

	int fadeStart = _fade;
	bool newDelays = (_target[ROOM_P_SIZE + 1] != _size) || (_target[ROOM_P_PREDELAY + 1] != _predelay);
	if (newDelays && (fadeStart == 0)) {
		_size = _target[ROOM_P_SIZE + 1];
		_predelay = _target[ROOM_P_PREDELAY + 1];
		updateDelays();
		newDelays = false;
	}
	if (newDelays) {
		_fade--;
	}else if (_fade < ROOM_FADE_BLOCKS) {
		_fade++;
	}

	// Step 2: input-filters and early reflections
	// =================================
	for (int ch = 0; ch < 2; ch++) {
		float low = _stateIn[ch][0];
		float high = _stateIn[ch][1];
		float coeffLow = param[ROOM_P_LOWCUT];
		float coeffHigh = param[ROOM_P_HIGHCUT];
		const float* src = in[ch];
		for (int s = 0; s < ROOM_BLOCK; s++) {
			float x = src[s];
			low += coeffLow * (x - low);
			high += coeffHigh * ((x - low) - high);
			_temp[s] = high;
		}
		_stateIn[ch][0] = low;
		_stateIn[ch][1] = high;
		lineWrite(&_input[ch], _temp);
	}

	// late input: buffer 2, 3
	lineRead(&_input[0], _predelaySamples, _buf[2]);
	lineRead(&_input[1], _predelaySamples, _buf[3]);

	// early reflections: buffer 0, 1
	// The 8 output-samples stay in registers, so every tap only needs 8 consecutive scalar reads from the SDRAM
	const float* tapGain = roomTapGain;
	const int* tapDelay = _tapDelay;
	const int length = _input[0].length; // both input-lines have the same length and position
	const int pos = _input[0].pos;
	for (int out = 0; out < 2; out++) {
		float e0 = 0.0f, e1 = 0.0f, e2 = 0.0f, e3 = 0.0f, e4 = 0.0f, e5 = 0.0f, e6 = 0.0f, e7 = 0.0f;
		for (int ch = 0; ch < 2; ch++) {
			const float* memory = _input[ch].memory;
			#pragma no_vectorization
			for (int t = 0; t < ROOM_TAPS_PER_PATH; t++) {
				int start = pos - *tapDelay++;
				if (start < 0) start += length;
				const float* x = &memory[start];
				float gain = *tapGain++;
				e0 += gain * x[0];
				e1 += gain * x[1];
				e2 += gain * x[2];
				e3 += gain * x[3];
				e4 += gain * x[4];
				e5 += gain * x[5];
				e6 += gain * x[6];
				e7 += gain * x[7];
			}
		}
		float* early = _buf[out];
		early[0] = e0;
		early[1] = e1;
		early[2] = e2;
		early[3] = e3;
		early[4] = e4;
		early[5] = e5;
		early[6] = e6;
		early[7] = e7;
	}

	// output of the FDN: buffer 4 ... 11
	for (int c = 0; c < ROOM_LINES; c++) {
		lineRead(&_line[c], _line[c].delay, _buf[4 + c]);
	}

	// Everything that is read with a variable delay is faded, also within the feedback of the FDN.
	// So a new delay does not leave a click in the lines.
	if ((fadeStart != ROOM_FADE_BLOCKS) || (_fade != ROOM_FADE_BLOCKS)) {
		const float step = 1.0f / (float)(ROOM_FADE_BLOCKS * ROOM_BLOCK);
		float gain = (float)(fadeStart * ROOM_BLOCK) * step;
		float gainStep = (float)(_fade - fadeStart) * step;
		for (int s = 0; s < ROOM_BLOCK; s++) {
			for (int i = 0; i < 4 + ROOM_LINES; i++) _buf[i][s] *= gain;
			gain += gainStep;
		}
	}

	// Step 3: diffusion and absorption
	// =================================
	float diffusion = param[ROOM_P_DIFFUSION];
	for (int ch = 0; ch < 2; ch++) {
		float* x = _buf[2 + ch];
		for (int a = 0; a < 2; a++) {
			// allpass: v = x + g * v[n-d], y = v[n-d] - g * v
			sRoomLine* line = &_allpass[ch][a];
			lineRead(line, line->delay, _temp);
			for (int s = 0; s < ROOM_BLOCK; s++) {
				float delayed = _temp[s];
				float v = x[s] + diffusion * delayed;
				_temp[s] = v;
				x[s] = delayed - diffusion * v;
			}
			lineWrite(line, _temp);
		}

		float* early = _buf[ch];
		float state = _stateEarly[ch];
		for (int s = 0; s < ROOM_BLOCK; s++) {
			state += ROOM_EARLY_LOWPASS * (early[s] - state);
			early[s] = state;
		}
		_stateEarly[ch] = state;
	}

	// Step 4: FDN
	// =================================
	for (int s = 0; s < ROOM_BLOCK; s++) {
		_sum[s] = 0.0f;
		_late[0][s] = 0.0f;
		_late[1][s] = 0.0f;
	}
	for (int c = 0; c < ROOM_LINES; c++) {
		const float* x = _buf[4 + c];
		float gainL = roomLineOut[0][c];
		float gainR = roomLineOut[1][c];
		for (int s = 0; s < ROOM_BLOCK; s++) {
			_sum[s] += x[s];
			_late[0][s] += gainL * x[s];
			_late[1][s] += gainR * x[s];
		}
	}

	for (int c = 0; c < ROOM_LINES; c++) {
		const float* x = _buf[4 + c];
		const float* input = _buf[2 + (c & 1)];
		float gainIn = roomLineIn[c];
		float coeffLow = param[ROOM_P_SPLIT_LOW];
		float coeffHigh = param[ROOM_P_SPLIT_HIGH];
		float stateLow = _stateLine[c][0];
		float stateHigh = _stateLine[c][1];
		// Two shelves in series. The gain of each shelf is always between its two gains, so the feedback-gain
		// is below 1.0 for all frequencies and the FDN is stable with any combination of parameters.
		float gainMid = param[ROOM_P_GAIN_MID + c];
		float gainLow = param[ROOM_P_GAIN_LOW + c] - gainMid;
		float gainHigh = param[ROOM_P_GAIN_HIGH + c]; // relative to mid
		float gainHighLowpass = 1.0f - gainHigh;
		for (int s = 0; s < ROOM_BLOCK; s++) {
			float feedback = x[s] - (2.0f / (float)ROOM_LINES) * _sum[s]; // householder-matrix
			stateLow += coeffLow * (feedback - stateLow);
			float shelf = gainMid * feedback + gainLow * stateLow;
			stateHigh += coeffHigh * (shelf - stateHigh);
			_temp[s] = gainIn * input[s] + gainHigh * shelf + gainHighLowpass * stateHigh;
		}
		_stateLine[c][0] = stateLow;
		_stateLine[c][1] = stateHigh;
		lineWrite(&_line[c], _temp);
	}

	// Step 5: output
	// =================================
	float dry = param[ROOM_P_DRY];
	float early = param[ROOM_P_EARLY];
	float late = param[ROOM_P_LATE];
	float width = param[ROOM_P_WIDTH];
	for (int s = 0; s < ROOM_BLOCK; s++) {
		float left = early * _buf[0][s] + late * _late[0][s];
		float right = early * _buf[1][s] + late * _late[1][s];
		float mid = 0.5f * (left + right);
		float side = 0.5f * width * (left - right);
		outL[s] = dry * inL[s] + mid + side;
		outR[s] = dry * inR[s] + mid - side;
	}
}
