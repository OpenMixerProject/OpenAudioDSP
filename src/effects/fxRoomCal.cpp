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

  This file implements an automatic room-calibration.

  Normal operation:
    Up to 12 peak-EQs with identical parameters for left and right using biquad_trans()

  Calibration:
    1. Both outputs play a periodic pink noise. The period is exactly the FFT-length, so after the
       room reached its steady state, every period of the microphone-signal is identical. The periods
       are simply summed up (no window, no leakage, independent of any latency). The right channel uses
       the same noise, but shifted by half a period. This inverts every second FFT-bin, so averaging over
       neighbouring bins gives the sum of the powers of both loudspeakers instead of a comb-filter.
    2. Even and odd periods are summed up separately. The sum of both is the signal, the difference is
       the background-noise. The measurement stops as soon as both are nearly identical.
       As both are real signals, a single complex FFT transforms them at once.
    3. The spectrum is converted to 128 logarithmic points. Two microphones are measured
       one after another and the powers are averaged.
    4. The target-curve is a straight line through the response, so the natural tilt of a room is kept.
    5. The PEQs are placed one by one at the biggest remaining error. After this, frequency,
       gain and Q of all PEQs are optimized together using the calculated response of the PEQs.
    6. Listening-test: the noise is played again, first without and then with the PEQs. If it
       stays silent, the calibration has failed.

  All calculations are distributed over many audio-blocks, the big buffers are in the external SDRAM.

  Important: after the calibration the outputs stay muted until the calibration is switched off,
  because the microphones are still connected to the inputs (acoustic feedback!).
  The calculation takes some seconds after the noise has stopped. If the calibration is switched off
  during this time, the audio is passed through and the PEQs become active at the end of the calculation.
*/

#include "fxRoomCal.h"

#if FX_USE_ROOMCAL == 1

#pragma file_attr("prefersMem=internal") // let the linker know, that all variables should be placed into the internal ram

#define RC_FADE_STEP	((float)SAMPLES_IN_BUFFER / (0.05f * SAMPLERATE_MAX)) // 50ms for a complete fade

#pragma optimize_for_space // program-memory is very limited: prefer small code over speed

static float rcClamp(float x, float lo, float hi) {
	return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static float rcExp2(float x) {
	return expf(x * 0.69314718f);
}

static float rcLog2(float x) {
	return logf(x) * 1.44269504f;
}

// the FFT delivers its result in bit-reversed order
static int rcBitReverse(int k) {
	int r = 0;
	for (int i = 0; i < RC_N_LOG2; i++) {
		r = (r << 1) | (k & 1);
		k >>= 1;
	}
	return r;
}

fxRoomCal::fxRoomCal(int fxSlot, float* bufIn[], float* bufOut[], int channelMode) : fx(fxSlot, bufIn, bufOut, channelMode) {
	// constructor
	// code of constructor of baseclass is called first. So add here only effect-specific things

	// get the pointers to the sample-buffers
	_bufIn[0] = bufIn[0];
	_bufIn[1] = bufIn[1];
	_bufOut[0] = bufOut[0];
	_bufOut[1] = bufOut[1];

	// set default parameters
	_numPeq = 8;
	_numMics = 1;
	_micsUsed = 1;
	_maxFrequency = 16000.0f;
	_calibrate = false;
	_reset = false;

	// external memory: ~215k words. It is initialized at the beginning of the calibration
#ifdef RC_PC_TEST
	_hostMem = new float[7 * RC_N];
	float* mem = _hostMem;
#else
	float* mem = (float*)(_memoryAddress);
#endif
	_cosTab = mem;
	mem += (RC_N / 2 + 2);
	_noise = mem;
	mem += RC_N;
	_pow = mem;
	mem += RC_N;
	for (int m = 0; m < RC_MAX_MICS; m++) {
		_buf[m] = mem;
		mem += (2 * RC_N);
		_sig[m] = mem;
		mem += RC_POINTS;
		_bg[m] = mem;
		mem += RC_POINTS;
	}
	_db = mem;
	mem += RC_POINTS;
	_weight = mem;
	mem += RC_POINTS;
	_tan2 = mem;
	mem += RC_POINTS;
	_resid = mem;

	_noiseLevel = helperFcn_db2lin(RC_NOISE_LEVEL_DB) * 2147483647.0f;
	_noiseReady = false;
	_noiseGain = 0.0f;
	_eqGain = 0.0f;
	_pos = 0;
	_period = 0;
	_mic = 0;
	setPhase(RC_RUN);

	memset(_states, 0, sizeof(_states));
	memset(_coeffs, 0, sizeof(_coeffs));
	resetPeqs();
	while (_coeffPos < RC_MAX_PEQ) updateCoeffs(); // set all PEQs to neutral
	_startup = false;
}

fxRoomCal::~fxRoomCal() {
    // destructor
#ifdef RC_PC_TEST
	delete[] _hostMem;
#endif
}

// ===========================================================================
// parameters
// ===========================================================================
void fxRoomCal::setParameters(int numPeq, bool calibrate, bool reset, int numMics, float maxFrequency) {
	if (numPeq < 1) numPeq = 1;
	if (numPeq > RC_MAX_PEQ) numPeq = RC_MAX_PEQ;
	if (numPeq != _numPeq) {
		_numPeq = numPeq;
		_coeffPos = 0; // recalculate coefficients to enable/disable PEQs
	}

	_numMics = (numMics >= 2) ? 2 : 1;
	_maxFrequency = rcClamp(maxFrequency, 100.0f, 20000.0f);

	// react only on changes as all parameters are transmitted together
	if (calibrate && !_calibrate) {
		startCalibration();
	}else if (!calibrate && _calibrate) {
		memset(_states, 0, sizeof(_states));
		if ((_phase == RC_DONE) || (_phase == RC_CHECK)) {
			setPhase(RC_RUN);
		}else if ((_phase <= RC_MEASURE) || (_phase == RC_ERROR)) {
			// measurement aborted or failed
			resetPeqs();
			setPhase(RC_RUN);
		}
		// otherwise the measurement is complete: the calculation continues in the
		// background and the PEQs are activated as soon as it is finished
	}
	if (reset && !_reset && !calibrate) {
		// not necessary during calibration as this already starts with cleared PEQs
		resetPeqs();
		setPhase(RC_RUN); // stops a calculation in the background
	}
	_calibrate = calibrate;
	_reset = reset;
}

void fxRoomCal::rxData(float data[], int len) {
	// data received from OMC
	if (len < 3) return;

	setParameters((int)(data[0] + 0.5f), data[1] > 0.5f, data[2] > 0.5f,
		(len > 3) ? (int)(data[3] + 0.5f) : _numMics,
		(len > 4) ? data[4] : _maxFrequency);
}

float fxRoomCal::getPeqFrequency(int i) {
	return rcExp2(_peq[i].lf);
}

float fxRoomCal::getPeqQ(int i) {
	return rcExp2(_peq[i].lq);
}

void fxRoomCal::resetPeqs() {
	for (int i = 0; i < RC_MAX_PEQ; i++) {
		_peq[i].lf = 10.0f; // 1kHz
		_peq[i].gain = 0.0f;
		_peq[i].lq = 0.0f;
	}
	_used = 0;
	_coeffPos = 0;
}

// calculate the coefficients of one PEQ per call
void fxRoomCal::updateCoeffs() {
	float c[5] = {1.0f, 0.0f, 0.0f, 0.0f, 0.0f}; // neutral
	int i = _coeffPos;

	if ((i < _used) && (i < _numPeq)) {
		helperFcn_calcBiquadCoeffs(1, rcExp2(_peq[i].lf), rcExp2(_peq[i].lq), _peq[i].gain, &c[0], dsp.samplerate); // 1 = Peak
	}

	// two sections are interleaved for SIMD
	float* dst = &_coeffs[(i >> 1) * 10 + (i & 1)];
	for (int n = 0; n < 5; n++) {
		dst[2 * n] = c[n];
	}
	_coeffPos++;
}

// start a new phase and reset all working-variables
void fxRoomCal::setPhase(ePhase phase) {
	_phase = phase;
	_i = 0;
	_k = 0;
	_pass = 0;
	_fftHalf = RC_N / 2;
	_fftJ = 0;
	_fftG = 0;
	_accS = 0.0f;
	_accD = 0.0f;
	_accW = 0.0f;
	_sumX = 0.0f;
	_sumY = 0.0f;
	_sumXX = 0.0f;
	_sumXY = 0.0f;
	_areaSum = 0.0f;
	_areaPeak = 0.0f;
	_maxSum = 0.0f;
	_maxPeak = 0.0f;
}

void fxRoomCal::startCalibration() {
	resetPeqs();
	_micsUsed = _numMics;
	_mic = 0;
	_refSum[0] = 0.0f;
	_refSum[1] = 0.0f;
	_valid = 0;
	_seed = 1;
	setPhase(_noiseReady ? RC_CLEAR : RC_PREP_TABLE);
}

float fxRoomCal::gridFrequency(int i) {
	return RC_GRID_F_MIN * rcExp2((float)i * (1.0f / RC_POINTS_PER_OCT));
}

// ===========================================================================
// measurement: sum up even and odd periods separately
// ===========================================================================
void fxRoomCal::measure() {
	const float* in = _bufIn[_mic];
	float* buf = &_buf[_mic][2 * _pos];
	int odd = _period & 1;
	bool clip = false;

	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		float x = in[s] * INT32_TO_FLOAT_NORM;
		if (fabsf(x) > RC_CLIP_LEVEL) clip = true;

		if (_period >= 0) {
			x += buf[2 * s + odd];
			buf[2 * s + odd] = x;
			if (odd) {
				float even = buf[2 * s];
				_sumDiff += (even - x) * (even - x);
				_sumSum += (even + x) * (even + x);
			}
		}
	}

	if (clip) {
		setPhase(RC_ERROR);
		return;
	}

	if (_pos + SAMPLES_IN_BUFFER < RC_N) return;

	// end of a period
	_period++;
	if ((_period > 0) && ((_period & 1) == 0)) {
		bool stable = (_sumDiff < RC_NSR_STOP * _sumSum);
		_sumDiff = 0.0f;
		_sumSum = 0.0f;
		if ((stable && (_period >= RC_MIN_PERIODS)) || (_period >= RC_MAX_PERIODS)) {
			_mic++;
			_period = 0; // the room is still in steady state, so the next microphone can start immediately
			if (_mic >= _micsUsed) {
				_mic = 0;
				setPhase(RC_FFT);
			}
		}
	}
}

// ===========================================================================
// FFT: complex radix-2 decimation-in-frequency, in-place
// ===========================================================================
bool fxRoomCal::fftStep() {
	float* buf = _buf[_mic];
	int budget = RC_FFT_PER_BLOCK;

	while (budget > 0) {
		int half = _fftHalf;
		int t = _fftJ * ((RC_N / 2) / half);
		float wr = _cosTab[t];
		float wi = -_cosTab[(t < RC_N / 4) ? (RC_N / 4 - t) : (t - RC_N / 4)]; // -sin()
		int g = _fftG + _fftJ;

		while ((g < RC_N) && (budget > 0)) {
			float* a = &buf[2 * g];
			float* b = &buf[2 * (g + half)];
			float ar = a[0];
			float ai = a[1];
			float br = b[0];
			float bi = b[1];
			float dr = ar - br;
			float di = ai - bi;
			a[0] = ar + br;
			a[1] = ai + bi;
			b[0] = dr * wr - di * wi;
			b[1] = dr * wi + di * wr;
			g += 2 * half;
			budget--;
		}
		_fftG = g - _fftJ;

		if (g >= RC_N) {
			_fftG = 0;
			_fftJ++;
			if (_fftJ >= half) {
				_fftJ = 0;
				_fftHalf = half >> 1;
				if (_fftHalf == 0) return true;
			}
		}
	}
	return false;
}

// ===========================================================================
// smoothing with a triangular window on the logarithmic frequency-grid
// ===========================================================================
bool fxRoomCal::bandStep() {
	float f = gridFrequency(_i);
	float center = f * (float)RC_N / dsp.samplerate;
	// width: +/- 1/12 octave up to 300Hz, rising to +/- 1/3 octave at 1.2kHz, but at least 2 bins
	float width = center * (rcExp2(rcClamp(f * (1.0f / 3600.0f), 1.0f / 12.0f, 1.0f / 3.0f)) - 1.0f);
	if (width < 2.0f) width = 2.0f;

	int last = (int)(center + width);
	if (last > RC_K_MAX) last = RC_K_MAX;
	if (_k == 0) {
		_k = (int)(center - width) + 1;
		if (_k < RC_K_MIN) _k = RC_K_MIN;
	}

	int end = _k + RC_BINS_PER_BLOCK;
	if (end > last + 1) end = last + 1;
	float invWidth = 1.0f / width;
	for (int k = _k; k < end; k++) {
		float w = 1.0f - fabsf((float)k - center) * invWidth;
		_accW += w;
		w *= (float)k; // the power of the pink noise falls with 1/k
		_accS += w * _pow[2 * k];
		_accD += w * _pow[2 * k + 1];
	}
	_k = end;
	if (_k <= last) return false;

	// point is finished
	float norm = 1.0f / _accW;
	float sig = _accS * norm;
	_sig[_mic][_i] = sig;
	_bg[_mic][_i] = _accD * norm;
	if ((f > 300.0f) && (f < 3000.0f)) {
		_refSum[_mic] += log10f(sig + 1e-30f);
		_refCount++;
	}
	_k = 0;
	_accS = 0.0f;
	_accD = 0.0f;
	_accW = 0.0f;
	_i++;
	if (_i < RC_POINTS) return false;

	// this is used to compensate different sensitivities of the microphones
	_refSum[_mic] = powf(10.0f, -_refSum[_mic] / (float)_refCount);
	return true;
}

// ===========================================================================
// target-curve: linear regression between 200Hz and 10kHz, constant below 200Hz.
// Big deviations are limited, so that resonances have less influence
// ===========================================================================
float fxRoomCal::line(int i) {
	if (i < 42) i = 42; // 200Hz
	return _lineA + _lineB * ((float)(i - RC_POINTS / 2) * (1.0f / RC_POINTS_PER_OCT));
}

bool fxRoomCal::lineStep() {
	int end = _i + RC_ITEMS_PER_BLOCK;
	if (end > RC_POINTS) end = RC_POINTS;
	float limit = (_pass < 2) ? 6.0f : 2.0f; // coarse search first
	for (; _i < end; _i++) {
		// 200Hz = point 42, 10kHz = point 114
		if ((_i < 42) || (_i > 114) || (_weight[_i] == 0.0f)) continue;
		float x = (float)(_i - RC_POINTS / 2) * (1.0f / RC_POINTS_PER_OCT);
		float y = line(_i);
		y += rcClamp(_db[_i] - y, -limit, limit);
		_accW += 1.0f;
		_sumX += x;
		_sumY += y;
		_sumXX += x * x;
		_sumXY += x * y;
	}
	if (_i < RC_POINTS) return false;

	float n = (_accW > 1.0f) ? _accW : 1.0f;
	float den = n * _sumXX - _sumX * _sumX;
	float slope = (den > 1.0f) ? ((n * _sumXY - _sumX * _sumY) / den) : 0.0f;
	_lineB = rcClamp(slope, -2.0f, 0.0f); // accept a falling response up to 2dB per octave
	_lineA = (_sumY - _lineB * _sumX) / n;

	int pass = _pass + 1;
	setPhase(RC_LINE); // clear sums
	_pass = pass;
	if (_pass < 8) return false;

	// find lower and upper limit of the loudspeakers. Outside we must not correct anything.
	// Search from the outside, as there can be deep cancellations in between
	_idxLow = 0;
	while ((_idxLow < RC_POINTS / 2) && (_db[_idxLow] < line(_idxLow) - RC_LIMIT_DB)) _idxLow++;
	_idxHigh = RC_POINTS - 1;
	while ((_idxHigh > RC_POINTS / 2) && (_db[_idxHigh] < line(_idxHigh) - RC_LIMIT_DB)) _idxHigh--;
	int idxMax = (int)(rcLog2(_maxFrequency * (1.0f / RC_GRID_F_MIN)) * RC_POINTS_PER_OCT);
	if (_idxHigh > idxMax) _idxHigh = idxMax;
	return true;
}

// ===========================================================================
// PEQ-optimization
// ===========================================================================

// find the range with the biggest error and place a new PEQ in its center
// returns true, if no further PEQ is necessary or available
bool fxRoomCal::findStep() {
	if (_used >= _numPeq) return true;

	int end = _i + RC_ITEMS_PER_BLOCK;
	if (end > RC_POINTS) end = RC_POINTS;
	for (; _i < end; _i++) {
		float w = _weight[_i];
		float r = (w >= RC_WEIGHT_BOOST) ? _resid[_i] : 0.0f;
		if (r < 0.0f) w = 1.0f; // too loud
		if (r * _areaPeak <= 0.0f) {
			// sign has changed -> new range starts here
			_areaSum = 0.0f;
			_areaPeak = 0.0f;
		}
		_areaSum += w * r * r;
		if (fabsf(r) > fabsf(_areaPeak)) {
			_areaPeak = r;
			_areaPos = _i;
		}
		if ((_areaSum > _maxSum) && (fabsf(_areaPeak) > RC_MIN_ERROR_DB)) {
			_maxSum = _areaSum;
			_maxPeak = _areaPeak;
			_maxPos = _areaPos;
		}
	}
	if (_i < RC_POINTS) return false;

	if (_maxPeak == 0.0f) return true; // remaining error is small enough

	// width at half gain
	float half = 0.5f * _maxPeak * _maxPeak;
	int lo = _maxPos;
	int hi = _maxPos;
	while ((lo > 0) && (_resid[lo] * _maxPeak > half)) lo--;
	while ((hi < RC_POINTS - 1) && (_resid[hi] * _maxPeak > half)) hi++;
	float bw = rcExp2((float)(hi - lo) * (1.0f / RC_POINTS_PER_OCT));

	sPeq* p = &_peq[_used];
	p->lf = rcLog2(RC_GRID_F_MIN) + (float)_maxPos * (1.0f / RC_POINTS_PER_OCT);
	p->gain = _maxPeak;
	p->lq = rcLog2(sqrtf(bw) / (bw - 1.0f));
	prepareTrial(p);
	*p = _trial; // with limits

	// subtract the new PEQ from the error and optimize all PEQs once
	_used++;
	startRefine(true, _used - 1, EVAL_APPLY);
	return false;
}

// limit the parameters and prepare the calculation of the frequency-response
void fxRoomCal::prepareTrial(const sPeq* p) {
	float base = rcLog2(RC_GRID_F_MIN);
	_trial.lf = rcClamp(p->lf, base + (float)_idxLow * (1.0f / RC_POINTS_PER_OCT), base + (float)_idxHigh * (1.0f / RC_POINTS_PER_OCT));
	_trial.gain = rcClamp(p->gain, RC_GAIN_MIN_DB, RC_GAIN_MAX_DB);

	float f = rcExp2(_trial.lf);
	float qMax = rcClamp(3000.0f / f, RC_Q_MAX_HF, RC_Q_MAX);
	float q = rcClamp(rcExp2(p->lq), RC_Q_MIN, qMax);
	_trial.lq = rcLog2(q);

	float k = tanf(M_PI * f / dsp.samplerate);
	_invK2 = 1.0f / (k * k);
	_invQ2 = 1.0f / (q * q);
	_v2 = powf(10.0f, fabsf(_trial.gain) * 0.1f);
	_sign = (_trial.gain < 0.0f) ? -4.3429448f : 4.3429448f; // 10 / ln(10)
}

// Calculate the response of _trial for some points of the grid. This is the exact response of the
// coefficients of helperFcn_calcBiquadCoeffs(), but without rounding-problems at low frequencies
bool fxRoomCal::evalStep() {
	int end = _i + RC_ITEMS_PER_BLOCK;
	if (end > RC_POINTS) end = RC_POINTS;
	for (; _i < end; _i++) {
		float u = _tan2[_i] * _invK2;
		float a = (1.0f - u) * (1.0f - u);
		float b = u * _invQ2;
		float h = _sign * logf((a + _v2 * b) / (a + b));
		float r = _resid[_i];
		if (_eval == EVAL_COST) {
			float w = _weight[_i];
			if ((r < h) && (w >= RC_WEIGHT_BOOST)) w = 1.0f; // too loud: a boost must not create new peaks
			_cost += w * (r - h) * (r - h);
		}else{
			_resid[_i] = (_eval == EVAL_APPLY) ? (r - h) : (r + h);
		}
	}
	if (_i < RC_POINTS) return false;
	_i = 0;
	return true;
}

void fxRoomCal::startRefine(bool single, int cur, eEval eval) {
	setPhase(RC_REFINE);
	_single = single;
	_cur = cur;
	_eval = eval;
	_sweep = 0;
	_step = 1.0f;
	_lastCost = 1e30f;
	prepareTrial(&_peq[_cur]);
}

// prepare next variation: 0 = unchanged, 1/2 = frequency, 3/4 = gain, 5/6 = Q
void fxRoomCal::nextTrial() {
	sPeq p = _peq[_cur];
	float d = (_try & 1) ? _step : -_step;
	if (_try >= 5) {
		p.lq += 0.5f * d;
	}else if (_try >= 3) {
		p.gain += 1.5f * d;
	}else if (_try >= 1) {
		p.lf += 0.15f * d;
	}
	prepareTrial(&p);
	_cost = 0.05f * _trial.gain * _trial.gain; // prevents PEQs from working against each other
}

// returns true if all PEQs have been optimized
bool fxRoomCal::refineStep() {
	if (!evalStep()) return false;

	if (_eval == EVAL_REMOVE) {
		// PEQ is removed from the error -> test variations of it
		_eval = EVAL_COST;
		_try = 0;
		nextTrial();
		return false;
	}

	if (_eval == EVAL_COST) {
		if ((_try == 0) || (_cost < _bestCost)) {
			_bestCost = _cost;
			_peq[_cur] = _trial;
			if (_try & 1) _try++; // positive direction was successful -> skip the negative direction
		}
		_try++;
		if (_try <= 6) {
			nextTrial();
		}else{
			prepareTrial(&_peq[_cur]);
			_eval = EVAL_APPLY;
		}
		return false;
	}

	// PEQ is applied again -> continue with next PEQ
	_cur++;
	if (_single && (_sweep == 0)) {
		_cur = 0; // only the new PEQ has been applied up to now -> start the sweep
		_sweep = 1;
	}else if (_cur >= _used) {
		// all PEQs are optimized
		if (_single) return true;
		_cur = 0;
		_sweep++;
		if (_bestCost > 0.99f * _lastCost) {
			_step *= 0.5f; // nearly no improvement -> use smaller steps
		}
		_lastCost = _bestCost;
		if ((_step < 0.05f) || (_sweep > 40)) return true;
	}
	prepareTrial(&_peq[_cur]);
	_eval = EVAL_REMOVE;
	return false;
}

// ===========================================================================
// background-calculations: a small piece of work in every block
// ===========================================================================
void fxRoomCal::background() {
	int end = _i + RC_ITEMS_PER_BLOCK;

	switch (_phase) {
		case RC_PREP_TABLE:
			for (; _i < end; _i++) {
				_cosTab[_i] = cosf((float)_i * (2.0f * M_PI / (float)RC_N));
			}
			if (_i >= RC_N / 2) {
				_cosTab[RC_N / 2] = -1.0f;
				setPhase(RC_PREP_NOISE);
			}
			break;

		case RC_PREP_NOISE:
			// pink spectrum with random phases
			for (; _i < end; _i++) {
				float re = 0.0f;
				float im = 0.0f;
				if ((_i >= RC_K_MIN) && (_i <= RC_K_MAX)) {
					_seed = _seed * 1664525u + 1013904223u;
					int t = (_seed >> 8) & (RC_N / 2 - 1);
					float amp = 1.0f / sqrtf((float)_i);
					if (_seed & 0x80000000u) amp = -amp;
					re = amp * _cosTab[t];
					im = amp * _cosTab[(t < RC_N / 4) ? (RC_N / 4 - t) : (t - RC_N / 4)];
				}
				_buf[0][2 * _i] = re;
				_buf[0][2 * _i + 1] = im;
			}
			if (_i >= RC_N) setPhase(RC_PREP_FFT);
			break;

		case RC_PREP_FFT:
			if (fftStep()) {
				setPhase(RC_PREP_COPY);
				// RMS = sqrt(sum(1/k) / 2) -> scale to RMS = 1.0
				_accW = sqrtf(2.0f / logf(((float)RC_K_MAX + 0.5f) / ((float)RC_K_MIN - 0.5f)));
			}
			break;

		case RC_PREP_COPY:
			for (; _i < end; _i++) {
				_noise[_i] = _buf[0][2 * rcBitReverse(_i)] * _accW;
			}
			if (_i >= RC_N) {
				_noiseReady = true;
				setPhase(RC_CLEAR);
			}
			break;

		case RC_CLEAR:
			memset(&_buf[0][_i], 0, 256 * sizeof(float));
			memset(&_buf[1][_i], 0, 256 * sizeof(float));
			_i += 256;
			if (_i >= 2 * RC_N) {
				_pos = 0;
				_period = -RC_SETTLE_PERIODS;
				_sumDiff = 0.0f;
				_sumSum = 0.0f;
				setPhase(RC_MEASURE);
			}
			break;

		case RC_FFT:
			if (fftStep()) setPhase(RC_POWER);
			break;

		case RC_POWER:
			// separate the spectra A and B of even and odd periods: Z = A + jB
			// signal = |A + B|^2, background-noise = |A - B|^2
			end = _i + (RC_ITEMS_PER_BLOCK / 2);
			for (; _i < end; _i++) {
				const float* z1 = &_buf[_mic][2 * rcBitReverse(_i)];
				const float* z2 = &_buf[_mic][2 * rcBitReverse((RC_N - _i) & (RC_N - 1))];
				float ar = z1[0] + z2[0];
				float ai = z1[1] - z2[1];
				float br = z1[1] + z2[1];
				float bi = z2[0] - z1[0];
				_pow[2 * _i] = (ar + br) * (ar + br) + (ai + bi) * (ai + bi);
				_pow[2 * _i + 1] = (ar - br) * (ar - br) + (ai - bi) * (ai - bi);
			}
			if (_i >= RC_N / 2) {
				_refCount = 0;
				setPhase(RC_BANDS);
			}
			break;

		case RC_BANDS:
			if (bandStep()) {
				_mic++;
				setPhase((_mic < _micsUsed) ? RC_FFT : RC_COMBINE);
			}
			break;

		case RC_COMBINE:
			for (; _i < end; _i++) {
				float sig = 0.0f;
				float bg = 0.0f;
				for (int m = 0; m < _micsUsed; m++) {
					sig += _sig[m][_i] * _refSum[m];
					bg += _bg[m][_i] * _refSum[m];
				}
				_weight[_i] = 0.0f;
				_db[_i] = -100.0f;
				if (sig > 10.0f * bg) { // signal has to be 10dB above background-noise
					_weight[_i] = 1.0f;
					_db[_i] = 10.0f * log10f((sig - bg) / (float)_micsUsed);
					_valid++;
				}
				float t = tanf(M_PI * gridFrequency(_i) / dsp.samplerate);
				_tan2[_i] = t * t;
			}
			if (_i >= RC_POINTS) {
				_lineA = 0.0f;
				_lineB = 0.0f;
				setPhase((_valid < RC_POINTS / 2) ? RC_ERROR : RC_LINE);
			}
			break;

		case RC_LINE:
			if (lineStep()) setPhase(RC_DESIRED);
			break;

		case RC_DESIRED:
			for (; _i < end; _i++) {
				float d = 0.0f;
				float w = RC_WEIGHT_IGNORE;
				if ((_i >= _idxLow) && (_i <= _idxHigh) && (_weight[_i] > 0.0f)) {
					d = line(_i) - _db[_i];
					if (d > RC_CANCELLATION_DB) {
						d = 0.0f; // deep cancellation: do not try to fill it
					}else if (d > 0.0f) {
						w = RC_WEIGHT_BOOST;
						// do not fill narrow cancellations: use average of neighbours if it is smaller
						float sum = 0.0f;
						for (int n = -3; n <= 3; n++) {
							int j = _i + n;
							if (j < 0) j = 0;
							if (j > RC_POINTS - 1) j = RC_POINTS - 1;
							sum += rcClamp(line(j) - _db[j], RC_GAIN_MIN_DB, 12.0f);
						}
						sum *= (1.0f / 7.0f);
						if (gridFrequency(_i) < RC_BOOST_F_MIN) sum = 0.0f;
						if (sum < d) d = sum;
						d = rcClamp(d, 0.0f, RC_GAIN_MAX_DB);
					}else{
						w = 1.0f;
						if (d < RC_GAIN_MIN_DB) d = RC_GAIN_MIN_DB;
					}
				}
				_weight[_i] = w;
				_resid[_i] = d;
			}
			if (_i >= RC_POINTS) setPhase(RC_FIND);
			break;

		case RC_FIND:
			if (findStep()) {
				// all necessary PEQs are placed -> final optimization of all PEQs
				if (_used > 0) {
					startRefine(false, 0, EVAL_REMOVE);
				}else{
					_coeffPos = 0;
					setPhase(RC_COEFFS);
				}
			}
			break;

		case RC_REFINE:
			if (refineStep()) {
				if (_single) {
					setPhase(RC_FIND);
				}else{
					_coeffPos = 0;
					setPhase(RC_COEFFS);
				}
			}
			break;

		case RC_COEFFS:
			// background() is called again after all coefficients have been calculated
			setPhase(_calibrate ? ((RC_CHECK_SECONDS > 0) ? RC_CHECK : RC_DONE) : RC_RUN);
			break;

		default:
			break;
	}
}

// ===========================================================================
// main audio-function (every SAMPLES_IN_BUFFER samples)
// ===========================================================================
#pragma optimize_for_speed

// process all PEQs in groups of 4, as peqCoeffs[] has space for 4 sections. Unused PEQs are neutral
void fxRoomCal::applyPeqs() {
	for (int i = 0; i < _numPeq; i += 4) {
		memcpy(&peqCoeffs[0], &_coeffs[5 * i], 20 * sizeof(float));
		biquad_trans(_bufOut[0], &peqCoeffs[0], &_states[0][2 * i], SAMPLES_IN_BUFFER, 4);
		biquad_trans(_bufOut[1], &peqCoeffs[0], &_states[1][2 * i], SAMPLES_IN_BUFFER, 4);
	}
}

void fxRoomCal::process() {
	// Step 1: record microphone (before writing to _bufOut as it may point to the same memory)
	bool playNoise = (_phase == RC_MEASURE);
	if (playNoise) measure();

	// listening-test: the noise fades out for a short moment before the PEQs are switched on
	bool checkPeqs = false;
	if (_phase == RC_CHECK) {
		const int length = RC_CHECK_SECONDS * SAMPLERATE_MAX;
		const int pause = SAMPLERATE_MAX / 10;
		if ((_i == 0) || (_i == length)) memset(_states, 0, sizeof(_states));
		checkPeqs = (_i >= length);
		playNoise = ((checkPeqs ? (_i - length) : _i) < length - pause);
		_i += SAMPLES_IN_BUFFER;
		if (_i >= 2 * length) setPhase(RC_DONE);
	}

	// Step 2: normal operation
	if (!_calibrate || (_eqGain > 0.0f)) {
		for (int ch = 0; ch < 2; ch++) {
			if (_bufOut[ch] != _bufIn[ch]) {
				memcpy(_bufOut[ch], _bufIn[ch], SAMPLES_IN_BUFFER * sizeof(float));
			}
		}
		applyPeqs();

		// fade in/out
		float target = _calibrate ? 0.0f : 1.0f;
		if (_eqGain != target) {
			_eqGain = rcClamp(_eqGain + ((target > 0.5f) ? RC_FADE_STEP : -RC_FADE_STEP), 0.0f, 1.0f);
			for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
				_bufOut[0][s] *= _eqGain;
				_bufOut[1][s] *= _eqGain;
			}
		}
	}else{
		memset(_bufOut[0], 0, SAMPLES_IN_BUFFER * sizeof(float));
		memset(_bufOut[1], 0, SAMPLES_IN_BUFFER * sizeof(float));
	}

	// Step 3: noise-generator. The right channel is shifted by half a period
	if (playNoise || (_noiseGain > 0.0f)) {
		_noiseGain = rcClamp(_noiseGain + (playNoise ? RC_FADE_STEP : -RC_FADE_STEP), 0.0f, 1.0f);
		float gain = _noiseGain * _noiseLevel;
		const float* noiseL = &_noise[_pos];
		const float* noiseR = &_noise[_pos ^ (RC_N / 2)];
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			_bufOut[0][s] += noiseL[s] * gain;
			_bufOut[1][s] += noiseR[s] * gain;
		}
		_pos = (_pos + SAMPLES_IN_BUFFER) & (RC_N - 1);
	}
	if (checkPeqs) applyPeqs();

	// Step 4: calculations in the background
	if (_coeffPos < RC_MAX_PEQ) {
		updateCoeffs();
	}else if (_phase != RC_RUN) {
		background();
	}
}

#endif
