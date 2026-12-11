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

  This file implements a stereo overdrive. Parts of this software are
  leaned on the overdrive-implementation of Philip Salmony:
  https://github.com/pms67/IFX-Guitar-DSP. Thank You!

  Signal-flow (per channel):

    in --+--> "tight"-drive --> input-LPF --> +bias --> soft-knee-clipper --> tone-LPF --> DC-blocker --> level --+--> mix --> out
         |    x + (G-1)*HPF(x)                           (ADAA, anti-aliased)   (12dB/oct)                         |
         +------------------------------------------------------- dry --------------------------------------------+

  - "tight"-drive (like a Tube Screamer): only the frequencies above hpfInputFreq get the full
    pre-gain, the bass passes the clipper nearly unity. This prevents the muddy "farting" of a
    plain pre-gain while keeping the low end in the signal.
  - soft-knee-clipper: linear up to 1-w, quadratic knee, saturation at 1+w (C1-continuous).
    The knee-width w follows Q (k = 1-Q, w = 1/k) like the knee of the former pow()-curve.
    No pow() per sample anymore.
  - ADAA (1st-order antiderivative anti-aliasing): the clipper is evaluated as
    (F(x[n]) - F(x[n-1])) / (x[n] - x[n-1]) with F = antiderivative of the curve. This
    suppresses the aliasing of the harmonics above fs/2 that make a digital clipper sound harsh,
    without the cost of oversampling.
  - all gains (pre-gain, bias, level, mix) are ramped over the block -> no zipper-noise
*/

#include "fxOverdrive.h"

#if FX_USE_OVERDRIVE == 1

#pragma file_attr("prefersMem=internal") // let the linker know, that all variables should be placed into the internal ram

#define FX_OD_DCBLOCK_COEF		0.999f		// DC-blocker after the clipper (approx. 7.6Hz @ 48kHz)
#define FX_OD_ADAA_EPS			1.0e-3f		// below this input-step the ADAA uses the curve itself (prevents 0/0)
#define FX_OD_KNEE_MIN			0.05f		// smallest knee-width (Q -> -inf, nearly hard-clip)

fxOverdrive::fxOverdrive(int fxSlot, float* bufIn[], float* bufOut[], int channelMode) : fx(fxSlot, bufIn, bufOut, channelMode) {
	// constructor
	// code of constructor of baseclass is called first. So add here only effect-specific things

	// get the pointers to the sample-buffers
	_bufIn[0] = bufIn[0];
	_bufIn[1] = bufIn[1];
	_bufOut[0] = bufOut[0];
	_bufOut[1] = bufOut[1];

	// clear all filter-states. Memory from "new" is NOT zeroed and garbage in the
	// states of an IIR-filter leads to noise, NaN or a stuck DC-offset
	for (int i_ch = 0; i_ch < 2; i_ch++) {
		_hpfInputStateIn[i_ch] = 0.0f;
		_hpfInputStateOut[i_ch] = 0.0f;
		_lpfInputState[i_ch] = 0.0f;
		_lpfOutputState1[i_ch] = 0.0f;
		_lpfOutputState2[i_ch] = 0.0f;
		_hpfOutputStateIn[i_ch] = 0.0f;
		_hpfOutputStateOut[i_ch] = 0.0f;
		_adaaX1[i_ch] = 0.0f;
		_adaaF1[i_ch] = 0.0f;
	}

	// set default effect parameters (calculated only once here)
	//            preGain  Q      bias  tight    inLPF     tone     level  mix
	setParameters(10.0f, -0.2f,  0.2f,  300.0f, 10000.0f, 6000.0f, -6.0f, 1.0f);

	// start without ramps
	_preGainApplied = _preGain;
	_biasApplied = _bias;
	_levelApplied = _level;
	_mixApplied = _mix;

	_startup = false;
}

fxOverdrive::~fxOverdrive() {
	// destructor
}

// precalculates the soft-knee-curve from Q (same direction as before: smaller Q = harder knee)
void fxOverdrive::setShape(float Q) {
	float k = 1.0f - Q;
	float w = (k > 1.0f) ? (1.0f / k) : 1.0f;		// Q >= 0 -> softest curve
	if (w < FX_OD_KNEE_MIN) w = FX_OD_KNEE_MIN;

	_kneeA = 1.0f - w;
	_kneeB = 1.0f + w;
	_kneeInv4w = 0.25f / w;
	_kneeInv12w = (1.0f / 12.0f) / w;
	_kneeFB = (0.5f * _kneeB * _kneeB) - ((2.0f / 3.0f) * w * w);
}

// the clipper-curve (odd function)
//   |x| <= 1-w        : y = x
//   1-w < |x| < 1+w   : y = x - (x - (1-w))^2 / (4w)
//   |x| >= 1+w        : y = 1
inline float fxOverdrive::shape(float x) {
	float ax = fabsf(x);
	float y;
	if (ax <= _kneeA) {
		y = ax;
	}else if (ax < _kneeB) {
		float d = ax - _kneeA;
		y = ax - (d * d * _kneeInv4w);
	}else{
		y = 1.0f;
	}
	return (x < 0.0f) ? -y : y;
}

// antiderivative of shape() (even function)
inline float fxOverdrive::shapeAntiderivative(float x) {
	float ax = fabsf(x);
	if (ax <= _kneeA) {
		return 0.5f * ax * ax;
	}else if (ax < _kneeB) {
		float d = ax - _kneeA;
		return (0.5f * ax * ax) - (d * d * d * _kneeInv12w);
	}else{
		return _kneeFB + (ax - _kneeB);
	}
}

// human-friendly parameter-settings, but more expensive for the DSP
void fxOverdrive::setParameters(float preGain, float Q, float bias, float hpfInputFreq, float lpfInputFreq, float lpfOutputFreq, float level, float mix) {
	float fs = _sampleRate;
	if (fs <= 0.0f) fs = 48000.0f; // safety, if the baseclass did not set the samplerate yet

	_preGain = (preGain < 1.0f) ? 1.0f : preGain;
	_bias = bias;
	_level = helperFcn_db2lin(level);
	_mix = (mix < 0.0f) ? 0.0f : ((mix > 1.0f) ? 1.0f : mix);
	setShape(Q);

	_hpfInputCoef = 1.0f / (1.0f + 2.0f * M_PI * hpfInputFreq / fs); // 1.0f / (1.0f + 2.0f * M_PI * f_c * (1.0f/f_s))
	_lpfInputCoef = (2.0f * M_PI * lpfInputFreq) / (fs + 2.0f * M_PI * lpfInputFreq); // (2.0f * M_PI * f_c) / (f_s + 2.0f * M_PI * f_c)
	_lpfOutputCoef = (2.0f * M_PI * lpfOutputFreq) / (fs + 2.0f * M_PI * lpfOutputFreq);
}

void fxOverdrive::rxData(float data[], int len) {
	// data received from x32ctrl
	// len = 6: preGain [lin], Q, bias, hpfInputCoef, lpfInputCoef, lpfOutputCoef (same protocol as before)
	// len = 8: additionally level [lin] and mix [0..1]
	if ((len != 6) && (len != 8)) return;

	_preGain = (data[0] < 1.0f) ? 1.0f : data[0];
	setShape(data[1]);
	_bias = data[2];
	_hpfInputCoef = data[3];
	_lpfInputCoef = data[4];
	_lpfOutputCoef = data[5];

	if (len == 8) {
		_level = data[6];
		_mix = (data[7] < 0.0f) ? 0.0f : ((data[7] > 1.0f) ? 1.0f : data[7]);
	}
}

void fxOverdrive::process() {
	// this function is called every "SAMPLES_IN_BUFFER"-samples

	// linear ramps from the values of the last block to the new targets
	const float invN = 1.0f / (float)SAMPLES_IN_BUFFER;
	float gainStep = (_preGain - _preGainApplied) * invN;
	float biasStep = (_bias - _biasApplied) * invN;
	float levelStep = (_level - _levelApplied) * invN;
	float mixStep = (_mix - _mixApplied) * invN;

	float cHpIn = _hpfInputCoef;
	float cLpIn = _lpfInputCoef;
	float cLpOut = _lpfOutputCoef;
	float kneeB = _kneeB;

	for (int i_ch = 0; i_ch < 2; i_ch++) {
		float* in = _bufIn[i_ch];
		float* out = _bufOut[i_ch];

		// load states into registers
		float hpX = _hpfInputStateIn[i_ch];
		float hpY = _hpfInputStateOut[i_ch];
		float lpIn = _lpfInputState[i_ch];
		float lp1 = _lpfOutputState1[i_ch];
		float lp2 = _lpfOutputState2[i_ch];
		float dcX = _hpfOutputStateIn[i_ch];
		float dcY = _hpfOutputStateOut[i_ch];
		float x1 = _adaaX1[i_ch];
		float F1 = shapeAntiderivative(x1); // recalculated every block: Q may have changed

		float gain = _preGainApplied;
		float bias = _biasApplied;
		float level = _levelApplied;
		float mix = _mixApplied;

		#pragma loop_count(SAMPLES_IN_BUFFER)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			gain += gainStep;
			bias += biasStep;
			level += levelStep;
			mix += mixStep;

			float dry = in[s] * INT32_TO_FLOAT_NORM;

			// "tight"-drive: x + (G-1) * HPF(x)
			// highpass: output = coeff * (zoutput + input - zinput)
			float hp = cHpIn * (hpY + dry - hpX);
			hpX = dry;
			hpY = hp;
			float x = dry + ((gain - 1.0f) * hp);

			// input lowpass (removes fizz before the clipper and reduces aliasing)
			lpIn += cLpIn * (x - lpIn);
			x = lpIn + bias; // asymmetrical bias -> even harmonics

			// soft-knee-clipper with 1st-order antiderivative anti-aliasing
			float y;
			float F = shapeAntiderivative(x);
			float dx = x - x1;
			if ((x >= kneeB) && (x1 >= kneeB)) {
				y = 1.0f;									// both in positive saturation
			}else if ((x <= -kneeB) && (x1 <= -kneeB)) {
				y = -1.0f;									// both in negative saturation
			}else if (fabsf(dx) > FX_OD_ADAA_EPS) {
				y = (F - F1) / dx;
			}else{
				y = shape(0.5f * (x + x1));					// ill-conditioned: use the curve itself
			}
			x1 = x;
			F1 = F;

			// tone: 2x 1-pole lowpass (12dB/oct) removes the harsh harmonics
			lp1 += cLpOut * (y - lp1);
			lp2 += cLpOut * (lp1 - lp2);

			// DC-blocker removes the offset from the bias
			float wet = FX_OD_DCBLOCK_COEF * (dcY + lp2 - dcX);
			dcX = lp2;
			dcY = wet;

			// level and dry/wet-mix
			float o = dry + (mix * ((wet * level) - dry));

			// limit output to +/-1.0f
			out[s] = fclipf(o, 1.0f) * 2147483647.0f;
		}

		// store states
		_hpfInputStateIn[i_ch] = hpX;
		_hpfInputStateOut[i_ch] = hpY;
		_lpfInputState[i_ch] = lpIn;
		_lpfOutputState1[i_ch] = lp1;
		_lpfOutputState2[i_ch] = lp2;
		_hpfOutputStateIn[i_ch] = dcX;
		_hpfOutputStateOut[i_ch] = dcY;
		_adaaX1[i_ch] = x1;
	}

	_preGainApplied = _preGain;
	_biasApplied = _bias;
	_levelApplied = _level;
	_mixApplied = _mix;
}

#endif
