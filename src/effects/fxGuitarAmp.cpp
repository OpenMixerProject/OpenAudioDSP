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

  This file implements a dual/stereo guitar-amp with cabinet-simulation. The controls
  follow the Guitar Amp of the X32 (which is modeled after the SansAmp principle):
  PREAMP, BUZZ, PUNCH, CRUNCH, DRIVE, LEVEL, LOW, HIGH + EVEN/ODD of the power-amp + CABINET

  Signal-flow (per channel):

          PREAMP                      +-- LP 250Hz  -- *BUZZ   -- clip --+
    in -- *gain -- HP 80Hz -- tube -- +-- BP 900Hz  -- *PUNCH  -- clip --+-- *0.5 -- *DRIVE -- +EVEN -- clip(ODD) -- DC-block --+
                              (clip,  +-- HP 2.5kHz -- *CRUNCH -- clip --+                      (power-amp)                     |
                              DC-block)                                                                                         |
    out <-- limit <-- *LEVEL <-- [CABINET: 5 biquads] <-- HIGH-shelf 3.2kHz <-- LOW-shelf 120Hz <-------------------------------+

  - every clipper is the soft-knee-curve of fxOverdrive (linear, quadratic knee, saturation) with
    1st-order antiderivative anti-aliasing (ADAA) -> no pow()/exp() per sample, low aliasing
  - EVEN = DC-bias in front of the power-amp (asymmetry -> even harmonics, "tube")
  - ODD  = knee-width of the power-amp (hard knee -> more odd harmonics, "transistor")
  - the bass gets less distortion than the mids (separate band-clippers) -> no mud
  - all gains are ramped over the block -> no zipper-noise
  - dual: every channel has its own parameter-set. Stereo: x32ctrl sends channel = 2 (both)

  Parameters from x32ctrl (i.MX25) -> rxData(), data[0] = message-type, data[1] = channel (0, 1, 2 = both):

    FX_GA_MSG_GAINS (len 11):
      data[2]  preGain  = db2lin(3.6 * PREAMP - 6)                    PREAMP 0..10 -> -6..+30dB
      data[3]  buzz     = db2lin(2.4 * BUZZ   - 12)                   BUZZ   0..10 -> -12..+12dB
      data[4]  punch    = db2lin(2.4 * PUNCH  - 12)
      data[5]  crunch   = db2lin(2.4 * CRUNCH - 12)
      data[6]  drive    = db2lin(2.4 * DRIVE  - 6)                    DRIVE  0..10 -> -6..+18dB
      data[7]  level    = (LEVEL <= 0) ? 0 : db2lin(4 * (LEVEL - 5))   LEVEL 0..10 -> off, -16..+20dB (5 = 0dB)
      data[8]  bias     = 0.04 * EVEN                                 EVEN   0..10 -> 0..0.4
      data[9]  knee     = 1 - 0.09 * ODD                              ODD    0..10 -> 1.0 (soft) .. 0.1 (hard)
      data[10] cabinet  = 0 or 1

    FX_GA_MSG_PREAMP_COEFFS (len 22), each biquad: 5 coefficients of helperFcn_calcBiquadCoeffs():
      data[2..6]   helperFcn_calcBiquadCoeffs(7,   80.0f, 0.7071f, 0.0f, c, fs)  input-highpass
      data[7..11]  helperFcn_calcBiquadCoeffs(6,  250.0f, 0.7071f, 0.0f, c, fs)  BUZZ-lowpass
      data[12..16] helperFcn_calcBiquadCoeffs(4,  900.0f, 0.7f,    0.0f, c, fs)  PUNCH-bandpass
      data[17..21] helperFcn_calcBiquadCoeffs(7, 2500.0f, 0.7071f, 0.0f, c, fs)  CRUNCH-highpass

    FX_GA_MSG_EQ_COEFFS (len 12):
      data[2..6]   helperFcn_calcBiquadCoeffs(2,  120.0f, 0.7071f, 2.4f * (LOW  - 5), c, fs)  LOW 0..10  -> -12..+12dB
      data[7..11]  helperFcn_calcBiquadCoeffs(3, 3200.0f, 0.7071f, 2.4f * (HIGH - 5), c, fs)  HIGH 0..10 -> -12..+12dB

    FX_GA_MSG_CAB_COEFFS (len 27), 4x12"-like closed-back cabinet:
      data[2..6]   helperFcn_calcBiquadCoeffs(7,   85.0f, 1.4f,    0.0f, c, fs)  low-resonance (highpass with bump)
      data[7..11]  helperFcn_calcBiquadCoeffs(1,  400.0f, 1.2f,   -4.0f, c, fs)  "boxy"-dip
      data[12..16] helperFcn_calcBiquadCoeffs(1, 2000.0f, 1.6f,    4.0f, c, fs)  speaker-presence
      data[17..21] helperFcn_calcBiquadCoeffs(6, 4200.0f, 1.0f,    0.0f, c, fs)  cone-breakup / roll-off
      data[22..26] helperFcn_calcBiquadCoeffs(6, 5600.0f, 0.6f,    0.0f, c, fs)  -> together 24dB/oct

  The same calculation is in setParameters() (compiled only with FX_GUITARAMP_SET_PARAMETERS = 1).
  The default-tables below were generated with exactly this code at 48kHz.
*/

#include "fxGuitarAmp.h"

#if FX_USE_GUITARAMP == 1

#pragma file_attr("prefersMem=internal") // let the linker know, that all variables should be placed into the internal ram
#pragma optimize_for_space // everything except process() runs only at startup or on parameter-changes

#define FX_GA_PRE_BIAS			0.1f		// small asymmetry of the preamp-tube
#define FX_GA_PRE_KNEE			1.0f		// softest curve for the preamp-tube
#define FX_GA_BAND_KNEE			0.7f		// curve of the BUZZ/PUNCH/CRUNCH-clippers
#define FX_GA_BAND_SUM			0.5f		// scaling of the sum of the three bands
#define FX_GA_DCBLOCK_COEF		0.999f		// DC-blocker (approx. 7.6Hz @ 48kHz)
#define FX_GA_ADAA_EPS			1.0e-3f		// below this input-step the ADAA uses the curve itself (prevents 0/0)
#define FX_GA_KNEE_MIN			0.05f

// default-parameters @ 48kHz, generated with setParameters(2, 5, 5, 5, 5, 4, 5, 5, 5, 3, 5, true):
// PREAMP 5, BUZZ 5, PUNCH 5, CRUNCH 5, DRIVE 4, LEVEL 5, LOW 5, HIGH 5, EVEN 3, ODD 5, CABINET on
static const float fxGaDefaultGains[FX_GA_LEN_GAINS] = {
	FX_GA_MSG_GAINS, 2,
	3.98107195f, 1.0f, 1.0f, 1.0f, 1.51356137f, 1.0f, 0.119999997f, 0.549999952f, 1.0f
};
static const float fxGaDefaultPreamp[FX_GA_LEN_PREAMP_COEFFS] = {
	FX_GA_MSG_PREAMP_COEFFS, 2,
	0.992622495f, -1.98524499f, 0.992622495f, 1.98519051f, -0.985299408f,
	0.000261652662f, 0.000523305323f, 0.000261652662f, 1.95372748f, -0.954774201f,
	0.0774527267f, 0.0f, -0.0774527267f, 1.83230531f, -0.845094562f,
	0.79317981f, -1.58635962f, 0.79317981f, 1.54311824f, -0.629601002f
};
static const float fxGaDefaultEq[FX_GA_LEN_EQ_COEFFS] = {
	FX_GA_MSG_EQ_COEFFS, 2,
	1.0f, -1.97778654f, 0.978030562f, 1.97778654f, -0.978030562f,
	1.0f, -1.41898251f, 0.553269863f, 1.41898251f, -0.553269863f
};
static const float fxGaDefaultCab[FX_GA_LEN_CAB_COEFFS] = {
	FX_GA_MSG_CAB_COEFFS, 2,
	0.996011257f, -1.99202251f, 0.996011257f, 1.99196088f, -0.992084146f,
	0.987671554f, -1.93053746f, 0.945515215f, 1.93053746f, -0.933186769f,
	1.04376686f, -1.78729367f, 0.806575716f, 1.78729367f, -0.850342572f,
	0.0584181957f, 0.116836391f, 0.0584181957f, 1.3520565f, -0.585729361f,
	0.0824517682f, 0.164903536f, 0.0824517682f, 0.954212427f, -0.28401947f
};

fxGuitarAmp::fxGuitarAmp(int fxSlot, float* bufIn[], float* bufOut[], int channelMode) : fx(fxSlot, bufIn, bufOut, channelMode) {
	// constructor
	// code of constructor of baseclass is called first. So add here only effect-specific things

	// get the pointers to the sample-buffers
	_bufIn[0] = bufIn[0];
	_bufIn[1] = bufIn[1];
	_bufOut[0] = bufOut[0];
	_bufOut[1] = bufOut[1];

	// clear everything. Memory from "new" is NOT zeroed and garbage in the
	// states of an IIR-filter leads to noise, NaN or an unstable filter
	memset(&_ch[0], 0, sizeof(_ch));

	setKnee(&_kneePre, FX_GA_PRE_KNEE);
	setKnee(&_kneeBand, FX_GA_BAND_KNEE);

	// load the default-parameters for both channels (same path as the data from x32ctrl)
	float msg[FX_GA_LEN_CAB_COEFFS]; // longest message
	memcpy(msg, fxGaDefaultGains, sizeof(fxGaDefaultGains));
	rxData(msg, FX_GA_LEN_GAINS);
	memcpy(msg, fxGaDefaultPreamp, sizeof(fxGaDefaultPreamp));
	rxData(msg, FX_GA_LEN_PREAMP_COEFFS);
	memcpy(msg, fxGaDefaultEq, sizeof(fxGaDefaultEq));
	rxData(msg, FX_GA_LEN_EQ_COEFFS);
	memcpy(msg, fxGaDefaultCab, sizeof(fxGaDefaultCab));
	rxData(msg, FX_GA_LEN_CAB_COEFFS);

	// start without ramps
	for (int i_ch = 0; i_ch < 2; i_ch++) {
		memcpy(&_ch[i_ch].gainApplied[0], &_ch[i_ch].gain[0], sizeof(_ch[i_ch].gain));
	}

	_startup = false;
}

fxGuitarAmp::~fxGuitarAmp() {
	// destructor
}

// precalculates a soft-knee-curve: linear up to 1-w, quadratic knee, saturation at 1+w
void fxGuitarAmp::setKnee(sGaKnee* k, float w) {
	if (w < FX_GA_KNEE_MIN) w = FX_GA_KNEE_MIN;
	if (w > 1.0f) w = 1.0f;
	k->a = 1.0f - w;
	k->b = 1.0f + w;
	k->inv4w = 0.25f / w;
	k->inv12w = (1.0f / 12.0f) / w;
	k->FB = (0.5f * k->b * k->b) - ((2.0f / 3.0f) * w * w);
}

#if FX_GUITARAMP_SET_PARAMETERS == 1
// human-friendly parameter-settings (knobs 0..10), but more expensive for the DSP.
// This is the reference for the calculation in x32ctrl.
void fxGuitarAmp::setParameters(int channel, float preamp, float buzz, float punch, float crunch, float drive, float level,
                                float low, float high, float even, float odd, bool cabinet) {
	float fs = _sampleRate;
	float msg[FX_GA_LEN_CAB_COEFFS];

	msg[1] = (float)channel;

	msg[0] = FX_GA_MSG_GAINS;
	msg[2] = helperFcn_db2lin((3.6f * preamp) - 6.0f);
	msg[3] = helperFcn_db2lin((2.4f * buzz) - 12.0f);
	msg[4] = helperFcn_db2lin((2.4f * punch) - 12.0f);
	msg[5] = helperFcn_db2lin((2.4f * crunch) - 12.0f);
	msg[6] = helperFcn_db2lin((2.4f * drive) - 6.0f);
	msg[7] = (level <= 0.0f) ? 0.0f : helperFcn_db2lin(4.0f * (level - 5.0f));
	msg[8] = 0.04f * even;
	msg[9] = 1.0f - (0.09f * odd);
	msg[10] = cabinet ? 1.0f : 0.0f;
	rxData(msg, FX_GA_LEN_GAINS);

	msg[0] = FX_GA_MSG_PREAMP_COEFFS;
	helperFcn_calcBiquadCoeffs(7,   80.0f, 0.7071f, 0.0f, &msg[2],  fs); // input-highpass
	helperFcn_calcBiquadCoeffs(6,  250.0f, 0.7071f, 0.0f, &msg[7],  fs); // BUZZ-lowpass
	helperFcn_calcBiquadCoeffs(4,  900.0f, 0.7f,    0.0f, &msg[12], fs); // PUNCH-bandpass
	helperFcn_calcBiquadCoeffs(7, 2500.0f, 0.7071f, 0.0f, &msg[17], fs); // CRUNCH-highpass
	rxData(msg, FX_GA_LEN_PREAMP_COEFFS);

	msg[0] = FX_GA_MSG_EQ_COEFFS;
	helperFcn_calcBiquadCoeffs(2,  120.0f, 0.7071f, 2.4f * (low - 5.0f),  &msg[2], fs); // LOW-shelf
	helperFcn_calcBiquadCoeffs(3, 3200.0f, 0.7071f, 2.4f * (high - 5.0f), &msg[7], fs); // HIGH-shelf
	rxData(msg, FX_GA_LEN_EQ_COEFFS);

	msg[0] = FX_GA_MSG_CAB_COEFFS;
	helperFcn_calcBiquadCoeffs(7,   85.0f, 1.4f,  0.0f, &msg[2],  fs); // low-resonance
	helperFcn_calcBiquadCoeffs(1,  400.0f, 1.2f, -4.0f, &msg[7],  fs); // "boxy"-dip
	helperFcn_calcBiquadCoeffs(1, 2000.0f, 1.6f,  4.0f, &msg[12], fs); // speaker-presence
	helperFcn_calcBiquadCoeffs(6, 4200.0f, 1.0f,  0.0f, &msg[17], fs); // roll-off
	helperFcn_calcBiquadCoeffs(6, 5600.0f, 0.6f,  0.0f, &msg[22], fs); // roll-off
	rxData(msg, FX_GA_LEN_CAB_COEFFS);
}
#endif

void fxGuitarAmp::rxData(float data[], int len) {
	// data received from x32ctrl: data[0] = message-type, data[1] = channel (0 = left/A, 1 = right/B, 2 = both)
	if (len < 2) return;

	int msgType = (int)data[0];
	int channel = (int)data[1];
	if ((channel < 0) || (channel > 2)) return;

	int chFirst = (channel == 2) ? 0 : channel;
	int chLast = (channel == 2) ? 1 : channel;

	for (int i_ch = chFirst; i_ch <= chLast; i_ch++) {
		sGaChannel* c = &_ch[i_ch];

		switch (msgType) {
			case FX_GA_MSG_GAINS:
				if (len != FX_GA_LEN_GAINS) return;
				c->gain[FX_GA_G_PRE] = data[2];
				c->gain[FX_GA_G_BUZZ] = data[3];
				c->gain[FX_GA_G_PUNCH] = data[4];
				c->gain[FX_GA_G_CRUNCH] = data[5];
				c->gain[FX_GA_G_DRIVE] = data[6];
				c->gain[FX_GA_G_LEVEL] = data[7];
				c->gain[FX_GA_G_BIAS] = data[8];
				setKnee(&c->kneePower, data[9]);
				c->cabinet = (data[10] > 0.5f);
				break;
			case FX_GA_MSG_PREAMP_COEFFS:
				if (len != FX_GA_LEN_PREAMP_COEFFS) return;
				memcpy(&c->coeffs[FX_GA_BQ_INPUT][0], &data[2], 4 * 5 * sizeof(float)); // INPUT, BUZZ, PUNCH, CRUNCH
				break;
			case FX_GA_MSG_EQ_COEFFS:
				if (len != FX_GA_LEN_EQ_COEFFS) return;
				memcpy(&c->coeffs[FX_GA_BQ_LOW][0], &data[2], 2 * 5 * sizeof(float)); // LOW, HIGH
				break;
			case FX_GA_MSG_CAB_COEFFS:
				if (len != FX_GA_LEN_CAB_COEFFS) return;
				memcpy(&c->coeffs[FX_GA_BQ_CAB][0], &data[2], FX_GA_CAB_SECTIONS * 5 * sizeof(float));
				break;
			default:
				return;
		}
	}
}

// the realtime-part is optimized for speed again
#pragma optimize_for_speed

// biquad in transposed direct form II, coefficients: b0, b1, b2, -a1, -a2
static inline float gaBiquad(float x, const float* c, float* st) {
	float y = (c[0] * x) + st[0];
	st[0] = (c[1] * x) + (c[3] * y) + st[1];
	st[1] = (c[2] * x) + (c[4] * y);
	return y;
}

// soft-knee-curve (odd function)
static inline float gaShape(float x, const sGaKnee* k) {
	float ax = fabsf(x);
	float y;
	if (ax <= k->a) {
		y = ax;
	}else if (ax < k->b) {
		float d = ax - k->a;
		y = ax - (d * d * k->inv4w);
	}else{
		y = 1.0f;
	}
	return (x < 0.0f) ? -y : y;
}

// antiderivative of gaShape() (even function)
static inline float gaShapeAD(float x, const sGaKnee* k) {
	float ax = fabsf(x);
	if (ax <= k->a) {
		return 0.5f * ax * ax;
	}else if (ax < k->b) {
		float d = ax - k->a;
		return (0.5f * ax * ax) - (d * d * d * k->inv12w);
	}else{
		return k->FB + (ax - k->b);
	}
}

// clipper with 1st-order antiderivative anti-aliasing: y = (F(x) - F(x1)) / (x - x1)
static inline float gaClip(float x, float* x1, float* F1, const sGaKnee* k) {
	float y;
	float F = gaShapeAD(x, k);
	float dx = x - *x1;
	if ((x >= k->b) && (*x1 >= k->b)) {
		y = 1.0f;									// both in positive saturation
	}else if ((x <= -k->b) && (*x1 <= -k->b)) {
		y = -1.0f;									// both in negative saturation
	}else if (fabsf(dx) > FX_GA_ADAA_EPS) {
		y = (F - *F1) / dx;
	}else{
		y = gaShape(0.5f * (x + *x1), k);			// ill-conditioned: use the curve itself
	}
	*x1 = x;
	*F1 = F;
	return y;
}

void fxGuitarAmp::processChannel(sGaChannel* c, float* in, float* out) {
	float amp[SAMPLES_IN_BUFFER];

	// linear ramps from the values of the last block to the new targets
	const float invN = 1.0f / (float)SAMPLES_IN_BUFFER;
	float g[FX_GA_GAINS];
	float gStep[FX_GA_GAINS];
	for (int i = 0; i < FX_GA_GAINS; i++) {
		g[i] = c->gainApplied[i];
		gStep[i] = (c->gain[i] - g[i]) * invN;
	}

	// antiderivatives of the last inputs (recalculated every block: ODD may have changed)
	float F1[FX_GA_CLIPPERS];
	F1[FX_GA_CLIP_PRE] = gaShapeAD(c->clipX1[FX_GA_CLIP_PRE], &_kneePre);
	F1[FX_GA_CLIP_BUZZ] = gaShapeAD(c->clipX1[FX_GA_CLIP_BUZZ], &_kneeBand);
	F1[FX_GA_CLIP_PUNCH] = gaShapeAD(c->clipX1[FX_GA_CLIP_PUNCH], &_kneeBand);
	F1[FX_GA_CLIP_CRUNCH] = gaShapeAD(c->clipX1[FX_GA_CLIP_CRUNCH], &_kneeBand);
	F1[FX_GA_CLIP_POWER] = gaShapeAD(c->clipX1[FX_GA_CLIP_POWER], &c->kneePower);

	float dcPreX = c->dcPreX;
	float dcPreY = c->dcPreY;
	float dcOutX = c->dcOutX;
	float dcOutY = c->dcOutY;

	// Step 1: preamp, band-distortion, power-amp and tone
	#pragma loop_count(SAMPLES_IN_BUFFER)
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		g[FX_GA_G_PRE] += gStep[FX_GA_G_PRE];
		g[FX_GA_G_BUZZ] += gStep[FX_GA_G_BUZZ];
		g[FX_GA_G_PUNCH] += gStep[FX_GA_G_PUNCH];
		g[FX_GA_G_CRUNCH] += gStep[FX_GA_G_CRUNCH];
		g[FX_GA_G_DRIVE] += gStep[FX_GA_G_DRIVE];
		g[FX_GA_G_BIAS] += gStep[FX_GA_G_BIAS];

		// PREAMP: gain, coupling-highpass, tube
		float x = in[s] * (INT32_TO_FLOAT_NORM * g[FX_GA_G_PRE]);
		x = gaBiquad(x, &c->coeffs[FX_GA_BQ_INPUT][0], &c->states[FX_GA_BQ_INPUT][0]);
		x = gaClip(x + FX_GA_PRE_BIAS, &c->clipX1[FX_GA_CLIP_PRE], &F1[FX_GA_CLIP_PRE], &_kneePre);
		float pre = FX_GA_DCBLOCK_COEF * (dcPreY + x - dcPreX);
		dcPreX = x;
		dcPreY = pre;

		// BUZZ / PUNCH / CRUNCH: band-specific distortion
		float lo = gaBiquad(pre, &c->coeffs[FX_GA_BQ_BUZZ][0], &c->states[FX_GA_BQ_BUZZ][0]);
		float mi = gaBiquad(pre, &c->coeffs[FX_GA_BQ_PUNCH][0], &c->states[FX_GA_BQ_PUNCH][0]);
		float hi = gaBiquad(pre, &c->coeffs[FX_GA_BQ_CRUNCH][0], &c->states[FX_GA_BQ_CRUNCH][0]);
		x = gaClip(lo * g[FX_GA_G_BUZZ], &c->clipX1[FX_GA_CLIP_BUZZ], &F1[FX_GA_CLIP_BUZZ], &_kneeBand);
		x += gaClip(mi * g[FX_GA_G_PUNCH], &c->clipX1[FX_GA_CLIP_PUNCH], &F1[FX_GA_CLIP_PUNCH], &_kneeBand);
		x += gaClip(hi * g[FX_GA_G_CRUNCH], &c->clipX1[FX_GA_CLIP_CRUNCH], &F1[FX_GA_CLIP_CRUNCH], &_kneeBand);

		// DRIVE / EVEN / ODD: power-amp
		x = (x * (FX_GA_BAND_SUM * g[FX_GA_G_DRIVE])) + g[FX_GA_G_BIAS];
		x = gaClip(x, &c->clipX1[FX_GA_CLIP_POWER], &F1[FX_GA_CLIP_POWER], &c->kneePower);
		float pwr = FX_GA_DCBLOCK_COEF * (dcOutY + x - dcOutX);
		dcOutX = x;
		dcOutY = pwr;

		// LOW / HIGH
		x = gaBiquad(pwr, &c->coeffs[FX_GA_BQ_LOW][0], &c->states[FX_GA_BQ_LOW][0]);
		amp[s] = gaBiquad(x, &c->coeffs[FX_GA_BQ_HIGH][0], &c->states[FX_GA_BQ_HIGH][0]);
	}

	// Step 2: cabinet
	if (c->cabinet) {
		for (int b = FX_GA_BQ_CAB; b < FX_GA_BIQUADS; b++) {
			const float* coeffs = &c->coeffs[b][0];
			float* states = &c->states[b][0];
			#pragma loop_count(SAMPLES_IN_BUFFER)
			for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
				amp[s] = gaBiquad(amp[s], coeffs, states);
			}
		}
	}

	// Step 3: LEVEL and limit output to +/-1.0f
	float level = g[FX_GA_G_LEVEL];
	float levelStep = gStep[FX_GA_G_LEVEL];
	#pragma loop_count(SAMPLES_IN_BUFFER)
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		level += levelStep;
		out[s] = fclipf(amp[s] * level, 1.0f) * 2147483647.0f;
	}

	c->dcPreX = dcPreX;
	c->dcPreY = dcPreY;
	c->dcOutX = dcOutX;
	c->dcOutY = dcOutY;
	memcpy(&c->gainApplied[0], &c->gain[0], sizeof(c->gain));
}

void fxGuitarAmp::process() {
	// this function is called every "SAMPLES_IN_BUFFER"-samples
	// dual: every channel uses its own parameter-set
	processChannel(&_ch[0], _bufIn[0], _bufOut[0]);
	processChannel(&_ch[1], _bufIn[1], _bufOut[1]);
}

#endif
