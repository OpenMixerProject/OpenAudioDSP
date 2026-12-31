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
  Copyright 2025 OpenMixerProject
  https://github.com/OpenMixerProject/OpenX32

  This program is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License
  version 3 as published by the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  This file implements a Stereo-2-5.1-Surround-Upmixer with decorrelation-feature and
  reverb for the surround-channels. Important parameters can be controlled using UART
  from OpenMixerControl
*/

#include "fxUpmixer.h"

#if FX_USE_UPMIXER == 1

#pragma file_attr("prefersMem=internal") // let the linker know, that all variables should be placed into the internal ram

static inline float biquadRun(const BiquadCoef& c, BiquadState& s, float x) {
	float y = c.b0 * x + s.z1;
	s.z1 = c.b1 * x - c.a1 * y + s.z2;
	s.z2 = c.b2 * x - c.a2 * y;
	return y;
}

static void biquadDesign(BiquadCoef* c, int highpass, float fc, float q) {
	float w0 = 2.0f * M_PI * fc / dsp.samplerate;
	float cs = cosf(w0);
	float alpha = sinf(w0) / (2.0f * q);
	float a0 = 1.0f + alpha;
	float b0, b1, b2;
	if (highpass) {
		b0 = (1.0f + cs) * 0.5f; b1 = -(1.0f + cs); b2 = b0;
	} else {
		b0 = (1.0f - cs) * 0.5f; b1 = 1.0f - cs;    b2 = b0;
	}
	c->b0 = b0 / a0;
	c->b1 = b1 / a0;
	c->b2 = b2 / a0;
	c->a1 = (-2.0f * cs) / a0;
	c->a2 = (1.0f - alpha) / a0;
}

static void biquadReset(BiquadState* s) { s->z1 = 0.0f; s->z2 = 0.0f; }

// ---------------------------------------------------------------------------
// Hilfsfunktionen
// ---------------------------------------------------------------------------
static inline float clampf(float x, float lo, float hi) {
	return (x < lo) ? lo : ((x > hi) ? hi : x);
}

// Schroeder-Allpass, Laenge len, Koeffizient g
static inline float allpassRun(float* buf, int len, int& idx, float g, float x) {
	float wd = buf[idx];
	float w = x + g * wd;
	float y = wd - g * w;
	buf[idx] = w;
	if (++idx >= len) idx = 0;
	return y;
}

// Leistung von w0*L + w1*R bei Kovarianz (P, Q, C)
static inline float quadForm(float w0, float w1, float P, float Q, float C) {
	return w0 * w0 * P + 2.0f * w0 * w1 * C + w1 * w1 * Q;
}

// ---------------------------------------------------------------------------
// Init
// ---------------------------------------------------------------------------
fxUpmixer::fxUpmixer(int fxSlot, float* bufIn[], float* bufOut[], int channelMode) : fx(fxSlot, bufIn, bufOut, channelMode) {
	// constructor
	// code of constructor of baseclass is called first. So add here only effect-specific things

	// get the pointers to the sample-buffers
	_bufIn[0] = bufIn[0]; // input left
	_bufIn[1] = bufIn[1]; // input right
	_bufOut[0] = bufOut[0]; // left
	_bufOut[1] = bufOut[1]; // right
	_bufSurroundOut[0] = bufOut[2]; // center
	_bufSurroundOut[1] = bufOut[3]; // back-left
	_bufSurroundOut[2] = bufOut[4]; // back-right
	_bufSurroundOut[3] = bufOut[5]; // LFE

	// alle SDRAM-Puffer liegen lueckenlos hintereinander ab _extMem
	_extMem = (float*)(_memoryAddress);

	apBufL0 = (float*)(_memoryAddress);
	_memoryAddress += (AP_L0 * sizeof(float));
	apBufL1 = (float*)(_memoryAddress);
	_memoryAddress += (AP_L1 * sizeof(float));
	apBufL2 = (float*)(_memoryAddress);
	_memoryAddress += (AP_L2 * sizeof(float));
	apBufR0 = (float*)(_memoryAddress);
	_memoryAddress += (AP_R0 * sizeof(float));
	apBufR1 = (float*)(_memoryAddress);
	_memoryAddress += (AP_R1 * sizeof(float));
	apBufR2 = (float*)(_memoryAddress);
	_memoryAddress += (AP_R2 * sizeof(float));
	fdnBuf0 = (float*)(_memoryAddress);
	_memoryAddress += (FDN_L0 * sizeof(float));
	fdnBuf1 = (float*)(_memoryAddress);
	_memoryAddress += (FDN_L1 * sizeof(float));
	fdnBuf2 = (float*)(_memoryAddress);
	_memoryAddress += (FDN_L2 * sizeof(float));
	fdnBuf3 = (float*)(_memoryAddress);
	_memoryAddress += (FDN_L3 * sizeof(float));

	rearDelayL = (float*)(_memoryAddress);
	_memoryAddress += (REAR_DELAY_LEN_MAX * sizeof(float));
	rearDelayR = (float*)(_memoryAddress);
	_memoryAddress += (REAR_DELAY_LEN_MAX * sizeof(float));

	for (int n = 0; n < DIFF_IN_N; n++) {
		diffInBuf[n] = (float*)(_memoryAddress);
		_memoryAddress += (diffInLen[n] * sizeof(float));
	}
	for (int n = 0; n < FDN_N; n++) {
		diffLoopBuf[n] = (float*)(_memoryAddress);
		_memoryAddress += (diffLoopLen[n] * sizeof(float));
	}

	// size of the available SDRAM. Will be cleared in startup-process lateron.
	_extMemSize = (int)((float*)(_memoryAddress) - _extMem);
	_extMemClearPos = 0;

	// set internal parameters
	_delayLineHead = 0;

	// set default-parameters until new values are received from OMC
	paramCenterAmount = 0.8f;
	paramFrontWidth = 1.0f;
	paramPrimaryGain = 1.0f;
	paramFrontAmbience = 0.7071f;
	paramAntiphaseToRear = 0.8f;
	paramRearAmbience = 0.7071f;
	paramRearDirect = 0.3f;
	paramRearDelayLength = ((int)(12.0f * dsp.samplerate / 1000.0f) + 1); // 12ms Reverb
	paramDecorrelationGain = 0.5f;
	paramReverbSend = 0.5f;
	paramReverbRT60 = 0.8f;
	paramReverbRear = 0.35f;
	paramReverbFront = 0.1f;

	// Bandaufteilung
	const float xf[NB - 1] = UPMIX_XOVER_FREQS;
	for (int b = 0; b < NB - 1; b++) {
		biquadDesign(&xoverCoef[b], 0, xf[b], 0.7071f);
		biquadReset(&xoverStL[b]);
		biquadReset(&xoverStR[b]);
	}

	// Analyse
	covAlpha = expf(-(float)SAMPLES_IN_BUFFER / (dsp.samplerate * UPMIX_ANALYSIS_TAU_MS * 0.001f));
	for (int b = 0; b < NB; b++) {
		covLL[b] = covRR[b] = covLR[b] = 0.0f;
		accLL[b] = accRR[b] = accLR[b] = 0.0f;
		for (int k = 0; k < NCOEF; k++) {
			coefCur[b][k] = coefTgt[b][k] = coefStep[b][k] = 0.0f;
		}
		// Startzustand: L->L, R->R
		coefCur[b][0] = 1.0f;
		coefCur[b][3] = 1.0f;
	}

	// Rear-Kette
	rearDelayIdx = 0;
	biquadDesign(&rearHpCoef, 1, UPMIX_REAR_HP_HZ, 0.7071f);
	biquadDesign(&rearLpCoef, 0, UPMIX_REAR_LP_HZ, 0.7071f);
	biquadReset(&rearHpStL); biquadReset(&rearHpStR);
	biquadReset(&rearLpStL); biquadReset(&rearLpStR);
	for (int a = 0; a < AP_NUM; a++) {
		apIdxL[a] = 0;
		apIdxR[a] = 0;
	}

	for (int n = 0; n < FDN_N; n++) {
		fdnIdx[n] = 0;
		diffLoopIdx[n] = 0;
		fdnLp[n] = 0.0f;
		// -60 dB nach RT60 Sekunden (Umlaufzeit = Leitung + Schleifen-Allpass)
		fdnGain[n] = powf(10.0f, -3.0f * (float)(fdnLen[n] + diffLoopLen[n]) / (dsp.samplerate * paramReverbRT60));
	}
	for (int n = 0; n < DIFF_IN_N; n++) {
		diffInIdx[n] = 0;
	}
	fdnDamp = expf(-2.0f * M_PI * UPMIX_REVERB_DAMP_HZ / dsp.samplerate);

	// LFE
	biquadDesign(&lfeCoef, 0, UPMIX_LFE_FREQ_HZ, 0.7071f);
	biquadReset(&lfeSt1);
	biquadReset(&lfeSt2);
}

fxUpmixer::~fxUpmixer() {
    // destructor
}

void fxUpmixer::rxData(float data[], int len) {
	// data received from OMC
	if (len != 13) return;

	paramCenterAmount = data[0];
	paramFrontWidth = data[1];
	paramPrimaryGain = data[2];
	paramFrontAmbience = data[3];
	paramAntiphaseToRear = data[4];

	paramRearAmbience = data[5];
	paramRearDirect = data[6];
	paramRearDelayLength = ((int)(data[7] * dsp.samplerate / 1000.0f) + 1);
	if (paramRearDelayLength > REAR_DELAY_LEN_MAX) paramRearDelayLength = REAR_DELAY_LEN_MAX;
	if (paramRearDelayLength < 1) paramRearDelayLength = 1;
	paramDecorrelationGain = data[8];
	paramReverbSend = data[9];

	if (paramReverbRT60 != data[10]) {
		paramReverbRT60 = data[10];

		for (int n = 0; n < FDN_N; n++) {
			// -60 dB nach RT60 Sekunden (Umlaufzeit = Leitung + Schleifen-Allpass)
			fdnGain[n] = powf(10.0f, -3.0f * (float)(fdnLen[n] + diffLoopLen[n]) / (dsp.samplerate * paramReverbRT60));
		}
	}
	paramReverbRear = data[11];
	paramReverbFront = data[12];
}

void fxUpmixer::process() {
	if (_startup) {
		// clear the used SD-RAM
		int end = _extMemClearPos + clearWords;
		if (end > _extMemSize) end = _extMemSize;
		for (int k = _extMemClearPos; k < end; k++) _extMem[k] = 0.0f;
		_extMemClearPos = end;

		for (int ch = 0; ch < 6; ch++) {
			float* out = ch < 2 ? _bufOut[ch] : _bufSurroundOut[ch - 2];
			for (int i = 0; i < SAMPLES_IN_BUFFER; i++) out[i] = 0.0f;
		}

		if (_extMemClearPos >= _extMemSize) {
			// Puffer leer -> Lese-/Schreibpositionen passend zuruecksetzen
			rearDelayIdx = 0;
			for (int a = 0; a < AP_NUM; a++) { apIdxL[a] = 0; apIdxR[a] = 0; }
			for (int n = 0; n < FDN_N; n++) { fdnIdx[n] = 0; diffLoopIdx[n] = 0; fdnLp[n] = 0.0f; }
			for (int n = 0; n < DIFF_IN_N; n++) diffInIdx[n] = 0;
			_extMemClearPos = 0;
			_startup = false;
		}
		return;
	}

	float* const apBufL[AP_NUM] = { apBufL0, apBufL1, apBufL2 };
	float* const apBufR[AP_NUM] = { apBufR0, apBufR1, apBufR2 };
	float* const fdnBuf[FDN_N] = { fdnBuf0, fdnBuf1, fdnBuf2, fdnBuf3 };

	const float invBs = 1.0f / (float)SAMPLES_IN_BUFFER;

	// read input-samples from _bufIn[ch][sample]
	float* __restrict inL  = _bufIn[0];
	float* __restrict inR  = _bufIn[1];
	float* __restrict outL = _bufOut[0];
	float* __restrict outR = _bufOut[1];
	float* __restrict outC = _bufSurroundOut[0];
	float* __restrict outSL = _bufSurroundOut[1];
	float* __restrict outSR = _bufSurroundOut[2];
	float* __restrict outLFE = _bufSurroundOut[3];

	// 1) Steuerung: Ziel-Koeffizienten aus der Analyse der bisherigen Bloecke
	for (int b = 0; b < NB; b++) {
		computeTargets(coefTgt[b], covLL[b], covRR[b], covLR[b], coefCur[b]);
		for (int k = 0; k < NCOEF; k++) {
			coefStep[b][k] = (coefTgt[b][k] - coefCur[b][k]) * invBs;
		}
		accLL[b] = accRR[b] = accLR[b] = 0.0f;
	}

	// 2) Sampleverarbeitung
	for (int i = 0; i < SAMPLES_IN_BUFFER; i++) {
		float xL = inL[i];
		float xR = inR[i];

		float rL = xL, rR = xR;          // Restsignal der Bandaufteilung
		float bL, bR;
		float yL = 0.0f, yR = 0.0f, yC = 0.0f, ySL = 0.0f, ySR = 0.0f;

		for (int b = 0; b < NB; b++) {
			if (b < NB - 1) {
				bL = biquadRun(xoverCoef[b], xoverStL[b], rL);
				bR = biquadRun(xoverCoef[b], xoverStR[b], rR);
				rL -= bL;
				rR -= bR;
			} else {
				bL = rL;
				bR = rR;
			}

			// Analyse
			accLL[b] += bL * bL;
			accRR[b] += bR * bR;
			accLR[b] += bL * bR;

			// Rendering
			float* c = coefCur[b];
			const float* d = coefStep[b];
			yL  += c[0] * bL + c[1] * bR;
			yR  += c[2] * bL + c[3] * bR;
			yC  += c[4] * bL + c[5] * bR;
			ySL += c[6] * bL + c[7] * bR;
			ySR += c[8] * bL + c[9] * bR;
			for (int k = 0; k < NCOEF; k++) c[k] += d[k];
		}

		// --- Rear-Kette ----------------------------------------------------
		// Verzoegerung
		float dL = rearDelayL[rearDelayIdx];
		float dR = rearDelayR[rearDelayIdx];
		rearDelayL[rearDelayIdx] = ySL;
		rearDelayR[rearDelayIdx] = ySR;
		if (++rearDelayIdx >= paramRearDelayLength) rearDelayIdx = 0;

		// Bandbegrenzung
		dL = biquadRun(rearLpCoef, rearLpStL, biquadRun(rearHpCoef, rearHpStL, dL));
		dR = biquadRun(rearLpCoef, rearLpStR, biquadRun(rearHpCoef, rearHpStR, dR));

		// Dekorrelation (L und R mit unterschiedlichen Allpaessen)
		float sL = dL, sR = dR;
		for (int a = 0; a < AP_NUM; a++) {
			sL = allpassRun(apBufL[a], apLenL[a], apIdxL[a], paramDecorrelationGain, sL);
			sR = allpassRun(apBufR[a], apLenR[a], apIdxR[a], paramDecorrelationGain, sR);
		}

		// --- Raummodell (FDN, 4x4 Hadamard) ---------------------------------
		float revSL = 0.0f, revSR = 0.0f, revFL = 0.0f, revFR = 0.0f;
		{
			float in = (dL + dR) * (0.5f * paramReverbSend);

			// Eingangs-Diffusor: verschmiert den Einsatz zu einem dichten Anfang
			for (int n = 0; n < DIFF_IN_N; n++) {
				in = allpassRun(diffInBuf[n], diffInLen[n], diffInIdx[n], UPMIX_DIFF_IN_G, in);
			}

			float y[FDN_N];
			for (int n = 0; n < FDN_N; n++) {
				float v = fdnBuf[n][fdnIdx[n]];
				// Schleifen-Diffusor: erhoeht die Echodichte mit jedem Umlauf
				v = allpassRun(diffLoopBuf[n], diffLoopLen[n], diffLoopIdx[n], UPMIX_DIFF_LOOP_G, v);
				y[n] = v;
				// Hochfrequenzdaempfung (Einpol-Tiefpass) und Abklinggewicht
				fdnLp[n] = v + fdnDamp * (fdnLp[n] - v);
			}
			float a0 = fdnGain[0] * fdnLp[0];
			float a1 = fdnGain[1] * fdnLp[1];
			float a2 = fdnGain[2] * fdnLp[2];
			float a3 = fdnGain[3] * fdnLp[3];
			float h0 = 0.5f * (a0 + a1 + a2 + a3);
			float h1 = 0.5f * (a0 - a1 + a2 - a3);
			float h2 = 0.5f * (a0 + a1 - a2 - a3);
			float h3 = 0.5f * (a0 - a1 - a2 + a3);
			fdnBuf[0][fdnIdx[0]] = h0 + in;
			fdnBuf[1][fdnIdx[1]] = h1 - in;
			fdnBuf[2][fdnIdx[2]] = h2 + in;
			fdnBuf[3][fdnIdx[3]] = h3 - in;
			for (int n = 0; n < FDN_N; n++) {
				if (++fdnIdx[n] >= fdnLen[n]) fdnIdx[n] = 0;
			}
			// orthogonale Auskopplungen -> geringe Korrelation zwischen den Kanaelen
			revSL = 0.5f * (y[0] - y[1] + y[2] - y[3]);
			revSR = 0.5f * (y[0] + y[1] - y[2] - y[3]);
			revFL = 0.5f * (y[0] - y[1] - y[2] + y[3]);
			revFR = 0.5f * (y[0] + y[1] + y[2] + y[3]);
		}

		// --- LFE -------------------------------------------------------------
		float lfe = biquadRun(lfeCoef, lfeSt2, biquadRun(lfeCoef, lfeSt1, 0.5f * (xL + xR)));

		// write output-samples to _bufOut[channel][sample]
		outL[i]   = yL + paramReverbFront * revFL;
		outR[i]   = yR + paramReverbFront * revFR;
		outC[i]   = yC;
		outSL[i]  = sL + paramReverbRear * revSL;
		outSR[i]  = sR + paramReverbRear * revSR;
		outLFE[i] = lfe;
	}

	// 3) Blockende: Rampen exakt auf Ziel setzen, Kovarianz glaetten
	const float a = covAlpha;
	const float oneMinusA = (1.0f - covAlpha) * invBs;
	for (int b = 0; b < NB; b++) {
		for (int k = 0; k < NCOEF; k++) coefCur[b][k] = coefTgt[b][k];
		covLL[b] = a * covLL[b] + oneMinusA * accLL[b];
		covRR[b] = a * covRR[b] + oneMinusA * accRR[b];
		covLR[b] = a * covLR[b] + oneMinusA * accLR[b];
	}
}

/*
 * Berechnet aus der Kovarianz eines Bandes die Ziel-Mischkoeffizienten.
 *
 * Signalmodell:  x = u * S + n,  u = [cos(th), sin(th)],  E[nL^2]=E[nR^2]=Pn, unkorreliert
 * Eigenzerlegung der 2x2-Kovarianz:
 *   lambda1/2 = (P+Q)/2 +- sqrt(((P-Q)/2)^2 + C^2)
 *   PS = lambda1 - lambda2,  Pn = lambda2,  th = 0.5*atan2(2C, P-Q)
 * Wiener-Schaetzer (nachskaliert auf Sollleistung):
 *   S^   = sqrt(k) * (cos*L + sin*R),         k = PS / lambda1
 *   nL^  = gL * ((1-k*cos^2) L - k*cos*sin R)
 *   nR^  = gR * (-k*cos*sin L + (1-k*sin^2) R)
 */
void fxUpmixer::computeTargets(float* t, float covLL, float covRR, float covLR, float coefCur[]) {
	float P = covLL;
	float Q = covRR;
	float C = covLR;
	float tr = P + Q;

	if (tr < 1.0e-10f) {
		// Stille: Koeffizienten beibehalten
		for (int k = 0; k < NCOEF; k++) t[k] = coefCur[k];
		return;
	}

	float h = 0.5f * (P - Q);
	float disc = sqrtf(h * h + C * C);
	float l1 = 0.5f * tr + disc;
	float l2 = 0.5f * tr - disc;
	if (l2 < 0.0f) l2 = 0.0f;
	float PS = l1 - l2;
	float Pn = l2;
	float k  = PS / (l1 + UPMIX_EPS);

	float th = 0.5f * atan2f(2.0f * C, P - Q);   // (-pi/2 .. pi/2]
	float cs = cosf(th);                          // >= 0
	float sn = sinf(th);                          // < 0: gegenphasig

	// --- Direktschall ------------------------------------------------------
	float sqk = sqrtf(k) * paramPrimaryGain;
	float vL = sqk * cs;
	float vR = sqk * sn;

	// Richtung 0 (links) .. 1 (rechts)
	float absTh = fabsf(th);
	float p = absTh / M_HALF_PI;
	p = clampf(0.5f + (p - 0.5f) * paramFrontWidth, 0.0f, 1.0f);

	// klassisches 2-Kanal-Panning
	float g2L = cosf(p * M_HALF_PI);
	float g2R = sinf(p * M_HALF_PI);
	// 3-Kanal-Panning L-C-R
	float g3L, g3C, g3R;
	if (p <= 0.5f) {
		float a = p * 2.0f * M_HALF_PI;
		g3L = cosf(a); g3C = sinf(a); g3R = 0.0f;
	} else {
		float a = (p - 0.5f) * 2.0f * M_HALF_PI;
		g3L = 0.0f; g3C = cosf(a); g3R = sinf(a);
	}
	// gegenphasige Anteile (sn < 0) nicht in den Center legen: dort wuerde
	// die Mono-Summe ausloeschen. Center-Anteil daher mit sin^2(2th) ausblenden.
	float s2 = 2.0f * sn * cs;                // sin(2th)
	float anti = (sn < 0.0f) ? s2 * s2 : 0.0f;
	const float m = paramCenterAmount * (1.0f - anti);
	float gL = (1.0f - m) * g2L + m * g3L;
	float gC = m * g3C;
	float gR = (1.0f - m) * g2R + m * g3R;
	float norm = 1.0f / sqrtf(gL * gL + gC * gC + gR * gR + UPMIX_EPS);
	gL *= norm; gC *= norm; gR *= norm;
	if (sn < 0.0f) gR = -gR;                  // Polaritaet im Front-Bus erhalten

	// gegenphasiger Anteil -> hinten (maximal bei th = -45 Grad)
	float r = paramAntiphaseToRear * anti;
	if (r < paramRearDirect * paramRearDirect) r = paramRearDirect * paramRearDirect;
	float fF = sqrtf(1.0f - r);
	float fR = sqrtf(r);
	float gSL = cs;                           // cos(|th|)
	float gSR = fabsf(sn);                    // sin(|th|)

	// --- Raumanteil (Ambience) ---------------------------------------------
	float kcs = k * cs * sn;
	float aLL = 1.0f - k * cs * cs;
	float aLR = -kcs;
	float aRL = -kcs;
	float aRR = 1.0f - k * sn * sn;

	float eL = quadForm(aLL, aLR, P, Q, C);
	float eR = quadForm(aRL, aRR, P, Q, C);
	if (eL < 0.0f) eL = 0.0f;                 // Rundungsfehler abfangen
	if (eR < 0.0f) eR = 0.0f;
	float gnL = clampf(sqrtf(Pn / (eL + UPMIX_EPS)), 0.0f, UPMIX_AMB_GAIN_MAX);
	float gnR = clampf(sqrtf(Pn / (eR + UPMIX_EPS)), 0.0f, UPMIX_AMB_GAIN_MAX);
	aLL *= gnL; aLR *= gnL;
	aRL *= gnR; aRR *= gnR;

	const float fa = paramFrontAmbience;
	const float ra = paramRearAmbience;

	// Bus L
	t[0] = fF * gL * vL + fa * aLL;
	t[1] = fF * gL * vR + fa * aLR;
	// Bus R
	t[2] = fF * gR * vL + fa * aRL;
	t[3] = fF * gR * vR + fa * aRR;
	// Bus C
	t[4] = fF * gC * vL;
	t[5] = fF * gC * vR;
	// Bus SL
	t[6] = fR * gSL * vL + ra * aLL;
	t[7] = fR * gSL * vR + ra * aLR;
	// Bus SR
	t[8] = fR * gSR * vL + ra * aRL;
	t[9] = fR * gSR * vR + ra * aRR;
}

#endif
