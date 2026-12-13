/*
 * Stereo -> 5.1 Upmixer (Machbarkeitsstudie), Beschreibung des Verfahrens
 * siehe fxUpmixer.h.
 *
 * Rechenaufwand (grobe Schaetzung, C-Code ohne Handoptimierung):
 *   pro Sample  : 8 Baender x (2 Biquads + 3 Kovarianz-MACs + 10 MACs
 *                 + 10 Koeffizienten-Rampen) + Rear-Kette + FDN + LFE
 *                 ~ 350..450 Gleitkomma-Operationen
 *   pro Block   : 8 x (atan2f, 4x sin/cos, ~6x sqrtf) fuer die Steuerung
 *   => ca. 15..30 % von 266 MHz bei 48 kHz (5541 Takte/Sample verfuegbar).
 *
 * Speicher (float = 4 Byte):
 *   Rear-Delay 2x576, Dekorrelatoren 2x~1080, FDN 3428 Samples
 *   => ca. 6.8k Worte (~27 kB) Daten, ohne FDN ~14 kB.
 *   Bei knappem internem SRAM koennen die Delay-Arrays per
 *   #pragma section(...) in externes SDRAM gelegt werden.
 */

#include "fxSpecialUpmixer2.h"

#pragma file_attr("prefersMem=internal") // let the linker know, that all variables should be placed into the internal ram

#if USE_SPECIAL_UPMIXER == 2

float* __restrict _bufIn[2];
float* __restrict _bufOut[6];

// ---------------------------------------------------------------------------
// interne Konstanten
// ---------------------------------------------------------------------------
#define UPMIX_PI                3.14159265358979f
#define UPMIX_HALF_PI           1.57079632679490f
#define UPMIX_EPS               1.0e-12f

#define NB                      UPMIX_NUM_BANDS
#define NCOEF                   10      // 5 Busse (L, R, C, SL, SR) x 2 Eingaenge (L, R)

#define REAR_DELAY_LEN          ((int)(UPMIX_REAR_DELAY_MS * UPMIX_FS / 1000.0f) + 1)

// Dekorrelations-Allpaesse (Laengen in Samples, L/R bewusst verschieden)
#define AP_NUM                  3
#define AP_L0 223
#define AP_L1 367
#define AP_L2 491
#define AP_R0 251
#define AP_R1 337
#define AP_R2 523

// FDN-Laengen (teilerfremd, ~12..23 ms)
#define FDN_N                   4
#define FDN_L0 601
#define FDN_L1 773
#define FDN_L2 937
#define FDN_L3 1117

// ---------------------------------------------------------------------------
// Biquad (Transposed Direct Form II)
// ---------------------------------------------------------------------------
typedef struct { float b0, b1, b2, a1, a2; } BiquadCoef;
typedef struct { float z1, z2; } BiquadState;

static inline float biquadRun(const BiquadCoef& c, BiquadState& s, float x) {
	float y = c.b0 * x + s.z1;
	s.z1 = c.b1 * x - c.a1 * y + s.z2;
	s.z2 = c.b2 * x - c.a2 * y;
	return y;
}

static void biquadDesign(BiquadCoef* c, int highpass, float fc, float q) {
	float w0 = 2.0f * UPMIX_PI * fc / UPMIX_FS;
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
// Zustaende
// ---------------------------------------------------------------------------
// Bandaufteilung
BiquadCoef  xoverCoef[NB - 1];
BiquadState xoverStL[NB - 1];
BiquadState xoverStR[NB - 1];

// Kovarianz je Band (geglaettet) und Akkumulatoren des laufenden Blocks
float covLL[NB], covRR[NB], covLR[NB];
float accLL[NB], accRR[NB], accLR[NB];
float covAlpha;

// Mischkoeffizienten je Band: aktuell (gerampt), Ziel und Schrittweite
float coefCur[NB][NCOEF];
float coefTgt[NB][NCOEF];
float coefStep[NB][NCOEF];

// Rear-Kette
float rearDelayL[REAR_DELAY_LEN];
float rearDelayR[REAR_DELAY_LEN];
int   rearDelayIdx;
BiquadCoef  rearHpCoef, rearLpCoef;
BiquadState rearHpStL, rearHpStR, rearLpStL, rearLpStR;

float apBufL0[AP_L0], apBufL1[AP_L1], apBufL2[AP_L2];
float apBufR0[AP_R0], apBufR1[AP_R1], apBufR2[AP_R2];
float* const apBufL[AP_NUM] = { apBufL0, apBufL1, apBufL2 };
float* const apBufR[AP_NUM] = { apBufR0, apBufR1, apBufR2 };
const int apLenL[AP_NUM] = { AP_L0, AP_L1, AP_L2 };
const int apLenR[AP_NUM] = { AP_R0, AP_R1, AP_R2 };
int apIdxL[AP_NUM], apIdxR[AP_NUM];

// Raummodell (FDN)
#if UPMIX_REVERB_ENABLE
float fdnBuf0[FDN_L0], fdnBuf1[FDN_L1], fdnBuf2[FDN_L2], fdnBuf3[FDN_L3];
float* const fdnBuf[FDN_N] = { fdnBuf0, fdnBuf1, fdnBuf2, fdnBuf3 };
const int fdnLen[FDN_N] = { FDN_L0, FDN_L1, FDN_L2, FDN_L3 };
int   fdnIdx[FDN_N];
float fdnGain[FDN_N];
float fdnLp[FDN_N];
float fdnDamp;
#endif

// LFE (Linkwitz-Riley 4. Ordnung = 2x Butterworth 2. Ordnung)
static BiquadCoef  lfeCoef;
static BiquadState lfeSt1, lfeSt2;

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
static void computeTargets(int b, float* t) {
	float P = covLL[b];
	float Q = covRR[b];
	float C = covLR[b];
	float tr = P + Q;

	if (tr < 1.0e-10f) {
		// Stille: Koeffizienten beibehalten
		for (int k = 0; k < NCOEF; k++) t[k] = coefCur[b][k];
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
	float sqk = sqrtf(k) * UPMIX_PRIMARY_GAIN;
	float vL = sqk * cs;
	float vR = sqk * sn;

	// Richtung 0 (links) .. 1 (rechts)
	float absTh = fabsf(th);
	float p = absTh / UPMIX_HALF_PI;
	p = clampf(0.5f + (p - 0.5f) * UPMIX_FRONT_WIDTH, 0.0f, 1.0f);

	// klassisches 2-Kanal-Panning
	float g2L = cosf(p * UPMIX_HALF_PI);
	float g2R = sinf(p * UPMIX_HALF_PI);
	// 3-Kanal-Panning L-C-R
	float g3L, g3C, g3R;
	if (p <= 0.5f) {
		float a = p * 2.0f * UPMIX_HALF_PI;
		g3L = cosf(a); g3C = sinf(a); g3R = 0.0f;
	} else {
		float a = (p - 0.5f) * 2.0f * UPMIX_HALF_PI;
		g3L = 0.0f; g3C = cosf(a); g3R = sinf(a);
	}
	// gegenphasige Anteile (sn < 0) nicht in den Center legen: dort wuerde
	// die Mono-Summe ausloeschen. Center-Anteil daher mit sin^2(2th) ausblenden.
	float s2 = 2.0f * sn * cs;                // sin(2th)
	float anti = (sn < 0.0f) ? s2 * s2 : 0.0f;
	const float m = UPMIX_CENTER_AMOUNT * (1.0f - anti);
	float gL = (1.0f - m) * g2L + m * g3L;
	float gC = m * g3C;
	float gR = (1.0f - m) * g2R + m * g3R;
	float norm = 1.0f / sqrtf(gL * gL + gC * gC + gR * gR + UPMIX_EPS);
	gL *= norm; gC *= norm; gR *= norm;
	if (sn < 0.0f) gR = -gR;                  // Polaritaet im Front-Bus erhalten

	// gegenphasiger Anteil -> hinten (maximal bei th = -45 Grad)
	float r = UPMIX_ANTIPHASE_TO_REAR * anti;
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

	const float fa = UPMIX_FRONT_AMBIENCE;
	const float ra = UPMIX_REAR_AMBIENCE;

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

// ---------------------------------------------------------------------------
// Init
// ---------------------------------------------------------------------------
void fxUpmixerInit(float* bufIn[], float* bufOut[]) {
	// get the pointers to the sample-buffers
	_bufIn[0] = bufIn[0]; // input left
	_bufIn[1] = bufIn[1]; // input right

	_bufOut[0] = bufOut[0]; // left
	_bufOut[1] = bufOut[1]; // right
	_bufOut[2] = bufOut[2]; // center
	_bufOut[3] = bufOut[3]; // back-left
	_bufOut[4] = bufOut[4]; // back-right
	_bufOut[5] = bufOut[5]; // LFE

	// Bandaufteilung
	const float xf[NB - 1] = UPMIX_XOVER_FREQS;
	for (int b = 0; b < NB - 1; b++) {
		biquadDesign(&xoverCoef[b], 0, xf[b], 0.7071f);
		biquadReset(&xoverStL[b]);
		biquadReset(&xoverStR[b]);
	}

	// Analyse
	covAlpha = expf(-(float)UPMIX_BLOCKSIZE / (UPMIX_FS * UPMIX_ANALYSIS_TAU_MS * 0.001f));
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
	for (int i = 0; i < REAR_DELAY_LEN; i++) { rearDelayL[i] = 0.0f; rearDelayR[i] = 0.0f; }
	rearDelayIdx = 0;
	biquadDesign(&rearHpCoef, 1, UPMIX_REAR_HP_HZ, 0.7071f);
	biquadDesign(&rearLpCoef, 0, UPMIX_REAR_LP_HZ, 0.7071f);
	biquadReset(&rearHpStL); biquadReset(&rearHpStR);
	biquadReset(&rearLpStL); biquadReset(&rearLpStR);
	for (int a = 0; a < AP_NUM; a++) {
		for (int i = 0; i < apLenL[a]; i++) apBufL[a][i] = 0.0f;
		for (int i = 0; i < apLenR[a]; i++) apBufR[a][i] = 0.0f;
		apIdxL[a] = 0;
		apIdxR[a] = 0;
	}

#if UPMIX_REVERB_ENABLE
	for (int n = 0; n < FDN_N; n++) {
		for (int i = 0; i < fdnLen[n]; i++) fdnBuf[n][i] = 0.0f;
		fdnIdx[n] = 0;
		fdnLp[n] = 0.0f;
		// -60 dB nach RT60 Sekunden
		fdnGain[n] = powf(10.0f, -3.0f * (float)fdnLen[n] / (UPMIX_FS * UPMIX_REVERB_RT60_S));
	}
	fdnDamp = expf(-2.0f * UPMIX_PI * UPMIX_REVERB_DAMP_HZ / UPMIX_FS);
#endif

	// LFE
	biquadDesign(&lfeCoef, 0, UPMIX_LFE_FREQ_HZ, 0.7071f);
	biquadReset(&lfeSt1);
	biquadReset(&lfeSt2);
}

// ---------------------------------------------------------------------------
// Process (ein Block mit UPMIX_BLOCKSIZE Samples)
// ---------------------------------------------------------------------------
void fxUpmixerProcess() {
	const float invBs = 1.0f / (float)UPMIX_BLOCKSIZE;

	// read input-samples from _bufIn[ch][sample]
	float* __restrict inL  = _bufIn[0];
	float* __restrict inR  = _bufIn[1];
	float* __restrict outL = _bufOut[0];
	float* __restrict outR = _bufOut[1];
	float* __restrict outC = _bufOut[2];
	float* __restrict outSL = _bufOut[3];
	float* __restrict outSR = _bufOut[4];
	float* __restrict outLFE = _bufOut[5];

	// 1) Steuerung: Ziel-Koeffizienten aus der Analyse der bisherigen Bloecke
	for (int b = 0; b < NB; b++) {
		computeTargets(b, coefTgt[b]);
		for (int k = 0; k < NCOEF; k++) {
			coefStep[b][k] = (coefTgt[b][k] - coefCur[b][k]) * invBs;
		}
		accLL[b] = accRR[b] = accLR[b] = 0.0f;
	}

	// 2) Sampleverarbeitung
	for (int i = 0; i < UPMIX_BLOCKSIZE; i++) {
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
		if (++rearDelayIdx >= REAR_DELAY_LEN) rearDelayIdx = 0;

		// Bandbegrenzung
		dL = biquadRun(rearLpCoef, rearLpStL, biquadRun(rearHpCoef, rearHpStL, dL));
		dR = biquadRun(rearLpCoef, rearLpStR, biquadRun(rearHpCoef, rearHpStR, dR));

		// Dekorrelation (L und R mit unterschiedlichen Allpaessen)
		float sL = dL, sR = dR;
		for (int a = 0; a < AP_NUM; a++) {
			sL = allpassRun(apBufL[a], apLenL[a], apIdxL[a], UPMIX_DECORR_GAIN, sL);
			sR = allpassRun(apBufR[a], apLenR[a], apIdxR[a], UPMIX_DECORR_GAIN, sR);
		}

		// --- Raummodell (FDN, 4x4 Hadamard) ---------------------------------
		float revSL = 0.0f, revSR = 0.0f, revFL = 0.0f, revFR = 0.0f;
#if UPMIX_REVERB_ENABLE
		{
			float in = (dL + dR) * (0.5f * UPMIX_REVERB_SEND);
			float y[FDN_N];
			for (int n = 0; n < FDN_N; n++) {
				float v = fdnBuf[n][fdnIdx[n]];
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
#endif

		// --- LFE -------------------------------------------------------------
		float lfe = biquadRun(lfeCoef, lfeSt2, biquadRun(lfeCoef, lfeSt1, 0.5f * (xL + xR)));

		// write output-samples to _bufOut[channel][sample]
		outL[i]   = UPMIX_GAIN_FRONT  * (yL + UPMIX_REVERB_FRONT * revFL);
		outR[i]   = UPMIX_GAIN_FRONT  * (yR + UPMIX_REVERB_FRONT * revFR);
		outC[i]   = UPMIX_GAIN_CENTER * yC;
		outSL[i]  = UPMIX_GAIN_REAR   * (sL + UPMIX_REVERB_REAR * revSL);
		outSR[i]  = UPMIX_GAIN_REAR   * (sR + UPMIX_REVERB_REAR * revSR);
		outLFE[i] = UPMIX_LFE_GAIN * lfe;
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

#endif
