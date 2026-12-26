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

  Stereo-to-5.1 upmixer (STFT) following
    S. Kraft, "Stereo Signal Decomposition and Upmixing to Surround and 3D Audio",
    PhD thesis, Helmut-Schmidt-University Hamburg, Ch. 4 and 5.

  Signal model per time-frequency tile (4.14), H_AL = 1, H_AR = e^(j*dBeta):
      XL = gL*S + A
      XR = gR*S + H_AR*A
  1) bin power PL, PR (optionally recursively smoothed, 4.17)
  2) panning gains  gL = sqrt(PL/(PL+PR)), gR = sqrt(PR/(PL+PR))         (4.20/4.21)
     position index Psi = (gR-gL)/(gR+gL)                                (4.22)
  3) direct / ambient (4.27/4.28), with den = H_AR*gL - gR:
        S = (H_AR*XL - XR) / den
        A = (gL*XR - gR*XL) / den
     |den|^2 = 1 - 2*gL*gR*cos(dBeta) >= 1 for dBeta >= 90 deg, so the
     division is always well conditioned. The decomposition is lossless:
     gL*S + A = XL and gR*S + H_AR*A = XR.
  4) direct signal repanned with VBAP on L/C/R (+-30 deg)                  (5.1/5.2)
  5) ambience: A_L = A, A_R = H_AR*A (ICC = cos(dBeta)), split into front/rear
     with magnitude-complementary random zero-phase filters H_Fr = 1 - H_Rr,
     H_Rr including a -12 dB high shelf, independent per side             (5.16/5.17)
  6) bins below/above the processed band are bypassed to front L/R        (5.5)

  SHARC specifics:
  - two outputs are packed into one complex IFFT (Y = a + j*b) -> 3 IFFTs for 5 channels
  - the block work is spread over the FX_UPMIX_SLOTS callbacks of one hop
    (slot 0: FFT, slots 1..S-5: bins, S-4..S-2: IFFTs, S-1: overlap-add),
    so the peak load per callback stays small
  - XL/XR spectra are overwritten in place by the packed output spectra
 */

#include "fxSpecialUpmixer1.h"

#if USE_SPECIAL_UPMIXER == 1

#include <math.h>
#include <string.h>

#if (FX_UPMIX_SLOTS < 6)
	#error "fxUpmixer: FX_UPMIX_HOP / SAMPLES_IN_BUFFER must be >= 6 (use FX_UPMIX_WINDOW_LEN >= 512)"
#endif
#if ((FX_UPMIX_HOP % SAMPLES_IN_BUFFER) != 0)
	#error "fxUpmixer: FX_UPMIX_HOP must be a multiple of SAMPLES_IN_BUFFER"
#endif

#define N_FFT FX_UPMIX_WINDOW_LEN
#define N_HALF (FX_UPMIX_WINDOW_LEN / 2)
#define N_MASK (FX_UPMIX_WINDOW_LEN - 1)
#define N_CHUNKS (FX_UPMIX_SLOTS - 5)

float* __restrict _bufIn[2];
float* __restrict _bufOut[6];

// ---- time domain buffers -----------------------------------------------------
float pm upmixWindow[N_FFT];     // periodic Hann, used for analysis and synthesis
float dm upmixInRing[2][N_FFT];    // last N input samples (ring)
float dm upmixOla[5][N_FFT];     // overlap-add accumulators (ring): L, R, C, BL, BR
int upmixInPos = 0;       // write position in upmixInRing
int upmixOlaPos = 0;       // start of the H finished samples in upmixOla
int upmixSlot = 0;

// ---- FFT buffers (real in dm, imag in pm, aligned to N) ------------------------
// A: XL -> packed (L + j*R),  B: XR -> packed (C + j*BL),  C: packed (BR + j*0)
#pragma align N_FFT
float dm upmixA_re[N_FFT];
#pragma align N_FFT
float pm upmixA_im[N_FFT];
#pragma align N_FFT
float dm upmixB_re[N_FFT];
#pragma align N_FFT
float pm upmixB_im[N_FFT];
#pragma align N_FFT
float dm upmixC_re[N_FFT];
#pragma align N_FFT
float pm upmixC_im[N_FFT];
#pragma align N_FFT
float dm upmixTmp_re[N_FFT];
#pragma align N_FFT
float pm upmixTmp_im[N_FFT];
#pragma align N_HALF
float dm upmixTwid_re[N_HALF];
#pragma align N_HALF
float pm upmixTwid_im[N_HALF];

// ---- per-bin state and static per-bin gains -------------------------------------
float dm upmixPowL[FX_UPMIX_BINS];   // smoothed power left
float dm upmixPowR[FX_UPMIX_BINS];   // smoothed power right
float pm upmixBinW[FX_UPMIX_BINS];   // band weight w(k) (1 = upmix, 0 = bypass)
float pm upmixBinF[2][FX_UPMIX_BINS];   // w(k) * gainAmbFront * H_Fr(k), left/right
float pm upmixBinR[2][FX_UPMIX_BINS];   // w(k) * gainAmbRear  * H_Rr(k), left/right
float upmixHarRe = 0.0f;     // H_AR = e^(j*dBeta)
float upmixHarIm = 1.0f;
float upmixLambda = 0.0f;
float upmixOneMinusLambda = 1.0f;

// ---- rear delay ----------------------------------------------------------------
int delayLineHead = 0;
float pm delayLineBackLeft[FX_UPMIXER_BUFFER_SIZE];
float pm delayLineBackRight[FX_UPMIXER_BUFFER_SIZE];

// ---- LFE: delay (latency compensation) + biquad --------------------------------
float pm lfeDelay[FX_UPMIX_LATENCY];
int lfeDelayPos = 0;
float lfeB0, lfeB1, lfeB2, lfeA1, lfeA2;
float lfeZ1 = 0.0f, lfeZ2 = 0.0f;

// constants
#define UPMIX_EPS 1e-12f
#define UPMIX_COS30 0.8660254037844386f
// 1/1.5: Hann^2 at 75 % overlap sums to 1.5
#define UPMIX_OLA_SCALE 0.6666666666666667f

// ============================================================================
// init helpers
// ============================================================================
static unsigned int upmixRandState = FX_UPMIX_RANDOM_SEED;
static float upmixRandUniform() {
	upmixRandState = upmixRandState * 1664525u + 1013904223u;
	return (float)(upmixRandState >> 8) * (1.0f / 16777216.0f); // [0, 1)
}
static float upmixRandGauss() {
	// sum of 4 uniforms -> mean 2, var 4/12 -> normalise to unit variance
	float s = upmixRandUniform() + upmixRandUniform() + upmixRandUniform() + upmixRandUniform();
	return (s - 2.0f) * 1.7320508f;
}

// raised cosine over one octave in log2(f), centred at fc: 0 below, 1 above
static float upmixSoftStep(float f, float fc) {
	if (f <= 0.0f) return 0.0f;
	float t = logf(f / fc) * 1.44269504f; // -0.5 .. +0.5 is the transition
	if (t <= -0.5f) return 0.0f;
	if (t >= 0.5f) return 1.0f;
	return 0.5f + 0.5f * sinf(3.14159265f * t);
}

void fxUpmixerInit(float* bufIn[], float* bufOut[]) {
	_bufIn[0] = bufIn[0]; // input left
	_bufIn[1] = bufIn[1]; // input right
	_bufOut[0] = bufOut[0]; // left
	_bufOut[1] = bufOut[1]; // right
	_bufOut[2] = bufOut[2]; // center
	_bufOut[3] = bufOut[3]; // back-left
	_bufOut[4] = bufOut[4]; // back-right
	_bufOut[5] = bufOut[5]; // LFE

	// periodic Hann (gen_hanning() is the symmetric N-1 version and not exactly COLA)
	for (int i = 0; i < N_FFT; i++) {
		upmixWindow[i] = 0.5f - 0.5f * cosf(2.0f * 3.14159265358979f * (float)i / (float)N_FFT);
	}
	twidfftf(&upmixTwid_re[0], &upmixTwid_im[0], N_FFT);

	memset(upmixInRing, 0, sizeof(upmixInRing));
	memset(upmixOla, 0, sizeof(upmixOla));
	memset(upmixPowL, 0, sizeof(upmixPowL));
	memset(upmixPowR, 0, sizeof(upmixPowR));
	upmixInPos = 0;
	upmixOlaPos = 0;
	upmixSlot = 0;

	// recursive power smoothing per hop: lambda = exp(-H / (fs * tau))
	if (FX_UPMIX_POWER_TAU_MS > 0.0f) {
		upmixLambda = expf(-(float)FX_UPMIX_HOP / ((float)FX_UPMIXER_SAMPLING_RATE * FX_UPMIX_POWER_TAU_MS * 0.001f));
	} else {
		upmixLambda = 0.0f;
	}
	upmixOneMinusLambda = 1.0f - upmixLambda;

	// ambient phase difference dBeta (4.11-4.13): ICC of the ambience = cos(dBeta)
	upmixHarRe = cosf(FX_UPMIX_AMBIENT_PHASE_DEG * 3.14159265358979f / 180.0f);
	upmixHarIm = sinf(FX_UPMIX_AMBIENT_PHASE_DEG * 3.14159265358979f / 180.0f);

	// static per-bin gains
	upmixRandState = FX_UPMIX_RANDOM_SEED;
	for (int k = 0; k < FX_UPMIX_BINS; k++) {
		float f = (float)k * (float)FX_UPMIXER_SAMPLING_RATE / (float)N_FFT;

		// band weight: 1 inside [LOW, HIGH], soft one-octave transitions
		float w = upmixSoftStep(f, FX_UPMIX_BAND_LOW_HZ) * (1.0f - upmixSoftStep(f, FX_UPMIX_BAND_HIGH_HZ));
		if ((k == 0) || (k == N_HALF)) w = 0.0f; // DC and Nyquist always bypass

		// decorrelation strength gamma(f): flat top, 2nd order roll-off at both ends
		float rl = f / FX_UPMIX_DECORR_LOW_HZ;
		float rh = f / FX_UPMIX_DECORR_HIGH_HZ;
		float gamma = FX_UPMIX_DECORR_GAMMA * (rl * rl / (1.0f + rl * rl)) / (1.0f + rh * rh);

		// rear filter (5.16): high shelf * (atan(gamma * R) / pi + 0.5); front = 1 - rear (5.17)
		// independent random sequences for the left and the right side
		float rs = f / FX_UPMIX_REAR_SHELF_HZ;
		rs = rs * rs * rs * rs;
		float shelf = (1.0f + FX_UPMIX_REAR_SHELF_GAIN * rs) / (1.0f + rs);
		upmixBinW[k] = w;
		for (int side = 0; side < 2; side++) {
			float hRear = shelf * (atanf(gamma * upmixRandGauss()) * 0.31830988618f + 0.5f);
			float hFront = 1.0f - hRear;
			upmixBinF[side][k] = w * FX_UPMIX_GAIN_AMB_FRONT * hFront;
			upmixBinR[side][k] = w * FX_UPMIX_GAIN_AMB_REAR * hRear;
		}
	}

	for (int i = 0; i < FX_UPMIXER_BUFFER_SIZE; i++) {
		delayLineBackLeft[i] = 0.0f;
		delayLineBackRight[i] = 0.0f;
	}
	delayLineHead = 0;

	// LFE: RBJ lowpass, Q = 1/sqrt(2)
	memset(lfeDelay, 0, sizeof(lfeDelay));
	lfeDelayPos = 0;
	{
		float w0 = 2.0f * 3.14159265358979f * FX_UPMIX_LFE_CUTOFF_HZ / (float)FX_UPMIXER_SAMPLING_RATE;
		float cw = cosf(w0);
		float alpha = sinf(w0) * 0.70710678f; // sin(w0) / (2*Q)
		float a0inv = 1.0f / (1.0f + alpha);
		lfeB0 = 0.5f * (1.0f - cw) * a0inv;
		lfeB1 = (1.0f - cw) * a0inv;
		lfeB2 = lfeB0;
		lfeA1 = -2.0f * cw * a0inv;
		lfeA2 = (1.0f - alpha) * a0inv;
		lfeZ1 = 0.0f;
		lfeZ2 = 0.0f;
	}
}

// ============================================================================
// block work
// ============================================================================

// copy the last N input samples (oldest first) windowed into A/B and run the FFT
static void upmixAnalysis() {
	int n1 = N_FFT - upmixInPos; // samples from upmixInPos to end of ring
	for (int ch = 0; ch < 2; ch++) {
		float* dst = (ch == 0) ? &upmixA_re[0] : &upmixB_re[0];
		const float* src = &upmixInRing[ch][0];
		for (int i = 0; i < n1; i++) {
			dst[i] = src[upmixInPos + i] * upmixWindow[i];
		}
		for (int i = n1; i < N_FFT; i++) {
			dst[i] = src[i - n1] * upmixWindow[i];
		}
	}
	memset(upmixA_im, 0, sizeof(upmixA_im));
	memset(upmixB_im, 0, sizeof(upmixB_im));

	rfftf_2(&upmixA_re[0], &upmixA_im[0], &upmixB_re[0], &upmixB_im[0], &upmixTwid_re[0], &upmixTwid_im[0], N_FFT);
}

// write one bin of the three packed output spectra (Y = a + j*b with a, b Hermitian)
// a = (ar, ai), b = (br, bi):  Y[k] = (ar - bi) + j(ai + br),  Y[N-k] = (ar + bi) + j(br - ai)
#define UPMIX_PACK(RE, IM, k, ar, ai, br, bi) \
	RE[k] = (ar) - (bi); \
	IM[k] = (ai) + (br); \
	RE[N_FFT - (k)] = (ar) + (bi); \
	IM[N_FFT - (k)] = (br) - (ai);

// DC / Nyquist: purely real, bypass only (w = 0 there)
static void upmixEdgeBin(int k) {
	float xl = upmixA_re[k] * UPMIX_OLA_SCALE;
	float xr = upmixB_re[k] * UPMIX_OLA_SCALE;
	upmixA_re[k] = xl;
	upmixA_im[k] = xr;  // L + j*R
	upmixB_re[k] = 0.0f;
	upmixB_im[k] = 0.0f; // C + j*BL
	upmixC_re[k] = 0.0f;
	upmixC_im[k] = 0.0f; // BR
}

static void upmixProcessBins(int k0, int k1) {
	const float lam = upmixLambda;
	const float oml = upmixOneMinusLambda;

	for (int k = k0; k < k1; k++) {
		// input spectra (OLA normalisation folded in here)
		float a = upmixA_re[k] * UPMIX_OLA_SCALE; // XL
		float b = upmixA_im[k] * UPMIX_OLA_SCALE;
		float c = upmixB_re[k] * UPMIX_OLA_SCALE; // XR
		float d = upmixB_im[k] * UPMIX_OLA_SCALE;

		// 1) power, recursive smoothing (4.17)
		float pL = lam * upmixPowL[k] + oml * (a * a + b * b);
		float pR = lam * upmixPowR[k] + oml * (c * c + d * d);
		upmixPowL[k] = pL;
		upmixPowR[k] = pR;
		pL += UPMIX_EPS; // silence -> centre, avoids 0/0
		pR += UPMIX_EPS;

		// 2) panning coefficients (4.20, 4.21) and position index (4.22)
		float invSum = 1.0f / (pL + pR);
		float gL = sqrtf(pL * invSum);
		float gR = sqrtf(pR * invSum);
		float psi = (gR - gL) / (gR + gL);   // -1 = left ... +1 = right

		// 3) direct / ambient decomposition (4.27, 4.28) with H_AL = 1, H_AR = e^(j*dBeta)
		//    den = H_AR*gL - gR,  |den|^2 = 1 - 2*gL*gR*cos(dBeta) >= 1 for dBeta >= 90 deg
		float denr = upmixHarRe * gL - gR;
		float deni = upmixHarIm * gL;
		float invDen2 = 1.0f / (denr * denr + deni * deni);
		denr *= invDen2;       // conj(den) / |den|^2 = 1/den
		deni = -deni * invDen2;
		float nr = upmixHarRe * a - upmixHarIm * b - c; // H_AR*XL - XR
		float ni = upmixHarRe * b + upmixHarIm * a - d;
		float sr = nr * denr - ni * deni;   // S = (H_AR*XL - XR) / den
		float si = nr * deni + ni * denr;
		float dr = gL * c - gR * a;     // D = gL*XR - gR*XL
		float di = gL * d - gR * b;
		float ar = dr * denr - di * deni;   // A = D / den  (= A_L)
		float ai = dr * deni + di * denr;
		float a2r = upmixHarRe * ar - upmixHarIm * ai; // A_R = H_AR * A
		float a2i = upmixHarRe * ai + upmixHarIm * ar;

		// 4) VBAP on C (0 deg) and L/R (+-30 deg), source angle asin(0.5*Psi) (5.1, 5.2)
		float ap = fabsf(psi);
		float gSide = ap;
		float gCen = sqrtf(1.0f - 0.25f * ap * ap) - UPMIX_COS30 * ap;
		float nrm = 1.0f / sqrtf(gCen * gCen + gSide * gSide);
		float w = upmixBinW[k];
		float wd = w * FX_UPMIX_GAIN_DIRECT * nrm;
		gSide *= wd;
		gCen *= wd;
		float gLv = (psi < 0.0f) ? gSide : 0.0f;
		float gRv = (psi < 0.0f) ? 0.0f : gSide;

		// 5) ambience A_L = A, A_R = H_AR*A, split front/rear (independent filters per side)
		float kfL = upmixBinF[0][k];
		float krL = upmixBinR[0][k];
		float kfR = upmixBinF[1][k];
		float krR = upmixBinR[1][k];
		float byp = 1.0f - w;

		float Lr = gLv * sr + kfL * ar + byp * a;
		float Li = gLv * si + kfL * ai + byp * b;
		float Rr = gRv * sr + kfR * a2r + byp * c;
		float Ri = gRv * si + kfR * a2i + byp * d;
		float Cr = gCen * sr;
		float Ci = gCen * si;
		float BLr = krL * ar;
		float BLi = krL * ai;
		float BRr = krR * a2r;
		float BRi = krR * a2i;

		// pack: A <- L + j*R, B <- C + j*BL, C <- BR (in place: only k <= N/2 is read)
		UPMIX_PACK(upmixA_re, upmixA_im, k, Lr, Li, Rr, Ri);
		UPMIX_PACK(upmixB_re, upmixB_im, k, Cr, Ci, BLr, BLi);
		UPMIX_PACK(upmixC_re, upmixC_im, k, BRr, BRi, 0.0f, 0.0f);
	}
}

// overlap-add of the three IFFT results into the ring accumulators
static void upmixOverlapAdd() {
	// the segment that was played during the last hop is free now -> becomes the new tail
	for (int ch = 0; ch < 5; ch++) {
		memset(&upmixOla[ch][upmixOlaPos], 0, FX_UPMIX_HOP * sizeof(float));
	}
	upmixOlaPos = (upmixOlaPos + FX_UPMIX_HOP) & N_MASK;

	const float* src[5] = {&upmixA_re[0], &upmixA_im[0], &upmixB_re[0], &upmixB_im[0], &upmixC_re[0]};
	int n1 = N_FFT - upmixOlaPos;
	for (int ch = 0; ch < 5; ch++) {
		float* acc = &upmixOla[ch][0];
		const float* y = src[ch];
		for (int i = 0; i < n1; i++) {
			acc[upmixOlaPos + i] += y[i] * upmixWindow[i];
		}
		for (int i = n1; i < N_FFT; i++) {
			acc[i - n1] += y[i] * upmixWindow[i];
		}
	}
}

static void upmixDoWork(int slot) {
	if (slot <= N_CHUNKS) {
		// slots 1 .. N_CHUNKS: bins 1 .. N/2-1 in N_CHUNKS parts, edge bins in the first part
		const int perChunk = (N_HALF - 1 + N_CHUNKS - 1) / N_CHUNKS;
		int k0 = 1 + (slot - 1) * perChunk;
		int k1 = k0 + perChunk;
		if (k1 > N_HALF) k1 = N_HALF;
		if (slot == 1) {
			upmixEdgeBin(0);
			upmixEdgeBin(N_HALF);
		}
		if (k0 < k1) upmixProcessBins(k0, k1);
	} else if (slot == N_CHUNKS + 1) {
		ifftf(&upmixA_re[0], &upmixA_im[0], &upmixTmp_re[0], &upmixTmp_im[0], &upmixTwid_re[0], &upmixTwid_im[0], N_FFT);
	} else if (slot == N_CHUNKS + 2) {
		ifftf(&upmixB_re[0], &upmixB_im[0], &upmixTmp_re[0], &upmixTmp_im[0], &upmixTwid_re[0], &upmixTwid_im[0], N_FFT);
	} else if (slot == N_CHUNKS + 3) {
		ifftf(&upmixC_re[0], &upmixC_im[0], &upmixTmp_re[0], &upmixTmp_im[0], &upmixTwid_re[0], &upmixTwid_im[0], N_FFT);
	} else {
		upmixOverlapAdd(); // last slot
	}
}

// ============================================================================
// called every SAMPLES_IN_BUFFER samples
// ============================================================================
void fxUpmixerProcess() {
	const int slot = upmixSlot;

	// slot 0: snapshot of the last N samples (before new input is written) + FFT
	if (slot == 0) {
		upmixAnalysis();
	}

	// write new input into the ring
	memcpy(&upmixInRing[0][upmixInPos], _bufIn[0], SAMPLES_IN_BUFFER * sizeof(float));
	memcpy(&upmixInRing[1][upmixInPos], _bufIn[1], SAMPLES_IN_BUFFER * sizeof(float));
	upmixInPos = (upmixInPos + SAMPLES_IN_BUFFER) & N_MASK;

	// output: finished samples of the previous frame
	const int o = upmixOlaPos + slot * SAMPLES_IN_BUFFER;
	memcpy(_bufOut[0], &upmixOla[0][o], SAMPLES_IN_BUFFER * sizeof(float)); // left
	memcpy(_bufOut[1], &upmixOla[1][o], SAMPLES_IN_BUFFER * sizeof(float)); // right
	memcpy(_bufOut[2], &upmixOla[2][o], SAMPLES_IN_BUFFER * sizeof(float)); // center

	// rear delay
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		delayLineBackLeft[delayLineHead] = upmixOla[3][o + s];
		delayLineBackRight[delayLineHead] = upmixOla[4][o + s];
		delayLineHead++;
		if (delayLineHead == FX_UPMIXER_BUFFER_SIZE) {
			delayLineHead = 0;
		}
	}
	int tailL = delayLineHead - SAMPLES_IN_BUFFER - (FX_UPMIXER_DELAY_BACKLEFT_MS * FX_UPMIXER_SAMPLING_RATE / 1000);
	int tailR = delayLineHead - SAMPLES_IN_BUFFER - (FX_UPMIXER_DELAY_BACKRIGHT_MS * FX_UPMIXER_SAMPLING_RATE / 1000);
	if (tailL < 0) {
		tailL += FX_UPMIXER_BUFFER_SIZE;
	}
	if (tailR < 0) {
		tailR += FX_UPMIXER_BUFFER_SIZE;
	}
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		_bufOut[3][s] = delayLineBackLeft[tailL++];
		if (tailL == FX_UPMIXER_BUFFER_SIZE) {
			tailL = 0;
		}
		_bufOut[4][s] = delayLineBackRight[tailR++];
		if (tailR == FX_UPMIXER_BUFFER_SIZE) {
			tailR = 0;
		}
	}

	// LFE: delayed by the STFT latency, then 2nd order lowpass (TDF-II)
	#pragma loop_count(SAMPLES_IN_BUFFER)
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		float x = lfeDelay[lfeDelayPos];
		lfeDelay[lfeDelayPos] = (_bufIn[0][s] + _bufIn[1][s]) * 0.5f;
		lfeDelayPos++;
		if (lfeDelayPos == FX_UPMIX_LATENCY) {
			lfeDelayPos = 0;
		}

		float y = lfeB0 * x + lfeZ1;
		lfeZ1 = lfeB1 * x - lfeA1 * y + lfeZ2;
		lfeZ2 = lfeB2 * x - lfeA2 * y;
		_bufOut[5][s] = y;
	}

	// block work of this slot (slot 0 did the FFT above)
	if (slot != 0) {
		upmixDoWork(slot);
	}

	upmixSlot = slot + 1;
	if (upmixSlot == FX_UPMIX_SLOTS) {
		upmixSlot = 0;
	}
}

#endif
