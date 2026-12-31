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

  fxDeFeedback v2: neural-netword-based feedback-suppressor with a bank of adaptive notch-filters

  Detection:
    - 1024-point real FFT (Hann) every 512 samples (10.7ms @ 48kHz, 46.9Hz/bin)
    - the FFT is calculated stage-by-stage, one radix-2 stage per audio-block,
      so the CPU-load is spread over the 32 blocks of one hop
    - spectral peaks are tracked over time. For every track 13 features are
      calculated (classic howling-detection-criteria, see van Waterschoot & Moonen,
      "Fifty Years of Acoustic Feedback Control", Proc. IEEE 2011):
        0: level (dBFS)
        1: PAPR  peak-to-average power ratio (dB)
        2: PNPR  peak-to-neighbouring power ratio (dB)
        3: PHPR  peak-to-harmonic power ratio (dB), incl. subharmonic f/2
        4: IPMP  interframe peak magnitude persistence, last 8 frames (0..1)
        5: IPMP  long-term persistence, last 32 frames (0..1)
        6: slope magnitude growth (dB/frame)
        7: frequency deviation over the history (bins)
        8: jitter: level-fluctuation around the trend (dB/frame)
        9: rise: level-increase since the minimum of the last 32 frames (dB)
       10: growth: share of frames with level-increase > 0.5dB (last 16 frames)
       11: age of the track (s, max. 4s)
       12: trend: fast level-EMA (100ms) minus slow level-EMA (1s) (dB)
       Howling starts quiet and grows steadily (fast or very slowly near the
       stability-limit), a musical tone reaches its level within one or two frames.
    - a small neural network (13-8-1) decides if a track is howling.
      The network is trained with TrainNeuralNetwork/v2 (numpy only)
  Suppression:
    - up to 8 notch-filters (peak-filters with negative gain, typ. 1/10 octave)
    - the analysis uses the OUTPUT of the notch-bank. This allows a verification:
      170ms after setting a notch the level at its frequency is compared:
        drop < 2dB                 -> howling continues     -> deepen by 3dB
        drop < notch-depth + 4dB   -> musical tone          -> fast release
        drop larger                -> howling has collapsed -> keep the notch
      If a frequency is detected again within 3s after a fast release
      ("second strike") the notch is kept without verification.
      So false detections cost only a short (~0.2s), shallow (-6dB) notch.
    - floating filters are released after the hold-time, fixed filters stay
    - safety-gain: broadband -6dB if no notch is left or a notch at maximum
      depth can not stop the howling (this is the old gate-idea as last resort)
*/

#include "fxDeFeedback.h"

#if FX_USE_DEFEEDBACK == 1

#include "fxDeFeedback_coeffs.h"

#pragma file_attr("prefersMem=internal") // let the linker know, that all variables should be placed into the internal ram

// 10*log10(P) of a full-scale sine with Hann-window: |X| = N/4 -> P = (N/4)^2
#define DFB_FULLSCALE_DB      (20.0f * 2.40823997f)  // 20*log10(256) = 48.165dB for N = 1024

// FFT twiddles, real FFT unpacking and Hann window use the same table.
static void fillCosTable(float* table) {
	for (int i = 0; i <= DFB_NC; i++) {
		table[i] = cosf(2.0f * M_PI * (float)i / (float)DFB_N);
	}
}

#ifdef DFB_BOOT_TABLE
float fxDeFeedback::_cosTab[DFB_NC + 1];
void fxDeFeedback::initTable() {
	fillCosTable(_cosTab);
}
#endif

#pragma optimize_for_space
fxDeFeedback::fxDeFeedback(int fxSlot, float* bufIn[], float* bufOut[], int channelMode) : fx(fxSlot, bufIn, bufOut, channelMode) {
	// constructor
	// code of constructor of baseclass is called first. So add here only effect-specific things
	_bufIn[0] = bufIn[0];
	_bufIn[1] = bufIn[1];
	_bufOut[0] = bufOut[0];
	_bufOut[1] = bufOut[1];

	// channelMode: 1 = mono, 2 = stereo (fx::_channelMode is a bool and can not distinguish these)
	_stereo = (channelMode >= 2);

#ifndef DFB_BOOT_TABLE
	fillCosTable(_cosTab);
#endif

	// default parameters
	_threshold = 0.77f; // sensitivity 0.5
	_maxDepthDb = -18.0f;
	_Q = 14.42f; // 1/10 octave
	_numFilters = DFB_MAX_NOTCHES;
	_numFixed = 0;
	_holdBlocks = 5 * BLOCKS_PER_SECOND; // 5 s
	_releaseDbBlock = 1.0f / (float)BLOCKS_PER_SECOND; // 1 dB/s
	_safetyEnabled = true;

	resetAll();

#ifdef DFB_PC_TEST
	debugHook = 0;
	debugCtx = 0;
	debugSuppress = true;
	debugFrame = 0;
#endif

	_startup = false; // everything is initialized here already
}

fxDeFeedback::~fxDeFeedback() {
    // destructor
}

void fxDeFeedback::resetAll() {
	memset(_ring, 0, sizeof(_ring));
	memset(_work, 0, sizeof(_work));
	memset(_pow, 0, sizeof(_pow));
	memset(_track, 0, sizeof(_track));
	memset(_notch, 0, sizeof(_notch));
	_ringPos = 0;
	_frameStart = 0;
	_phase = 0;
	_numCand = 0;
	_coeffRR = 0;
	_meanPow = 0.0f;
	_safetyDb = 0.0f;
	_safetyGainLin = 1.0f;
	_safetyHold = 0;
	_frameCnt = 0;
	for (int i = 0; i < DFB_STRIKE_MEM; i++) {
		_strikeFreq[i] = 0.0f;
		_strikeAge[i] = DFB_STRIKE_FRAMES;
	}

	_binHz = dsp.samplerate / (float)DFB_N;
	_kMin = (int)(DFB_F_MIN / _binHz) + 1;
	if (_kMin < 2) _kMin = 2;
	_kMax = (int)(DFB_F_MAX / _binHz);
	if (_kMax > (DFB_NC - 8)) _kMax = DFB_NC - 8;
}

void fxDeFeedback::rxData(float data[], int len) {
	// data received from OMC
	if (len < 8) return;

	float sens = data[0];
	if (sens < 0.0f) sens = 0.0f;
	if (sens > 1.0f) sens = 1.0f;
	_threshold = 0.97f - 0.4f * sens; // 0 -> 0.97 (conservative), 0.5 -> 0.77 (default), 1 -> 0.57 (aggressive)

	_maxDepthDb = data[1];
	if (_maxDepthDb > -3.0f) _maxDepthDb = -3.0f;
	if (_maxDepthDb < -30.0f) _maxDepthDb = -30.0f;

	// bandwidth in octaves -> Q
	float bw = data[2];
	if (bw < 0.02f) bw = 0.02f;
	if (bw > 0.5f) bw = 0.5f;
	float p = expf(bw * 0.69314718f);
	_Q = sqrtf(p) / (p - 1.0f);

	_numFilters = (int)data[3];
	if (_numFilters < 1) _numFilters = 1;
	if (_numFilters > DFB_MAX_NOTCHES) _numFilters = DFB_MAX_NOTCHES;

	_numFixed = (int)data[4];
	if (_numFixed < 0) _numFixed = 0;
	if (_numFixed > _numFilters) _numFixed = _numFilters;

	float hold = data[5];
	if (hold < 0.5f) hold = 0.5f;
	if (hold > 600.0f) hold = 600.0f;
	_holdBlocks = (int)(hold * dsp.samplerate / (float)SAMPLES_IN_BUFFER);

	float rel = data[6];
	if (rel < 0.1f) rel = 0.1f;
	if (rel > 20.0f) rel = 20.0f;
	_releaseDbBlock = rel * (float)SAMPLES_IN_BUFFER / dsp.samplerate;

	_safetyEnabled = (data[7] > 0.5f);

	// filters above the new limit are switched off, all coefficients are recalculated (new Q)
	for (int i = 0; i < DFB_MAX_NOTCHES; i++) {
		if (i >= _numFilters) {
			_notch[i].active = false;
		}
		_notch[i].dirty = true;
	}

	if ((len >= 9) && (data[8] > 0.5f)) {
		resetAll();
	}
}

float fxDeFeedback::powToDb(float p) {
	return 10.0f * log10f(p + 1e-20f) - DFB_FULLSCALE_DB;
}

#pragma optimize_for_speed

// ===========================================================================
// analysis: Hann-window + packing of 2 real samples into one complex value
// (z[n] = x[2n] + j*x[2n+1]) + bit-reversal for the in-place radix-2 FFT
// ===========================================================================
void fxDeFeedback::windowAndPack(int nStart, int nEnd) {
	// bit-reversed index of nStart
	int r = 0;
	for (int b = 0; b < DFB_NC_LOG2; b++) {
		if (nStart & (1 << b)) r |= (1 << (DFB_NC_LOG2 - 1 - b));
	}

	for (int n = nStart; n < nEnd; n++) {
		int i0 = 2 * n;
		int i1 = i0 + 1;
		// Hann: w(i) = 0.5 - 0.5*cos(2*pi*i/N), cos symmetric around N/2
		float w0 = 0.5f - 0.5f * _cosTab[(i0 <= DFB_NC) ? i0 : (DFB_N - i0)];
		float w1 = 0.5f - 0.5f * _cosTab[(i1 <= DFB_NC) ? i1 : (DFB_N - i1)];
		_work[2 * r]     = w0 * _ring[(_frameStart + i0) & (DFB_N - 1)];
		_work[2 * r + 1] = w1 * _ring[(_frameStart + i1) & (DFB_N - 1)];

		// increment bit-reversed counter
		int bit = DFB_NC >> 1;
		while (r & bit) {
			r ^= bit;
			bit >>= 1;
		}
		r |= bit;
	}
}

// one radix-2 decimation-in-time stage (stage = 1...DFB_NC_LOG2)
void fxDeFeedback::fftStage(int stage) {
	int m = 1 << stage;
	int half = m >> 1;
	int tStep = (DFB_NC / m) * 2; // twiddle W_NC^k = W_N^(2k) -> index into the N-table

	for (int j = 0; j < half; j++) {
		float wr = cosT(j * tStep);
		float wi = -sinT(j * tStep);
		for (int g = j; g < DFB_NC; g += m) {
			float* a = &_work[2 * g];
			float* b = &_work[2 * (g + half)];
			float tr = wr * b[0] - wi * b[1];
			float ti = wr * b[1] + wi * b[0];
			b[0] = a[0] - tr;
			b[1] = a[1] - ti;
			a[0] += tr;
			a[1] += ti;
		}
	}
}

// split the complex FFT of the packed signal into the spectrum of the real signal
// X[k] = E[k] + W_N^k * O[k], with E = (Z[k] + Z*[NC-k]) / 2, O = (Z[k] - Z*[NC-k]) / 2j
void fxDeFeedback::unpackPower(int kStart, int kEnd) {
	for (int k = kStart; k < kEnd; k++) {
		int k1 = k & (DFB_NC - 1);
		int k2 = (DFB_NC - k) & (DFB_NC - 1);
		float zr = _work[2 * k1];
		float zi = _work[2 * k1 + 1];
		float nr = _work[2 * k2];
		float ni = -_work[2 * k2 + 1]; // conjugate

		float er = 0.5f * (zr + nr);
		float ei = 0.5f * (zi + ni);
		float dr = zr - nr;
		float di = zi - ni;
		float orr = 0.5f * di;   // (dr + j*di) / 2j
		float oi = -0.5f * dr;

		float c = cosT(k);
		float s = -sinT(k);
		float xr = er + (c * orr - s * oi);
		float xi = ei + (c * oi + s * orr);
		_pow[k] = xr * xr + xi * xi;
	}
}

// The following functions run only once per analysis-frame or on changes: small code is more important
#pragma optimize_for_space

// ===========================================================================
// peak-picking: local maxima with sufficient peak-to-neighbour ratio
// ===========================================================================
void fxDeFeedback::findPeaks() {
	float sum = 0.0f;
	float minPow = 1e-20f;
	{
		// DFB_MIN_LEVEL_DB as power-value
		float db = DFB_MIN_LEVEL_DB + DFB_FULLSCALE_DB;
		minPow = helperFcn_pow10(db * 0.1f);
	}
	float pnprLin = helperFcn_pow10(DFB_MIN_PNPR_DB * 0.1f);

	_numCand = 0;
	for (int k = _kMin; k <= _kMax; k++) {
		float p = _pow[k];
		sum += p;
		if ((p > minPow) && (p > _pow[k - 1]) && (p >= _pow[k + 1])) {
			float nb = _pow[k - 6] + _pow[k - 5] + _pow[k - 4] + _pow[k - 3] + _pow[k + 3] + _pow[k + 4] + _pow[k + 5] + _pow[k + 6];
			if (p * 8.0f > pnprLin * nb) {
				// insert into candidate-list sorted by power
				int pos = _numCand;
				while ((pos > 0) && (_candPow[pos - 1] < p)) {
					if (pos < DFB_MAX_CAND) {
						_candPow[pos] = _candPow[pos - 1];
						_candBin[pos] = _candBin[pos - 1];
					}
					pos--;
				}
				if (pos < DFB_MAX_CAND) {
					_candPow[pos] = p;
					_candBin[pos] = k;
					if (_numCand < DFB_MAX_CAND) _numCand++;
				}
			}
		}
	}
	_meanPow = sum / (float)(_kMax - _kMin + 1);
}

// ===========================================================================
// features of a track (see header of this file)
// ===========================================================================
void fxDeFeedback::computeFeatures(sTrack* t, float* x) {
	int k = (int)(t->bin + 0.5f);
	if (k < 7) k = 7;
	if (k > (DFB_NC - 7)) k = DFB_NC - 7;

	float p = _pow[k];
	if (_pow[k - 1] > p) p = _pow[k - 1];
	if (_pow[k + 1] > p) p = _pow[k + 1];
	float pDb = powToDb(p);

	float nb = (_pow[k - 6] + _pow[k - 5] + _pow[k - 4] + _pow[k - 3] + _pow[k + 3] + _pow[k + 4] + _pow[k + 5] + _pow[k + 6]) * 0.125f;

	// harmonics 2f, 3f and subharmonic f/2
	float ph = 0.0f;
	int valid = 0;
	const float mult[3] = {2.0f, 3.0f, 0.5f};
	for (int h = 0; h < 3; h++) {
		int kh = (int)(t->bin * mult[h] + 0.5f);
		if ((kh >= 2) && (kh < (DFB_NBINS - 2))) {
			valid = 1;
			for (int d = -1; d <= 1; d++) {
				if (_pow[kh + d] > ph) ph = _pow[kh + d];
			}
		}
	}

	x[0] = pDb;
	x[1] = 10.0f * log10f((p + 1e-20f) / (_meanPow + 1e-20f));
	x[2] = 10.0f * log10f((p + 1e-20f) / (nb + 1e-20f));
	x[3] = valid ? (10.0f * log10f((p + 1e-20f) / (ph + 1e-20f))) : 30.0f;

	// persistence: number of frames in the history where this track was a peak
	int cnt8 = 0, cnt32 = 0;
	for (int i = 0; i < 32; i++) {
		if (t->hits & (1u << i)) {
			cnt32++;
			if (i < DFB_HIST) cnt8++;
		}
	}
	x[4] = (float)cnt8 / (float)DFB_HIST;
	x[5] = (float)cnt32 * (1.0f / 32.0f);

	// magnitude slope over the last 3 frames (t->lvl[0] contains the current level)
	t->lvl[0] = pDb;
	x[6] = (t->lvl[0] - t->lvl[3]) * (1.0f / 3.0f);

	// frequency deviation
	float dev = 0.0f;
	for (int i = 1; i < DFB_HIST; i++) {
		dev += fabsf(t->binHist[i] - t->binHist[0]);
	}
	x[7] = dev / (float)(DFB_HIST - 1);

	// jitter: mean deviation of the level-differences from the mean slope
	float meanD = (t->lvl[0] - t->lvl[DFB_HIST - 1]) * (1.0f / (float)(DFB_HIST - 1));
	float jit = 0.0f;
	for (int i = 0; i < (DFB_HIST - 1); i++) {
		jit += fabsf((t->lvl[i] - t->lvl[i + 1]) - meanD);
	}
	x[8] = jit / (float)(DFB_HIST - 1);

	// rise and growth over the long history
	float mn = t->lvl[0];
	for (int i = 1; i < DFB_HIST_LONG; i++) {
		if (t->lvl[i] < mn) mn = t->lvl[i];
	}
	x[9] = t->lvl[0] - mn;
	int grow = 0;
	for (int i = 0; i < 16; i++) {
		if ((t->lvl[i] - t->lvl[i + 1]) > 0.5f) grow++;
	}
	x[10] = (float)grow * (1.0f / 16.0f);

	// age and slow trend
	x[11] = (float)t->age * ((float)(DFB_HOP_BLOCKS * SAMPLES_IN_BUFFER) / dsp.samplerate);
	t->lvlFast += 0.1f * (pDb - t->lvlFast);
	t->lvlSlow += 0.01f * (pDb - t->lvlSlow);
	x[12] = t->lvlFast - t->lvlSlow;

	// limit the features to the trained range
	const float lo[DFB_NUM_FEATURES] = {-80.0f, -10.0f, -10.0f, -30.0f, 0.0f, 0.0f, -10.0f, 0.0f,  0.0f,  0.0f, 0.0f, 0.0f, -20.0f};
	const float hi[DFB_NUM_FEATURES] = {  6.0f,  60.0f,  60.0f,  30.0f, 1.0f, 1.0f,  10.0f, 2.0f, 20.0f, 60.0f, 1.0f, 4.0f,  20.0f};
	for (int i = 0; i < DFB_NUM_FEATURES; i++) {
		if (x[i] < lo[i]) x[i] = lo[i];
		if (x[i] > hi[i]) x[i] = hi[i];
	}
}

// small MLP: 13 -> 8 (ReLU) -> 1 (sigmoid)
float fxDeFeedback::classify(const float* x) {
	float z[DFB_NUM_FEATURES];
	for (int i = 0; i < DFB_NUM_FEATURES; i++) {
		z[i] = (x[i] - dfb_nn_mean[i]) * dfb_nn_invstd[i];
	}
	float logit = dfb_nn_b2;
	for (int h = 0; h < DFB_NN_HIDDEN; h++) {
		float sum = dfb_nn_b1[h];
		for (int i = 0; i < DFB_NUM_FEATURES; i++) {
			sum += dfb_nn_w1[h][i] * z[i];
		}
		if (sum > 0.0f) {
			logit += dfb_nn_w2[h] * sum;
		}
	}
	if (logit > 30.0f) logit = 30.0f;
	if (logit < -30.0f) logit = -30.0f;
	return 1.0f / (1.0f + expf(-logit));
}

// ===========================================================================
// peak-tracking and decision
// ===========================================================================
void fxDeFeedback::updateTracks() {
	for (int t = 0; t < DFB_MAX_TRACKS; t++) {
		_track[t].matched = false;
	}

	// Step 1: assign candidates to existing tracks or open new tracks
	for (int c = 0; c < _numCand; c++) {
		int k = _candBin[c];

		// parabolic interpolation on the dB-scale
		float a = 10.0f * log10f(_pow[k - 1] + 1e-20f);
		float b = 10.0f * log10f(_pow[k] + 1e-20f);
		float g = 10.0f * log10f(_pow[k + 1] + 1e-20f);
		float den = a - 2.0f * b + g;
		float delta = (den < -1e-6f) ? (0.5f * (a - g) / den) : 0.0f;
		if (delta > 0.5f) delta = 0.5f;
		if (delta < -0.5f) delta = -0.5f;
		float binF = (float)k + delta;

		int best = -1;
		float bestDist = 1.0f;
		for (int t = 0; t < DFB_MAX_TRACKS; t++) {
			if (_track[t].active && !_track[t].matched) {
				float d = fabsf(_track[t].bin - binF);
				if (d < bestDist) {
					bestDist = d;
					best = t;
				}
			}
		}

		if (best < 0) {
			// open a new track: use a free slot or replace the weakest track
			int weakest = -1;
			float weakestLvl = 1000.0f;
			for (int t = 0; t < DFB_MAX_TRACKS; t++) {
				if (!_track[t].active) {
					weakest = t;
					break;
				}
				if (!_track[t].matched && (_track[t].lvl[0] < weakestLvl)) {
					weakestLvl = _track[t].lvl[0];
					weakest = t;
				}
			}
			if (weakest < 0) continue;

			sTrack* tr = &_track[weakest];
			memset(tr, 0, sizeof(sTrack));
			tr->active = true;
			float lvl = powToDb(_pow[k]);
			for (int i = 0; i < DFB_HIST_LONG; i++) {
				tr->lvl[i] = lvl;
			}
			tr->lvlFast = lvl;
			tr->lvlSlow = lvl;
			for (int i = 0; i < DFB_HIST; i++) {
				tr->binHist[i] = binF;
			}
			best = weakest;
		}

		_track[best].bin = binF;
		_track[best].matched = true;
	}

	// Step 2: update all tracks, calculate features and classify
	for (int t = 0; t < DFB_MAX_TRACKS; t++) {
		sTrack* tr = &_track[t];
		if (!tr->active) continue;

		for (int i = DFB_HIST_LONG - 1; i > 0; i--) {
			tr->lvl[i] = tr->lvl[i - 1];
		}
		for (int i = DFB_HIST - 1; i > 0; i--) {
			tr->binHist[i] = tr->binHist[i - 1];
		}
		tr->hits = (tr->hits << 1) | (tr->matched ? 1u : 0u);
		tr->binHist[0] = tr->bin;
		tr->age++;

		if ((tr->hits & ((1u << DFB_HIST) - 1u)) == 0) {
			tr->active = false; // not seen for DFB_HIST frames
			continue;
		}

		float x[DFB_NUM_FEATURES];
		computeFeatures(tr, x);

		float score = 0.0f;
		if (tr->age >= DFB_MIN_AGE) {
			score = classify(x);
		}

#ifdef DFB_PC_TEST
		if (debugHook && (tr->age >= DFB_MIN_AGE)) {
			debugHook(debugCtx, debugFrame, tr->bin * _binHz, x, score);
		}
#endif

		if (tr->cooldown > 0) tr->cooldown--;
		if (score > _threshold) {
			tr->consec++;
		}else{
			tr->consec = 0;
		}

		if ((tr->consec >= DFB_CONSEC_FRAMES) && (tr->cooldown == 0)) {
			triggerNotch(tr->bin * _binHz, x[0]);
			tr->cooldown = DFB_COOLDOWN_FRAMES;
		}
	}

	verifyNotches();
	_frameCnt++;
	for (int i = 0; i < DFB_STRIKE_MEM; i++) {
		if (_strikeAge[i] < DFB_STRIKE_FRAMES) _strikeAge[i]++;
	}

#ifdef DFB_PC_TEST
	debugFrame++;
#endif
}

float fxDeFeedback::levelAt(float freq) {
	int k = (int)(freq / _binHz + 0.5f);
	if (k < 1) k = 1;
	if (k > (DFB_NC - 1)) k = DFB_NC - 1;
	float p = _pow[k];
	if (_pow[k - 1] > p) p = _pow[k - 1];
	if (_pow[k + 1] > p) p = _pow[k + 1];
	return powToDb(p);
}

// verification of new / deepened notches (called once per analysis-frame)
void fxDeFeedback::verifyNotches() {
	for (int i = 0; i < _numFilters; i++) {
		sNotch* n = &_notch[i];
		if (!n->active || n->fastRelease || (n->verifyFrames <= 0)) continue;
		if (--n->verifyFrames > 0) continue;

		float now = levelAt(n->freq);
		float drop = n->refLevelDb - now;
		if (drop < 2.0f) {
			// howling continues -> deepen and verify again
			if (n->targetDb > (_maxDepthDb + 0.01f)) {
				n->targetDb += DFB_DEPTH_STEP_DB;
				if (n->targetDb < _maxDepthDb) n->targetDb = _maxDepthDb;
				n->refLevelDb = now;
				n->verifyFrames = DFB_VERIFY_FRAMES;
			}else if (_safetyEnabled) {
				_safetyHold = DFB_SAFETY_HOLD_BLOCKS;
			}
		}else if (drop < (4.0f - n->targetDb)) {
			// the level dropped only by the notch-depth: this is a musical tone
			if (!n->fixed) {
				n->fastRelease = true;
				// remember the frequency for the "second strike"
				int oldest = 0;
				for (int s = 1; s < DFB_STRIKE_MEM; s++) {
					if (_strikeAge[s] > _strikeAge[oldest]) oldest = s;
				}
				_strikeFreq[oldest] = n->freq;
				_strikeAge[oldest] = 0;
			}
		}
		// else: howling has collapsed -> notch confirmed
	}
}

// ===========================================================================
// notch-controller
// ===========================================================================
void fxDeFeedback::triggerNotch(float freq, float levelDb) {
	float tol = 0.03f * freq;
	if (tol < _binHz) tol = _binHz;

	// Step 1: is there already a notch at this frequency?
	for (int i = 0; i < _numFilters; i++) {
		sNotch* n = &_notch[i];
		if (n->active && (fabsf(n->freq - freq) < tol)) {
			if (n->verifyFrames > 0) return; // verification is running
			if (n->fastRelease) {
				// detected again while releasing: keep the notch
				n->fastRelease = false;
				n->targetDb = n->curDb;
				if (n->targetDb > DFB_INITIAL_DEPTH_DB) n->targetDb = DFB_INITIAL_DEPTH_DB;
			}
			n->holdBlocks = _holdBlocks;
			if (levelDb > (n->refLevelDb - 3.0f)) {
				// howling did not collapse after the last action -> deepen the notch
				n->refLevelDb = levelDb;
				if (n->targetDb > (_maxDepthDb + 0.01f)) {
					n->targetDb += DFB_DEPTH_STEP_DB;
					if (n->targetDb < _maxDepthDb) n->targetDb = _maxDepthDb;
					n->verifyFrames = DFB_VERIFY_FRAMES;
				}else if (_safetyEnabled) {
					_safetyHold = DFB_SAFETY_HOLD_BLOCKS; // maximum depth reached: last resort
				}
			}
			return;
		}
	}

	// Step 2: allocate a new notch
	int numFixedUsed = 0;
	int freeSlot = -1;
	int stealSlot = -1;
	float stealDb = -1000.0f;
	for (int i = 0; i < _numFilters; i++) {
		sNotch* n = &_notch[i];
		if (!n->active) {
			if (freeSlot < 0) freeSlot = i;
		}else if (n->fixed) {
			numFixedUsed++;
		}else if (n->curDb > stealDb) {
			// shallowest floating filter will be replaced if necessary
			stealDb = n->curDb;
			stealSlot = i;
		}
	}

	int slot = (freeSlot >= 0) ? freeSlot : stealSlot;
	if (slot < 0) {
		// all filters are fixed and in use
		if (_safetyEnabled) _safetyHold = DFB_SAFETY_HOLD_BLOCKS;
		return;
	}

	sNotch* n = &_notch[slot];
	memset(n, 0, sizeof(sNotch));
	n->active = true;
	n->fixed = (numFixedUsed < _numFixed);
	n->freq = freq;
	n->targetDb = (DFB_INITIAL_DEPTH_DB < _maxDepthDb) ? _maxDepthDb : DFB_INITIAL_DEPTH_DB;
	n->curDb = 0.0f;
	n->appliedDb = 0.0f;
	n->holdBlocks = _holdBlocks;
	n->dirty = true;
	n->refLevelDb = levelDb;
	n->coeffs[0] = 1.0f; // identity until the first calculation

	// second strike: this frequency failed a verification recently -> trust the detection now
	n->verifyFrames = DFB_VERIFY_FRAMES;
	for (int s = 0; s < DFB_STRIKE_MEM; s++) {
		if ((_strikeAge[s] < DFB_STRIKE_FRAMES) && (fabsf(_strikeFreq[s] - freq) < tol)) {
			n->verifyFrames = 0;
			_strikeAge[s] = DFB_STRIKE_FRAMES;
		}
	}
}

void fxDeFeedback::updateNotches() {
	int updates = 0;

	for (int j = 0; j < DFB_MAX_NOTCHES; j++) {
		int i = (_coeffRR + j) % DFB_MAX_NOTCHES;
		sNotch* n = &_notch[i];
		if (!n->active) continue;

		// release of floating filters after the hold-time
		if (n->fastRelease) {
			n->targetDb = 0.0f;
			n->curDb += DFB_FAST_RELEASE_DB_BLOCK;
			if (n->curDb >= -0.05f) {
				n->active = false;
				continue;
			}
		}else if (!n->fixed) {
			if (n->holdBlocks > 0) {
				n->holdBlocks--;
			}else{
				n->targetDb += _releaseDbBlock;
				if (n->targetDb >= 0.0f) {
					n->targetDb = 0.0f;
					if (n->curDb > -0.05f) {
						n->active = false;
						continue;
					}
				}
			}
		}

		// ramp the gain towards the target
		if (n->curDb > n->targetDb) {
			n->curDb -= DFB_ATTACK_DB_BLOCK;
			if (n->curDb < n->targetDb) n->curDb = n->targetDb;
		}else if (!n->fastRelease) {
			n->curDb = n->targetDb; // release is already slow
		}

		// recalculate coefficients if necessary (limited number per block)
		if ((n->dirty || (fabsf(n->curDb - n->appliedDb) >= DFB_COEFF_STEP_DB)) && (updates < DFB_MAX_COEFF_UPDATES)) {
			helperFcn_calcBiquadCoeffs(1, n->freq, _Q, n->curDb, &n->coeffs[0], dsp.samplerate);
			n->appliedDb = n->curDb;
			n->dirty = false;
			updates++;
		}
	}
	_coeffRR = (_coeffRR + 1) % DFB_MAX_NOTCHES;

	// safety-gain
	if (_safetyHold > 0) {
		_safetyHold--;
		_safetyDb -= 0.1f; // fast attack: 0.1dB/block = 300dB/s
		if (_safetyDb < DFB_SAFETY_DB) _safetyDb = DFB_SAFETY_DB;
	}else if (_safetyDb < 0.0f) {
		_safetyDb += DFB_SAFETY_RELEASE_DB_BLOCK;
		if (_safetyDb > 0.0f) _safetyDb = 0.0f;
	}
}

void fxDeFeedback::analysisStep() {
	switch (_phase) {
		case 0:
			_frameStart = _ringPos; // oldest sample of the current frame
			windowAndPack(0, DFB_NC / 2);
			break;
		case 1:
			windowAndPack(DFB_NC / 2, DFB_NC);
			break;
		case 2: case 3: case 4: case 5: case 6: case 7: case 8: case 9: case 10:
			fftStage(_phase - 1); // stages 1...9
			break;
		case 11:
			unpackPower(0, DFB_NBINS / 2);
			break;
		case 12:
			unpackPower(DFB_NBINS / 2, DFB_NBINS);
			break;
		case 13:
			findPeaks();
			break;
		case 14:
			updateTracks();
			break;
		default:
			break;
	}
	_phase++;
	if (_phase >= DFB_HOP_BLOCKS) _phase = 0;
}

// the realtime-part is optimized for speed again
#pragma optimize_for_speed

// ===========================================================================
// main audio-function (every SAMPLES_IN_BUFFER samples)
// ===========================================================================
void fxDeFeedback::process() {
	int numCh = _stereo ? 2 : 1;

	// Step 1: notch-bank (the input is copied first, as _bufIn and _bufOut may point to the same memory)
	for (int ch = 0; ch < numCh; ch++) {
		float* buf = _bufOut[ch];
		if (buf != _bufIn[ch]) {
			memcpy(buf, _bufIn[ch], SAMPLES_IN_BUFFER * sizeof(float));
		}

#ifdef DFB_PC_TEST
		if (debugSuppress)
#endif
		for (int i = 0; i < DFB_MAX_NOTCHES; i++) {
			sNotch* n = &_notch[i];
			if (!n->active) continue;

			// transposed direct form II
			float b0 = n->coeffs[0];
			float b1 = n->coeffs[1];
			float b2 = n->coeffs[2];
			float a1 = n->coeffs[3]; // already negated
			float a2 = n->coeffs[4]; // already negated
			float s1 = n->state[ch][0];
			float s2 = n->state[ch][1];
			#pragma loop_count(SAMPLES_IN_BUFFER)
			for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
				float x = buf[s];
				float y = b0 * x + s1;
				s1 = b1 * x + a1 * y + s2;
				s2 = b2 * x + a2 * y;
				buf[s] = y;
			}
			n->state[ch][0] = s1;
			n->state[ch][1] = s2;
		}
	}

	// Step 2: feed the analysis-buffer with the (mono) output of the notch-bank
	float* dst = &_ring[_ringPos];
	if (_stereo) {
		#pragma loop_count(SAMPLES_IN_BUFFER)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			dst[s] = (_bufOut[0][s] + _bufOut[1][s]) * (0.5f * INT32_TO_FLOAT_NORM);
		}
	}else{
		#pragma loop_count(SAMPLES_IN_BUFFER)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			dst[s] = _bufOut[0][s] * INT32_TO_FLOAT_NORM;
		}
	}
	_ringPos = (_ringPos + SAMPLES_IN_BUFFER) & (DFB_N - 1);

	// Step 3: one step of the (distributed) analysis
	analysisStep();

	// Step 4: notch-controller (ramps, release, coefficients)
	updateNotches();

	// Step 5: safety-gain (linear interpolation within the block)
	if ((_safetyDb < 0.0f) || (_safetyGainLin < 1.0f)) {
		float gainStart = _safetyGainLin;
		_safetyGainLin = helperFcn_db2lin(_safetyDb);
		float gainInc = (_safetyGainLin - gainStart) * (1.0f / (float)SAMPLES_IN_BUFFER);
		for (int ch = 0; ch < numCh; ch++) {
			float gain = gainStart;
			float* buf = _bufOut[ch];
			#pragma loop_count(SAMPLES_IN_BUFFER)
			for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
				gain += gainInc;
				buf[s] *= gain;
			}
		}
	}

	if (!_stereo) {
		// mono: copy data to second channel
		memcpy(_bufOut[1], _bufOut[0], SAMPLES_IN_BUFFER * sizeof(float));
	}
}

#ifdef DFB_PC_TEST
int fxDeFeedback::debugActiveNotches() {
	int c = 0;
	for (int i = 0; i < DFB_MAX_NOTCHES; i++) {
		if (_notch[i].active) c++;
	}
	return c;
}

void fxDeFeedback::debugFftOnly(const float* x, float* powOut) {
	for (int i = 0; i < DFB_N; i++) _ring[i] = x[i];
	_frameStart = 0;
	windowAndPack(0, DFB_NC);
	for (int s = 1; s <= DFB_NC_LOG2; s++) fftStage(s);
	unpackPower(0, DFB_NBINS);
	for (int k = 0; k < DFB_NBINS; k++) powOut[k] = _pow[k];
}
#endif

#endif
