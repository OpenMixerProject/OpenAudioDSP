#ifndef __FXSPECIALUPMIXER1_H_
#define __FXSPECIALUPMIXER1_H_

#include "dsp2.h"

#if USE_SPECIAL_UPMIXER == 1

// ============================================================================
// Stereo -> 5.1 upmixer after S. Kraft (HSU Hamburg), Dissertation Ch. 4/5
// (STFT variant): power-based panning estimation, lossless direct/ambient
// decomposition, VBAP repanning on L/C/R, complementary ambience decorrelation.
// ============================================================================

#define FX_UPMIXER_SAMPLING_RATE		48000

// ---- STFT --------------------------------------------------------------------
// 512  -> 93.75 Hz bins, latency 640 samples (13.3 ms), ~48 kB RAM
// 1024 -> 46.9 Hz bins,  latency 1280 samples (26.7 ms), ~92 kB RAM
// Kraft uses 2048 @ 44.1 kHz. 64 (old version) is far too coarse: 750 Hz bins.
// Requirement: (FX_UPMIX_WINDOW_LEN / 4) / SAMPLES_IN_BUFFER >= 6
#define FX_UPMIX_WINDOW_LEN				512
#define FX_UPMIX_HOP					(FX_UPMIX_WINDOW_LEN / 4)		// 75 % overlap, Hann/Hann is COLA (sum = 1.5)
#define FX_UPMIX_BINS					(FX_UPMIX_WINDOW_LEN / 2 + 1)
#define FX_UPMIX_SLOTS					(FX_UPMIX_HOP / SAMPLES_IN_BUFFER)	// callbacks per hop, work is spread over them
#define FX_UPMIX_LATENCY				(FX_UPMIX_WINDOW_LEN + FX_UPMIX_HOP)

// ---- panning estimation (Kraft 4.3 / 4.4.3) ------------------------------------
// recursive smoothing of the bin power. Kraft: lambda = 0.3..0.5 at H=512/44.1 kHz,
// i.e. tau ~ 10..16 ms. 0.0f = no smoothing (best time resolution, more "nervous").
#define FX_UPMIX_POWER_TAU_MS			12.0f

// ---- ambient phase difference dBeta (Kraft 4.2.1, 4.11-4.13), 90..180 deg ----
// ICC(ambience) = cos(dBeta). 90 = ICC 0 (Kraft STFT default), 180 = M/S-like
// (Kraft time-domain paper). Larger values send less diffuse sound to the center.
#define FX_UPMIX_AMBIENT_PHASE_DEG		90.0f

// ---- processed band (Kraft 5.5): outside of it the bins go 1:1 to front L/R -----
#define FX_UPMIX_BAND_LOW_HZ			100.0f
#define FX_UPMIX_BAND_HIGH_HZ			12000.0f

// ---- ambience decorrelation front/rear (Kraft 5.4.2 / 5.4.4) --------------------
#define FX_UPMIX_DECORR_GAMMA			4.0f		// decorrelation strength (0 = none, ~100 = binary)
#define FX_UPMIX_DECORR_LOW_HZ			300.0f		// gamma rolls off below ...
#define FX_UPMIX_DECORR_HIGH_HZ			10000.0f	// ... and above
#define FX_UPMIX_REAR_SHELF_HZ			8000.0f		// rear high-shelf damping
#define FX_UPMIX_REAR_SHELF_GAIN		0.25f		// -12 dB
#define FX_UPMIX_RANDOM_SEED			0x1234567u

// ---- remix gains (Kraft 5.5) --------------------------------------------------
#define FX_UPMIX_GAIN_DIRECT			1.0f
#define FX_UPMIX_GAIN_AMB_FRONT			1.0f
#define FX_UPMIX_GAIN_AMB_REAR			1.0f

// ---- rear delay (precedence effect, keeps the front image stable) ---------------
#define FX_UPMIXER_DELAY_BACKLEFT_MS	13
#define FX_UPMIXER_DELAY_BACKRIGHT_MS	17
#define FX_UPMIXER_DELAY_MS_MAX			17
#define FX_UPMIXER_BUFFER_SIZE			((FX_UPMIXER_SAMPLING_RATE * FX_UPMIXER_DELAY_MS_MAX) / 1000 + SAMPLES_IN_BUFFER)

// ---- LFE: (L+R)/2, 2nd order Butterworth lowpass, latency compensated ---------
#define FX_UPMIX_LFE_CUTOFF_HZ			120.0f

// function prototypes
void fxUpmixerInit(float* inBuf[], float* outBuf[]);
void fxUpmixerProcess();

#endif

#endif /* FXSPECIALUPMIXER1_H_ */
