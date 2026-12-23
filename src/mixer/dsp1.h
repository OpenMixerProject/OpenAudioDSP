/*****************************************************************************
 * dsp1.h - state of the mixing engine (DSP1)
 *****************************************************************************/

#ifndef __DSP1_H__
#define __DSP1_H__

#include "version.h"
#include "defines.h"
#include "openaudiodsp/dynamics.h"

// general includes
#include <stdio.h>     				// Get declaration of puts and definition of NULL
#include <stdint.h>    				// Get definition of uint32_t
#include <stdbool.h>
#include <assert.h>    				// Get the definition of support for standard C asserts
#include <builtins.h>  				// Get definitions of compiler built-in functions
#include <math.h>
#include <string.h>
#include <matrix.h>
#include <vector.h>
#include <stats.h>

// include for fir, iir, biquad, fft, etc.
#include <filter.h>                 // vectorized version
//#include <filters.h>              // scalar version for fir, iir, biquad
//#include <trans.h>                // scalar version for fft
#include <window.h>

#ifdef DO_CYCLE_COUNTS
#include <cycle_count.h>
#endif

// global variables
extern volatile uint32_t cyclemap[CYCLEMAP_SIZE];

// state of a delay line in the external SDRAM (input- or output-delay of one channel)
typedef struct {
	int delaySamples;	// requested delay in samples (0 = no delay, the SDRAM is not used at all)
	int validSamples;	// samples written since the delay was switched on (warm-up of the delay line)
} sDelayLine;

typedef struct
{
	// ---- channel strip: lowcut (input channels + AUX, coefficients are in lowcutCoeffs in PM) ----
	bool lowcutEnable[CHANNELS_WITH_LOWCUT];
	#if FEATURE_LOWCUT_SLOPES == 1
	float lowcutStates[CHANNELS_WITH_LOWCUT][4]; // two biquads
	#else
	float lowcutCoeff[CHANNELS_WITH_LOWCUT];
	float lowcutStatesInput[CHANNELS_WITH_LOWCUT];
	float lowcutStatesOutput[CHANNELS_WITH_LOWCUT];
	#endif

	// ---- channel strip: gate and compressor (input channels 1-32), two channels per element ----
	bool gateEnable[MAX_CHAN_FULLFEATURED];
	sDynamicsPair gate[MAX_CHAN_FULLFEATURED / 2];
	#if FEATURE_GATE_KEYSOURCE == 1
	const float* gateKeySource[MAX_CHAN_FULLFEATURED]; // signals of the detectors
	#endif

	bool compressorEnable[MAX_CHAN_FULLFEATURED];
	sDynamicsPair compressor[MAX_CHAN_FULLFEATURED / 2];

	// ---- channel strip: 4-band EQ (coefficients are in peqCoeffs_4BD_EQ in PM) ----
	bool eqActive[CHANNELS_WITH_4BD_EQ];
	float peqStates_4BD_EQ[CHANNELS_WITH_4BD_EQ][2 * EQ_4BD_BANDS]; // biquad states in data memory

	// ---- bus strip: 6-band EQ + compressor for mixbus, matrix and main (see BUS_INDEX_xxx) ----
	bool busEqActive[CHANNELS_WITH_6BD_EQ];
	float peqStates_6BD_EQ[CHANNELS_WITH_6BD_EQ][2 * EQ_6BD_BANDS]; // biquad states in data memory
	bool busCompressorEnable[2 * BUS_COMPRESSOR_PAIRS];
	sDynamicsPair busCompressor[BUS_COMPRESSOR_PAIRS];

	// ---- volume-settings (index 0..47: channels + FX returns, 48..63: mix busses) ----
	float trim[MAX_CHAN_FPGA]; // in p.u. (software trim of the input channels)
	float channelVolume[MAIN_SEND_SOURCES]; // in p.u. (smoothed)
	float channelVolumeSet[MAIN_SEND_SOURCES]; // in p.u. (target)
	bool mixbusActive[MAX_MIXBUS]; // true if at least one channel sends to this mix bus

	#if DEBUG_DISABLE_MATRIX == 0
		float matrixVolume[MAX_MATRIX]; // in p.u. (smoothed)
		float matrixVolumeSet[MAX_MATRIX]; // in p.u. (target)
		bool matrixActive[MAX_MATRIX]; // true if at least one bus sends to this matrix
		bool matrixSolo[MAX_MATRIX];
	#endif

	float mainVolumeSet[MAX_MAIN]; // left, right, sub
	float mainVolume[MAX_MAIN]; // left, right, sub
	bool mainLrSolo;
	bool mainSubSolo;

	// ---- routing ----
	float* inputSourcePtr[MAX_CHAN_FPGA];
	float* outputSourcePtr[MAX_CHAN_FPGA + MAX_CHAN_DSP2];
	sDelayLine inputDelay[MAX_CHAN_FPGA];
	sDelayLine outputDelay[MAX_CHAN_FPGA];

	// ---- solo and monitoring ----
	bool dspChannelSolo[MAIN_SEND_SOURCES];
	short monitorChannelTapPoint;
	short monitorMatrixTapPoint;
	short monitorMainTapPoint;
	float monitorVolume;
	bool soloActive;
} sDsp1;

typedef struct
{
	float samplerate;
} sDsp1Settings;

extern sDsp1 dsp;
extern sDsp1Settings dsp_settings;

// Arrays that are read together with audio samples in the inner loops are placed
// in program memory (pm). The SHARC can then fetch a coefficient over the PM bus
// and a sample over the DM bus in the same cycle ("dual memory access").
// The biquad_trans() library function requires its coefficients in pm anyway.
extern float pm peqCoeffs_4BD_EQ[CHANNELS_WITH_4BD_EQ][5 * EQ_4BD_BANDS];
extern float pm peqCoeffs_6BD_EQ[CHANNELS_WITH_6BD_EQ][5 * EQ_6BD_BANDS];
extern float pm mixbusSendVolume[MAX_MIXBUS][MIXBUS_SEND_SOURCES]; // gain from channel to mix bus (pre-fader)
#if FEATURE_LOWCUT_SLOPES == 1
extern float pm lowcutCoeffs[CHANNELS_WITH_LOWCUT][10]; // two biquads per channel
#endif
#if DEBUG_DISABLE_MATRIX == 0
extern float pm matrixSendVolume[MAX_MATRIX][MATRIX_SEND_SOURCES]; // gain from mix bus 1-16, main left, right, sub to the matrices
#endif
extern float pm mainSendVolume[MAX_MAIN][MAIN_SEND_SOURCES]; // gain from channel/mixbus to main left, right, sub (post-fader)

enum eBufferIndex {
    TAP_INPUT,
	TAP_PRE_EQ,
	TAP_POST_EQ,
	TAP_PRE_FADER,
	TAP_POST_FADER,
	TAP_COUNT
};


// function prototypes

void openx32Init(void);

#endif /* __DSP1_H__ */
