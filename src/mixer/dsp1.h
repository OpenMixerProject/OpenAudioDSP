/*****************************************************************************
 * dsp1.h - state of the mixing engine (DSP1)
 *****************************************************************************/

#ifndef __DSP1_H__
#define __DSP1_H__

#include "version.h"
#include "defines.h"
#include "openaudiodsp/compressor.h"
#include "openaudiodsp/gate.h"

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
	// ---- channel strip: lowcut (input channels + AUX) ----
	bool lowcutEnable[CHANNELS_WITH_LOWCUT];
	float lowcutCoeff[CHANNELS_WITH_LOWCUT];
	float lowcutStatesInput[CHANNELS_WITH_LOWCUT];
	float lowcutStatesOutput[CHANNELS_WITH_LOWCUT];

	#if USE_HIGHCUT == 1
	float highcutCoeff[CHANNELS_WITH_LOWCUT];
	float highcutStates[CHANNELS_WITH_LOWCUT];
	#endif

	// ---- channel strip: gate and compressor (input channels 1-32) ----
	sGate dspChannelGate[MAX_CHAN_FULLFEATURED];
	sGateState gateState[MAX_CHAN_FULLFEATURED];

	bool compressorEnable[MAX_CHAN_FULLFEATURED];
	sCompressor dspChannelCompressor[MAX_CHAN_FULLFEATURED];
	sCompressorState compressorState[MAX_CHAN_FULLFEATURED];

	// ---- channel strip: 4-band EQ (coefficients are in peqCoeffs_4BD_EQ in PM) ----
	bool eqActive[CHANNELS_WITH_4BD_EQ];
	float peqStates_4BD_EQ[CHANNELS_WITH_4BD_EQ][2 * EQ_4BD_BANDS]; // biquad states in data memory

	// ---- bus strip: 6-band EQ + compressor for mixbus, matrix and main (see BUS_INDEX_xxx) ----
	bool busEqActive[CHANNELS_WITH_6BD_EQ];
	float peqStates_6BD_EQ[CHANNELS_WITH_6BD_EQ][2 * EQ_6BD_BANDS]; // biquad states in data memory
	bool busCompressorEnable[CHANNELS_WITH_6BD_EQ];
	sCompressor busCompressor[CHANNELS_WITH_6BD_EQ];
	sCompressorState busCompressorState[CHANNELS_WITH_6BD_EQ];

	// ---- volume-settings (index 0..47: channels + FX returns, 48..63: mix busses) ----
	float trim[MAX_CHAN_FPGA]; // in p.u. (software trim of the input channels)
	float channelVolume[MAIN_SEND_SOURCES]; // in p.u. (smoothed)
	float channelVolumeSet[MAIN_SEND_SOURCES]; // in p.u. (target)
	short channelSendMixbusTapPoint[MAX_MIXBUS][CHANNELS_WITH_FADER]; // received, but all sends are pre-fader at the moment
	bool mixbusActive[MAX_MIXBUS]; // true if at least one channel sends to this mix bus

	#if DEBUG_DISABLE_MATRIX == 0
		float sendMatrixVolume[MAX_MATRIX][MAX_MIXBUS + MAX_MAIN];
		short sendMatrixTapPoint[MAX_MATRIX][MAX_MIXBUS + MAX_MAIN];

		float matrixVolume[MAX_MATRIX];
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
extern float pm mixbusSendVolume[MAX_MIXBUS][CHANNELS_WITH_FADER]; // gain from channel to mix bus (pre-fader)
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
