/*****************************************************************************
 * dsp1.h
 *****************************************************************************/

#ifndef __DSP2_H__
#define __DSP2_H__

#include "version.h"
#include "defines.h"

// general includes
#include <stdio.h>     				// Get declaration of puts and definition of NULL
#include <stdint.h>    				// Get definition of uint32_t
#include <stdlib.h>
#include <assert.h>    				// Get the definition of support for standard C asserts
#include <builtins.h>  				// Get definitions of compiler built-in functions
#include <math.h>
#include <string.h>
#include <matrix.h>
#include <vector.h>
#include <stats.h>

// include for fir, iir, biquad, fft, etc.
#include <filter.h>                 // vectorized version for fir, iir, biquad and more
#include <window.h>
#include <complex.h>

// own helper-functions
#include "helperFcn.h"
#include "fastApproxMath.h"

typedef struct {
	float samplerate;
	// oscillators run as rotating phasors: OMC sends cos/sin of the phase step 2*pi*f/fs
	float oscillatorStepCos[2];
	float oscillatorStepSin[2];
	float oscillatorVolume[2];
	float oscillatorRe[2]; // current phasor state
	float oscillatorIm[2];
} sDsp;

// global variables
extern volatile int audioProcessing;
extern volatile int audioReady;
extern volatile bool spiNewRxDataReady;
extern uint32_t cyclesAudio;
extern uint32_t cyclesMain;
extern uint32_t cyclesTotal;
extern sDsp dsp;
extern float pm peqCoeffs[5 * 4]; // storage for IIR-coefficients in PM for biquad_trans

enum eBufferIndex {
    TAP_INPUT,
	TAP_OUTPUT
};

void openx32Init(void);
void openx32Command(unsigned short classId, unsigned short channel, unsigned short index, unsigned short valueCount, void* values);

#endif /* __DSP2_H__ */
