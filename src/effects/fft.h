#ifndef FFT_H_
#define FFT_H_

#include "dsp2.h"

// state of a FFT that is distributed over many audio-blocks
typedef struct {
	int size;		// number of complex values (power of two)
	int half;		// current stage: distance of the butterfly-inputs
	int j;			// current twiddle-factor
	int g;			// current group
} sFft;

void fftStart(sFft* fft, int size);

// Calculates up to "budget" butterflies and returns true if the transformation is finished.
//   buf     complex values (re, im), in-place. May be located in the external SDRAM.
//           The result is in bit-reversed order, see fftBitReverse()
//   cosTab  cos(2 * pi * i / size) for i = 0 ... size / 2
bool fftStep(sFft* fft, float* buf, const float* cosTab, int budget);

int fftBitReverse(int k, int size);

#endif /* FFT_H_ */
