#ifndef RTA_H_
#define RTA_H_

#include "dsp2.h"

// number of logarithmic bands for the RTA-page of OMC (always transmitted to stay compatible)
#define RTA_DISPLAY_BANDS			64
extern float pm rta_display[RTA_DISPLAY_BANDS];

#if USE_RTA == 1
	#define RTA_FFT_SIZE			512		// power of two, maximum 1024 (see SDRAM_RTA_SIZE)
	// calculation per audio-block: these values limit the DSP-load (all buffers are in the slow SDRAM)
	#define RTA_BUTTERFLIES			16
	#define RTA_SAMPLES				16

	// function prototypes
	void rtaInit(void);
	void rtaProcess(const float* inBuf);
#endif

#endif /* RTA_H_ */
