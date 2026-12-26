// PC-stub of dsp2.h for the DeFeedback testbench
#ifndef __DSP2_H__
#define __DSP2_H__
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "defines.h"
#include "helperFcn.h"
typedef struct {
	float samplerate;
} sDsp;
extern sDsp dsp;
#endif
