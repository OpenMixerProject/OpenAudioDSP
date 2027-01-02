#ifndef REVERB_H_
#define REVERB_H_

#include "dsp2.h"

void reverbInit(void);

// level  linear, 1.0 = the reverb is as loud as a source at the reference distance, 0 ... 2
// time   seconds until the reverb is 60 dB quieter, 0.2 ... 10
void reverbSetParameters(float level, float time);

// adds the reverb of the mono signal "in" to both outputs
void reverbProcess(const float* in, float* outLeft, float* outRight);

#endif
