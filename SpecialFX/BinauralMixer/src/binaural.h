#ifndef BINAURAL_H_
#define BINAURAL_H_

#include "dsp2.h"

#define BINAURAL_SOURCES			16	// number of input channels (channel 1-16 from DSP1)

#ifdef __cplusplus
extern "C" {
#endif

void binauralInit(void);

// Mixes all sources into a stereo signal
//   in    BINAURAL_SOURCES * SAMPLES_IN_BUFFER samples
void binauralProcess(const float pm* in, float pm* outLeft, float pm* outRight);

// Parameters. The transitions are smoothed, so the values can be changed at any time.
// Invalid values are ignored. source = 0 ... BINAURAL_SOURCES - 1
void binauralSetVolume(int source, float volume);						// linear, 1.0 = 0 dB, maximum 4.0
void binauralSetPosition(int source, float azimuth, float elevation, float distance);	// degrees, degrees, meter
void binauralSetCoordinate(int source, char coordinate, float value);	// 'a'zimuth, 'e'levation or 'l' = distance
void binauralSetRotation(int source, float azimuthSpeed, float elevationSpeed);			// degrees per second
void binauralSetMasterVolume(float volume);								// linear, 1.0 = 0 dB, maximum 4.0
void binauralSetDistanceModel(float referenceDistance, float rolloff, float airAbsorption);
void binauralSetHead(float yaw, float pitch, float roll);				// orientation of the head in degrees

#ifdef __cplusplus
}
#endif

#endif
