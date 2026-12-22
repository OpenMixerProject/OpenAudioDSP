#ifndef __AUDIO_H__
#define __AUDIO_H__

#include "dsp1.h"

extern volatile bool audioReady;
extern volatile bool audioProcess;
extern volatile bool audioGlitchDetected;

// all audio of one block: audioBuffer[TAPPOINT][CHANNEL][SAMPLE] (channel numbering: DSP_BUF_IDX_xxx)
extern float audioBuffer[TAP_COUNT][DSP_BUF_CHANNELS][SAMPLES_IN_BUFFER];
extern const float* audioBufferBusSource[MAX_MIXBUS][MIXBUS_SEND_SOURCES]; // directs to the desired tappoint of each channel
extern const float* audioBufferInsertSource[DSP_BUF_CHANNELS]; // directs to the desired source for insert-point

// function prototypes
void audioInit(void);
const float* audioInsertOffSource(int row); // source of a fader if its insert is switched off
void audioSmoothVolume(void);
void audioProcessData(void);

#endif
