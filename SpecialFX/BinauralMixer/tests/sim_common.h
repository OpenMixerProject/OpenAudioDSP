// Common part of the simulator tests: replaces the globals of dsp2.cpp and runs single audio blocks
#include "dsp2.h"
#include "system.h"
#include "audio.h"
#include "audio_io.h"
#include "binaural.h"
#include "comm.h"

uint32_t cyclesTotal;
sDsp dsp;
uint32_t spiTimeoutCounter = 0;
extern "C" int adi_osal_Init(void) { return 0; }

static float simIn[BINAURAL_SOURCES][SAMPLES_IN_BUFFER];
static float simOut[2][SAMPLES_IN_BUFFER];

static void simInit(void) {
	systemExternalMemoryInit();
	dsp.samplerate = 48000;
	audioIoInit();
	audioInit();
}

// same command path as a SPI message
static void simCommand(char channel, int index, int count, float a, float b = 0.0f, float c = 0.0f) {
	float values[3] = {a, b, c};
	commExecCommand('b', channel, index, count, values);
}

// one block through the complete audio loop including the TDM buffers
static void simBlock(void) {
	int offset = bufferSwitch ? 0 : BUFFER_SIZE;
	for (int i = 0; i < BINAURAL_SOURCES; i++) {
		int tdm = i / CHANNELS_PER_TDM, slot = i % CHANNELS_PER_TDM;
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			((float pm*)audioRxBuf)[tdm * BUFFER_COUNT * BUFFER_SIZE + offset + s * CHANNELS_PER_TDM + slot] = simIn[i][s];
		}
	}
	audioProcessData();
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		simOut[0][s] = ((float pm*)audioTxBuf)[offset + s * CHANNELS_PER_TDM];
		simOut[1][s] = ((float pm*)audioTxBuf)[offset + s * CHANNELS_PER_TDM + 1];
	}
	bufferSwitch = !bufferSwitch;
}

// One line per block (every output stops the simulator for a while): 8 samples left, 8 samples right.
// puts() instead of printf(), because the program memory is almost full
static void simPrint(void) {
	static char text[2 * SAMPLES_IN_BUFFER * 9 + 1];
	char* c = text;
	for (int ch = 0; ch < 2; ch++) {
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			unsigned int value = *(const unsigned int*)&simOut[ch][s];
			for (int shift = 28; shift >= 0; shift -= 4) *c++ = "0123456789abcdef"[(value >> shift) & 15];
			*c++ = ' ';
		}
	}
	*c = 0;
	puts(text);
}
