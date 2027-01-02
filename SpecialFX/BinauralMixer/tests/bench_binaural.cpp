// Cycles per audio block of the complete audio loop. Budget: 44000 cycles (264 MHz, 8 samples, 48 kHz)
#include "dsp2.h"
#include "system.h"
#include "audio.h"
#include "audio_io.h"
#include "binaural.h"
#include <cycle_count.h>

uint32_t cyclesTotal;
sDsp dsp;
uint32_t spiTimeoutCounter = 0;
extern "C" int adi_osal_Init(void) { return 0; }

#define BUDGET (264000000 / 48000 * SAMPLES_IN_BUFFER)

static void report(const char* name, float sum, cycle_t maximum, int blocks) {
	int avg = (int)(sum / (float)blocks);
	printf("%-28s avg %6d  max %6d cycles = %4.1f %% of %d\n", name, avg, (int)maximum, 100.0f * (float)maximum / (float)BUDGET, BUDGET);
}

int main() {
	systemExternalMemoryInit();
	dsp.samplerate = 48000;
	audioIoInit();
	audioInit();
	unsigned int seed = 1;
	for (int i = 0; i < BINAURAL_SOURCES; i++) {
		binauralSetVolume(i, 1.0f);
		binauralSetPosition(i, 20.0f * i, 10.0f * i - 70.0f, 1.0f + i);
		binauralSetRotation(i, 45.0f + 10.0f * i, 30.0f);
	}
	for (int mode = 0; mode < 2; mode++) {
		float sum = 0.0f;
		cycle_t start, cycles, maximum = 0;
		for (int b = 0; b < 400; b++) {
			for (int i = 0; i < (TDM_INPUTS * BUFFER_COUNT * BUFFER_SIZE); i++) {
				seed = seed * 1664525u + 1013904223u;
				((float pm*)audioRxBuf)[i] = 0.1f * (float)(int)seed;
			}
			if (mode == 0) {
				START_CYCLE_COUNT(start);
				binauralProcess(&audioBuffer[TAP_INPUT][0][0], &audioBuffer[TAP_OUTPUT][0][0], &audioBuffer[TAP_OUTPUT][1][0]);
				STOP_CYCLE_COUNT(cycles, start);
			} else {
				START_CYCLE_COUNT(start);
				audioProcessData();
				STOP_CYCLE_COUNT(cycles, start);
				bufferSwitch = !bufferSwitch;
			}
			if (cycles > maximum) maximum = cycles;
			sum += (float)cycles;
		}
		report(mode ? "complete audio loop" : "binaural mixer (16 sources)", sum, maximum, 400);
	}
	printf("free heap %d, output %g %g\n", heap_space_unused(0), audioBuffer[TAP_OUTPUT][0][0], audioBuffer[TAP_OUTPUT][1][0]);
	return 0;
}
