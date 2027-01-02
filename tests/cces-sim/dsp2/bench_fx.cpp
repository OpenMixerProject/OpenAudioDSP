// Runs every effect in the complete audio-loop with a deterministic signal and prints
// cycles, free heap and a checksum of the output. Compare two versions with SIM_REPO.
#include "dsp2.h"
#include "system.h"
#include "audio.h"
#include "audio_io.h"
#include "fxBase.h"
#include <cycle_count.h>

uint32_t cyclesTotal;
sDsp dsp;
float pm peqCoeffs[5 * 4];
uint32_t spiTimeoutCounter = 0;
extern "C" int adi_osal_Init(void) { return 0; }

// default-settings of OpenMixerControl, fxRoom is silent without parameters
static float roomParams[35] = {
	1.000000f, 240.000000f, 0.560000f, 0.000000f, 0.501187f, 0.251189f, 1.000000f, 0.013005f, 0.692136f, 0.025840f, 0.480297f,
	0.879028f, 0.863074f, 0.845933f, 0.827446f, 0.806077f, 0.784574f, 0.761649f, 0.735749f,
	0.867766f, 0.850458f, 0.831897f, 0.811921f, 0.788885f, 0.765768f, 0.741192f, 0.713514f,
	0.753018f, 0.723278f, 0.692052f, 0.659216f, 0.622340f, 0.586401f, 0.549365f, 0.509103f};

#ifndef BLOCKS
#define BLOCKS 400
#endif

static unsigned int seed;
static float phase;
static float noise(void) {
	seed = seed * 1664525u + 1013904223u;
	return (float)(int)seed;
}

static void run(int fxId, const char* name, int blocks) {
	seed = 1;
	phase = 0.0f;
	int heapBefore = heap_space_unused(0);
	audioFxChangeSlot(0, fxId, 2);
	if (fxId == FX_ROOM) audioFxData(0, roomParams, 35);
	int heapAfter = heap_space_unused(0);
	uint32_t hash = 0;
	float sumAbs = 0.0f, last[2] = {0, 0};
	cycle_t start, cycles, maxCycles = 0;
	float sumCycles = 0.0f;
	for (int b = 0; b < blocks; b++) {
		int offset = bufferSwitch ? 0 : BUFFER_SIZE;
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			phase += 0.0327f;
			if (phase > 6.2831853f) phase -= 6.2831853f;
			float level = (b & 64) ? 0.4f : 0.05f;
			float x = level * (2.0e9f * sinf(phase) + 0.1f * noise());
			for (int c = 0; c < 8; c++) ((float pm*)audioRxBuf)[offset + s * 8 + c] = (c & 1) ? 0.7f * x : x;
			for (int c = 0; c < 8; c++) ((float pm*)audioRxBuf)[2 * BUFFER_COUNT * BUFFER_SIZE + offset + s * 8 + c] = x;
		}
		START_CYCLE_COUNT(start);
		audioProcessData();
		STOP_CYCLE_COUNT(cycles, start);
		if (cycles > maxCycles) maxCycles = cycles;
		sumCycles += (float)cycles;
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			for (int c = 0; c < 2; c++) {
				float y = audioBuffer[TAP_OUTPUT][c][s];
				hash = hash * 31u + *(uint32_t*)&y;
				sumAbs += fabsf(y) * 1.0e-9f;
				last[c] = y * 1.0e-9f;
			}
		}
		bufferSwitch = !bufferSwitch;
	}
	printf("%-18s heap %5d  cycles avg %6d max %6d  hash %08x  sum %.6f  last %.7f %.7f\n", name, heapBefore - heapAfter,
		(int)(sumCycles / blocks), (int)maxCycles, (unsigned)hash, sumAbs, last[0], last[1]);
	audioFxChangeSlot(0, 0, 2);
}

int main() {
	systemExternalMemoryInit();
	dsp.samplerate = 48000;
	audioIoInit();
	audioInit();
	printf("heap free %d\n", heap_space_unused(0));
	run(99, "none", 40);
#ifdef ONLY
	run(ONLY, "selected", BLOCKS);
#else
	run(FX_GUITARAMP, "guitaramp", BLOCKS);
	run(FX_CHORUS, "chorus", BLOCKS);
	run(FX_TRANSIENTSHAPER, "transientshaper", BLOCKS);
	run(FX_DELAY, "delay", BLOCKS);
	run(FX_DEQ, "dynamiceq", BLOCKS);
	run(FX_REVERB, "reverb", BLOCKS);
	run(FX_ROOMCAL, "roomcal", BLOCKS);
	run(FX_DEFEEDBACK, "defeedback", 5 * BLOCKS);
	run(FX_ROOM, "room", BLOCKS);
#endif
	printf("DONE\n");
	return 0;
}
