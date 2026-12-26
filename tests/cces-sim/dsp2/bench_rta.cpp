// Prints the RTA display for a sine and for noise: compare two versions with SIM_REPO (needs -DUSE_RTA=1)
#include "dsp2.h"
#include "system.h"
#include "audio.h"
#include "audio_io.h"
#include "rta.h"
#include <cycle_count.h>
uint32_t cyclesTotal;
sDsp dsp;
float pm peqCoeffs[5 * 4];
uint32_t spiTimeoutCounter = 0;
extern "C" int adi_osal_Init(void) { return 0; }
int main() {
	systemExternalMemoryInit();
	dsp.samplerate = 48000;
	rtaInit();
	unsigned int seed = 1;
	for (int mode = 0; mode < 3; mode++) {
		float buf[SAMPLES_IN_BUFFER], phase = 0.0f;
		cycle_t start, c, maxC = 0;
		float sum = 0.0f;
		for (int b = 0; b < 1920; b++) {
			for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
				phase += (mode == 0) ? (2.0f * M_PI * 1000.0f / 48000.0f) : (2.0f * M_PI * 9000.0f / 48000.0f);
				if (phase > 2.0f * M_PI) phase -= 2.0f * M_PI;
				seed = seed * 1664525u + 1013904223u;
				buf[s] = (mode < 2) ? 1.0e9f * sinf(phase) : 0.5f * (float)(int)seed;
			}
			START_CYCLE_COUNT(start);
			rtaProcess(buf);
			STOP_CYCLE_COUNT(c, start);
			if (c > maxC) maxC = c;
			sum += (float)c;
		}
		printf("mode %d cycles avg %d max %d\n", mode, (int)(sum / 1920.0f), (int)maxC);
		for (int i = 0; i < 64; i++) printf("%d%c", (int)(rta_display[i] * 1.0e-4f), ((i & 15) == 15) ? '\n' : ' ');
	}
	return 0;
}
