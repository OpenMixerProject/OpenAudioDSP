// Impulse response of the room alone, evaluated by check.py. Prints the energy of short sections
#include "sim_common.h"
#include "reverb.h"
#include <cycle_count.h>

#ifndef TIME
#define TIME 0.5f
#endif

int main() {
	simInit();
	reverbSetParameters(1.0f, TIME);
	float x[SAMPLES_IN_BUFFER] = {0}, l[SAMPLES_IN_BUFFER], r[SAMPLES_IN_BUFFER];
	cycle_t start, cycles, maximum = 0;
	for (int b = 0; b < 1100; b++) reverbProcess(x, l, r); // smoothing of the level
	unsigned int seed = 1;
	for (int part = 0; part < 40; part++) { // 40 * 60 blocks = 0.4 s
		float ll = 0.0f, rr = 0.0f, lr = 0.0f;
		for (int b = 0; b < 60; b++) {
			for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
				l[s] = 0.0f;
				r[s] = 0.0f;
				seed = seed * 1664525u + 1013904223u;
				x[s] = (part < 4) ? (float)(int)seed * (1.0f / 2147483648.0f) : 0.0f; // 40 ms noise
			}
			START_CYCLE_COUNT(start);
			reverbProcess(x, l, r);
			STOP_CYCLE_COUNT(cycles, start);
			if (cycles > maximum) maximum = cycles;
			for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
				ll += l[s] * l[s];
				rr += r[s] * r[s];
				lr += l[s] * r[s];
			}
		}
		printf("section %d %.6e %.6e %.6e\n", part, ll, rr, lr);
	}
	printf("cycles %d\n", (int)maximum);
	return 0;
}
