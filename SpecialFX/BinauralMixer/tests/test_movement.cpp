// A 1 kHz sine that is moved, evaluated by check.py (no clicks, continuous level)
#include "sim_common.h"

static float phase = 0.0f;
static void run(int blocks, bool print) {
	for (int b = 0; b < blocks; b++) {
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			simIn[0][s] = sinf(phase);
			phase += 2.0f * M_PI * 1000.0f / 48000.0f;
			if (phase > 2.0f * M_PI) phase -= 2.0f * M_PI;
		}
		simBlock();
		if (print) simPrint();
	}
}

int main() {
	simInit();
	simCommand('v', 0, 1, 1.0f);
	simCommand('p', 0, 3, 0.0f, 0.0f, 1.0f);
	#if PART == 0			// no movement
		run(400, false);
	#elif PART == 1			// fast rotation: one turn per second
		simCommand('r', 0, 2, 360.0f, 0.0f);
		run(400, false);
	#elif PART == 2			// over the head: crosses the pole after 0.083 s
		simCommand('p', 0, 3, 20.0f, 60.0f, 1.0f);
		simCommand('r', 0, 2, 0.0f, 360.0f);
		run(400, false);
	#elif PART == 3			// jump from the front to the right side
		run(400, false);
		simCommand('p', 0, 3, -90.0f, 0.0f, 1.0f);
	#elif PART == 5			// jump from left to right: maximum change of level and delay
		simCommand('p', 0, 3, 90.0f, 0.0f, 1.0f);
		run(400, false);
		simCommand('p', 0, 3, -90.0f, 0.0f, 1.0f);
	#elif PART == 4			// jump to the opposite side
		run(400, false);
		simCommand('p', 0, 3, 180.0f, 0.0f, 1.0f);
	#endif
	run(400, true);
	return 0;
}
