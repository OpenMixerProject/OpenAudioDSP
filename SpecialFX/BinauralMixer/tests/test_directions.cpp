// Impulse response of 16 sources with different directions, evaluated by check.py
#include "sim_common.h"

#define DEG 0.0174532925f

// The final state does not depend on the smoothing: use -DSMOOTHING_SECONDS=0.004f for a short test.
// (the volume of the master needs about 100 blocks per time constant, so it is not shortened)
#ifndef SETTLE_BLOCKS
#define SETTLE_BLOCKS 500
#endif

// azimuth (positive = left), elevation, distance. The same table is in check.py
static const float positions[BINAURAL_SOURCES][3] = {
	{0, 0, 1}, {90, 0, 1}, {-90, 0, 1}, {180, 0, 1}, {0, 90, 1}, {0, -90, 1}, {30, 0, 1}, {-30, 0, 1},
	{37, 22, 1}, {-128, -33, 1}, {157, 51, 1}, {-8, -67, 1}, {285, 8, 1}, {30, 0, 2}, {30, 0, 10}, {0, 0, 0.3f}};

int main() {
	simInit();
	for (int i = 0; i < BINAURAL_SOURCES; i++) {
		simCommand('p', i, 3, positions[i][0], positions[i][1], positions[i][2]);
		simCommand('v', i, 1, (i == 12) ? 0.5f : 1.0f);
	}
	// invalid commands must not change anything
	unsigned int nan = 0x7FC00000;
	simCommand('p', 0, 3, *(float*)&nan, 0.0f, 1.0f);
	simCommand('p', 0, 3, 10.0f, 91.0f, 1.0f);
	simCommand('p', 16, 3, 10.0f, 0.0f, 1.0f);
	simCommand('v', 200, 1, 1.0f);
	simCommand('v', 0, 1, -1.0f);
	simCommand('d', 0, 3, 0.0f, 1.0f, 1.0f);
	#ifdef HEAD_TEST
	// the head and all sources are turned by the same angles: the result has to be the same as without
	const float yaw = 50.0f * DEG, pitch = 20.0f * DEG, roll = -35.0f * DEG;
	for (int i = 0; i < BINAURAL_SOURCES; i++) {
		float az = positions[i][0] * DEG, el = positions[i][1] * DEG;
		float x = cosf(el) * cosf(az), y = cosf(el) * sinf(az), z = sinf(el);
		float y1 = y * cosf(roll) - z * sinf(roll), z1 = y * sinf(roll) + z * cosf(roll); // the left ear moves up
		float x2 = x * cosf(pitch) - z1 * sinf(pitch), z2 = x * sinf(pitch) + z1 * cosf(pitch); // the nose moves up
		float x3 = x2 * cosf(yaw) - y1 * sinf(yaw), y3 = x2 * sinf(yaw) + y1 * cosf(yaw); // the nose moves to the left
		simCommand('p', i, 3, 0.0f, 0.0f, 5.0f);
		simCommand('a', i, 1, atan2f(y3, x3) / DEG);
		simCommand('e', i, 1, asinf(z2 > 1.0f ? 1.0f : (z2 < -1.0f ? -1.0f : z2)) / DEG);
		simCommand('l', i, 1, positions[i][2]);
	}
	simCommand('k', 0, 3, 50.0f, 20.0f, -35.0f);
	#endif
	for (int b = 0; b < SETTLE_BLOCKS; b++) simBlock();
	for (int i = 0; i < BINAURAL_SOURCES; i++) {
		simIn[i][0] = 1.0f;
		for (int b = 0; b < 16; b++) {
			simBlock();
			simIn[i][0] = 0.0f;
			simPrint();
		}
	}
	return 0;
}
