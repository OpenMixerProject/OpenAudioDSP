/*
  OpenX32 - The OpenSource Operating System for the Behringer X32 Audio Mixing Console
  Copyright 2025-2026 OpenMixerProject
  https://github.com/OpenMixerProject/OpenX32

  This program is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License
  version 3 as published by the Free Software Foundation.

  Binaural mixer: every source is placed at a direction and distance around the listener.

  Signal flow of one source:

                                         +-> delay left  -> FIR 64 taps left  -> sum left
    in -> volume * distance -> air (LP) -+
                                         +-> delay right -> FIR 64 taps right -> sum right

  The FIR filters are the minimum phase head-related impulse responses (level differences and
  the filtering of the outer ears). The time difference between both ears is a separate delay.

  All sources together also feed the room (see reverb.cpp). A distant source becomes quieter in
  the room as well, but only with half of the decibels: the farther, the more reverb.

  Movement: in every audio block the target values of ONE source are calculated. All values
  (volume, delays, coefficients) then move linearly to these targets during the next
  BINAURAL_SOURCES blocks (16 blocks = 2.7 ms), so there are no steps and the load is constant.

  Memory: the FIR needs a sample and a coefficient in the same cycle. The signals are in block 1,
  the coefficients in block 2 and the impulse responses in block 3 (see app.ldf).
*/

#include "binaural.h"
#include "hrtf_data.h"
#include "reverb.h"

#pragma file_attr("prefersMem=internal")

#define SOURCES				BINAURAL_SOURCES
#define UPDATE_BLOCKS		SOURCES										// one source per block
#define UPDATE_SAMPLES		(UPDATE_BLOCKS * SAMPLES_IN_BUFFER)
#define UPDATE_SECONDS		((float)UPDATE_SAMPLES / (float)SAMPLERATE_MAX)
#ifndef SMOOTHING_SECONDS
#define SMOOTHING_SECONDS	0.02f										// time constant for new positions
#endif
#define DEG_TO_RAD			(M_PI / 180.0f)
#define SPEED_OF_SOUND		343.0f

// All signal buffers are written twice (at pos and pos + length). So the last samples
// are always available as a contiguous array without a wrap around.
#define LINE_LENGTH			64											// input signal for both delays
#define HISTORY_LENGTH		(HRTF_TAPS + SAMPLES_IN_BUFFER)				// delayed signal = input of the FIR

// Fractional delay: windowed sinc with 8 taps and 128 positions between two samples
#define SINC_TAPS			8
#define SINC_PHASE_BITS		7
#define SINC_PHASES			(1 << SINC_PHASE_BITS)
#define DELAY_FRAC_BITS		20											// delay values: fixed-point 12.20
#define DELAY_CENTER		20											// delay of both ears for a source in the center

#if (LINE_LENGTH % SAMPLES_IN_BUFFER) || (HISTORY_LENGTH % SAMPLES_IN_BUFFER)
#error "the buffer lengths must be a multiple of SAMPLES_IN_BUFFER"
#endif

typedef struct {
	// parameters set by SPI
	float volume;
	float azimuth;			// radian
	float elevation;		// radian
	float distance;			// meter
	float azimuthStep;		// rotation in radian per update
	float elevationStep;

	// smoothed position
	float x, y, z;			// direction: front, left, above (length = 1)
	float smoothDistance;

	// values for the signal processing
	float gain;
	float gainStep;			// per sample
	float send;				// volume of the signal for the room
	float sendStep;
	float airCoeff;
	float airState;
	int delay[2];
	int delayStep[2];		// per sample
} sSource;

static sSource sources[SOURCES];
static float smoothing;
static float masterTarget;
static float master;
static float referenceDistance;
static float rolloff;
static float airAbsorption;
static float head[3][3];	// rotation from the room to the head: rows = front, left, above of the head
static int updateSource;
static int linePos;
static int historyPos;

#pragma section("seg_binaural_dm")
#pragma align 2
static float line[SOURCES][2 * LINE_LENGTH];
#pragma section("seg_binaural_dm")
#pragma align 2
static float history[SOURCES][2][2 * HISTORY_LENGTH];

#pragma section("seg_binaural_dm")
#pragma align 2
static float sum[2][SAMPLES_IN_BUFFER];				// stereo mix
#pragma section("seg_binaural_dm")
#pragma align 2
static float room[SAMPLES_IN_BUFFER];				// mono signal for the reverb

#pragma section("seg_binaural_pm")
#pragma align 2
static float pm coeffs[SOURCES][2][HRTF_TAPS];			// time-reversed
#pragma section("seg_binaural_pm")
#pragma align 2
static float pm coeffSteps[SOURCES][2][HRTF_TAPS];		// per block
#pragma section("seg_binaural_pm")
#pragma align 2
static float pm sincTable[SINC_PHASES][SINC_TAPS];

static void updateTargets(int source);

// also false for NaN
static bool inRange(float value, float min, float max) {
	return (value >= min) && (value <= max);
}

static float wrapAngle(float rad) {
	return rad - (2.0f * M_PI) * floorf(rad * (0.5f / M_PI) + 0.5f);
}

// ---------------------------------------------------------------------------------------------
// Parameters
// ---------------------------------------------------------------------------------------------

#pragma optimize_for_space
void binauralSetVolume(int source, float volume) {
	if ((source < 0) || (source >= SOURCES) || !inRange(volume, 0.0f, 4.0f)) return;
	sources[source].volume = volume;
}

#pragma optimize_for_space
void binauralSetPosition(int source, float azimuth, float elevation, float distance) {
	if ((source < 0) || (source >= SOURCES)) return;
	if (!inRange(azimuth, -3600.0f, 3600.0f) || !inRange(elevation, -90.0f, 90.0f) || !inRange(distance, 0.0f, 1000.0f)) return;
	sources[source].azimuth = wrapAngle(azimuth * DEG_TO_RAD);
	sources[source].elevation = elevation * DEG_TO_RAD;
	sources[source].distance = distance;
}

// Changes one value, the others keep the current value of a movement
#pragma optimize_for_space
void binauralSetCoordinate(int source, char coordinate, float value) {
	if ((source < 0) || (source >= SOURCES)) return;
	if ((coordinate == 'a') && inRange(value, -3600.0f, 3600.0f)) sources[source].azimuth = wrapAngle(value * DEG_TO_RAD);
	if ((coordinate == 'e') && inRange(value, -90.0f, 90.0f)) sources[source].elevation = value * DEG_TO_RAD;
	if ((coordinate == 'l') && inRange(value, 0.0f, 1000.0f)) sources[source].distance = value;
}

#pragma optimize_for_space
void binauralSetRotation(int source, float azimuthSpeed, float elevationSpeed) {
	if ((source < 0) || (source >= SOURCES)) return;
	if (!inRange(azimuthSpeed, -1440.0f, 1440.0f) || !inRange(elevationSpeed, -1440.0f, 1440.0f)) return;
	sources[source].azimuthStep = azimuthSpeed * (DEG_TO_RAD * UPDATE_SECONDS);
	sources[source].elevationStep = elevationSpeed * (DEG_TO_RAD * UPDATE_SECONDS);
}

#pragma optimize_for_space
void binauralSetMasterVolume(float volume) {
	if (inRange(volume, 0.0f, 4.0f)) masterTarget = volume;
}

// Volume = reference / (reference + rolloff * (distance - reference)), sources closer than the
// reference distance keep their volume. rolloff 1 = -6 dB per doubling, 0 = no attenuation.
// airAbsorption: 1 = natural damping of high frequencies (0.15 dB/m at 10 kHz), 0 = off
#pragma optimize_for_space
void binauralSetDistanceModel(float reference, float rolloffFactor, float airFactor) {
	if (!inRange(reference, 0.1f, 100.0f) || !inRange(rolloffFactor, 0.0f, 10.0f) || !inRange(airFactor, 0.0f, 20.0f)) return;
	referenceDistance = reference;
	rolloff = rolloffFactor;
	airAbsorption = airFactor;
}

// Orientation of the head in the room, e.g. of a head-tracker. Yaw: positive = turned to the left,
// pitch: positive = looking up, roll: positive = tilted to the right shoulder
#pragma optimize_for_space
void binauralSetHead(float yaw, float pitch, float roll) {
	if (!inRange(yaw, -3600.0f, 3600.0f) || !inRange(pitch, -3600.0f, 3600.0f) || !inRange(roll, -3600.0f, 3600.0f)) return;
	float cy = cosf(yaw * DEG_TO_RAD), sy = sinf(yaw * DEG_TO_RAD);
	float cp = cosf(pitch * DEG_TO_RAD), sp = sinf(pitch * DEG_TO_RAD);
	float cr = cosf(roll * DEG_TO_RAD), sr = sinf(roll * DEG_TO_RAD);
	head[0][0] = cy * cp;
	head[0][1] = sy * cp;
	head[0][2] = sp;
	head[1][0] = -sy * cr - cy * sp * sr;
	head[1][1] = cy * cr - sy * sp * sr;
	head[1][2] = cp * sr;
	head[2][0] = sy * sr - cy * sp * cr;
	head[2][1] = -cy * sr - sy * sp * cr;
	head[2][2] = cp * cr;
}

// ---------------------------------------------------------------------------------------------
// Init
// ---------------------------------------------------------------------------------------------

#pragma optimize_for_space
static float besselI0(float x) {
	float sum = 1.0f, term = 1.0f;
	for (int k = 1; k < 20; k++) {
		term *= (0.5f * x / (float)k) * (0.5f * x / (float)k);
		sum += term;
	}
	return sum;
}

#pragma optimize_for_space
void binauralInit(void) {
	// Interpolation filters: phase p delays by p / SINC_PHASES samples. Kaiser window
	for (int p = 0; p < SINC_PHASES; p++) {
		float sum = 0.0f;
		for (int j = 0; j < SINC_TAPS; j++) {
			float t = (float)(j - SINC_TAPS / 2) + (float)p / (float)SINC_PHASES;
			float u = t / (float)(SINC_TAPS / 2);
			float w = (u * u < 1.0f) ? besselI0(5.0f * sqrtf(1.0f - u * u)) : 0.0f;
			float value = ((t == 0.0f) ? 1.0f : sinf(M_PI * t) / (M_PI * t)) * w;
			if ((p == 0) && (t != 0.0f)) value = 0.0f; // exact delay of full samples
			sincTable[p][j] = value;
			sum += value;
		}
		for (int j = 0; j < SINC_TAPS; j++) {
			sincTable[p][j] /= sum;
		}
	}

	memset(line, 0, sizeof(line));
	memset(history, 0, sizeof(history));
	for (int s = 0; s < SOURCES; s++) {
		for (int ear = 0; ear < 2; ear++) {
			for (int i = 0; i < HRTF_TAPS; i++) {
				coeffs[s][ear][i] = 0.0f;
				coeffSteps[s][ear][i] = 0.0f;
			}
		}
	}

	smoothing = 1.0f - expf(-UPDATE_SECONDS / SMOOTHING_SECONDS);
	master = 0.0f;
	masterTarget = 1.0f;
	updateSource = 0;
	linePos = 0;
	historyPos = 0;
	binauralSetDistanceModel(1.0f, 1.0f, 1.0f);
	binauralSetHead(0.0f, 0.0f, 0.0f);
	reverbInit();

	// Default: all sources are muted and located on a circle around the listener
	for (int s = 0; s < SOURCES; s++) {
		sSource* src = &sources[s];
		memset(src, 0, sizeof(sSource));
		binauralSetPosition(s, (360.0f / (float)SOURCES) * (float)s, 0.0f, 1.0f);
		src->x = cosf(src->azimuth);
		src->y = sinf(src->azimuth);
		src->smoothDistance = 1.0f;
		src->delay[0] = DELAY_CENTER << DELAY_FRAC_BITS;
		src->delay[1] = DELAY_CENTER << DELAY_FRAC_BITS;
	}
}

// ---------------------------------------------------------------------------------------------
// Control: targets of one source
// ---------------------------------------------------------------------------------------------

// Interpolates the impulse response of a direction between the four neighbours of the grid and
// calculates the steps from the current coefficients to it. azimuth in radian (-pi ... pi)
#pragma optimize_for_speed
static void updateCoeffs(float azimuth, float elevation, const float pm* __restrict current, float pm* __restrict steps) {
	const int* p[4];
	float w[4];

	float ringPos = (elevation + M_HALF_PI) * (1.0f / (HRTF_RING_STEP * DEG_TO_RAD));
	int ring = (int)ringPos;
	if (ring < 0) ring = 0;
	if (ring > (HRTF_RINGS - 2)) ring = HRTF_RINGS - 2;
	float ringFrac = ringPos - (float)ring;

	float turn = azimuth * (0.5f / M_PI);
	if (turn < 0.0f) turn += 1.0f;

	for (int r = 0; r < 2; r++) {
		int count = hrtfRings[ring + r].count;
		const int* first = &hrtfData[hrtfRings[ring + r].start][0];
		float pos = turn * (float)count;
		int i0 = (int)pos;
		if (i0 >= count) i0 = count - 1;
		int i1 = (i0 + 1 < count) ? i0 + 1 : 0;
		float frac = pos - (float)i0;
		float weight = ((r == 0) ? (1.0f - ringFrac) : ringFrac) * HRTF_SCALE;
		p[2 * r] = first + i0 * (HRTF_TAPS / 2);
		p[2 * r + 1] = first + i1 * (HRTF_TAPS / 2);
		w[2 * r] = weight * (1.0f - frac);
		w[2 * r + 1] = weight * frac;
	}

	const int* __restrict p0 = p[0];
	const int* __restrict p1 = p[1];
	const int* __restrict p2 = p[2];
	const int* __restrict p3 = p[3];
	float w0 = w[0], w1 = w[1], w2 = w[2], w3 = w[3];

	#pragma loop_count(32, 32) // HRTF_TAPS / 2
	#pragma no_alias
	for (int i = 0; i < (HRTF_TAPS / 2); i++) {
		int a = p0[i], b = p1[i], c = p2[i], d = p3[i];
		// two signed 16 bit values per word
		float even = w0 * (float)((a << 16) >> 16) + w1 * (float)((b << 16) >> 16) + w2 * (float)((c << 16) >> 16) + w3 * (float)((d << 16) >> 16);
		float odd = w0 * (float)(a >> 16) + w1 * (float)(b >> 16) + w2 * (float)(c >> 16) + w3 * (float)(d >> 16);
		steps[2 * i] = (even - current[2 * i]) * (1.0f / (float)UPDATE_BLOCKS);
		steps[2 * i + 1] = (odd - current[2 * i + 1]) * (1.0f / (float)UPDATE_BLOCKS);
	}
}

static void updateTargets(int source) {
	sSource* src = &sources[source];

	// automatic rotation around the listener
	src->azimuth = wrapAngle(src->azimuth + src->azimuthStep);
	src->elevation += src->elevationStep;
	if (fabsf(src->elevation) > M_HALF_PI) {
		// the source crosses the pole (above or below the head) and moves down on the other side
		src->elevation = ((src->elevation > 0.0f) ? M_PI : -M_PI) - src->elevation;
		src->azimuth = wrapAngle(src->azimuth + M_PI);
		src->elevationStep = -src->elevationStep;
	}

	// Smooth the direction as a vector: always the shortest way on the surface of the sphere
	// (maximum 8 degrees per update) and no problems at the poles.
	float cosEl = cosf(src->elevation);
	float roomX = cosEl * cosf(src->azimuth);
	float roomY = cosEl * sinf(src->azimuth);
	float roomZ = sinf(src->elevation);
	float targetX = head[0][0] * roomX + head[0][1] * roomY + head[0][2] * roomZ;
	float targetY = head[1][0] * roomX + head[1][1] * roomY + head[1][2] * roomZ;
	float targetZ = head[2][0] * roomX + head[2][1] * roomY + head[2][2] * roomZ;
	if ((src->x * targetX + src->y * targetY + src->z * targetZ) < -0.99f) {
		// The target is on the opposite side, there is no shortest way: start sideways
		if (fabsf(src->z) < 0.9f) {
			float x = src->x;
			src->x += 0.14f * src->y;
			src->y -= 0.14f * x;
		} else {
			src->x += 0.14f; // from pole to pole: via the front
		}
	}
	float x = src->x + smoothing * (targetX - src->x);
	float y = src->y + smoothing * (targetY - src->y);
	float z = src->z + smoothing * (targetZ - src->z);
	float norm = 1.0f / sqrtf(x * x + y * y + z * z); // the length is always > 0.7
	src->x = x * norm;
	src->y = y * norm;
	src->z = z * norm;
	src->smoothDistance += smoothing * (src->distance - src->smoothDistance);

	// distance: volume and damping of high frequencies
	float extra = src->smoothDistance - referenceDistance;
	if (extra < 0.0f) extra = 0.0f;
	float attenuation = referenceDistance / (referenceDistance + rolloff * extra);
	src->gainStep = (src->volume * attenuation - src->gain) * (1.0f / (float)UPDATE_SAMPLES);
	src->sendStep = (src->volume * sqrtf(attenuation) - src->send) * (1.0f / (float)UPDATE_SAMPLES);

	float damping = expf(-0.0345388f * airAbsorption * extra); // power at 10 kHz: 10^(-0.015 * extra)
	if (damping < 0.001f) damping = 0.001f;
	if (damping > 0.9999f) {
		src->airCoeff = 1.0f;
	} else {
		// first order lowpass with this damping at 10 kHz
		const float cos10k = 0.258819045f; // cos(2 * pi * 10000 / 48000)
		float k = (1.0f - cos10k * damping) / (1.0f - damping);
		src->airCoeff = 1.0f - 1.0f / (k + sqrtf(k * k - 1.0f));
	}

	// time difference between the ears (Woodworth), lateral = angle towards the left ear
	float side = src->y;
	if (side > 1.0f) side = 1.0f;
	if (side < -1.0f) side = -1.0f;
	float lateral = asinf(side);
	const float scale = 0.5f * HRTF_HEAD_RADIUS / SPEED_OF_SOUND * (float)SAMPLERATE_MAX * (float)(1 << DELAY_FRAC_BITS);
	int difference = (int)(scale * (lateral + side));
	int center = DELAY_CENTER << DELAY_FRAC_BITS;
	src->delayStep[0] = (center - difference - src->delay[0]) / UPDATE_SAMPLES;
	src->delayStep[1] = (center + difference - src->delay[1]) / UPDATE_SAMPLES;

	// filters: the head is symmetrical, the right ear uses the mirrored direction
	float height = src->z;
	if (height > 1.0f) height = 1.0f;
	if (height < -1.0f) height = -1.0f;
	float elevation = asinf(height);
	float azimuth = atan2f(src->y, src->x);
	updateCoeffs(azimuth, elevation, &coeffs[source][0][0], &coeffSteps[source][0][0]);
	updateCoeffs(-azimuth, elevation, &coeffs[source][1][0], &coeffSteps[source][1][0]);
}

// ---------------------------------------------------------------------------------------------
// Audio
// ---------------------------------------------------------------------------------------------

// Reads the input signal with a moving fractional delay and writes it to the history of the FIR
#pragma optimize_for_speed
static int delayProcess(const float* __restrict newest, float* __restrict out, int delay, int step) {
	#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER)
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		const float* __restrict x = newest + s - (delay >> DELAY_FRAC_BITS) - (SINC_TAPS / 2);
		const float pm* __restrict h = &sincTable[(delay >> (DELAY_FRAC_BITS - SINC_PHASE_BITS)) & (SINC_PHASES - 1)][0];
		float sum = 0.0f;
		#pragma SIMD_for
		#pragma loop_count(SINC_TAPS, SINC_TAPS)
		for (int j = 0; j < SINC_TAPS; j++) {
			sum += x[j] * h[j];
		}
		out[s] = sum;
		out[s + HISTORY_LENGTH] = sum;
		delay += step;
	}
	return delay;
}

#pragma optimize_for_speed
static void firProcess(const float* __restrict x, const float pm* __restrict h, float* __restrict out) {
	#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER)
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		float sum = 0.0f;
		// the compiler calculates two output samples at once (SIMD), one cycle per tap
		#pragma loop_count(HRTF_TAPS, HRTF_TAPS)
		for (int i = 0; i < HRTF_TAPS; i++) {
			sum += x[s + i] * h[i];
		}
		out[s] += sum;
	}
}

#pragma optimize_for_speed
static void coeffsMove(float pm* __restrict h, const float pm* __restrict step) {
	#pragma SIMD_for
	#pragma loop_count(128, 128) // 2 * HRTF_TAPS
	for (int i = 0; i < (2 * HRTF_TAPS); i++) {
		h[i] += step[i];
	}
}

#pragma optimize_for_speed
void binauralProcess(const float pm* in, float pm* outLeft, float pm* outRight) {
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		sum[0][s] = 0.0f;
		sum[1][s] = 0.0f;
		room[s] = 0.0f;
	}

	updateTargets(updateSource);
	updateSource++;
	if (updateSource == SOURCES) updateSource = 0;

	#pragma loop_count(SOURCES, SOURCES)
	for (int i = 0; i < SOURCES; i++) {
		sSource* src = &sources[i];

		// volume, distance and air absorption
		const float pm* __restrict input = in + i * SAMPLES_IN_BUFFER;
		float* __restrict newest = &line[i][linePos];
		float gain = src->gain;
		float gainStep = src->gainStep;
		float send = src->send;
		float sendStep = src->sendStep;
		float state = src->airState;
		float coeff = src->airCoeff;
		#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			gain += gainStep;
			send += sendStep;
			room[s] += input[s] * send;
			state += coeff * (input[s] * gain - state);
			newest[s] = state;
			newest[s + LINE_LENGTH] = state;
		}
		src->gain = gain;
		src->send = send;
		src->airState = state;

		coeffsMove(&coeffs[i][0][0], &coeffSteps[i][0][0]);

		#pragma loop_count(2, 2)
		for (int ear = 0; ear < 2; ear++) {
			float* hist = &history[i][ear][historyPos];
			src->delay[ear] = delayProcess(&line[i][linePos + LINE_LENGTH], hist, src->delay[ear], src->delayStep[ear]);
			firProcess(hist + HISTORY_LENGTH - (HRTF_TAPS - 1), &coeffs[i][ear][0], &sum[ear][0]);
		}
	}

	linePos += SAMPLES_IN_BUFFER;
	if (linePos == LINE_LENGTH) linePos = 0;
	historyPos += SAMPLES_IN_BUFFER;
	if (historyPos == HISTORY_LENGTH) historyPos = 0;

	reverbProcess(room, &sum[0][0], &sum[1][0]);

	float volume = master;
	float volumeStep = (masterTarget - volume) * (0.01f / (float)SAMPLES_IN_BUFFER); // time constant 17 ms
	#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER)
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		volume += volumeStep;
		outLeft[s] = sum[0][s] * volume;
		outRight[s] = sum[1][s] * volume;
	}
	master = volume;
}
