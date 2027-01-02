// Converts the user-parameters of fxRoom to the 35 values of rxData(), identical to FxMath::fxCalcParameters_Room() of OpenMixerControl
#ifndef ROOM_PARAMS_H
#define ROOM_PARAMS_H

#include <math.h>
#include <string.h>
#include "roomKernel.h"

struct RoomSettings {
	float size = 1.0f;
	float rt60 = 0.9f;   // s (ms in OpenMixerControl)
	float bass = 1.1f;
	float high = 0.5f;
	float predelayMs = 5.0f;
	float diffusion = 0.8f;
	float earlyDb = -6.0f;  // -60dB = off
	float lateDb = -12.0f;
	float width = 1.0f;
	float lowCut = 100.0f;  // Hz
	float highCut = 9000.0f;
	float dry = 0.0f;
};

// presets, identical to Doc/fxRoom.md of OpenMixerControl
static inline bool roomPreset(const char* name, RoomSettings& s) {
	const struct {
		const char* name;
		float size, rt60, bass, high, predelayMs, diffusion, earlyDb, lateDb, width, lowCut, highCut;
	} presets[] = {
		{"club", 0.75f, 0.6f, 1.1f, 0.5f, 3.0f, 0.8f, -6.0f, -14.0f, 0.9f, 120.0f, 8000.0f},
		{"theater", 1.2f, 1.1f, 1.0f, 0.6f, 8.0f, 0.8f, -7.0f, -11.0f, 1.0f, 100.0f, 9000.0f},
		{"stage", 1.6f, 1.5f, 1.2f, 0.45f, 15.0f, 0.9f, -7.0f, -11.0f, 1.0f, 100.0f, 8000.0f},
		{"rehearsal", 0.67f, 0.4f, 0.9f, 0.4f, 0.0f, 0.7f, -6.0f, -20.0f, 0.8f, 150.0f, 7000.0f}};
	for (const auto& p : presets) {
		if (strcmp(name, p.name)) continue;
		s.size = p.size;
		s.rt60 = p.rt60;
		s.bass = p.bass;
		s.high = p.high;
		s.predelayMs = p.predelayMs;
		s.diffusion = p.diffusion;
		s.earlyDb = p.earlyDb;
		s.lateDb = p.lateDb;
		s.width = p.width;
		s.lowCut = p.lowCut;
		s.highCut = p.highCut;
		return true;
	}
	return false;
}

static inline float roomLevel(float db) { return db <= -60.0f ? 0.0f : powf(10.0f, db / 20.0f); }

static inline void roomCalcParameters(const RoomSettings& r, float data[ROOM_PARAMS]) {
	const float fs = 48000.0f;
	const int lines[ROOM_LINES] = {887, 1013, 1151, 1303, 1483, 1669, 1873, 2111};
	auto coeff = [&](float f) { return 1.0f - expf(-2.0f * 3.14159265f * f / fs); };
	data[0] = r.size;
	data[1] = r.predelayMs * fs / 1000.0f;
	data[2] = 0.7f * r.diffusion;
	data[3] = r.dry;
	data[4] = roomLevel(r.earlyDb);
	data[5] = roomLevel(r.lateDb);
	data[6] = r.width;
	data[7] = coeff(r.lowCut);
	data[8] = coeff(r.highCut);
	data[9] = coeff(200.0f);
	data[10] = coeff(5000.0f);
	for (int c = 0; c < ROOM_LINES; c++) {
		float d = roundf(lines[c] * r.size);
		data[11 + c] = powf(10.0f, -3.0f * d / (fs * r.rt60 * r.bass));
		data[19 + c] = powf(10.0f, -3.0f * d / (fs * r.rt60));
		data[27 + c] = powf(10.0f, -3.0f * d / (fs * r.rt60 * r.high));
	}
}

#endif
