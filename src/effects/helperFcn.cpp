/*
    ____                  __   ______ ___
   / __ \                 \ \ / /___ \__ \
  | |  | |_ __   ___ _ __  \ V /  __) | ) |
  | |  | | '_ \ / _ \ '_ \  > <  |__ < / /
  | |__| | |_) |  __/ | | |/ . \ ___) / /_
   \____/| .__/ \___|_| |_/_/ \_\____/____|
         | |
         |_|

  OpenX32 - The OpenSource Operating System for the Behringer X32 Audio Mixing Console
  Copyright 2025-2026 OpenMixerProject
  https://github.com/OpenMixerProject/OpenX32

  This program is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License
  version 3 as published by the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  This file contains some helper-functions that will be used from multiple other files
*/

#include "helperFcn.h"

#pragma optimize_for_space // these functions run only on parameter-changes

// 10^x: powf() of the library needs 163 instructions, expf() is used by other functions anyway
float helperFcn_pow10(float x) {
	return expf(x * 2.302585093f); // ln(10)
}

// Hilfsfunktion: dB zu Linear
float helperFcn_db2lin(float db) {
	return helperFcn_pow10(db * 0.05f); // lin = 10^(dB / 20)
}

// Hilfsfunktion: Linear zu dB
float helperFcn_lin2db(float lin) {
	return 20.0f * log10f(lin + 1e-9f);
}

// Calculates one polynomial of the bilinear transform: c0 + m + c2,  2 * (c2 - c0),  c0 - m + c2
static void biquadPolynomial(float* out, float c0, float m, float c2) {
	out[0] = c0 + c2 + m;
	out[1] = 2.0f * (c2 - c0);
	out[2] = c0 + c2 - m;
}

// All filter-types have the same structure, only the parameters of the two polynomials are different:
//   type           numerator c0, m, c2               denominator c0, m, c2
//   0 allpass      1, -K/Q, K^2                      1, K/Q, K^2
//   1 peak         1, V*K/Q, K^2                     1, K/Q, K^2
//   2 low-shelf    1, sqrt(2V)*K, V*K^2              1, sqrt(2)*K, K^2
//   3 high-shelf   V, sqrt(2V)*K, K^2                1, sqrt(2)*K, K^2
//   4 bandpass     0, K/Q, 0                         1, K/Q, K^2
//   5 notch        1, 0, K^2                         1, K/Q, K^2
//   6 lowpass      0, 0, K^2                         1, K/Q, K^2
//   7 highpass     1, 0, 0                           1, K/Q, K^2
// A cut (gain < 0) of peak and shelf is the inverse of the boost: numerator and denominator are exchanged.
// Result: b0, b1, b2, -a1, -a2
void helperFcn_calcBiquadCoeffs(int type, float frequency, float Q, float gain, float peqCoeffs[], float samplerate) {
	float V = helperFcn_db2lin(fabsf(gain));
	float K = tanf(M_PI * frequency / samplerate);
	float K2 = K * K;

	float c0 = 1.0f;
	float m = 0.0f;
	float c2 = K2;
	float mDen = K / Q;
	bool cut = false;

	if ((type == 2) || (type == 3)) {
		mDen = 1.41421356f * K;
	}

	switch (type) {
		case 0: // Allpass
			m = -mDen;
			break;
		case 1: // Peak
			m = V * mDen;
			cut = (gain < 0.0f);
			break;
		case 2: // Low-Shelf
			m = sqrtf(V) * mDen;
			c2 = V * K2;
			cut = (gain < 0.0f);
			break;
		case 3: // High-Shelf
			m = sqrtf(V) * mDen;
			c0 = V;
			cut = (gain < 0.0f);
			break;
		case 4: // Bandpass
			m = mDen;
			c0 = 0.0f;
			c2 = 0.0f;
			break;
		case 6: // LowPass
			c0 = 0.0f;
			break;
		case 7: // HighPass
			c2 = 0.0f;
			break;
		default: // Notch
			break;
	}

	float num[3];
	float den[3];
	biquadPolynomial(cut ? den : num, c0, m, c2);
	biquadPolynomial(cut ? num : den, 1.0f, mDen, K2);

	float norm = 1.0f / den[0];
	peqCoeffs[0] = num[0] * norm;
	peqCoeffs[1] = num[1] * norm;
	peqCoeffs[2] = num[2] * norm;
	peqCoeffs[3] = -den[1] * norm;
	peqCoeffs[4] = -den[2] * norm;
}

void helperFcn_lowPassFilter(float input, float* output, float coeff) {
	*output = *output + coeff * (input - *output);
}
