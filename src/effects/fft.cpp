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

  This file contains a FFT that is calculated in small steps, so it neither needs a lot of
  cycles within a single audio-block nor buffers in the internal memory.
  It is used by the RTA and by the RoomCalibration.
*/

#include "fft.h"

#pragma file_attr("prefersMem=internal")
#pragma optimize_for_space

void fftStart(sFft* fft, int size) {
	fft->size = size;
	fft->half = size / 2;
	fft->j = 0;
	fft->g = 0;
}

// complex radix-2 decimation-in-frequency, in-place
#pragma never_inline
bool fftStep(sFft* fft, float* buf, const float* cosTab, int budget) {
	int size = fft->size;
	int quarter = size / 4;

	while (budget > 0) {
		int half = fft->half;
		int t = fft->j * ((size / 2) / half);
		float wr = cosTab[t];
		float wi = -cosTab[(t < quarter) ? (quarter - t) : (t - quarter)]; // -sin()
		int g = fft->g + fft->j;

		while ((g < size) && (budget > 0)) {
			float* a = &buf[2 * g];
			float* b = &buf[2 * (g + half)];
			float ar = a[0];
			float ai = a[1];
			float br = b[0];
			float bi = b[1];
			float dr = ar - br;
			float di = ai - bi;
			a[0] = ar + br;
			a[1] = ai + bi;
			b[0] = dr * wr - di * wi;
			b[1] = dr * wi + di * wr;
			g += 2 * half;
			budget--;
		}
		fft->g = g - fft->j;

		if (g >= size) {
			fft->g = 0;
			fft->j++;
			if (fft->j >= half) {
				fft->j = 0;
				fft->half = half >> 1;
				if (fft->half == 0) return true;
			}
		}
	}
	return false;
}

// the FFT delivers its result in bit-reversed order
int fftBitReverse(int k, int size) {
	int r = 0;
	for (int i = 1; i < size; i <<= 1) {
		r = (r << 1) | (k & 1);
		k >>= 1;
	}
	return r;
}
