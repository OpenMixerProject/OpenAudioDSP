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
  Copyright 2025 OpenMixerProject
  https://github.com/OpenMixerProject/OpenX32

  This program is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License
  version 3 as published by the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.
*/

#include "fx.h"

float linearToDb(float linear) {
	if (linear <= 0.00001f) return -100.0f;
	return 20.0f * log10f(linear);
}

float dbToLinear(float dB) {
    return powf(10.0f, dB * 0.05f);
}

float calcRMS(const float* __restrict src) {
    float sumOfSquares = 0.0f;

    #pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER, 2)
    #pragma vector_for
    for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
        float sample = src[s];
        sumOfSquares += sample * sample;
    }

    float meanSquare = sumOfSquares * (1.0f / SAMPLES_IN_BUFFER);

    return sqrtf(meanSquare);
}
