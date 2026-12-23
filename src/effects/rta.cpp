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

  This file implements a nice Real-Time-Analyzer (RTA) using FFT
  The spectrum will be smoothed to display a nice spectrogram

  Only the 64 values of the display are located in the internal memory. All other buffers are in
  the external SDRAM and the calculation is distributed over 240 audio-blocks (40ms):
     32 blocks  copy the last 512 samples and apply the window
    144 blocks  FFT
     64 blocks  convert the spectrum to the logarithmic bands of the display
*/

#include "rta.h"
#include "fft.h"

#pragma file_attr("prefersMem=internal")
#pragma optimize_for_space

float pm rta_display[RTA_DISPLAY_BANDS]; // peak-amplitude, full-scale = 2^31

#if USE_RTA == 1

#if (4 * RTA_FFT_SIZE) > SDRAM_RTA_SIZE
	#error "RTA_FFT_SIZE is too large for the reserved SDRAM"
#endif

// buffers in the external SDRAM (reserved in app.ldf)
static float* const rtaWork = (float*)SDRAM_RTA_START;									// complex values of the FFT
static float* const rtaRing = (float*)(SDRAM_RTA_START + (2 * RTA_FFT_SIZE));	// last input-samples
static float* const rtaCos = (float*)(SDRAM_RTA_START + (3 * RTA_FFT_SIZE));	// cos(2 * pi * i / N)

enum eRtaPhase { RTA_WINDOW, RTA_FFT, RTA_DISPLAY };
static eRtaPhase rtaPhase;
static sFft rtaFft;
static int rtaPos;			// position within the current phase
static int rtaRingPos;		// next position to write, points to the oldest sample
static int rtaRingStart;	// first sample of the current calculation
static int rtaBin;			// next FFT-bin for the display
static float rtaExp;		// logarithmic distribution of the bands

void rtaInit(void) {
	for (int i = 0; i <= (RTA_FFT_SIZE / 2); i++) {
		rtaCos[i] = cosf((2.0f * M_PI / (float)RTA_FFT_SIZE) * (float)i);
	}
	for (int i = 0; i < RTA_FFT_SIZE; i++) {
		rtaRing[i] = 0.0f;
	}
	for (int i = 0; i < RTA_DISPLAY_BANDS; i++) {
		rta_display[i] = 0.0f;
	}
	rtaRingPos = 0;
	rtaRingStart = 0;
	rtaPos = 0;
	rtaPhase = RTA_WINDOW;
}

// power of a single FFT-bin
static float rtaPower(int bin) {
	const float* z = &rtaWork[2 * fftBitReverse(bin, RTA_FFT_SIZE)];
	float re = z[0];
	float im = z[1];
	return re * re + im * im;
}

void rtaProcess(const float* inBuf) {
	// the ring-buffer always contains the last RTA_FFT_SIZE samples
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		rtaRing[rtaRingPos + s] = inBuf[s];
	}
	rtaRingPos = (rtaRingPos + SAMPLES_IN_BUFFER) & (RTA_FFT_SIZE - 1);

	switch (rtaPhase) {
		case RTA_WINDOW:
			// Hann-window. This phase reads faster than the input writes, so the frame is consistent
			if (rtaPos == 0) {
				rtaRingStart = rtaRingPos;
			}
			for (int i = 0; i < RTA_SAMPLES; i++) {
				int t = (rtaPos <= (RTA_FFT_SIZE / 2)) ? rtaPos : (RTA_FFT_SIZE - rtaPos);
				rtaWork[2 * rtaPos] = rtaRing[(rtaRingStart + rtaPos) & (RTA_FFT_SIZE - 1)] * (0.5f - 0.5f * rtaCos[t]);
				rtaWork[2 * rtaPos + 1] = 0.0f;
				rtaPos++;
			}
			if (rtaPos >= RTA_FFT_SIZE) {
				fftStart(&rtaFft, RTA_FFT_SIZE);
				rtaPhase = RTA_FFT;
			}
			break;

		case RTA_FFT:
			if (fftStep(&rtaFft, rtaWork, rtaCos, RTA_BUTTERFLIES)) {
				rtaPos = 0;
				rtaBin = 0;
				rtaExp = 1.0f; // = exp(k * band)
				rtaPhase = RTA_DISPLAY;
			}
			break;

		case RTA_DISPLAY:
			{
				// Step 1: get the value of a single band
				// bin = (N/2 - 1) * (exp(k * band) - 1) / (exp(k * (bands - 1)) - 1) with k = 0.07
				const float scale = (float)((RTA_FFT_SIZE / 2) - 1) * (1.0f / 81.2694638f); // exp(0.07 * 63) - 1
				float index = scale * (rtaExp - 1.0f);
				rtaExp *= 1.0725081813f; // exp(0.07)

				int bin = (int)index;
				if (bin > ((RTA_FFT_SIZE / 2) - 2)) bin = (RTA_FFT_SIZE / 2) - 2;

				// linear interpolation between two bins (several bands per bin at low frequencies)
				float low = sqrtf(rtaPower(bin));
				float target = low + (index - (float)bin) * (sqrtf(rtaPower(bin + 1)) - low);

				// at high frequencies each band covers several bins: take the maximum of all bins since
				// the last band, otherwise a tone between two bands would not be displayed
				float power = 0.0f;
				for (; rtaBin < bin; rtaBin++) {
					float binPower = rtaPower(rtaBin);
					if (binPower > power) power = binPower;
				}
				rtaBin = bin + 1;
				if (power > (target * target)) target = sqrtf(power);

				// Step 2: temporal smoothing of the amplitude (ballistic optimization to smooth the spectrum)
				float diff = (target * (2.0f / (float)RTA_FFT_SIZE)) - rta_display[rtaPos];
				rta_display[rtaPos] += ((diff > 0.0f) ? 0.95f : 0.7f) * diff;
				rtaPos++;
			}
			if (rtaPos >= RTA_DISPLAY_BANDS) {
				rtaPos = 0;
				rtaPhase = RTA_WINDOW;
			}
			break;
	}
}

#endif
