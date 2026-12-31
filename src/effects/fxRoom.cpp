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
  Copyright 2026 OpenMixerProject
  https://github.com/OpenMixerProject/OpenX32

  This program is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License
  version 3 as published by the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.
*/

#include "fxRoom.h"

#if FX_USE_ROOM == 1

#pragma file_attr("prefersMem=internal") // let the linker know, that all variables should be placed into the internal ram

#if SAMPLES_IN_BUFFER != ROOM_BLOCK
	#error fxRoom needs SAMPLES_IN_BUFFER = ROOM_BLOCK
#endif

// everything except the kernel runs only at startup or on parameter-changes
#pragma optimize_for_space

fxRoom::fxRoom(int fxSlot, float* bufIn[], float* bufOut[], int channelMode) : fx(fxSlot, bufIn, bufOut, channelMode) {
	// constructor
	// code of constructor of baseclass is called first. So add here only effect-specific things

	// get the pointers to the sample-buffers
	_bufIn[0] = bufIn[0];
	_bufIn[1] = bufIn[1];
	_bufOut[0] = bufOut[0];
	_bufOut[1] = bufOut[1];

	// The effect is silent until the first parameters are received (OpenMixerControl sends them right after the installation)
	_extMem = (float*)(_memoryAddress);
	_extMemSize = _kernel.init(_extMem);
	_extMemClearPos = 0;
}

fxRoom::~fxRoom() {
    // destructor
}

void fxRoom::rxData(float data[], int len) {
	// data received from x32ctrl, see fxRoom.h
	if (len != ROOM_PARAMS) return;

	_kernel.setParameters(data);
}

void fxRoom::process() {
	if (_startup) {
		// clear the used SD-RAM
		int end = _extMemClearPos + clearWords;
		if (end > _extMemSize) end = _extMemSize;
		#pragma no_vectorization // no SIMD-access to the SDRAM
		for (int k = _extMemClearPos; k < end; k++) _extMem[k] = 0.0f;
		_extMemClearPos = end;

		for (int ch = 0; ch < 2; ch++) {
			for (int i = 0; i < SAMPLES_IN_BUFFER; i++) _bufOut[ch][i] = 0.0f;
		}

		if (_extMemClearPos >= _extMemSize) {
			_startup = false;
		}
		return;
	}

	_kernel.process(_bufIn[0], _bufIn[1], _bufOut[0], _bufOut[1]);
}

#endif
