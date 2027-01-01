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

#include "comm.h"
#include "spi.h"
#include "audio.h"
#include "binaural.h"
#include "reverb.h"

void commExecCommand(unsigned short classId, unsigned short channel, unsigned short index, unsigned short valueCount, void* values) {
	/*
	  SPI ClassIds:
	  '?' = Request of the status data
	  'b' = Binaural mixer (see README.md)
	  'a' = Auxiliary
	*/

	float* floatValues = (float*)values;
	int* intValues = (int*)values;

	switch (classId) {
		case '?': // request-class
			switch (channel) {
				case 0:
					// use this for reading data from the txBuffer without putting new data to buffer
					break;
				case 'u': // update-packet
					#if USE_SPI_TXD_MODE == 0
						spiCommData[0] = DSP_VERSION;
						memcpy(&spiCommData[1], &cyclesTotal, sizeof(uint32_t));
						spiCommData[2] = heap_space_unused(0); // returns free heap in 32-bit words. ID=0: internal RAM, ID=1: external SDRAM
						spiSendArray('s', 'u', 0, 3, &spiCommData[0]);
					#elif USE_SPI_TXD_MODE == 1
						parameter = 0x0000002A; // *
						memcpy(&spiCommData[0], &parameter, sizeof(uint32_t));

						_classId = 's';
						_channel = 'u';
						_index = 0;
						_valueCount = 3;
						parameter = (_valueCount << 24) + (_index << 16) + (_channel << 8) + _classId;
						memcpy(&spiCommData[1], &parameter, sizeof(uint32_t));
						parameter = 0x00000023; // #
						memcpy(&spiCommData[5], &parameter, sizeof(uint32_t));

						spiCommData[2] = DSP_VERSION;
						memcpy(&spiCommData[3], &cyclesTotal, sizeof(uint32_t));
						spiCommData[4] = heap_space_unused(0); // returns free heap in 32-bit words. ID=0: internal RAM, ID=1: external SDRAM

						spiDmaBegin((unsigned int*)&spiCommData[0], _valueCount + 3, false);
					#elif USE_SPI_TXD_MODE == 2
						spiCommData[2] = DSP_VERSION;
						memcpy(&spiCommData[3], &cyclesTotal, sizeof(uint32_t));
						spiCommData[4] = heap_space_unused(0); // returns free heap in 32-bit words. ID=0: internal RAM, ID=1: external SDRAM
						spiCommData[5] = audioGlitchCounter;

						spiDmaBegin((unsigned int*)&spiCommData[0], 6, false); // start DMA-transmission and transmit the first 4 elements of spiCommData
						// after this the DMA-chain will switch to the next spi_tcb
					#endif
					break;
				default:
					break;
			}
			break;
		case 'b': // Binaural mixer: index = first source (0-15), several sources can be sent in one message
			switch (channel) {
				case 'p': // position: azimuth, elevation [degrees], distance [meter]
					for (int i = 0; i < (valueCount / 3); i++) {
						binauralSetPosition(index + i, floatValues[3 * i], floatValues[3 * i + 1], floatValues[3 * i + 2]);
					}
					break;
				case 'v': // volume (linear)
					for (int i = 0; i < valueCount; i++) {
						binauralSetVolume(index + i, floatValues[i]);
					}
					break;
				case 'r': // automatic rotation: azimuth-speed, elevation-speed [degrees per second]
					for (int i = 0; i < (valueCount / 2); i++) {
						binauralSetRotation(index + i, floatValues[2 * i], floatValues[2 * i + 1]);
					}
					break;
				case 'a': // only the azimuth, e.g. while the source is rotating over the head
				case 'e': // only the elevation
				case 'l': // only the distance (length)
					for (int i = 0; i < valueCount; i++) {
						binauralSetCoordinate(index + i, channel, floatValues[i]);
					}
					break;
				case 'm': // master volume (linear)
					if (valueCount == 1) {
						binauralSetMasterVolume(floatValues[0]);
					}
					break;
				case 'h': // room: level (linear), reverb time [seconds]
					if (valueCount == 2) {
						reverbSetParameters(floatValues[0], floatValues[1]);
					}
					break;
				case 'k': // orientation of the head: yaw, pitch, roll [degrees]
					if (valueCount == 3) {
						binauralSetHead(floatValues[0], floatValues[1], floatValues[2]);
					}
					break;
				case 'd': // distance model: reference distance [meter], rolloff, air absorption
					if (valueCount == 3) {
						binauralSetDistanceModel(floatValues[0], floatValues[1], floatValues[2]);
					}
					break;
				default:
					break;
			}
			break;
		case 'a': // Auxiliary
			switch (channel) {
				case 'o':
					// set sine-wave-frequency for both oscillators
					if (valueCount == 4) {
						memcpy(&dsp.oscillatorFreq[0], &floatValues[0], 2 * sizeof(float));
						memcpy(&dsp.oscillatorVolume[0], &floatValues[2], 2 * sizeof(float));
					}
					break;
				case 42:
					// LED Control
					if (valueCount == 1) {
						switch(intValues[0]) {
							case 0:
								break;
							case 1:
								break;
							default:
								break;
						}
					}
					break;
			}
			break;
		default:
			break;
	}

	// for later use: enable DMA-transmission via SPI
	// read data via DMA
	// spiDmaBegin(true, 20);
	// send data via DMA
	// spiDmaBegin(false, 20);
}
