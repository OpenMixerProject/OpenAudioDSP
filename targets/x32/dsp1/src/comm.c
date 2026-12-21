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

// returns true if tapPoint and channel describe a valid row of audioBuffer[][][]
static bool commIsValidAudioRow(unsigned int tapPoint, unsigned int row) {
	return (tapPoint < TAP_COUNT) && (row < DSP_BUF_CHANNELS);
}

// a mix bus is only calculated if at least one channel sends to it
static void commUpdateMixbusActive(void) {
	for (int bus = 0; bus < MAX_MIXBUS; bus++) {
		bool active = false;
		for (int ch = 0; ch < MIXBUS_SEND_SOURCES; ch++) {
			if (mixbusSendVolume[bus][ch] != 0.0f) {
				active = true;
				break;
			}
		}
		dsp.mixbusActive[bus] = active;
	}
}

static void commSetCompressor(sCompressor* comp, bool* enable, const float values[]) {
	comp->value_thresholdDb = values[0];
	comp->value_1_minus_1_by_ratio = values[1]; // here the precalculated (1.0f - 1.0f/ratio) is sent by OMC
	comp->value_makeup = values[2];
	comp->value_coeff_attack = values[3];
	comp->value_hold_ticks = values[4];
	comp->value_coeff_release = values[5];
	*enable = (values[6] == 1.0f);
}

void commExecCommand(unsigned short classId, unsigned short channel, unsigned short index, unsigned short valueCount, void* values) {
	/*
	SPI ClassIds:
	====================
	'?' request-class
	'r' DSP-routing
		index 0: input routing  [row, tapPoint]
		index 1: output routing [row, tapPoint]
	't' set tap-points
		index 0: channel-send-tappoint
		index 1: mixbus-send-tappoint
		index 2: main-send-tappoint
	'v' volume
		index 0: dsp-channels
		index 1: mixbus-channels
		index 2: matrix-channels
		index 3: main-channels
		index 4: monitor-volume

		index 10: solo dsp-channels
		index 11: solo mixbus
		index 12: solo matrix
		index 13: solo main
	'd' delay (in samples)
		'i': input-delay
		'o': output-delay
	'i' insert-point
	's' sends to mixbus
	'm' sends to matrix
	'g' gate
	'e' equalizer
		index 'l': lowcut
		index 'e': 4-band EQ of channel 0..47 (20 biquad_trans coefficients + enable)
		index 'r': reset
		index 'b': 6-band EQ of bus 0..24 (30 biquad_trans coefficients + enable)       [new, not used by OMC yet]
		           bus 0..15 = mix bus 1-16, 16..21 = matrix 1-6, 22..24 = main L/R/Sub
	'c' compressor
		index 0:   compressor of channel 0..31 (7 values)
		index 'b': compressor of bus 0..24 (same 7 values as for channels)               [new, not used by OMC yet]
	'a' auxiliary
		index 0: led-control
	*/

	float* floatValues = (float*)values;
	unsigned int* intValues = (unsigned int*)values;


	switch (classId) {
		case '?': // request-class
			switch (channel) {
				case 0:
					// use this for reading data from the txBuffer without putting new data to buffer
					break;
				case 'u': // update-packet
				{
						cycle_t cycletemp;
						START_CYCLE_COUNT(cycletemp);

						// copy the current cyclemap to spiCommData (as raw 32-bit values)
						for (int i = 0; i < CYCLEMAP_SIZE; i++) {
							memcpy(&spiCommData[SPI_DATA_CYCLE_MAP_STARTINDEX + i], (uint32_t*)&cyclemap[i], sizeof(uint32_t));
						}

						STOP_CYCLE_COUNT(cyclemap[23], cycletemp);

						spiCommData[2] = DSP_VERSION;
						spiCommData[3] = 0.0f;
						spiCommData[4] = 0.0f;

						spiDmaBegin((unsigned int*)&spiCommData[0], 5, false); // start DMA-transmission and transmit the first 5 elements of spiCommData
						// after this the DMA-chain will switch to the next spi_tcb

					break;
				}
				default:
					break;
			}
			break;
		case 'r': // DSP routing
			if ((valueCount != 2) || !commIsValidAudioRow(intValues[1], intValues[0])) {
				return;
			}

			// intValues[0] contains the audioBuffer-row (DSP_BUF_IDX_xxx) for this channel
			// intValues[1] contains the tapPoint for this channel
			switch (index) {
				case 0:
					if (channel >= MAX_CHAN_FPGA) {
						return;
					}
					dsp.inputSourcePtr[channel] = &audioBuffer[intValues[1]][intValues[0]][0];
					break;
				case 1:
					if (channel >= (MAX_CHAN_FPGA + MAX_CHAN_DSP2)) {
						return;
					}
					dsp.outputSourcePtr[channel] = &audioBuffer[intValues[1]][intValues[0]][0];
					break;
			}

			break;
		case 't': // set tapPoints
			if ((valueCount != 2) || (intValues[1] >= TAP_COUNT)) {
				return;
			}

			switch (index) {
				case 0: // ChannelSend-TapPoint
					if ((channel >= MIXBUS_SEND_SOURCES) || (intValues[0] >= MAX_MIXBUS)) {
						return;
					}
					{
						int bus = intValues[0];
						int tap = intValues[1];
						audioBufferBusSource[bus][channel] = &audioBuffer[tap][DSP_BUF_IDX_DSPCHANNEL + channel][0];
					}
					break;
				#if DEBUG_DISABLE_MATRIX == 0
				case 1: // MixbusSend-TapPoint
					if ((channel >= MAX_MIXBUS) || (intValues[0] >= MAX_MATRIX)) {
						return;
					}
					//dsp.sendMatrixTapPoint[intValues[0]][channel] = intValues[1];
					break;
				case 2: // MainSend-TapPoint
					if ((channel >= MAX_MAIN) || (intValues[0] >= MAX_MATRIX)) {
						return;
					}
					//dsp.sendMatrixTapPoint[intValues[0]][MAX_MIXBUS + channel] = intValues[1];
					break;
				#endif
			}
			break;
		case 'v': // volume
			switch (index) {
				case DSP_SETTINGS_VOLUME: // Volume DSP-Channels / FX-Return / Mixbusses
					if (channel >= MAIN_SEND_SOURCES) {
						return;
					}

					if (valueCount == 5)
					{
						// Trim only on the 40 DSP-Channels
						if (channel < MAX_CHAN_FPGA)
						{
							dsp.trim[channel] = floatValues[0];
						}
						dsp.channelVolumeSet[channel] = floatValues[1];
						mainSendVolume[0][channel] = floatValues[2]; // to main left
						mainSendVolume[1][channel] = floatValues[3]; // to main right
						mainSendVolume[2][channel] = floatValues[4]; // to main sub
					}
					break;

				case DSP_SETTINGS_MATRIX_VOLUME: // Matrix-Channels
					#if DEBUG_DISABLE_MATRIX == 0
					if ((valueCount == 1) && (channel < MAX_MATRIX)) {
						dsp.matrixVolume[channel] = floatValues[0];
					}
					#endif
					break;
				case DSP_SETTINGS_MAIN_VOLUME: // Main-Channels
					if (valueCount == 3) {
						memcpy(&dsp.mainVolumeSet[0], &floatValues[0], 3 * sizeof(float));
					}
					break;
				case DSP_SETTINGS_MONITORING_VOLUME: // Monitoring
					if (valueCount == 1) {
						dsp.monitorVolume = floatValues[0];
					}
					break;

				case DSP_SETTINGS_SOLO: // Solo DSP-Channel / FX-Return / Mixbusses
					if (channel >= MAIN_SEND_SOURCES) {
						return;
					}

					if (valueCount == 2) {
						dsp.dspChannelSolo[channel] = (intValues[0] > 0);
						dsp.soloActive = (intValues[1] > 0);
					}

					break;

				case DSP_SETTINGS_MATRIX_SOLO: // Matrix Solo
					#if DEBUG_DISABLE_MATRIX == 0
					if (channel >= (MAX_MATRIX)) {
						return;
					}

					if (valueCount == 2) {
						dsp.matrixSolo[channel] = (intValues[0] > 0);
						dsp.soloActive = (intValues[1] > 0);
					}
					#endif
					break;

				case DSP_SETTINGS_MAIN_SOLO: // Solo Main
					if (valueCount == 3) {
						dsp.mainLrSolo = (intValues[0] > 0);
						dsp.mainSubSolo = (intValues[1] > 0);
						dsp.soloActive = (intValues[2] > 0);
					}
					break;

				default:
					break;
			}
			break;
		case 'd': // delay for input or output (in samples)
		{
			if ((channel >= MAX_CHAN_FPGA) || (valueCount != 1)) {
				return;
			}

			// limit the delay to the length of the delay line (otherwise we would read outside of it)
			int delaySamples = (intValues[0] > MAX_DELAY_SAMPLES) ? MAX_DELAY_SAMPLES : (int)intValues[0];

			switch (index) {
				#if DEBUG_DISABLE_INTPUTDELAY == 0
				case 'i': // input-delay
					dsp.inputDelay[channel].delaySamples = delaySamples;
					break;
				#endif
				#if DEBUG_DISABLE_OUTPUTDELAY == 0
				case 'o': // output-delay
					dsp.outputDelay[channel].delaySamples = delaySamples;
					break;
				#endif
			}
			break;
		}
		case 'i': // set insert-point of individual channels
			if (valueCount == 1) {
				if (channel >= DSP_BUF_CHANNELS) {
					return;
				}

				int channel_1based = channel + 1;
				int source = intValues[0];

				if (source == 0)
				{
					// insert = OFF -> connect to own channel
					int tap = TAP_PRE_FADER;

					// DSP_BUF_IDX_DSP2_FXINS and all channels >= DSP_BUF_IDX_DSP2_AUX have no fader, so we have to use TAP_INPUT instead TAP_PRE_FADER
					if (
							((channel_1based >= DSP_BUF_IDX_MIXBUS) && (channel_1based <= DSP_BUF_IDX_MIXBUS + MAX_MIXBUS)) ||
							((channel_1based >= DSP_BUF_IDX_DSP2_FXINS) && (channel_1based <= (DSP_BUF_IDX_DSP2_FXINS + MAX_DSP2_FXINSERT))) ||
							(channel_1based >= DSP_BUF_IDX_DSP2_AUX)
					   )
					{
						tap = TAP_INPUT;
					}

					audioBufferInsertSource[channel_1based] = &audioBuffer[tap][channel_1based][0];
				}
				else
				{
					// insert = ON -> connect to desired audio-source
					audioBufferInsertSource[channel_1based] = &audioBuffer[TAP_INPUT][source][0];
				}
			}
			break;
		case 's': // sends to Mixbus
			if (valueCount == MAX_MIXBUS) {
				if (channel >= MIXBUS_SEND_SOURCES) {
					return;
				}

				for (int i = 0; i < MAX_MIXBUS; i++) {
					mixbusSendVolume[i][channel] = floatValues[i];
				}
				commUpdateMixbusActive();
			}
			break;
		case 'm': // sends to Matrix
			#if DEBUG_DISABLE_MATRIX == 0
			if (valueCount == (MAX_MIXBUS + MAX_MAIN)) {
				if (channel >= (MAX_MATRIX)) {
					return;
				}

				for (int i = 0; i < (MAX_MIXBUS + MAX_MAIN); i++) {
					dsp.sendMatrixVolume[channel][i] = floatValues[i];
				}
			}
			#endif
			break;
		case 'g': // gate
			if (channel >= (MAX_CHAN_FULLFEATURED)) {
				return;
			}

			if (valueCount == 6) {
				dsp.dspChannelGate[channel].value_threshold = floatValues[0];
				dsp.dspChannelGate[channel].value_gainmin = floatValues[1];
				dsp.dspChannelGate[channel].value_coeff_attack = floatValues[2];
				dsp.dspChannelGate[channel].value_hold_ticks = floatValues[3];
				dsp.dspChannelGate[channel].value_coeff_release = floatValues[4];
				dsp.dspChannelGate[channel].value_enable = (floatValues[5] == 1.0f);
			}
			break;
		case 'e': // Equalizer/Filter
			switch (index) {
				case 'l': // LowCut
					if (channel >= CHANNELS_WITH_LOWCUT) {
						return;
					}

					if (valueCount == 2) {
						// copy coefficient
						dsp.lowcutCoeff[channel] = floatValues[0]; // equation = 1.0f / (1.0f + 2.0f * M_PI * desiredLowCutFrequency * (1.0f/samplerate));
						dsp.lowcutEnable[channel] = (floatValues[1] == 1.0f);
					}
					break;
				case 'e': // 4-band EQ of a channel
					if (channel >= CHANNELS_WITH_4BD_EQ) {
						return;
					}

					if (valueCount == ((5 * EQ_4BD_BANDS) + 1)) {
						// copy biquad-coefficients (already interleaved for biquad_trans by OMC)
						for (int i = 0; i < (5 * EQ_4BD_BANDS); i++) {
							peqCoeffs_4BD_EQ[channel][i] = floatValues[i];
						}
						dsp.eqActive[channel] = floatValues[5 * EQ_4BD_BANDS] != 0;
					}
					break;
				case 'b': // 6-band EQ of a bus (mix bus, matrix, main)
					if (channel >= CHANNELS_WITH_6BD_EQ) {
						return;
					}

					if (valueCount == ((5 * EQ_6BD_BANDS) + 1)) {
						for (int i = 0; i < (5 * EQ_6BD_BANDS); i++) {
							peqCoeffs_6BD_EQ[channel][i] = floatValues[i];
						}
						dsp.busEqActive[channel] = floatValues[5 * EQ_6BD_BANDS] != 0;
					}
					break;
				case 'r': // reset channel-parameters
					if (channel < CHANNELS_WITH_LOWCUT) {
						// init single-pole lowcut (50 Hz) and clear its state
						dsp.lowcutCoeff[channel] = 0.993497573586;
						dsp.lowcutStatesInput[channel] = 0.0;
						dsp.lowcutStatesOutput[channel] = 0.0;
					}
					if (channel >= CHANNELS_WITH_4BD_EQ) {
						return;
					}

					// initialize PEQs
					float coeffs[5] = {1, 0, 0, 0, 0}; // a0, a1, a2, b1, b2: direct passthrough
					for (int i_peq = 0; i_peq < EQ_4BD_BANDS; i_peq++) {
						fxSetPeqCoeffs(channel, i_peq, &coeffs[0]);
					}

					// reset biquad-integrators
					memset(&dsp.peqStates_4BD_EQ[channel][0], 0, 2 * EQ_4BD_BANDS * sizeof(float));

					break;
			}
			break;
		case 'c': // Compressor
			if (valueCount != 7) {
				return;
			}

			if (index == 'b') {
				// compressor of a bus (mix bus, matrix, main)
				if (channel < CHANNELS_WITH_6BD_EQ) {
					commSetCompressor(&dsp.busCompressor[channel], &dsp.busCompressorEnable[channel], floatValues);
				}
			} else {
				// compressor of an input channel
				if (channel < MAX_CHAN_FULLFEATURED) {
					commSetCompressor(&dsp.dspChannelCompressor[channel], &dsp.compressorEnable[channel], floatValues);
				}
			}
			break;
		default:
			break;
	}
}
