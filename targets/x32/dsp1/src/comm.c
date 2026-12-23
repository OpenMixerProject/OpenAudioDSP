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

// a bus is only calculated if at least one source sends to it
static bool commHasSend(const float pm gains[], int count) {
	for (int i = 0; i < count; i++) {
		if (gains[i] != 0.0f) {
			return true;
		}
	}
	return false;
}

static void commUpdateMixbusActive(void) {
	for (int bus = 0; bus < MAX_MIXBUS; bus++) {
		dsp.mixbusActive[bus] = commHasSend(&mixbusSendVolume[bus][0], MIXBUS_SEND_SOURCES);
	}
}

// Compressor or expander: the values are precalculated by OMC, see dynamics.h
static void commSetCompressor(sDynamicsPair pairs[], bool enabled[], int channel, const float values[]) {
	sDynamicsSettings settings;
	settings.thresholdDb = values[0];
	settings.slope = values[1];
	settings.wet = values[2];
	settings.coeffAttack = values[3];
	settings.holdTicks = values[4];
	settings.coeffRelease = values[5];
	settings.direction = values[7];
	settings.kneeDb = values[8];
	settings.dry = values[9];
	settings.limitDb = -100.0f;
	settings.attackOnClose = (values[7] > 0.0f); // the expander opens with the attack time (like a gate)
	dynamicsSet(pairs, enabled, channel, values[6] == 1.0f, &settings);
}

// Gate, expander or ducker (= negative slope)
static void commSetGate(int channel, const float values[]) {
	bool ducker = (values[6] < 0.0f);
	sDynamicsSettings settings;
	settings.thresholdDb = values[0];
	settings.limitDb = values[1];
	settings.coeffAttack = values[2];
	settings.holdTicks = values[3];
	settings.coeffRelease = values[4];
	settings.slope = ducker ? -values[6] : values[6];
	settings.direction = ducker ? 1.0f : -1.0f;
	settings.kneeDb = 0.0f;
	settings.wet = 1.0f;
	settings.dry = 0.0f;
	settings.attackOnClose = ducker;
	dynamicsSet(dsp.gate, dsp.gateEnable, channel, values[5] == 1.0f, &settings);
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
		index 1: mixbus-send-tappoint: channel = mix bus 0..15, [matrix 0..5, tapPoint]
		index 2: main-send-tappoint:   channel = main left/right/sub 0..2, [matrix 0..5, tapPoint]
		index 3: monitor-tappoints [channels and mix busses, matrices, main]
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
	'm' sends to matrix: channel = matrix 0..5, [16 x mix bus, main left, main right, main sub]
	'g' gate
		index 0: [threshold dBFS, range dB (negative), attack, hold, release, enable, slope]
		         gate: slope 100, expander: slope = ratio - 1, ducker: slope -100
		index 'k': key source [audioBuffer-row, 0 = own channel]
	'e' equalizer
		index 'l': lowcut of channel 0..39 (10 biquad_trans coefficients of two sections + enable)
		index 'e': 4-band EQ of channel 0..47 (20 biquad_trans coefficients + enable)
		index 'r': reset EQ and lowcut of channel 0..47
		index 'b': 6-band EQ of bus 0..24 (30 biquad_trans coefficients + enable)
		           bus 0..15 = mix bus 1-16, 16..21 = matrix 1-6, 22..24 = main L/R/Sub
		index 'q': reset EQ of bus 0..24
	'c' compressor / expander
		index 0:   channel 0..31 [threshold dBFS, slope, wet, attack, hold, release, enable,
		           direction, knee dB, dry] (see dynamics.h)
		           compressor: direction +1, slope = 1 - 1/ratio, expander: direction -1, slope = ratio - 1
		           wet = mix * makeup, dry = 1 - mix
		index 'b': bus 0..24 (same 10 values as for channels)
		index 'l': stereo link of bus 0, 2, 4 ... 22 with the next bus [0/1] (common detector)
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
			if (index == 3) { // tappoints of the monitor bus (solo)
				if ((valueCount != 3) || (intValues[0] >= TAP_COUNT) || (intValues[1] >= TAP_COUNT) || (intValues[2] >= TAP_COUNT)) {
					return;
				}
				dsp.monitorChannelTapPoint = intValues[0];
				dsp.monitorMatrixTapPoint = intValues[1];
				dsp.monitorMainTapPoint = intValues[2];
				return;
			}

			if ((valueCount != 2) || (intValues[1] >= TAP_COUNT)) {
				return;
			}

			switch (index) {
				case 0: // ChannelSend-TapPoint
					if ((channel >= MIXBUS_SEND_SOURCES) || (intValues[0] >= MAX_MIXBUS)) {
						return;
					}
					audioBufferBusSource[intValues[0]][channel] = &audioBuffer[intValues[1]][DSP_BUF_IDX_DSPCHANNEL + channel][0];
					break;
				#if DEBUG_DISABLE_MATRIX == 0
				case 1: // MixbusSend-TapPoint
					if ((channel >= MAX_MIXBUS) || (intValues[0] >= MAX_MATRIX)) {
						return;
					}
					audioBufferMatrixSource[intValues[0]][channel] = &audioBuffer[intValues[1]][DSP_BUF_IDX_MIXBUS + channel][0];
					break;
				case 2: // MainSend-TapPoint
					if ((channel >= MAX_MAIN) || (intValues[0] >= MAX_MATRIX)) {
						return;
					}
					audioBufferMatrixSource[intValues[0]][MAX_MIXBUS + channel] = &audioBuffer[intValues[1]][DSP_BUF_IDX_MAINLEFT + channel][0];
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
						dsp.channelVolumeSet[channel] = floatValues[1]; // channel-fader-volume to TAP_POST_FADER
						mainSendVolume[0][channel] = floatValues[2]; // to main left
						mainSendVolume[1][channel] = floatValues[3]; // to main right
						mainSendVolume[2][channel] = floatValues[4]; // to main sub
					}
					break;

				case DSP_SETTINGS_MATRIX_VOLUME: // Matrix-Channels
					#if DEBUG_DISABLE_MATRIX == 0
					if ((valueCount == 1) && (channel < MAX_MATRIX)) {
						dsp.matrixVolumeSet[channel] = floatValues[0];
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
				int channel_1based = channel + 1;
				unsigned int source = intValues[0];

				if ((channel_1based >= DSP_BUF_CHANNELS) || (source >= DSP_BUF_CHANNELS)) {
					return;
				}

				if (source == 0)
				{
					// insert = OFF -> connect to own channel
					audioBufferInsertSource[channel_1based] = audioInsertOffSource(channel_1based);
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
					matrixSendVolume[channel][i] = floatValues[i];
				}
				dsp.matrixActive[channel] = commHasSend(&matrixSendVolume[channel][0], MATRIX_SEND_SOURCES);
			}
			#endif
			break;
		case 'g': // gate
			if (channel >= (MAX_CHAN_FULLFEATURED)) {
				return;
			}

			if (index == 'k') {
				#if FEATURE_GATE_KEYSOURCE == 1
				if ((valueCount == 1) && (intValues[0] < DSP_BUF_CHANNELS)) {
					dsp.gateKeySource[channel] = (intValues[0] == 0) ? audioGateKeyOffSource(channel) : &audioBuffer[TAP_INPUT][intValues[0]][0];
				}
				#endif
			} else if (valueCount == 7) {
				commSetGate(channel, floatValues);
			}
			break;
		case 'e': // Equalizer/Filter
			switch (index) {
				case 'l': // LowCut
					if (channel >= CHANNELS_WITH_LOWCUT) {
						return;
					}

					if (valueCount == 11) {
						#if FEATURE_LOWCUT_SLOPES == 1
						for (int i = 0; i < 10; i++) {
							lowcutCoeffs[channel][i] = floatValues[i];
						}
						#else
						// coefficient of the single-pole lowcut from the first section (exact for 6 dB/oct)
						dsp.lowcutCoeff[channel] = floatValues[6];
						#endif
						dsp.lowcutEnable[channel] = (floatValues[10] == 1.0f);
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
						#if FEATURE_LOWCUT_SLOPES == 1
						memset(&dsp.lowcutStates[channel][0], 0, sizeof(dsp.lowcutStates[0]));
						#else
						dsp.lowcutStatesInput[channel] = 0.0f;
						dsp.lowcutStatesOutput[channel] = 0.0f;
						#endif
					}
					if (channel < CHANNELS_WITH_4BD_EQ) {
						audioResetEq4(channel);
					}
					break;
				case 'q': // reset the EQ of a bus
					if (channel < CHANNELS_WITH_6BD_EQ) {
						audioResetEq6(channel);
					}
					break;
			}
			break;
		case 'c': // Compressor
			if (index == 'l') {
				// stereo link of two busses
				if ((valueCount == 1) && (channel < (CHANNELS_WITH_6BD_EQ - 1)) && ((channel % 2) == 0)) {
					dynamicsSetLink(dsp.busCompressor, channel, intValues[0] > 0);
				}
				return;
			}
			if (valueCount != 10) {
				return;
			}

			if (index == 'b') {
				// compressor of a bus (mix bus, matrix, main)
				if (channel < CHANNELS_WITH_6BD_EQ) {
					commSetCompressor(dsp.busCompressor, dsp.busCompressorEnable, channel, floatValues);
				}
			} else {
				// compressor of an input channel
				if (channel < MAX_CHAN_FULLFEATURED) {
					commSetCompressor(dsp.compressor, dsp.compressorEnable, channel, floatValues);
				}
			}
			break;
		default:
			break;
	}
}
