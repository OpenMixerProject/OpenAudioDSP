#ifndef DEFINES_H_
#define DEFINES_H_

#include "defines_settings.h"
#include "openaudiodsp/block_size.h"

// ------------------------------------------------------------------------------------
// Debugging / profiling

#define DO_CYCLE_COUNTS				   // enable cycle counter (and the DSP Load Indicator)
#define DEBUG_COUNT_CYCLES_DETAIL 1    // fills cyclemap[] with the cycles of every processing stage (~300 cycles overhead)

#define SRUDEBUG  					// Check SRU Routings for errors. Can be removed on final design

// ------------------------------------------------------------------------------------
// Feature set of the mixing engine
//
// Every feature below costs DSP cycles only when it is switched on via SPI
// (the enable-flags are false after boot), except for a few memory copies.

#define CHANNELS_WITH_LOWCUT	MAX_CHAN_FPGA		// 40: 32 input channels + 8 AUX channels
#define MAX_CHAN_FULLFEATURED	32	// channels with gate + compressor: the 32 input channels (AUX channels have no dynamics)
#define CHANNELS_WITH_4BD_EQ	(MAX_CHAN_FPGA + MAX_DSP2_FXRETURN)	// 48: input channels, AUX and FX returns use a 4-band PEQ
#define EQ_4BD_BANDS			4

// "Bus processing": 6-band PEQ + compressor for mix busses, matrices and the main bus.
// 0 = busses are only summed and faded (as in the previous firmware)
// 1 = full bus channel strip: sum -> 6-band EQ -> compressor -> fader
#define BUS_PROCESSING			1
#define EQ_6BD_BANDS			6
#define BUS_INDEX_MIXBUS		0							// bus 0..15:  mix bus 1-16
#define BUS_INDEX_MATRIX		(BUS_INDEX_MIXBUS + MAX_MIXBUS)	// bus 16..21: matrix 1-6
#define BUS_INDEX_MAIN			(BUS_INDEX_MATRIX + MAX_MATRIX)	// bus 22..24: main left, right, sub
#define CHANNELS_WITH_6BD_EQ	(MAX_MIXBUS + MAX_MATRIX + MAX_MAIN)	// 25 busses with 6-band EQ and compressor

#define BUS_COMPRESSOR_PAIRS	((CHANNELS_WITH_6BD_EQ + 1) / 2)	// the dynamics are calculated in pairs, the partner of main sub is unused

// Optional functions of the original X32. They can be switched off here to save cycles and memory.
// The SPI protocol does not change, the values of a disabled function are just ignored.
#ifndef FEATURE_LOWCUT_SLOPES
#define FEATURE_LOWCUT_SLOPES	1	// 1 = lowcut with 6, 12, 18 or 24 dB/oct, 0 = always 6 dB/oct
#endif
#ifndef FEATURE_GATE_KEYSOURCE
#define FEATURE_GATE_KEYSOURCE	1	// 1 = the gate can be controlled by another signal (key source)
#endif
#ifndef FEATURE_GAIN_METERS
#define FEATURE_GAIN_METERS		1	// 1 = send the gain reduction of all gates and compressors to OMC
#endif

// ------------------------------------------------------------------------------------
// Indices of the channels in audioBuffer[TAP][CHANNEL][SAMPLE] (same numbering as in OMC)

#define DSP_BUF_IDX_OFF			0	// no audio
#define DSP_BUF_IDX_DSPCHANNEL	1	// DSP-Channel 1-32
#define DSP_BUF_IDX_AUX			33	// Aux-Channel 1-8
#define DSP_BUF_IDX_DSP2_FXRET	41  // FXDSP2 FX-Return-Channel 1-8
#define DSP_BUF_IDX_MIXBUS		49	// Mixbus 1-16
#define DSP_BUF_IDX_DSP2_FXINS	65	// FXDSP2 FX-Insert-Channel 1-8
#define DSP_BUF_IDX_MAINLEFT	73	// main left
#define DSP_BUF_IDX_MAINRIGHT	74	// main right
#define DSP_BUF_IDX_MAINSUB		75	// main sub
#define DSP_BUF_IDX_MATRIX		76	// Matrix 1-6
#define DSP_BUF_IDX_DSP2_AUX	82	// FXDSP2 AUX-Channel 1-8
#define DSP_BUF_IDX_MONLEFT		90	// Monitor Left
#define DSP_BUF_IDX_MONRIGHT	91	// Monitor Right
#define DSP_BUF_IDX_TALKBACK	92	// Talkback
#define DSP_BUF_CHANNELS		93	// number of rows in audioBuffer[][]

// ------------------------------------------------------------------------------------
// SPI protocol (must match OMC)

#define CYCLEMAP_SIZE			33
#define SPI_DATA_CYCLE_MAP_STARTINDEX 5
#define SPI_DATA_VU_DATA_STARTINDEX (SPI_DATA_CYCLE_MAP_STARTINDEX + CYCLEMAP_SIZE)
#define SPI_DATA_GAIN_STARTINDEX (SPI_DATA_VU_DATA_STARTINDEX + DSP_BUF_CHANNELS - 1)	// gain of the dynamics, four values per word
#define GAIN_METERS				(MAX_CHAN_FULLFEATURED + MAX_CHAN_FULLFEATURED + CHANNELS_WITH_6BD_EQ)	// 32 gates, 32 channel compressors, 25 bus compressors
#define GAIN_METER_WORDS		((GAIN_METERS + 3) / 4)
#define SPI_DMA_COMMDATA_SIZE	(3 + CYCLEMAP_SIZE + MAX_CHAN_FPGA + 3 + 100)

#define SDRAM_START  			0x04000000	// start address of SDRAM on Bank1 (nMS1)
#define SDRAM_AUDIO_START  		0x04080000	// start address of audio-data in SDRAM on Bank1 (nMS1)
#define SDRAM_SIZE	 			0x00400000	// size of SDRAM in 32-bit words (16 MiB)

#define MAX_CHAN_FPGA			40	// total channels that are received from FPGA
#define MAX_CHAN_DSP2			24	// total channels that are received from DSP2
#define MAX_DSP2_FXRETURN		8	// FX Return-Channels from DSP2
#define MAX_DSP2_FXINSERT		8	// FX Insert-Channels from DSP2
#define MAX_DSP2_AUX			8	// AUX-Return-Channels from DSP2
#define MAX_MIXBUS				16	// internal Mixbus-Channels
#define MAX_MATRIX				6	// internal Matrix-Channels
#define MAX_MAIN				3	// internal Mainbus-Channels
#define MAX_MONITOR				3	// internal Monitor-Channels

#define CHANNELS_WITH_FADER		(MAX_CHAN_FPGA + MAX_DSP2_FXRETURN)	// 48 channels with fader (and sends to the mix busses)
#define MIXBUS_SEND_SOURCES		(MAX_CHAN_FPGA + MAX_DSP2_FXRETURN)
#define MAIN_SEND_SOURCES		(CHANNELS_WITH_FADER + MAX_MIXBUS)	// 64 sources that are summed to main L/R/Sub

#define MATRIX_SEND_SOURCES		20	// 16 mix busses, main left, right, sub and one unused source (the kernel needs an even number)

#define CHANNELS_PER_TDM		8
#define TDM_INPUTS_FPGA			(MAX_CHAN_FPGA / CHANNELS_PER_TDM)
#define TDM_INPUTS_DSP2			3
#define TDM_INPUTS				(TDM_INPUTS_FPGA + TDM_INPUTS_DSP2)

// Block size: set it in include/openaudiodsp/block_size.h (8 or 16 samples).
// This keeps the target and all processing kernels on the same value.
#define SAMPLES_IN_BUFFER		OPENAUDIODSP_BLOCK_SAMPLES
#define BUFFER_COUNT			2	// single-, double-, triple- or multi-buffering (e.g. for delay or other things)
#define BUFFER_SIZE				(SAMPLES_IN_BUFFER * CHANNELS_PER_TDM)
#define M_PI					3.1415926535897932384626433832795f
#define FLOAT_NORM_TO_INT32		2147483647.0f
#define INT32_TO_FLOAT_NORM		(1.0f / 2147483647.0f)

#define PCI						(1 << 19)	//0x00080000
#define OFFSET_MASK				0x7FFFF
#define SPI_MAX_RX_PAYLOAD_SIZE	100  // 27 int-values + * + # + parameter
#define SPI_RX_RING_SIZE		256  // words in the receive ring buffer (written by DMA), must be a power of two.
                                     // 256 words = 1 ms of continuous data at 8 MHz SPI clock.
                                     // Memory: 5 words per entry (data + DMA-TCB)
#ifndef SPI_RX_USE_DMA
#define SPI_RX_USE_DMA			1    // 1 = SPI reception by DMA (no interrupts)
                                     // 0 = one SPI interrupt per received word (core-mode)
#endif
#define SPI_TX_BUFFER_SIZE		400 // transmit up to 200 values - must be dividable by 2!
#define SAMPLERATE_MAX			48000
#define	DELAYLINE_LENGTH_MS		500 // 500ms
#define SAMPLES_IN_DELAYLINE	((SAMPLERATE_MAX * DELAYLINE_LENGTH_MS) / 1000)
#define MAX_DELAY_SAMPLES		(SAMPLES_IN_DELAYLINE - SAMPLES_IN_BUFFER)	// largest delay that fits into the delay line

#if (SAMPLES_IN_DELAYLINE % SAMPLES_IN_BUFFER) != 0
#error "The delay line length must be a multiple of the block size (a block is then never split when written)"
#endif

// blocks per second, e.g. 3000 for 16 samples or 6000 for 8 samples @ 48 kHz
#define BLOCKS_PER_SECOND		(SAMPLERATE_MAX / SAMPLES_IN_BUFFER)
// reset the SPI receiver if no data was received within 250 ms
#define SPI_TIMEOUT_BLOCKS		(BLOCKS_PER_SECOND / 4)

// Fader smoothing: first-order lowpass that is updated once per block.
// Time constant of 1600 samples (33 ms @ 48 kHz), independent of the block size.
#define VOLUME_SMOOTHING_SAMPLES	1600.0f
#define audioVolumeSmootherCoeff	((float)SAMPLES_IN_BUFFER / VOLUME_SMOOTHING_SAMPLES) // 0.01 for 16 samples

#define em						section("seg_ext_data")		// pm = ProgramMemory, dm = DataMemory, em = ExternalMemory

#endif /* DEFINES_H_ */
