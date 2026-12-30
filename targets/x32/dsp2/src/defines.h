#ifndef DEFINES_H_
#define DEFINES_H_

#define DSP2_MODE						0	// Mode 0=Default DSP-Programs, Mode 1=Upmixing and MultiBandComp


#if DSP2_MODE == 0
	// this is the "general-purpose"-configuration with most of the effect-plugins
	#define FX_USE_REVERB				1
	#define FX_USE_DYNAMICEQ			1
	#define FX_USE_GUITARAMP			1	// GuitarAmp with Cabinet-emulation and more Guitar-stuff
	#define FX_USE_DEFEEDBACK			1	// neural-network-based DeFeeback-Plugin using dynamic notch-filters
	#define FX_USE_ROOMCAL				1	// FFT-based multi-PEQ auto-RoomCalibration that uses a room-mic to flatten the room-response
	#define FX_USE_ROOM					1	// early reflections and short reverb of a stage for close-miked bands. Needs 1000 words program-memory: set to 0 for the program with TrueEQ and Upmixer

	// special functions
	#define FX_USE_TRUEEQ				0	// a true-curve-EQ that uses a resulting EQ-curve without the Crown-Effect
	#define FX_USE_UPMIXER				0	// enables a stereo-decompositing and 5.1-surround-upmixing effect
	#define FX_USE_MULTIBANDCOMPRESSOR	0	// working multiband-compressor, but configuration in OMC has to be improved
	#define FX_USE_OVERDRIVE			0	// quite simple overdrive effect. GuitarAmp sounds better
	#define FX_USE_DEFEEDBACK_LIGHT		0	// neural-network-based DeFeedback-Plugin using simple gate-approach
	#define FX_USE_MATRIXUPMIXER		0	// enables a matrix-based stereo-to-5.1-upmixer
#elif DSP2_MODE == 1
	// this is the "general-purpose"-configuration with most of the effect-plugins
	#define FX_USE_REVERB				1
	#define FX_USE_DYNAMICEQ			0
	#define FX_USE_GUITARAMP			0	// GuitarAmp with Cabinet-emulation and more Guitar-stuff
	#define FX_USE_DEFEEDBACK			0	// neural-network-based DeFeeback-Plugin using dynamic notch-filters
	#define FX_USE_ROOMCAL				1	// FFT-based multi-PEQ auto-RoomCalibration that uses a room-mic to flatten the room-response
	#define FX_USE_ROOM					1	// early reflections and short reverb of a stage for close-miked bands. Needs 1000 words program-memory: set to 0 for the program with TrueEQ and Upmixer

	// special functions
	#define FX_USE_TRUEEQ				1	// a true-curve-EQ that uses a resulting EQ-curve without the Crown-Effect
	#define FX_USE_UPMIXER				1	// enables a stereo-decompositing and 5.1-surround-upmixing effect
	#define FX_USE_MULTIBANDCOMPRESSOR	1	// working multiband-compressor, but configuration in OMC has to be improved
	#define FX_USE_OVERDRIVE			0	// quite simple overdrive effect. GuitarAmp sounds better
	#define FX_USE_DEFEEDBACK_LIGHT		0	// neural-network-based DeFeedback-Plugin using simple gate-approach
	#define FX_USE_MATRIXUPMIXER		0	// enables a matrix-based stereo-to-5.1-upmixer
#elif DSP2_MODE == 2
#endif


// special functions are for testing-purposes and will be removed in a future release
#ifndef USE_SPECIAL_UPMIXER
#define USE_SPECIAL_UPMIXER			0	// 0=regular DSP-mode, 1=Sepcial Upmixer #1 (Sebastian Kraft), 2=Special Upmixer #2 (Claude Opus 5.5) | enables a stereo-decompositing and 5.1-surround-upmixing effect (all other effects will be disabled)
#endif
#ifndef USE_RTA
#define USE_RTA						1	// Real-Time-Analyzer for the Meter-page of OMC (uses 220 instructions, all buffers are in the SDRAM)
#endif

// DSP2 receives 24 Audio-channels from DSP1
// Channel 1-8		-> FX Sends 1-8
// Channel 9-16		-> FX Sends 9-16
// Channel 17-24	-> Aux 1-8
//    Aux Ch 1-2	-> Output to i.MX25 L/R
//    Aux Ch 3-4	-> Output to AES/EBU XLR L/R
//    Aux Ch 5-6	-> Unused
//    Aux Ch 7-8	-> Channel 7 unused / Channel 8 = RTA-Source

// DSP2 sends 24 Audio-channels back to DSP1
// Channel 1-8		-> FX-Return 1-8 of FX 1-4
// Channel 9-16		-> FX-Return 9-16 of FX 5-8
// Channel 17-24	-> Aux 1-8
//	  Aux Ch 1-2	->
//	  Aux Ch 3-4	->
//	  Aux Ch 5-6	->
//	  Aux Ch 7-8	->

// input buffer indices
#define DSP_BUF_IDX_FXA				0	// FX-Sends 1-8
#define DSP_BUF_IDX_FXB				8	// FX-Sends 9-16
#define DSP_BUF_IDX_IMXOUT_LEFT		16  // Audio to iMX25 Left
#define DSP_BUF_IDX_IMXOUT_RIGHT	17  // Audio to iMX25 Right
#define DSP_BUF_IDX_SPDIF_LEFT		18  // Audio to SPDIF-XLR Left
#define DSP_BUF_IDX_SPDIF_RIGHT		19  // Audio to SPDIF-XLR Right
//#define DSP_BUF_IDX_UNUSED		20	// unused input-channel
//#define DSP_BUF_IDX_UNUSED		21	// unused input-channel
//#define DSP_BUF_IDX_UNUSED		22	// unused input-channel
#define DSP_BUF_IDX_RTA_SOURCE		23  // Audio to RTA-Analyzer

// output buffer indices
#define DSP_BUF_IDX_IMXIN_LEFT		16  // Audio from iMX25 Left
#define DSP_BUF_IDX_IMXIN_RIGHT		17  // Audio from iMX25 Right
#define DSP_BUF_IDX_UPMIX_CENTER	18  // Audio from Surround-Upmixer
#define DSP_BUF_IDX_UPMIX_BACKLEFT	19  // Audio from Surround-Upmixer
#define DSP_BUF_IDX_UPMIX_BACKRIGHT	20  // Audio from Surround-Upmixer
#define DSP_BUF_IDX_UPMIX_LFE		21  // Audio from Surround-Upmixer
#define DSP_BUF_IDX_OSC_LEFT		22  // Audio from Oscillator Left
#define DSP_BUF_IDX_OSC_RIGHT		23  // Audio from Oscillator Right

#define USE_SPI_TXD_MODE		2 // 0 = CoreWrite, 1 = DMA Single, 2 = DMA-Chaining

#define SDRAM_START  			0x04000000	// start address (in words) of SDRAM on Bank1 (nMS1)
#define SDRAM_RTA_START			0x0407F000	// buffers of the RTA. The linker does not use this area (see mem_sdram_data in app.ldf)
#define SDRAM_RTA_SIZE			0x1000		// 4096 words
#define SDRAM_AUDIO_START  		0x04080000	// start address (in words) of audio-data in SDRAM on Bank1 (nMS1)
#define SDRAM_AUDIO_SIZE_BYTE	(14 * 1024 * 1024)	// we are using 1MB for external program-code, 1MB for system-data and remaining 14MB for audio-data
// we are slicing the external 16MB SDRAM into parts for each effect-slot
//#define SDRAM_FX_x			(SDRAM_START + (x * (SDRAM_SIZE_BYTE / 8)))

#define MAX_CHAN				24
#define MAX_CHAN_EQS			4
#define CHANNELS_PER_TDM		8
#define TDM_INPUTS				3
// Samples per channel and block: 8 (167 us @ 48 kHz) or 16 (333 us, previous setting).
// DSP2 is independent of the block size of DSP1 (the TDM streams are continuous).
#define SAMPLES_IN_BUFFER		8
#define BUFFER_COUNT			2	// single-, double-, triple- or multi-buffering (e.g. for delay or other things)
#define BUFFER_SIZE				(SAMPLES_IN_BUFFER * CHANNELS_PER_TDM)
// The I2S stream from the i.MX25 (Linux audio) is read via the current DMA position,
// independent of the TDM blocks. Its ring buffer stays at 2 x 16 stereo frames for every
// block size, so there is always a safety margin between DMA write and read position.
#define I2S_FRAMES_PER_TCB		16
#define BUFFER_SIZE_I2S			(I2S_FRAMES_PER_TCB * 2)	// words per TCB (stereo)
#define I2S_RING_FRAMES			(BUFFER_COUNT * I2S_FRAMES_PER_TCB) // must be a power of two

#define BLOCKS_PER_SECOND		(SAMPLERATE_MAX / SAMPLES_IN_BUFFER)
#define SPI_TIMEOUT_BLOCKS		(BLOCKS_PER_SECOND / 4)	// 250 ms
#define M_PI					3.1415926535897932384626433832795f
#define M_HALF_PI           	1.57079632679490f
#define INT32_TO_FLOAT_NORM		(1.0f / 2147483647.0f)
#define SRUDEBUG  					// Check SRU Routings for errors. Can be removed on final design
#define PCI						(1 << 19)	//0x00080000
#define OFFSET_MASK				0x7FFFF
#define SPI_MAX_RX_PAYLOAD_SIZE	45  // 41 int-values + * + # + parameter
#define SPI_RX_RING_SIZE		256  // words in the receive ring buffer (written by DMA), must be a power of two.
                                     // 256 words = 1 ms of continuous data at 8 MHz SPI clock.
                                     // Memory: 5 words per entry (data + DMA-TCB)
#ifndef SPI_RX_USE_DMA
#define SPI_RX_USE_DMA			1    // 1 = SPI reception by DMA (no interrupts)
                                     // 0 = one SPI interrupt per received word (core-mode, as before)
#endif
#define SPI_TX_BUFFER_SIZE		200 // transmit up to 200 values

#define SAMPLERATE_MAX			48000	// this is not the current samplerate, but the maximum supported to allocate correct amount of memory

// SPDIF configuration			Input-Clock is 24.576 MHz on DAI4
#define CLKA_DIVIDER			8	// provides SCLK (3.072 MHz) serial clock to S/PDIF RX/TX and SPORTs
#define FSA_DIVIDER				512	// provides FrameSync (48kHz) to S/PDIF RX/TX and SPORTs
#define CLKB_DIVIDER			2 	// provides HFCLK (12.288 MHz) to S/PDIF RX/TX

// some system-defines
#define DO_CYCLE_COUNTS				// enable cycle counter

// defines for memory-access
// our external RAM is sliced into multiple regions:
// 1) external program-code
// 2) external data-memory for variables  -> defined as "em" afterwards
// 3) external data-memory for audio-data -> defined as "am" afterwards
#define em						section("seg_ext_data")		// pm = ProgramMemory, dm = DataMemory, em = ExternalMemory, am = AudioMemory
#define am						section("seg_ext_audio")	// pm = ProgramMemory, dm = DataMemory, em = ExternalMemory, am = AudioMemory

#endif /* DEFINES_H_ */
