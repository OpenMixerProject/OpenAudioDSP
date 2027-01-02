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

#include "system.h"

#define SDMODIFY 1

#pragma section("seg_int_code")
void systemPllSetBypass(bool bypass) {
	int i;

	if (bypass) {
		// enable bypass-mode
		*pPMCTL |= PLLBP;
	} else {
		// wait at least 4096 CLKIN cycles
		for (i = 0; i < 4096; i++) {
			asm("nop;");
		}
		// disable bypass-mode
		*pPMCTL &= ~PLLBP;
	}

	// wait 16 CCLK cycles
	for (i = 0; i < 16; i++) {
		asm("nop;");
	}
}

#pragma section("seg_int_code")
void systemPllInit() {
	/*
	PLL is special on the SHARC...

	The general clock-path looks like this:
	CLKIN -> INDIV -> PLLM -> PLLD -> CCLK

	BOOTCFG[1:0] is set to 00 on the X32, so the console boots at 6*16MHz = 96MHz

	Here some important things for the ADSP-21371:
	- CCLK_max = 266MHz
	- f_VCO = 200MHz ... 800MHz
	- do _not_ set DIVEN and PLLBP in same CCLK
	- CLKIN x PLLM < f_VCO_max/2 if INDIV==0
	- CLKIN x PLLM < f_VCO_max   if INDIV==1
	- setting INDIV bit requires the PLL to be set into bypass mode first
	- all changes to the VCO-frequency requires the PLL to be set in bypass mode first

	Calculation of the best fitting settings:
	f_CCLK = (2 * PLLM * f_input)     / (2 * PLLD)
	       = (2 * PLLM * CLKIN/INDIV) / (2 * PLLD)
	       = (2 * 33   * 16MHz/2)     / (2 * 1)
	       = 264MHz

	check f_VCO:
	f_VCO = 2 * PLLM * f_input
	      = 2 * PLLM * (CLKIN/DIVIN)
	      = 2 * 33   * 16MHz/2
	      = 528MHz < 800MHz <- this is valid
	*/

	// All settings are written in one step (Processor Hardware Reference v2.2 page 16-14, second method).
	// Do not enable INDIV on its own first: with the boot multiplier 6 the VCO would run at only
	// 2 * 6 * 8MHz = 96MHz. On the X32 the PLL then sometimes stayed at 48MHz CCLK, although
	// PMCTL showed the new multiplier.
	const unsigned int pll = INDIV | PLLM33 | PLLD1 | SDCKR2;
	int i;

	// set multiplier and dividers and enter bypass-mode
	*pPMCTL = pll | PLLBP;
	// wait at least 4096 CLKIN cycles until the PLL has locked (CCLK = CLKIN in bypass-mode)
	for (i = 0; i < 8192; i++) {
		asm("nop;");
	}
	// leave bypass-mode
	*pPMCTL = pll;
	for (i = 0; i < 16; i++) {
		asm("nop;");
	}

	// load the post divider: not together with PLLBP. DIVEN is WriteOnly, so write the whole setting without it afterwards
	*pPMCTL = pll | DIVEN;
	for (i = 0; i < 16; i++) {
		asm("nop;");
	}
	*pPMCTL = pll;
	for (i = 0; i < 16; i++) {
		asm("nop;");
	}
}

#pragma section("seg_int_code")
void systemExternalMemoryInit() {
	// in X32 the RAM of each DSP is a MT48LC8M16A2-6A SDRAM (2 Meg x 16 x 4 Banks)
	// from datasheet page 1
	// t_WR = 2 CLK
	// t_RCD = 18ns (3 CLK)
	// t_RP = 18ns (3 CLK)
	// t_CL = 18ns (3 CLK)
	// t_RAS = 42..120 ns = 6 CLK ... 16 CLK
	// t_REF = max. 64 ns = 8 CLK
	// Auto-Refresh: 64ms for 4096 cycles
	//
	// From datasheet page 2
	// - col addressing 9bit
	// - row addressing 12 bit
	// - refresh count 4k
	// - bank addressing 2 bit
	//
	// it is connected as 16-bit Row and Column Address Mapping (2k Words) but without A12 connected
	// see table 3-10 in Hardware Reference of ADSP-21371

	// set SDRRC and enable SDRAM read optimization
	// RDIV from datasheet: RDIV = (f_SDCLK * t_REF/NRA) - (t_RAS + t_RP)
	// RDIV from datasheet: RDIV = (131.072MHz * 64ms/4096) - (7 + 3ns) = 2039 = 2039 = 0x7F7
	*pSDRRC = 0x7F7 | (1 << 17) | SDROPT; // SDMODIFY is set to 0001 (default) and SDROPT is enabled

	//  SDCL3     = SDRAM CAS Latency = 3 cycles
	//  X16DE     = SDRAM external bus width = 16 bits wide
	//  SDNOBSTOP = SDRAM No Burst Stop
	//  SDCAW9    = SDRAM Bank Column Address Width = 9 bits
	//  SDRAW12   = SDRAM Row Address Width = 12 bits
	//  SDTRAS7   = SDRAM tRAS Specification = 7 cycles
	//  SDTRP3    = SDRAM tRP Specification = 3 cycles.
	//  SDTWR2    = SDRAM tWR Specification = 2 cycles.
	//  SDTRCD3   = SDRAM tRCD Specification = 3 cycles.
	//  DSDCLK1   = Disable SDRAM Clock 1
	//  SDPSS     = Start SDRAM Power up Sequence
	*pSDCTL = SDCL3 | X16DE | SDNOBSTOP | SDCAW9 | SDRAW12 | SDTRAS7 | SDTRP3 | SDTWR2 | SDTRCD3 | DSDCLK1 | SDPSS;
	*pSDCTL &= ~DSDCTL; // enable controller

	// enable SDRAM
	*pSYSCTL |= MSEN;

	// Mapping Bank 1 to SDRAM and disable all other banks
	*pEPCTL |= B1SD;
	*pEPCTL &= ~(B0SD | B2SD | B3SD);

	// wait at least 8 PCLK cycles before next activity
	for (int i = 0; i < 20; i++) {
		asm("nop;");
	}

	// configure the AMI Control Register of Bank1 for the K4S281632E
	// 1:1 mapping for 8 bits per byte
	// AMIEN  = enables AMI Controller
	// BW8    = set DataBusWidth to 8bit
	// WS23   = 23 WaitStates (we need two cycles to read/write 32-bit values due to 16-bit databus)
	*pAMICTL1 = AMIEN | BW16 | WS23; // minimum WaitState without ACK is WS2

	// dummy access to initialize the controller
	int dummy = *(int*)SDRAM_START;
	NOP();
	NOP();
	NOP();
	NOP();
	NOP();

	/*
	// clear audio-memory that is used by fxRack
    float* ptr = (float*)SDRAM_AUDIO_START;
    for (int i = 0; i < (SDRAM_AUDIO_SIZE_BYTE / sizeof(float)); i++) {
        ptr[i] = 0.0f;
    }
*/
}

#pragma section("seg_int_code")
void systemPcgInit(void) {
	// configure precision clock generator (PCG)
	// fundamental clock can be CLKIN, PCLK (= CCLK/2) or a DAI-pin-input (used here)
	// FSASOURCE = External FrameSync-Source
	// CLKASOURCE = External Clock-Source
	// FS_DIVIDER = fixed clock divider
	// ENFSA  = Enable FS A
	// ENCLKA = Enable CLK A
	// ENCLKB = Enable CLK B
	*pPCG_CTLA1 = CLKA_DIVIDER | FSASOURCE | CLKASOURCE; // align FS rising with CLK falling from PCG for I2S mode
	*pPCG_CTLA0 = FSA_DIVIDER | ENFSA | ENCLKA;
	*pPCG_CTLB1 = CLKB_DIVIDER | CLKBSOURCE;
	*pPCG_CTLB0 = ENCLKB;
	*pPCG_PW = 0; // FS Bypass | Active High FS

	// PCG is used for SPDIF-outputs only, so we do not need a synchronization. But in case we want a sync use the second option
	*pPCG_SYNC = 0; // No FS Sync | Outputs selected by CLKxSOURCE and FSxSOURCE
	//*pPCG_SYNC = FSA_SYNC | CLKA_SYNC | CLKB_SYNC; // Sync all clocks to external LRCLK
}

// One route of the signal routing unit as a single word: 16 bit register-address, 5 bit position,
// 3 bit width and 8 bit signal. The SRU() macro of ADI does the same with 5 instructions per route.
// The routes are checked during the compilation: an invalid route leads to an array with negative size.
#define SRU_FIELD_MASK(out, in) ((unsigned int)~sru_mask(out, in) >> in##_SHIFT)
#define SRU_WIDTH(out, in) ((SRU_FIELD_MASK(out, in) >= 0x80) ? 8 : (SRU_FIELD_MASK(out, in) >= 0x40) ? 7 \
		: (SRU_FIELD_MASK(out, in) >= 0x20)                                                           ? 6 \
																									  : 5)
#define SRU_VALID(out, in) (sizeof(char[sru_check(out, in) ? 1 : -1]) * 0)
#define SRU_ROUTE(out, in) (((unsigned int)(in##_REG) << 16) | (in##_SHIFT << 11) | ((SRU_WIDTH(out, in) - 1) << 8) | ((unsigned int)sru_field(out, in) >> in##_SHIFT) | SRU_VALID(out, in))

static const unsigned int sruRoutes[] = {
	// name-convention: output/input is relative to signals peripheral
	// _O of pinbuffer is used for internal connections of an external input pin
	// _I of pinbuffer is used for internal connections of an external output pin
	//
	// SPORT0_CLK_O
	//    |    |  |_______ direction relative to signals peripherals
	//    |    |__________ signal function
	//    |_______________ peripheral
	//
	//
	// o--- DAI_PBxx_O ---------------\
	//                                |
	//                    ___         |
	//                   |   ___      |
	//                   |      ___   |
	// o--- DAI_PBxx_I --|      ___---o---o External DAI pin buffer
	//                   |   ___
	//                   |___ |
	//                        |
	// o--- PBENxx_I ---------|
	//

	// setting up SRU for LED-control via Flag-signals
	// =======================================
	// flags 4 to 15 are supported for DPI. Flags 0 to 3 not available on the DPI
	SRU_ROUTE(FLAG7_O, DPI_PB07_I), // connect output of Flag7 to input of DPI-PinBuffer 7 (LED on DPI7)
	SRU_ROUTE(HIGH, DPI_PBEN07_I), // set Pin-Buffer to output (HIGH=Output, LOW=Input)

	// setup SRU for TDM
	// setting up DAI
	// =======================================
	// route Framesync to SPORT
	SRU_ROUTE(DAI_PB01_O, SPORT0_FS_I),  // TDM FS    -> SPORT0 FS
	SRU_ROUTE(DAI_PB01_O, SPORT1_FS_I),  // TDM FS    -> SPORT1 FS
	SRU_ROUTE(DAI_PB01_O, SPORT2_FS_I),  // TDM FS    -> SPORT2 FS
	SRU_ROUTE(DAI_PB01_O, SPORT3_FS_I),  // TDM FS    -> SPORT3 FS
	SRU_ROUTE(DAI_PB01_O, DAI_INT_28_I), // TDM FS    -> DAI_INT_28 (MISCA0_INT)

	// route Bitclock to SPORT
	SRU_ROUTE(DAI_PB02_O, SPORT0_CLK_I), // TDM BCLK  -> SPORT0 CLK
	SRU_ROUTE(DAI_PB02_O, SPORT1_CLK_I), // TDM BCLK  -> SPORT1 CLK
	SRU_ROUTE(DAI_PB02_O, SPORT2_CLK_I), // TDM BCLK  -> SPORT2 CLK
	SRU_ROUTE(DAI_PB02_O, SPORT3_CLK_I), // TDM BCLK  -> SPORT3 CLK

	// route data-inputs to SPORT
	SRU_ROUTE(DAI_PB05_O, SPORT1_DA_I),  // TDM FX IN0 -> SPORT1 DATA IN0
	SRU_ROUTE(DAI_PB07_O, SPORT1_DB_I),  // TDM FX IN1 -> SPORT1 DATA IN1
	SRU_ROUTE(DAI_PB09_O, SPORT3_DA_I),  // TDM REC IN -> SPORT3 DATA IN0

	// tie the pin buffer inputs LOW as these pins are input-pins and buffer is not used
	SRU_ROUTE(LOW, DAI_PB01_I), // TDM FS
	SRU_ROUTE(LOW, DAI_PB02_I), // TDM BCLK
	SRU_ROUTE(LOW, DAI_PB03_I), // FS2
	SRU_ROUTE(LOW, DAI_PB04_I), // BCLK2
	SRU_ROUTE(LOW, DAI_PB05_I), // TDM FX IN0
	SRU_ROUTE(LOW, DAI_PB07_I), // TDM FX IN1
	SRU_ROUTE(LOW, DAI_PB09_I), // TDM REC IN

	// tie the pin buffer enable inputs LOW to make DAI pins 1-5, 7 and 9 inputs
	SRU_ROUTE(LOW, PBEN01_I), // TDM FS
	SRU_ROUTE(LOW, PBEN02_I), // TDM BCLK
	SRU_ROUTE(LOW, PBEN03_I), // FS2
	SRU_ROUTE(LOW, PBEN04_I), // BCLK2
	SRU_ROUTE(LOW, PBEN05_I), // TDM FX IN0
	SRU_ROUTE(LOW, PBEN07_I), // TDM FX IN1
	SRU_ROUTE(LOW, PBEN09_I), // TDM REC IN

	// route SPORT to data-outputs
	SRU_ROUTE(SPORT0_DA_O, DAI_PB06_I), // SPORT0 DATA OUT0 -> TDM FX OUT0
	SRU_ROUTE(SPORT0_DB_O, DAI_PB08_I), // SPORT0 DATA OUT1 -> TDM FX OUT1
	SRU_ROUTE(SPORT2_DA_O, DAI_PB10_I), // SPORT2 DATA OUT0 -> TDM PLAY OUT

	// tie the pin buffer enable inputs HIGH to make DAI pins 15-18 and 20 outputs
	SRU_ROUTE(HIGH, PBEN06_I), // TDM FX OUT0
	SRU_ROUTE(HIGH, PBEN08_I), // TDM FX OUT1
	SRU_ROUTE(HIGH, PBEN10_I), // TDM PLAY OUT

	// setup SRU for I2S to/from i.MX253 (Linux)
	// ========================================
	// route Framesync to SPORT
	SRU_ROUTE(DAI_PB03_O, SPORT4_FS_I),  // I2S FS -> SPORT4 FS
	SRU_ROUTE(DAI_PB03_O, SPORT5_FS_I),  // I2S FS -> SPORT5 FS

	// route Bitclock to SPORT
	SRU_ROUTE(DAI_PB04_O, SPORT4_CLK_I), // I2S BCLK  -> SPORT4 CLK
	SRU_ROUTE(DAI_PB04_O, SPORT5_CLK_I), // I2S BCLK  -> SPORT5 CLK

	// route data-input to SPORT
	SRU_ROUTE(DAI_PB11_O, SPORT5_DA_I), // I2S MCUPLAY -> SPORT4 IN0

	// tie the pin buffer inputs LOW as these pins are input-pins and buffer is not used
	SRU_ROUTE(LOW, DAI_PB11_I), // I2S MCUPLAY

	// tie the pin buffer enable inputs LOW to make DAI pins inputs
	SRU_ROUTE(LOW, PBEN11_I), // I2S MCUPLAY

	// route SPORT to data-output
	SRU_ROUTE(SPORT4_DA_O, DAI_PB12_I), // SPORT5 DATA OUT0 -> I2S MCUREC

	// tie the pin buffer enable inputs HIGH to make DAI pin 12 an output
	SRU_ROUTE(HIGH, PBEN12_I), // I2S MCUREC

	// setup SRU for SPDIF (see Figure 13 on page 12 in EE-266)
	// ========================================
	// SPORT 6 is used for AES/EBU Output on DAI13

	// configure the SPDIF Transmitter (Output) to XLR-connector
	// connecting PrecisionClockGenerator to Clock-Source and SPORT6
	SRU_ROUTE(DAI_PB04_O, PCG_EXTA_I), // connect 3.072MHz Clock to PCG_CLKA-Input
	SRU_ROUTE(DAI_PB04_O, PCG_EXTB_I), // connect 3.072MHz Clock to PCG_CLKB-Input
	SRU_ROUTE(PCG_CLKA_O, SPORT6_CLK_I), // connecting PCG_CLKA to SPORT6_CLK
	SRU_ROUTE(PCG_CLKA_O, DIT_CLK_I), // connecting PCG_CLKA to DIT_CLK
	SRU_ROUTE(PCG_CLKB_O, DIT_HFCLK_I), // connecting PCG_CLKB to DIT_HFCLK
	SRU_ROUTE(PCG_FSA_O, SPORT6_FS_I), // connecting PCG_FSA to SPORT6_FS
	SRU_ROUTE(PCG_FSA_O, DIT_FS_I), // connecting PCG_FSA to DIT_FS
	SRU_ROUTE(SPORT6_DA_O, DIT_DAT_I), // connecting SPORT6_DA to DIT_DAT

	// connecting DIT to DAI_PIN13
	SRU_ROUTE(HIGH, PBEN13_I), // set DAI Pin 13 to output
	SRU_ROUTE(DIT_O, DAI_PB13_I), // connect DIT-signal-output to DAI Pin13

	// setup SPI interface to i.MX25
	// ========================================
	// route SPI signals to i.MX25
	SRU_ROUTE(DPI_PB01_O, SPI_MOSI_I), // Connect DPI PB1 to MOSI
	SRU_ROUTE(DPI_PB03_O, SPI_CLK_I),  // Connect DPI PB3 to SPI CLK
	SRU_ROUTE(DPI_PB04_O, SPI_DS_I),   // Connect DPI PB4 to SPI ChipSelect
	SRU_ROUTE(SPI_MISO_O, DPI_PB02_I), // Connect MISO to DPI PB2

	SRU_ROUTE(SPI_MISO_PBEN_O, DPI_PBEN02_I), // control PinBuffer for MISO by SPI-Hardware
	//SRU_ROUTE(LOW, DPI_PBEN02_I), // disable MISO for Debugging

	// set all other pins to input
	SRU_ROUTE(LOW, DPI_PBEN01_I),   // set to input
	SRU_ROUTE(LOW, DPI_PBEN03_I),   // set to input
	SRU_ROUTE(LOW, DPI_PBEN04_I),   // set to input
};

#pragma section("seg_int_code")
void systemSruInit(void) {
	// Enable pull-up resistors on unused DAI pins
	*(volatile int*)DAI_PIN_PULLUP = 0xdfff0;

	for (int i = 0; i < (int)(sizeof(sruRoutes) / sizeof(sruRoutes[0])); i++) {
		unsigned int route = sruRoutes[i];
		volatile unsigned int* reg = (volatile unsigned int*)(route >> 16);
		int shift = (route >> 11) & 31;
		unsigned int mask = ((2u << ((route >> 8) & 7)) - 1u) << shift;
		*reg = (*reg & ~mask) | ((route & 0xFF) << shift);
	}

	sysreg_bit_set(sysreg_FLAGS, FLG7O); // set flag-pins
	sysreg_bit_clr(sysreg_FLAGS, FLG7); // turn on LED
}

#pragma section("seg_int_code")
static inline void systemSportInit() {
	// see Processor Hardware Reference v2.2 page 7-57

	// clear multi-channel control-registers
	*pSPCTL0 = 0; // SPORT 0 control register
	*pSPCTL1 = 0;
	*pSPCTL2 = 0;
	*pSPCTL3 = 0;
	*pSPCTL4 = 0;
	*pSPCTL5 = 0;
	*pSPMCTL0 = 0; // SPORT 0 Multichannel Control Register
	*pSPMCTL1 = 0;
	*pSPMCTL2 = 0;
	*pSPMCTL3 = 0;
	*pSPMCTL4 = 0;
	*pSPMCTL5 = 0;
	*pDIV0 = 0x00000000;
	*pDIV1 = 0x00000000;
	*pDIV2 = 0x00000000;
	*pDIV3 = 0x00000000;
	*pDIV4 = 0x00000000;
	*pDIV5 = 0x00000000;

	// configure TDM8 transmitter
	// SPEN_A	Channel A enabled
	// SLEN32	Serial data length is 32 (only 24 bits are used here)
	// CKRE		Rising Edge of Clock
	// FSR		Frame sync required
	// SDEN_A	Enable serial port channel A DMA
	// SCHEN_A	Enable serial port channel A DMA chaining
	// SPTRAN	SPORT Channel A as transmitter
	*pSPCTL0 = SLEN32 | CKRE | FSR | SDEN_A | SCHEN_A | SPTRAN;
	*pSPCTL0 |= SLEN32 | CKRE | FSR | SDEN_B | SCHEN_B | SPTRAN;
	*pSPCTL2 = SLEN32 | CKRE | FSR | SDEN_A | SCHEN_A | SPTRAN;
	*pSPCTL2 |= SLEN32 | CKRE | FSR | SDEN_B | SCHEN_B | SPTRAN;
	// configure I2S transmitter : std philips i2s
	*pSPCTL4 = SLEN32 | OPMODE | L_FIRST | SDEN_A | SCHEN_A | SPTRAN;

	// configure TDM8 receiver
	// SPEN_A 	Channel A enabled
	// SLEN32 	Serial data length is 32 (only 24 bits are used here)
	// CKRE 	Rising Edge of Clock
	// FSR 		Frame sync required
	// SDEN_A 	Enable serial port channel A DMA
	// SCHEN_A	Enable serial port channel A DMA chaining
	*pSPCTL1 = SLEN32 | CKRE | FSR | SDEN_A | SCHEN_A;
	*pSPCTL1 |= SLEN32 | CKRE | FSR | SDEN_B | SCHEN_B;
	*pSPCTL3 = SLEN32 | CKRE | FSR | SDEN_A | SCHEN_A;
	*pSPCTL3 |= SLEN32 | CKRE | FSR | SDEN_B | SCHEN_B;
	// configure I2S receiver (std philips i2s)
	*pSPCTL5 = SLEN32 | OPMODE | L_FIRST | SDEN_A | SCHEN_A;

	// configure DMA memory
	// chained DMA is used to autoinitialize next DMA in line
	// IOP automatically loads new index, modify, and count values from a memory location
	// chain-pointer is 20-bit while the lower 19-bit are the memory address field (therefore 0x7FFFF)
	//
	// *pCPSP0A requires the address of tx0a_buf and settings 19th bit -> enabling the interrupt after the current TCB
	*pCPSP0A = (((unsigned int)&audioTx_tcb[0][0][0] + 3) & OFFSET_MASK); // pointing DMA to desired memory
	*pCPSP0B = (((unsigned int)&audioTx_tcb[1][0][0] + 3) & OFFSET_MASK); // pointing DMA to desired memory
	*pCPSP2A = (((unsigned int)&audioTx_tcb[2][0][0] + 3) & OFFSET_MASK); // pointing DMA to desired memory
	*pCPSP2B = (((unsigned int)&audioTx_tcb[4][0][0] + 3) & OFFSET_MASK); // unused channel
	*pCPSP4A = (((unsigned int)&audioTx_tcb[3][0][0] + 3) & OFFSET_MASK); // pointing DMA to desired memory
	*pCPSP4B = (((unsigned int)&audioTx_tcb[4][0][0] + 3) & OFFSET_MASK); // unused channel

	*pCPSP1A = (((unsigned int)&audioRx_tcb[0][0][0] + 3) & OFFSET_MASK); // pointing DMA to desired memory
	*pCPSP1B = (((unsigned int)&audioRx_tcb[1][0][0] + 3) & OFFSET_MASK); // pointing DMA to desired memory
	*pCPSP3A = (((unsigned int)&audioRx_tcb[2][0][0] + 3) & OFFSET_MASK); // pointing DMA to desired memory
	*pCPSP3B = (((unsigned int)&audioRx_tcb[4][0][0] + 3) & OFFSET_MASK); // unused channel
	*pCPSP5A = (((unsigned int)&audioRx_tcb[3][0][0] + 3) & OFFSET_MASK); // pointing DMA to desired memory
	*pCPSP5B = (((unsigned int)&audioRx_tcb[4][0][0] + 3) & OFFSET_MASK) | PCI; // unused channel and enable interrupt after every processed TCB (set PCI-bit)


	// set multichannel mode to 8 channels with 1 clock delay of framesync
	*pSPMCTL0 = NCH7 | MFD1; // set to 8 channels | multichannel mode 1 cycle frame sync delay
	*pSPMCTL1 = NCH7 | MFD1; // set to 8 channels | multichannel mode 1 cycle frame sync delay
	*pSPMCTL2 = NCH7 | MFD1; // set to 8 channels | multichannel mode 1 cycle frame sync delay
	*pSPMCTL3 = NCH7 | MFD1; // set to 8 channels | multichannel mode 1 cycle frame sync delay

	// enable transmit channels 0-39 (see Processor Hardware Reference v2.2 page 7-38)
	*pMT0CS0 = 0x0000FFFF; // SPORT 0 multichannel tx select, select channels 15-0 of 31 - 0
	*pMT2CS0 = 0x0000FFFF; // SPORT 2 multichannel tx select, channels 15-0 of 31 - 0
	*pMT4CS0 = 0x0000FFFF; // SPORT 4 multichannel tx select, channels 15-0 of 31 - 0
	// enable receive channels 0-39
	*pMR1CS0 = 0x0000FFFF; // SPORT 1 multichannel rx select, channels 15-0 of 31 - 0
	*pMR3CS0 = 0x0000FFFF; // SPORT 3 multichannel rx select, channels 15-0 of 31 - 0
	*pMR5CS0 = 0x0000FFFF; // SPORT 5 multichannel rx select, channels 15-0 of 31 - 0

	// no companding for the 8 active timeslots for transmitter (would be available on channel A anyway)
	*pMT0CCS0 = 0;
	*pMT2CCS0 = 0;
	*pMT4CCS0 = 0;
	// no companding for the 8 active timeslots for receiver (would be available on channel A anyway)
	*pMR1CCS0 = 0;
	*pMR3CCS0 = 0;
	*pMR5CCS0 = 0;

	// enable multichannel operation (SPORT mode and DMA in standby and ready)
	*pSPMCTL0 |= MCEA | MCEB; // Sender A/B for FX OUT0/1
	*pSPMCTL2 |= MCEA;   // Sender A for FX PLAY OUT
	*pSPMCTL1 |= MCEA | MCEB; // Receiver A/B for FX IN0/1
	*pSPMCTL3 |= MCEA;   // Receiver A for FX REC IN

	// enable SPORT
	*pSPCTL0 |= SPEN_A | SPEN_B;
	*pSPCTL2 |= SPEN_A;
	*pSPCTL4 |= SPEN_A; // I2S sender to i.MX253
	*pSPCTL1 |= SPEN_A | SPEN_B;
	*pSPCTL3 |= SPEN_A;
	*pSPCTL5 |= SPEN_A; // I2S transmitter to i.MX253


	// setup SPORT for SPDIF
	// SPEN_A = enable primary channel
	// SLEN32 = WordLength = 32 bit
	// OPMODE = I2S mode enable
	// SPTRAN = Transmitter
	*pSPCTL6 |= SPEN_A | SLEN32 | OPMODE | SPTRAN; // SPDIF transmitter to AES/EBU output
}

// ISR is called once on first falling edge of FrameSync
// direct interrupt function, see interrupts.s
#pragma section("seg_int_code")
#pragma interrupt_complete
void misc0ISR(void) {
	systemSportInit();

	// make sure, that this ISR is called only once: disable MISC0 interrupt
	*pDAI_IRPTL_PRI &= ~DAI_INT_28; // DAI Interrupt Priority Register
	*pDAI_IRPTL_FE &= ~DAI_INT_28; // DAI Rising Edge Interrupt Latch Register
	*pDAI_IMASK_FE &= ~DAI_INT_28; // DAI Rising Edge Interrupt Latch Register
	sysreg_bit_clr(sysreg_IMASK, P0I);
}

#pragma section("seg_int_code")
void systemSpdifTxInit(void) {
	// AES/EBU supports only 24-bit, so we have to set the 8 LSB to zero
	// otherwise the channel-status-byte will contain data

	// DIT_EN       = Enables SPDIF transmitter
	// DIT_SMODEIN0 = Serial Input Format: Left justified (000)
	// DIT_AUTO		= Automatically Generate Block Start
	*pDITCTL = DIT_EN | DIT_SMODEIN0 | DIT_AUTO; //configuration of SPDIF TX in automatic-mode
	//*pDITCTL = DIT_EN | DIT_SMODEIN0; //configuration of SPDIF TX in manual-mode -> status-bits have to be set manually
}

// endless loop for the case, that CPU-load is above 100% so that
// new audio-data cannot be processed
#pragma section("seg_int_code")
void systemCrash(void) {
	//sysreg_bit_clr(sysreg_FLAGS, FLG7);
	//while(1) {
	//	NOP();
	//}
}
