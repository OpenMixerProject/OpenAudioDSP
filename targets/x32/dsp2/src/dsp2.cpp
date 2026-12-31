/*
                               =#%@@@@@###%@@@@%-
                           =*###+               :#@*
                        +****.                      :%-
                      #++++             ############  :%-          @@@@@@@@@@@@
                    .+===             ###======++==*##  *+       @@@*#%%#****#@@@
                   -=-+               #+======+=.*===*#         @@#**@.*@******%@
                  -=-+                ##======*  #====+#.      @@****@  @******@@
                  +:-                  ##+====#  #***==+#+   =@@**@@@@  @****%@@
                 =*=*                   -#*===#  ## #===+## @@@***@ @@  @@#*@@@
      @@@@@@       ..                     ##+*#- ## #***==#= @@@@@@ @@   +@@@   @@@@@@@  @@@@@
    @@@    @@@                             ##= + ## ## #+==#- @@ @@ @@ = @@@    @@  @@  @@   @@
    @@      .@@#@@@@@@@  @@@ @@@ @@@@@@@@   .# # ## .= #-#++#= @ @  @@ * @*       @@*        @@
    @@       @@ @@    @@ @@@@@@@  @@   @@      # =#  = + *::=#   @  @+ *           -@@@   @@@=
    @@@    @@@  @@:   @@ @@       @@   @@      #  : .- : *::-#   @  +  #             @@ @@    @@
      @@@@@@    @@@@@@@   @@@@@@  @@   @@@  =# # ## :+ #-#++#+ @ @  @@.* @@     @@@@@@  @@@@@@@@
                @@                         ##+ * ## ## #+==#+ @@@@@ @@ = @@@
                @@                        ##+= = ## #***==#+ @@***@ @@   #@@@
                   :                    :#*==+#: ## #===+## @@@***@ @@  @@#*@@#
                  .%+                  ##+====#  #***==+#=   +@@**@@@@  @****%@@
                    %.                ##======*  #====*#  .*-  @@****@  @******@@
                     %=               #*======+: *===*#   +-=+  @@#**@ -@******@@
                      -@-             +##+=====+++=*##  ==-=-    @@@#%@@#****%@@@
                        *@*             =###########  -===*        @@@@@@@@@@@@
                           @@%.                   .::=++*
                             .#@@%%*-.    .:=+**##***+.
                                  .-+%%%%%%#***=-.

  ControlSystem for DSP2 (FX DSP) in the Behringer X32/M32 devices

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
*/

#include "dsp2.h"
#include "system.h"
#include "audio.h"
#ifdef DFB_BOOT_TABLE
#include "fxDeFeedback.h"
#endif
#include "spi.h"
#include <cycles.h>

// global data
//static volatile uint32_t timerCounter;
static cycle_stats_t systemStats; // static limits this global variable to this file
static uint32_t cyclesAudio; // static limits this global variable to this file
static uint32_t cyclesMain; // static limits this global variable to this file
uint32_t cyclesTotal;
sDsp dsp;
float pm peqCoeffs[5 * 4]; // storage for IIR-coefficients in PM for biquad_trans
uint32_t spiTimeoutCounter = 0;

#pragma section("seg_int_code")
void openx32Init(void) {
	// initialize the default samplerate with 48kHz
	// other samplerates up to 192kHz are possible with AD and DA converters
	dsp.samplerate = 48000;
}

// The runtime startup code calls adi_osal_Init() of the ADI operating-system-abstraction-layer.
// Nothing uses this layer in DSP2, so this function replaces the one of the library (saves memory).
extern "C" int adi_osal_Init(void) {
	return 0; // = E_ADI_OSAL_SUCCESS
}

#pragma section("seg_int_code")
int main() {
	// initialize all components
	adi_initComponents();
	systemPllInit();
	systemExternalMemoryInit();
	systemSruInit();
	openx32Init();
#ifdef DFB_BOOT_TABLE
	fxDeFeedback::initTable();
#endif
	spiInit();
	audioIoInit();
	audioInit();

	// initialize hardware-peripherals for AES3-output
	systemPcgInit();
	systemSpdifTxInit();

	// The interrupt vectors lead directly to the ISRs (see interrupts.s): just enable the interrupts.
	// P0I = DAI high priority -> misc0ISR(),   P1I = SPI -> spiISR(),   P4I = SPORT3 -> audioRxISR()
	*pDAI_IRPTL_PRI |= DAI_INT_28; // DAI Interrupt Priority Register
	*pDAI_IRPTL_FE |= DAI_INT_28; // DAI Rising Edge Interrupt Latch Register
	*pDAI_IMASK_FE |= DAI_INT_28; // DAI Rising Edge Interrupt Latch Register
	sysreg_bit_set(sysreg_IMASK, P0I | P1I | P4I);
	sysreg_bit_set(sysreg_MODE1, IRPTEN); // global interrupt enable

	// turn-off LED
	sysreg_bit_set(sysreg_FLAGS, FLG7);

	CYCLES_INIT(systemStats);

	// the main-loop
	while(1) {
		// check for new audio-data to process
		if (audioReady) {
			CYCLES_START(systemStats);

			audioProcessData();

			CYCLES_STOP(systemStats);
			cyclesAudio = systemStats._cycles;
			cyclesTotal = cyclesAudio + cyclesMain;
			CYCLES_RESET(systemStats);

			spiTimeoutCounter++; // incremented every block (167 us for 8 samples, 333 us for 16 samples)
		}

		// check for new SPI-data to process (the SPI-DMA writes it into a ring buffer)
		if (spiRxDataAvailable()) {
			spiTimeoutCounter = 0; // reset SPI counter

			CYCLES_START(systemStats);

			spiProcessRxData();

			CYCLES_STOP(systemStats);
			cyclesMain = systemStats._cycles;
			CYCLES_RESET(systemStats);
		}

		// check if we have received some data over SPI within the last 250ms
		if (spiTimeoutCounter >= SPI_TIMEOUT_BLOCKS) {
			// we ran into a SPI-timeout -> reset SPI system
			spiRxBegin();

			spiTimeoutCounter = 0;
		}

		// received words were lost (receive overflow): the receiver has been restarted
		spiRxCheckOverflow();

		spiCallback();
	}
}
