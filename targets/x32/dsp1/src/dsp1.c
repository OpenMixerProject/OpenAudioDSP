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

  ControlSystem for DSP1 (MainDSP) in the Behringer X32/M32 devices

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

#include "dsp1.h"
#include "system.h"
#include "audio.h"
#include "fx.h"
#include "spi.h"

// global data
volatile uint32_t cyclemap[CYCLEMAP_SIZE];


void openx32Init(void)
{
	// initialize the default samplerate with 48kHz
	// other samplerates up to 192kHz are possible with AD and DA converters
	dsp_settings.samplerate = 48000;

	// the states of the audio processing (gates, compressors, EQs, routing) are initialized in audioInit()
}

// ISR is called once on first falling edge of FrameSync
void misc0ISR(int sig)
{
	systemSportInit();

	// make sure, that this ISR is called only once
	adi_int_UninstallHandler(ADI_CID_P0I);
}

int main()
{
	// initialize all components
	adi_initComponents();
	systemPllInit();
	systemExternalMemoryInit();
	systemSruInit();
	openx32Init();
	spiInit();
	audioIoInit();
	audioInit();

	// install interrupt handlers (see Processor Hardware Reference v2.2 page B-5)
	adi_int_InstallHandler(ADI_CID_P1I, (ADI_INT_HANDLER_PTR)spiISR, 0, true); // SPI Interrupt (called on new SPI-data)
	adi_int_InstallHandler(ADI_CID_P11I, (ADI_INT_HANDLER_PTR)audioRxISR, 0, true); // SPORT7 Interrupt (called on new audio-data)
	adi_int_InstallHandler(ADI_CID_P0I, (ADI_INT_HANDLER_PTR)misc0ISR, 0, true); // MISCA0 Interrupt on P0I or P12I

	// enable interrupts
	*pDAI_IRPTL_PRI |= DAI_INT_28; // DAI Interrupt Priority Register
	*pDAI_IRPTL_FE |= DAI_INT_28; // DAI Rising Edge Interrupt Latch Register
	*pDAI_IMASK_FE |= DAI_INT_28; // DAI Rising Edge Interrupt Latch Register

	// turn-off LED
	sysreg_bit_set(sysreg_FLAGS, FLG7);

	// cyclemap[] is sent to OMC via SPI (see audio.c for the processing stages)
	// cyclemap[0]  = cycles in audioProcessData()
	// cyclemap[1]  = DataInput (receive TDM)
	// cyclemap[2]  = InputDelay/Routing
	// cyclemap[3]  = Lowcut
	// cyclemap[4]  = Noisegate
	// cyclemap[5]  = EQ
	// cyclemap[6]  = Dynamics
	// cyclemap[7]  = Channel/Fader
	// cyclemap[8]  = Mixbus (= [18] + [19])
	// cyclemap[9]  = Main-Out (sum)
	// cyclemap[10] = EQMain (main bus strip: EQ, dynamics and main volume)
	// cyclemap[11] = unused (main volume is part of [10])
	// cyclemap[12] = Matrix (sum and bus strip)
	// cyclemap[13] = Monitor
	// cyclemap[14] = Routing/OutputDelay (transmit TDM)
	// cyclemap[15] = copy VU-Data
	// cyclemap[18] = Mixbus: sum of the channels ("acc channels" in OMC)
	// cyclemap[19] = Mixbus: bus strip with EQ, dynamics and fader ("write back" in OMC)
	// cyclemap[16], [17], [20] = unused
	// cyclemap[21] = SPI timeouts (no data for 250 ms, receiver restarted), cyclemap[27] = SPI receive overflows
	// cyclemap[22] = audioSmoothVolume
	// cyclemap[23] = copy cyclemap to SPI (in comm.c on request '?' 'u'), cyclemap[24] = process SPI
	// cyclemap[25] = SPI receive errors (message without end marker), cyclemap[26] = audio glitches
	memset((uint32_t*)cyclemap, 0, sizeof(cyclemap));

	uint32_t spiTimeoutCounter = 0;
	uint32_t LedCounter = 0;

	// the main-loop
	while(1)
	{
		cycle_t cycletemp;

		LedCounter++;
		if (LedCounter > 100000)
		{
			sysreg_bit_tgl(sysreg_FLAGS, FLG7);
			LedCounter = 0;
		}

		if (audioReady)
		{
			START_CYCLE_COUNT(cycletemp);

			audioReady = false;
			audioProcessData(); // process audio
			spiTimeoutCounter++; // incremented every block (333 us for 16 samples, 167 us for 8 samples)

			STOP_CYCLE_COUNT(cyclemap[0], cycletemp);
		}

		// check for new SPI-data to process (the SPI-DMA writes it into a ring buffer)
		if (spiRxDataAvailable())
		{
			START_CYCLE_COUNT(cycletemp);

			spiTimeoutCounter = 0; // reset SPI counter
			spiProcessRxData();

			STOP_CYCLE_COUNT(cyclemap[24], cycletemp);
		}

		// Glitch detection counter
		if (audioGlitchDetected)
		{
			audioGlitchDetected = false;
			cyclemap[26]++;
		}

		// check if we have received some data over SPI within the last 250ms
		if (spiTimeoutCounter >= SPI_TIMEOUT_BLOCKS)
		{
			spiTimeoutCounter = 0;

			// we ran into a SPI-timeout -> reset SPI system
			spiRxBegin();
			cyclemap[21]++;
		}

		// received words were lost (receive overflow): the receiver has been restarted
		if (spiRxCheckOverflow())
		{
			cyclemap[27]++;
		}

		spiCallback();
	}
}
