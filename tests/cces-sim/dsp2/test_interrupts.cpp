// Triggers the interrupts of DSP2 by software and checks that the direct ISRs (interrupts.s) work
// and that they do not change the registers of the interrupted code.
#include "dsp2.h"
#include "system.h"
#include "audio.h"
#include "audio_io.h"
#include "spi.h"
#include <sysreg.h>
uint32_t cyclesTotal; sDsp dsp; float pm peqCoeffs[5 * 4]; uint32_t spiTimeoutCounter = 0;
extern "C" int adi_osal_Init(void) { return 0; }
extern bool spiTxDmaActive; extern volatile bool spiTxDmaDone;

int main() {
	int errors = 0;
	sysreg_bit_set(sysreg_IMASK, P0I | P1I | P4I);
	sysreg_bit_set(sysreg_MODE1, IRPTEN);
	bool sw = bufferSwitch;
	for (int i = 0; i < 1000; i++) {
		audioReady = 0;
		// SIMD-loop with interrupt inside: the result must not depend on the interrupt
		static float a[64], b[64]; float sum = 0.0f;
		for (int k = 0; k < 64; k++) { a[k] = (float)k; b[k] = 2.0f; }
		if (i & 1) sysreg_bit_set(sysreg_IRPTL, P4I);
		#pragma SIMD_for
		for (int k = 0; k < 64; k++) sum += a[k] * b[k];
		if (sum != 4032.0f) errors++;
		NOP(); NOP(); NOP();
		if (audioReady != (i & 1)) errors++;
		if (i & 1) sw = !sw;
		if (bufferSwitch != sw) errors++;
	}
	printf("audioRxISR errors %d\n", errors);

	spiTxDmaDone = false; spiTxDmaActive = true;
	sysreg_bit_set(sysreg_IRPTL, P1I); NOP(); NOP(); NOP(); NOP();
	if (!spiTxDmaDone) errors++;
	printf("spiISR errors %d\n", errors);

	// misc0ISR() can not be tested here: the simulator hangs as soon as the SPORT-DMA is enabled

	systemSruInit();
	const int regs[] = {SRU_CLK0, SRU_CLK1, SRU_CLK2, SRU_CLK3, SRU_CLK4, SRU_DAT0, SRU_DAT1, SRU_DAT2, SRU_DAT3, SRU_DAT4, SRU_FS0, SRU_FS1, SRU_FS2,
		SRU_PIN0, SRU_PIN1, SRU_PIN2, SRU_PIN3, SRU_PIN4, SRU_EXT_MISCA, SRU_EXT_MISCB, SRU_PBEN0, SRU_PBEN1, SRU_PBEN2, SRU_PBEN3,
		SRU2_INPUT0, SRU2_INPUT1, SRU2_INPUT2, SRU2_INPUT3, SRU2_INPUT4, SRU2_PIN0, SRU2_PIN1, SRU2_PIN2, SRU2_PBEN0, SRU2_PBEN1, SRU2_PBEN2};
	for (int i = 0; i < (int)(sizeof(regs) / sizeof(int)); i++) printf("%04x=%08x ", regs[i], *(volatile unsigned int*)regs[i]);
	printf("\n%s\n", errors ? "FAILED" : "PASS");
	return 0;
}
