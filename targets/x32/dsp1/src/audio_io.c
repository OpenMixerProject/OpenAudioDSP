/* X32 ADSP-21371 SPORT DMA transport. Processing lives in src/mixer. */
#include "audio.h"
#include "system.h"
#include "spi.h"

#pragma optimize_for_speed

volatile bool bufferSwitch = false;
#pragma align 8
int audioRxBuf[TDM_INPUTS * BUFFER_COUNT * BUFFER_SIZE] = {0};
#pragma align 8
int audioTxBuf[TDM_INPUTS * BUFFER_COUNT * BUFFER_SIZE] = {0};

/* SPORT chain pointers address the last word of each four-word TCB. */
int audioRx_tcb[8][BUFFER_COUNT][4];
int audioTx_tcb[8][BUFFER_COUNT][4];

void audioIoInit(void) {
	for (int i_buf = 0; i_buf < BUFFER_COUNT; i_buf++) {
		int nextBuffer = (i_buf + 1) % BUFFER_COUNT;
		for (int i_tcb = 0; i_tcb < TDM_INPUTS; i_tcb++) {
			audioRx_tcb[i_tcb][i_buf][0] = ((int)&audioRx_tcb[i_tcb][nextBuffer][0] + 3);
			audioRx_tcb[i_tcb][i_buf][1] = BUFFER_SIZE;
			audioRx_tcb[i_tcb][i_buf][2] = 1;
			audioRx_tcb[i_tcb][i_buf][3] = (int)&audioRxBuf[(BUFFER_COUNT * BUFFER_SIZE * i_tcb) + (BUFFER_SIZE * i_buf)];
			audioTx_tcb[i_tcb][i_buf][0] = ((int)&audioTx_tcb[i_tcb][nextBuffer][0] + 3);
			audioTx_tcb[i_tcb][i_buf][1] = BUFFER_SIZE;
			audioTx_tcb[i_tcb][i_buf][2] = 1;
			audioTx_tcb[i_tcb][i_buf][3] = (int)&audioTxBuf[(BUFFER_COUNT * BUFFER_SIZE * i_tcb) + (BUFFER_SIZE * i_buf)];
		}
	}
}

#pragma interrupt_complete
void audioRxISR(void) {
	bufferSwitch = !bufferSwitch;
	audioReady = true;
	audioGlitchDetected = audioProcess;
}

// Updates the peaks of consecutive rows of audioBuffer: vu[i] = max(vu[i], |samples of row i|), see kernels.s
// ATTENTION: the word after the last peak (vu[count]) is overwritten.
extern void peakKernel(float* vu, const float* rows, int count);

// Peaks of all channels. They are not collected directly in spiCommData: peakKernel() writes two
// words at once, so the next value (behind the last meter: the gain of the gates 1-4) is wrong for
// some cycles. The SPI-DMA can read at any time and would send these intermediate values to OMC.
// The additional last word is overwritten by peakKernel().
#define VU_METERS (DSP_BUF_CHANNELS - 1)
#pragma align 8
static float vuPeaks[VU_METERS + 1];

#if FEATURE_GAIN_METERS == 1
// Gain reduction of all gates and compressors: 8 bit per value (255 = no reduction), four values per word.
// Order: gates 1-32, compressors 1-32, bus compressors (mix bus 1-16, matrix 1-6, main left, right, sub)
// Only one word is updated per block to save cycles. So every value is updated each 23 blocks (4 ms).
static inline unsigned int gainToByte(float gain) {
	return (unsigned int)(gain * 255.0f) & 0xFF;
}

static float gainMeterValue(int index) {
	if (index < MAX_CHAN_FULLFEATURED) {
		return dynamicsGetGain(dsp.gate, index);
	}
	index -= MAX_CHAN_FULLFEATURED;
	if (index < MAX_CHAN_FULLFEATURED) {
		return dynamicsGetGain(dsp.compressor, index);
	}
	index -= MAX_CHAN_FULLFEATURED;
	if (index < CHANNELS_WITH_6BD_EQ) {
		return dynamicsGetGain(dsp.busCompressor, index);
	}
	return 1.0f;
}

static void updateGainMeters(void) {
	static int word = 0;
	unsigned int value = 0;
	for (int i = 3; i >= 0; i--) {
		value = (value << 8) | gainToByte(gainMeterValue(word * 4 + i));
	}
	((unsigned int pm*)spiCommData)[SPI_DATA_GAIN_STARTINDEX + word] = value;

	word++;
	if (word >= GAIN_METER_WORDS) {
		word = 0;
	}
}
#endif

// VU meters: the peak (largest absolute value) of every channel is collected over all
// blocks until OMC has read the status data via SPI. Then a new measurement starts.
// OMC reads the meters every 50 ms, so it gets the peak of these 50 ms
void audioIoPublishMeters(void) {
	float* restrict vu = vuPeaks;
	float pm* restrict vuSpi = &spiCommData[SPI_DATA_VU_DATA_STARTINDEX];

	// OMC has read the values: start a new measurement period
	// (if the SPI sets the flag right after this check, the next period is just a bit longer)
	if (spiStatusSent) {
		spiStatusSent = false;
		for (int i = 0; i < VU_METERS; i++) {
			vu[i] = 0.0f;
		}
	}

	#if SAMPLES_IN_BUFFER == 8
	// VU-meters with input-tappoint (peakKernel() destroys the first value of the second range)
	const int firstMain = DSP_BUF_IDX_MAINLEFT - 1;
	float saved = vu[firstMain];
	peakKernel(vu, &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL][0], firstMain);
	vu[firstMain] = saved;

	// VU-meters with post-fader-tappoint
	peakKernel(&vu[firstMain], &audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_MAINLEFT][0], DSP_BUF_CHANNELS - DSP_BUF_IDX_MAINLEFT);
	#else
	for (int i_ch = DSP_BUF_IDX_DSPCHANNEL; i_ch < DSP_BUF_CHANNELS; i_ch++) {
		const float* x = &audioBuffer[(i_ch < DSP_BUF_IDX_MAINLEFT) ? TAP_INPUT : TAP_POST_FADER][i_ch][0];
		float peak = vu[i_ch - 1];
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			float level = fabsf(x[s]);
			peak = (level > peak) ? level : peak;
		}
		vu[i_ch - 1] = peak;
	}
	#endif

	// copy only the final values to the transmit data
	#pragma vector_for
	for (int i = 0; i < VU_METERS; i++) {
		vuSpi[i] = vu[i];
	}

	#if FEATURE_GAIN_METERS == 1
	updateGainMeters();
	#endif
}
