/* X32 ADSP-21371 SPORT DMA transport. Processing lives in src/mixer. */
#include "audio.h"
#include "system.h"
#include "spi.h"

#pragma optimize_for_speed

bool bufferSwitch = false;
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

void audioRxISR(uint32_t iid, void *handlerarg) {
	bufferSwitch = !bufferSwitch;
	audioReady = true;
	audioGlitchDetected = audioProcess;
}

// VU meters: the peak (largest absolute value) of every channel is collected over all
// blocks until OMC has read the status data via SPI. Then a new measurement starts.
// OMC reads the meters every 50 ms, so it gets the peak of these 50 ms
void audioIoPublishMeters(void) {
	float pm* vu = &spiCommData[SPI_DATA_VU_DATA_STARTINDEX];

	// OMC has read the values: start a new measurement period
	// (if the SPI sets the flag right after this check, the next period is just a bit longer)
	bool restart = spiStatusSent;
	if (restart) {
		spiStatusSent = false;
	}

	// VU-meters with input-tappoint
	for (int i_ch = 0; i_ch < (DSP_BUF_IDX_MAINLEFT - 1); i_ch++) {
		const float* x = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL + i_ch][0];
		float peak = restart ? 0.0f : vu[i_ch];

		#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER, 2)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			float level = fabsf(x[s]);
			peak = (level > peak) ? level : peak;
		}
		vu[i_ch] = peak;
	}

	// VU-meters with post-fader-tappoint
	for (int i_ch = (DSP_BUF_IDX_MAINLEFT - 1); i_ch < (DSP_BUF_CHANNELS - 1); i_ch++) {
		const float* x = &audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_DSPCHANNEL + i_ch][0];
		float peak = restart ? 0.0f : vu[i_ch];

		#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER, 2)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			float level = fabsf(x[s]);
			peak = (level > peak) ? level : peak;
		}
		vu[i_ch] = peak;
	}
}
