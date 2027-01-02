/* Drives the complete DSP1 mixing engine through its SPI commands with pseudo-random audio and
 * records samples of the busses. Built with CCES (printf) and with open-sharc-toolchain
 * (OPEN_TRACE: records into memory, compare/runner prints it). */
#include "dsp1.h"
#include "audio.h"
#include "audio_io.h"
#include "comm.h"
#include "spi.h"

volatile uint32_t cyclemap[CYCLEMAP_SIZE];
void openx32Init(void) { dsp_settings.samplerate = 48000; }

#ifdef OPEN_TRACE
#define MODE1_OUT "=r"
#pragma section(".ext.trace")
unsigned int trace_words[8192];
unsigned int trace_count;
static void out(unsigned int x) {
	if (trace_count < 8192) trace_words[trace_count++] = x;
}
#else
#define MODE1_OUT "=d"
static void out(unsigned int x) { printf("%08x\n", x); }
#endif
static void outf(float x) {
	union {
		float f;
		unsigned int u;
	} v;
	v.f = x;
	out(v.u);
}

static unsigned int param[64];
static float* const f = (float*)param;
static unsigned int seed = 12345;
static float amp = 4.0e8f;

static int noise(void) {
	seed = seed * 1664525u + 1013904223u;
	return (int)seed >> 1;
}
/* a value of 0 ... 1 in steps of 1/64 */
static float level01(void) { return (float)((noise() >> 8) & 63) * 0.015625f; }
static void cmd(int classId, int channel, int index, int count) { commExecCommand(classId, channel, index, count, param); }

static void run(int blocks) {
	while (blocks--) {
		bufferSwitch = !bufferSwitch;
		int offset = bufferSwitch ? 0 : BUFFER_SIZE;
		for (int ch = 0; ch < TDM_INPUTS * 8; ch++)
			for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
				int* dst = &audioRxBuf[(BUFFER_COUNT * BUFFER_SIZE * (ch / 8)) + offset + s * 8 + (ch % 8)];
				int n = noise() >> (ch % 5);
				if (ch < MAX_CHAN_FPGA)
					*dst = n;
				else
					*(float*)dst = (float)n;
			}
		audioProcessData();
	}
}

static void show(int row0, int rows) {
	for (int r = row0; r < row0 + rows; r++) outf(audioBuffer[TAP_POST_FADER][r][SAMPLES_IN_BUFFER - 1]);
}

static void record(int blocks) {
	while (blocks--) {
		run(1);
		show(DSP_BUF_IDX_MAINLEFT, 3);
		show(DSP_BUF_IDX_MIXBUS, 4);
		show(DSP_BUF_IDX_MATRIX, 3);
		int offset = bufferSwitch ? 0 : BUFFER_SIZE;
		for (int k = 0; k < 4; k++) out(audioTxBuf[(BUFFER_COUNT * BUFFER_SIZE * k) + offset + 8 * k + k]);
	}
}

static void sections(float* q, int pairs) {
	for (int p = 0; p < pairs; p++)
		for (int s = 0; s < 2; s++) {
			int n = p * 2 + s;
			q[p * 10 + s] = 1.0f + 0.03f * n;
			q[p * 10 + 2 + s] = -1.2f + 0.1f * n;
			q[p * 10 + 4 + s] = 0.5f - 0.04f * n;
			q[p * 10 + 6 + s] = 1.5f - 0.1f * n;
			q[p * 10 + 8 + s] = -0.8f + 0.03f * n;
		}
}

int main(void) {
	openx32Init();
	audioIoInit();
	audioInit();
	dsp.monitorVolume = 1.0f;
	for (int ch = 0; ch < 64; ch++) {
		for (int i = 0; i < 5; i++) f[i] = level01();
		cmd('v', ch, 0, 5);
		if (ch < MAX_CHAN_FPGA) {
			param[0] = ch + 1;
			param[1] = TAP_INPUT;
			cmd('r', ch, 0, 2);
		}
	}
	for (int ch = 0; ch < MAX_CHAN_FPGA; ch++) {
		param[0] = DSP_BUF_IDX_MAINLEFT + ch % 3;
		param[1] = TAP_POST_FADER;
		cmd('r', ch, 1, 2);
	}
	f[0] = 0.75f;
	f[1] = 0.5f;
	f[2] = 1.0f;
	cmd('v', 0, 3, 3);
	for (int ch = 0; ch < 16; ch++) {
		for (int i = 0; i < 16; i++) f[i] = level01();
		cmd('s', ch, 0, 16);
	}
	for (int m = 0; m < 6; m++) {
		for (int i = 0; i < 19; i++) f[i] = level01();
		cmd('m', m, 0, 19);
		f[0] = level01();
		cmd('v', m, 2, 1);
	}
	{
		unsigned int m;
		asm volatile("%0 = MODE1;" : MODE1_OUT(m));
		out(m);
	}
	for (int b = 0; b < 2; b++) {
		run(1);
		for (int i = 0; i < 8; i++) {
			outf(dsp.channelVolume[i]);
			outf(mainSendVolume[0][i]);
		}
		outf(dsp.mainVolume[0]);
		outf(dsp.mainVolume[1]);
		outf(dsp.matrixVolume[0]);
		for (int t = 0; t < TAP_COUNT; t++)
			for (int r = 1; r < 5; r++)
				for (int s = 0; s < 4; s++) outf(audioBuffer[t][r][s]);
		for (int t = 0; t < TAP_COUNT; t++)
			for (int s = 0; s < 4; s++) outf(audioBuffer[t][DSP_BUF_IDX_MAINLEFT][s]);
	}
	return 0;
}
