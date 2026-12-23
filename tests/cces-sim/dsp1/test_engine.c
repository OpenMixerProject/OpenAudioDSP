/* functional test of the complete mixing engine of DSP1 using the SPI commands of OMC */
#include "dsp1.h"
#include "audio.h"
#include "audio_io.h"
#include "comm.h"
#include "spi.h"

/* the test is too large for the program memory: build it with -DPART=1, -DPART=2 and -DPART=3 */
#ifndef PART
#define PART 1
#endif
#pragma optimize_for_space

volatile uint32_t cyclemap[CYCLEMAP_SIZE];
void openx32Init(void) { dsp_settings.samplerate = 48000; }

static unsigned int param[64];
static float* const f = (float*)param;
static int failed = 0;
static float level[TDM_INPUTS * 8];
static int phase = 0;

static void cmd(int classId, int channel, int index, int count) { commExecCommand(classId, channel, index, count, param); }

/* constant (DC) level per channel or a square wave with 1/8 fs (alternating blocks) */
static void run(int blocks, bool square) {
	while (blocks--) {
		bufferSwitch = !bufferSwitch;
		int offset = bufferSwitch ? 0 : BUFFER_SIZE;
		float sign = (square && (phase++ & 1)) ? -1.0f : 1.0f;
		for (int ch = 0; ch < TDM_INPUTS * 8; ch++) for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			int* dst = &audioRxBuf[(BUFFER_COUNT * BUFFER_SIZE * (ch / 8)) + offset + s * 8 + (ch % 8)];
			if (ch < MAX_CHAN_FPGA) *dst = (int)(sign * level[ch]); else *(float*)dst = sign * level[ch];
		}
		audioProcessData();
	}
}

/* skips the smoothing of the faders (33 ms are too long for the simulator) */
static void settle(void) {
	memcpy(dsp.channelVolume, dsp.channelVolumeSet, sizeof(dsp.channelVolume));
	memcpy(dsp.mainVolume, dsp.mainVolumeSet, sizeof(dsp.mainVolume));
	memcpy(dsp.matrixVolume, dsp.matrixVolumeSet, sizeof(dsp.matrixVolume));
	run(3, false);
}

static float row(int tap, int r) { return audioBuffer[tap][r][SAMPLES_IN_BUFFER - 1]; }

static void expect(const char* name, float value, float target, float tolerance) {
	bool ok = fabsf(value - target) <= tolerance;
	if (!ok) failed++;
	printf("%s: %f (%f) %s\n", name, value, target, ok ? "ok" : "FAILED");
}

#define MATRIX(m) (DSP_BUF_IDX_MATRIX + (m))

int main(void) {
	const float A = 1.0e8f;
	openx32Init(); audioIoInit(); audioInit();
	dsp.monitorVolume = 1.0f;

	/* channel 1 -> hard left and mix bus 1, channel 2 -> hard right and mix bus 2, channel 3 -> sub */
	for (int ch = 0; ch < 64; ch++) {
		f[0] = f[1] = 1.0f; f[2] = f[3] = f[4] = 0.0f;
		if (ch == 0) f[2] = 1.0f;
		if (ch == 1) f[3] = 1.0f;
		if (ch == 2) f[4] = 1.0f;
		cmd('v', ch, 0, 5);
		if (ch < MAX_CHAN_FPGA) { param[0] = ch + 1; param[1] = TAP_INPUT; cmd('r', ch, 0, 2); }
	}
	f[0] = f[1] = f[2] = 1.0f; cmd('v', 0, 3, 3);
	for (int i = 0; i < 16; i++) f[i] = 0.0f;
	f[0] = 0.5f; cmd('s', 0, 0, 16);
	f[0] = 0.0f; f[1] = 0.25f; cmd('s', 1, 0, 16);
	level[0] = A; level[1] = 2 * A; level[2] = 3 * A;

	/* matrix 1: bus 1 + bus 2, matrix 2: mono sum of main, matrix 3/4: main left/right, matrix 5: sub */
	for (int m = 0; m < 6; m++) {
		for (int i = 0; i < 19; i++) f[i] = 0.0f;
		if (m == 0) { f[0] = 1.0f; f[1] = 2.0f; }
		if (m == 1) { f[16] = 0.5f; f[17] = 0.5f; }
		if (m == 2) f[16] = 1.0f;
		if (m == 3) f[17] = 1.0f;
		if (m == 4) f[18] = 1.0f;
		cmd('m', m, 0, 19);
	}
#if PART == 1
	settle();
	expect("main left", row(TAP_POST_FADER, DSP_BUF_IDX_MAINLEFT), A, 1e3f);
	expect("main right", row(TAP_POST_FADER, DSP_BUF_IDX_MAINRIGHT), 2 * A, 1e3f);
	expect("mix bus 1", row(TAP_POST_FADER, DSP_BUF_IDX_MIXBUS), 0.5f * A, 1e3f);
	expect("matrix 1 (busses)", row(TAP_POST_FADER, MATRIX(0)), 1.5f * A, 1e3f);
	expect("matrix 2 (mono)", row(TAP_POST_FADER, MATRIX(1)), 1.5f * A, 1e3f);
	expect("matrix 3 (left)", row(TAP_POST_FADER, MATRIX(2)), A, 1e3f);
	expect("matrix 4 (right)", row(TAP_POST_FADER, MATRIX(3)), 2 * A, 1e3f);
	expect("matrix 5 (sub)", row(TAP_POST_FADER, MATRIX(4)), 3 * A, 1e3f);
	expect("matrix 6 (unused)", row(TAP_POST_FADER, MATRIX(5)), 0, 0);

	/* tap points: mute main, matrix 2 pre fader, matrix 3 post fader */
	param[0] = 1; param[1] = TAP_PRE_FADER; cmd('t', 0, 2, 2); param[0] = 1; cmd('t', 1, 2, 2);
	param[0] = 0; param[1] = TAP_PRE_FADER; cmd('t', 0, 1, 2);
	f[0] = f[1] = 0.0f; f[2] = 1.0f; cmd('v', 0, 3, 3);
	f[0] = 1.0f; f[1] = f[2] = f[3] = f[4] = 0.0f; cmd('v', 48, 0, 5); /* fader of mix bus 1 down */
	settle();
	expect("matrix 2 pre fader", row(TAP_POST_FADER, MATRIX(1)), 1.5f * A, 1e3f);
	expect("matrix 3 post fader", row(TAP_POST_FADER, MATRIX(2)), 0, 1e2f);
	expect("matrix 1 pre fader bus", row(TAP_POST_FADER, MATRIX(0)), 1.5f * A, 1e3f);

	/* matrix fader and solo */
	f[0] = 0.5f; cmd('v', 1, 2, 1);
	param[0] = 1; param[1] = 1; cmd('v', 1, 12, 2);
	settle();
	expect("matrix 2 fader", row(TAP_POST_FADER, MATRIX(1)), 0.75f * A, 1e3f);
	expect("matrix 2 solo (pre fader)", row(TAP_POST_FADER, DSP_BUF_IDX_MONLEFT), 1.5f * A, 1e3f);
	param[0] = TAP_PRE_FADER; param[1] = TAP_POST_FADER; param[2] = TAP_POST_FADER; cmd('t', 0, 3, 3);
	run(1, false);
	expect("matrix 2 solo (post fader)", row(TAP_POST_FADER, DSP_BUF_IDX_MONLEFT), 0.75f * A, 1e3f);
	param[0] = 0; param[1] = 0; cmd('v', 1, 12, 2);
	param[0] = 0; param[1] = 1; param[2] = 1; cmd('v', 0, 13, 3);
	run(1, false);
	expect("sub solo", row(TAP_POST_FADER, DSP_BUF_IDX_MONLEFT), 3 * A, 1e3f);

#endif
	settle();
#if PART == 2
	/* EQ of matrix 5 (bus 20): gain of 2 in the third section */
	for (int i = 0; i < 31; i++) f[i] = 0.0f;
	for (int p = 0; p < 3; p++) f[p * 10] = f[p * 10 + 1] = 1.0f;
	f[10] = 2.0f; f[30] = 1.0f; cmd('e', 20, 'b', 31);
	run(1, false);
	expect("matrix 5 EQ", row(TAP_POST_EQ, MATRIX(4)), 6 * A, 1e3f);
	cmd('e', 20, 'q', 1);
	run(1, false);
	expect("matrix 5 EQ reset", row(TAP_POST_EQ, MATRIX(4)), 3 * A, 1e3f);

	/* compressor of main: common detector. right is 6 dB louder than left, both get the same gain */
	f[0] = -40.0f; f[1] = 0.5f; f[2] = 1.0f; f[3] = 0.1f; f[4] = 0; f[5] = 0.1f; f[6] = 1.0f; f[7] = 1.0f; f[8] = 0; f[9] = 0;
	cmd('c', 22, 'b', 10); cmd('c', 23, 'b', 10);
	run(200, false);
	{
		/* -20.62 dBFS, 19.38 dB over the threshold, ratio 2:1 -> -9.69 dB = 0.328 */
		float gain = row(TAP_PRE_FADER, DSP_BUF_IDX_MAINRIGHT) / (2 * A);
		expect("main compressor", gain, 0.328f, 0.02f);
		expect("main stereo link", row(TAP_PRE_FADER, DSP_BUF_IDX_MAINLEFT) / A, gain, 1e-5f);
		run(GAIN_METER_WORDS, false);
		unsigned int word;
		int index = 64 + 22;
		memcpy(&word, &spiCommData[SPI_DATA_GAIN_STARTINDEX + index / 4], 1);
		expect("gain meter main left", (float)((word >> (8 * (index % 4))) & 0xFF) / 255.0f, gain, 0.01f);
		expect("vu meter channel 3", spiCommData[SPI_DATA_VU_DATA_STARTINDEX + 2], 3 * A, 1e3f);
		expect("vu meter main sub", spiCommData[SPI_DATA_VU_DATA_STARTINDEX + DSP_BUF_IDX_MAINSUB - 1], 3 * A, 1e3f);
		expect("vu meter main left", spiCommData[SPI_DATA_VU_DATA_STARTINDEX + DSP_BUF_IDX_MAINLEFT - 1], A, 1e3f);
		expect("vu meter matrix 1", spiCommData[SPI_DATA_VU_DATA_STARTINDEX + MATRIX(0) - 1], 1.5f * A, 1e3f);
	}

#endif
#if PART == 3
	/* gate of channel 5 with range 20 dB, then keyed by channel 1 */
	level[4] = 1.0e6f; /* -66.6 dBFS */
	f[0] = -40.0f; f[1] = -20.0f; f[2] = 0.1f; f[3] = 0; f[4] = 0.1f; f[5] = 1.0f; f[6] = 100.0f; cmd('g', 4, 0, 7);
	run(100, false);
	expect("gate closed (range)", row(TAP_PRE_FADER, 5) / 1.0e6f, 0.1f, 0.006f);
	param[0] = 1; cmd('g', 4, 'k', 1);
	run(100, false);
	expect("gate opened by key", row(TAP_PRE_FADER, 5) / 1.0e6f, 1.0f, 1e-3f);
	f[0] = -40.0f; f[1] = -12.0f; f[2] = 0.1f; f[3] = 0; f[4] = 0.1f; f[5] = 1.0f; f[6] = -100.0f; cmd('g', 4, 0, 7);
	run(100, false);
	expect("ducker", row(TAP_PRE_FADER, 5) / 1.0e6f, 0.251f, 0.015f);
	level[0] = 0;
	run(100, false);
	expect("ducker without key", row(TAP_PRE_FADER, 5) / 1.0e6f, 1.0f, 1e-3f);

	/* phase invert = negative trim, lowcut blocks DC */
	f[0] = -1.0f; f[1] = 1.0f; f[2] = f[3] = f[4] = 0.0f; cmd('v', 5, 0, 5);
	level[5] = A;
	run(2, false);
	expect("phase invert", row(TAP_PRE_FADER, 6), -A, 1e2f);
	for (int i = 0; i < 11; i++) f[i] = 0.0f;
	f[0] = 0.98f; f[1] = 1.0f; f[2] = -0.98f; f[6] = 0.96f; f[10] = 1.0f; cmd('e', 5, 'l', 11);
	run(200, false);
	expect("lowcut", row(TAP_PRE_EQ, 6), 0, 200.0f);

#endif
	/* invalid parameters must be ignored */
	param[0] = 200; param[1] = 1; cmd('t', 0, 1, 2); cmd('t', 40, 2, 2); cmd('g', 4, 'k', 1); cmd('m', 9, 0, 19); cmd('c', 30, 'b', 10); cmd('e', 30, 'q', 1);
	run(2, false);
	printf("engine part %d: errors=%d %s\n", PART, failed, failed ? "FAILED" : "ok");
	return failed;
}
