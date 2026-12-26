/* Cycle benchmark of the complete DSP1 mixing engine in the CCES simulator.
 * Replaces dsp1.c: feeds one TDM block after the other into audioProcessData()
 * and prints the cycles of every processing stage (cyclemap[]). */
#include "dsp1.h"
#include "audio.h"
#include "audio_io.h"
#include "comm.h"

volatile uint32_t cyclemap[CYCLEMAP_SIZE];
void openx32Init(void) { dsp_settings.samplerate = 48000; }

static unsigned int param[64];
static float* const fparam = (float*)param;

static void cmd(int classId, int channel, int index, int count) {
	commExecCommand(classId, channel, index, count, param);
}

static void feed(void) {
	static unsigned int seed = 1;
	int offset = bufferSwitch ? 0 : BUFFER_SIZE;
	for (int tdm = 0; tdm < TDM_INPUTS; tdm++) {
		for (int i = 0; i < BUFFER_SIZE; i++) {
			seed = seed * 1664525u + 1013904223u;
			int value = (int)seed >> 3; /* about -18 dBFS */
			int* dst = &audioRxBuf[(BUFFER_COUNT * BUFFER_SIZE * tdm) + offset + i];
			if (tdm < TDM_INPUTS_FPGA) {
				*dst = value;
			} else {
				*(float*)dst = (float)value;
			}
		}
	}
}

static void run(const char* name) {
	for (int block = 0; block < 6; block++) {
		cycle_t t;
		bufferSwitch = !bufferSwitch;
		feed();
		START_CYCLE_COUNT(t);
		audioProcessData();
		STOP_CYCLE_COUNT(cyclemap[0], t);
	}
	printf("%s total %d = %d%%\n", name, (int)cyclemap[0], (int)(cyclemap[0] / 440));
	for (int i = 1; i < 23; i++) {
		if (cyclemap[i]) printf(" [%d]=%d", i, (int)cyclemap[i]);
	}
	printf("\n");
}

static void setCompressor(int channel, int index) {
	fparam[0] = -30.0f;
	fparam[1] = 0.66f;
	fparam[2] = 1.0f;
	fparam[3] = 0.05f;
	fparam[4] = 10;
	fparam[5] = 0.01f;
	fparam[6] = 1.0f;
	fparam[7] = 1.0f;
	fparam[8] = 5.0f;
	fparam[9] = 0.3f;
	cmd('c', channel, index, 10);
}

int main(void) {
	openx32Init();
	audioIoInit();
	audioInit();

	/* basic mixer: 1:1 routing, faders at 0 dB, no processing */
	for (int ch = 0; ch < 64; ch++) {
		fparam[0] = fparam[1] = fparam[2] = fparam[3] = 1.0f;
		fparam[4] = 0.5f;
		cmd('v', ch, 0, 5);
		param[0] = ch + 1;
		param[1] = TAP_INPUT;
		cmd('r', ch, 0, 2);
		param[1] = TAP_POST_FADER;
		cmd('r', ch, 1, 2);
	}
	run("basic");

	for (int ch = 0; ch < 48; ch++) {
		for (int i = 0; i < 16; i++) fparam[i] = 0.5f;
		cmd('s', ch, 0, 16);
	}
	run("+16 mixbus sends");

	for (int ch = 0; ch < 48; ch++) {
		for (int i = 0; i < 21; i++) fparam[i] = 0.01f;
		fparam[0] = 1.0f;
		fparam[20] = 1.0f;
		cmd('e', ch, 'e', 21);
		fparam[10] = 1.0f;
		cmd('e', ch, 'l', 11);
		fparam[0] = -10.0f;
		fparam[1] = -20.0f;
		fparam[2] = 0.05f;
		fparam[3] = 10;
		fparam[4] = 0.01f;
		fparam[5] = 1.0f;
		fparam[6] = 1.0f;
		cmd('g', ch, 0, 7);
		param[0] = 1 + (ch ^ 1);
		cmd('g', ch, 'k', 1);
		setCompressor(ch, 0);
	}
	run("+all channel strips");

	for (int bus = 0; bus < 25; bus++) {
		for (int i = 0; i < 31; i++) fparam[i] = 0.01f;
		fparam[0] = 1.0f;
		fparam[30] = 1.0f;
		cmd('e', bus, 'b', 31);
		setCompressor(bus, 'b');
	}
	for (int m = 0; m < 6; m++) {
		for (int i = 0; i < 19; i++) fparam[i] = 0.1f;
		cmd('m', m, 0, 19);
		fparam[0] = 1.0f;
		cmd('v', m, 2, 1);
	}
	run("+all bus strips");
	return 0;
}
