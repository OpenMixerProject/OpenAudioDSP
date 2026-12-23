/* compares the assembler kernels of mixmatrix.c and the peak meter with plain C */
#include "dsp1.h"
#include "openaudiodsp/mixmatrix.h"
void openx32Init(void) {}
volatile uint32_t cyclemap[CYCLEMAP_SIZE];
#define SRC 20
#define OUT 3
static float in[SRC + 1][8], out[OUT + 1][8];
static float pm gain[OUT * SRC + 2];
static const float* ptr[OUT * SRC + 2];
static bool active[OUT] = {true, false, true};

extern void peakKernel(float pm* vu, const float* rows, int count);
static float pm vu[SRC + 1];

static int checkPeaks(void) {
	int errors = 0;
	static float old[SRC];
	for (int pass = 0; pass < 2; pass++) for (int count = 1; count < SRC; count++) {
		for (int i = 0; i < SRC; i++) { old[i] = pass ? (float)((i * 5) % 17) : 0.0f; vu[i] = old[i]; }
		peakKernel(vu, &in[0][0], count);
		for (int i = 0; i < SRC; i++) {
			float peak = old[i];
			if (i < count) for (int s = 0; s < 8; s++) { float x = in[i][s] < 0 ? -in[i][s] : in[i][s]; if (x > peak) peak = x; }
			if (i != count && vu[i] != peak) errors++;
		}
	}
	printf("peaks errors=%d %s\n", errors, errors ? "FAILED" : "ok");
	return errors;
}

static int check(const char* name, int count, bool pointers) {
	int errors = 0;
	for (int o = 0; o < OUT; o++) for (int s = 0; s < 8; s++) {
		float ref = 0;
		if (active[o]) for (int i = 0; i < count; i++)
			ref += gain[o * count + i] * (pointers ? ptr[o * count + i][s] : in[i][s]);
		float d = out[o][s] - ref;
		if (d < 0) d = -d;
		if (d > 1e-3f) errors++;
	}
	for (int s = 0; s < 8; s++) if (out[OUT][s] != 77.0f) errors++; /* guard row */
	printf("%s count=%d errors=%d %s\n", name, count, errors, errors ? "FAILED" : "ok");
	return errors;
}

int main(void) {
	int errors = 0;
	for (int i = 0; i <= SRC; i++) for (int s = 0; s < 8; s++) in[i][s] = (float)((i * 37 + s * 11) % 23) * (float)(1 + (i * 7) % 5) - 9.5f;
	for (int i = 0; i < OUT * SRC + 2; i++) { gain[i] = 0.1f * (float)((i * 7) % 13) - 0.4f; ptr[i] = in[(i * 5) % SRC]; }
	for (int s = 0; s < 8; s++) out[OUT][s] = 77.0f;
	for (int count = 2; count <= SRC; count += 2) {
		mixMatrixBusProcess(OUT, out, count, ptr, gain, active);
		errors += check("bus ", count, true);
		mixMatrixMainProcess(out, in, gain, active, OUT, count);
		errors += check("main", count, false);
	}
	errors += checkPeaks();
	printf("errors total %d\n", errors);
	return errors;
}
