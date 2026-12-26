/* compares the assembler kernel of dynamics.c with the C version */
#include "dsp1.h"
void openx32Init(void) {}
volatile uint32_t cyclemap[CYCLEMAP_SIZE];

/* second copy of the module that uses the C code */
#define DYNAMICS_USE_C
#define dynamicsInit refInit
#define dynamicsSet refSet
#define dynamicsSetLink refSetLink
#define dynamicsProcess refProcess
#include "../../../src/mixer/dynamics.c"
#undef dynamicsInit
#undef dynamicsSet
#undef dynamicsSetLink
#undef dynamicsProcess
void dynamicsInit(sDynamicsPair pairs[], bool enabled[], int channelCount);
void dynamicsSet(sDynamicsPair pairs[], bool enabled[], int channel, bool enable, const sDynamicsSettings* settings);
void dynamicsSetLink(sDynamicsPair pairs[], int channel, bool linked);
void dynamicsProcess(float input[][N], float output[][N], const float* const keys[], sDynamicsPair pairs[], const bool enabled[], int pairCount);

#define CH 8
static sDynamicsPair pa[CH / 2], pb[CH / 2];
static bool ea[CH], eb[CH];
static float in[CH + 1][N], a[CH + 1][N], b[CH + 1][N], key[N];
static const float* keys[CH];

static float absf(float x) { return x < 0 ? -x : x; }

int main(void) {
	int bad = 0;
	float minGain = 1.0f, maxGain = 0.0f, linkDiff = 0.0f;
	dynamicsInit(pa, ea, CH);
	refInit(pb, eb, CH);
	for (int c = 0; c < CH; c++) {
		sDynamicsSettings s = {-20.0f, 1.0f, 0.75f, 0.0f, -100.0f, 1.5f, 0.0f, 0.2f, 0.05f, 4.0f, true};
		if (c == 1) {
			s.kneeDb = 10.0f;
			s.dry = 0.4f;
			s.wet = 0.6f;
		}                                        /* knee and mix */
		if (c == 2) {
			s.direction = -1.0f;
			s.slope = 2.0f;
			s.limitDb = -30.0f;
			s.attackOnClose = false;
		}       /* expander 1:3 */
		if (c == 3) {
			s.direction = -1.0f;
			s.slope = 100.0f;
			s.limitDb = -60.0f;
			s.attackOnClose = false;
		}     /* gate */
		if (c == 5) {
			s.slope = 100.0f;
			s.limitDb = -12.0f;
		}                                                  /* ducker */
		bool on = (c != 4) && (c < 6 || c == 7 || c == 6);
		dynamicsSet(pa, ea, c, on, &s);
		refSet(pb, eb, c, on, &s);
	}
	dynamicsSetLink(pa, 6, true);
	refSetLink(pb, 6, true);
	for (int block = 0; block < 60; block++) {
		static const float level[6] = {2.0e9f, 1.0e8f, 3.0e8f, 1.0e5f, 0.0f, 1.0e9f};
		float amp = level[(block / 10) % 6];
		int withKeys = block >= 30, inPlace = block & 1;
		for (int s = 0; s < N; s++) {
			key[s] = (s & 1) ? -1.0e7f : 3.0e8f;
			for (int c = 0; c < CH; c++) in[c][s] = a[c][s] = b[c][s] = amp * 0.1f * (float)(((s * 5 + c * 3 + block) % 19) - 9) * (c == 7 ? 0.1f : 1.0f);
		}
		for (int s = 0; s < N; s++) a[CH][s] = b[CH][s] = 5.0f;
		for (int c = 0; c < CH; c++) keys[c] = (c == 5) ? key : in[c];
		dynamicsProcess(inPlace ? a : in, a, withKeys ? keys : NULL, pa, ea, CH / 2);
		refProcess(inPlace ? b : in, b, withKeys ? keys : NULL, pb, eb, CH / 2);
		for (int c = 0; c <= CH; c++)
			for (int s = 0; s < N; s++) {
				if (absf(a[c][s] - b[c][s]) > 2.0e-6f * absf(b[c][s]) + 1.0f) {
					if (bad++ < 6) printf("block %d ch %d sample %d: %f (%f)\n", block, c, s, a[c][s], b[c][s]);
				}
				if (c == 4 && a[c][s] != in[c][s]) bad++;    /* disabled channel is bit-exact */
				if (c == CH && a[c][s] != 5.0f) bad++;       /* nothing written behind the last row */
			}
		for (int i = 0; i < CH / 2; i++)
			for (int v = 0; v < DYN_VALUES; v++)
				for (int s = 0; s < 2; s++)
					if (absf(pa[i].value[v][s] - pb[i].value[v][s]) > 1.0e-5f * absf(pb[i].value[v][s]) + 1.0e-6f) {
						if (bad++ < 12) printf("block %d ch %d value %d: %f (%f)\n", block, 2 * i + s, v, pa[i].value[v][s], pb[i].value[v][s]);
					}
		float g = dynamicsGetGain(pa, 0);
		if (g < minGain) minGain = g;
		if (g > maxGain) maxGain = g;
		g = absf(dynamicsGetGain(pa, 6) - dynamicsGetGain(pa, 7));
		if (g > linkDiff) linkDiff = g;
	}
	if (linkDiff != 0.0f) bad++;
	if (minGain > 0.3f || maxGain < 0.9f) bad++;   /* the compressor really worked */
	printf("dynamics: errors=%d %s (gain %f ... %f, link difference %f)\n", bad, bad ? "FAILED" : "ok", minGain, maxGain, linkDiff);
	return bad;
}
