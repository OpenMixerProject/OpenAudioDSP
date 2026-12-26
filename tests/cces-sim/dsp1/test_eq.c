/* compares the assembler kernel of eq.c with biquad_trans() of the ADI library */
#include "dsp1.h"
#include "openaudiodsp/eq.h"
#include <cycle_count.h>
void openx32Init(void) {}
volatile uint32_t cyclemap[CYCLEMAP_SIZE];
#define CH 3
static bool on[CH] = {true, false, true};
static float a[CH + 1][SAMPLES_IN_BUFFER], b[CH + 1][SAMPLES_IN_BUFFER];
static float sa[CH * 12 + 4], sb[CH * 12 + 4];
static float pm coeffs[CH * 30];

int main(void) {
	static const int bandTab[3] = {2, 4, 6};
	int errors = 0;
	cycle_t t, ta = 0, tb = 0;
	for (int k = 0; k < 3; k++) {
		int bands = bandTab[k];
		for (int c = 0; c < CH; c++)
			for (int p = 0; p < bands / 2; p++)
				for (int s = 0; s < 2; s++) {
					float pm* q = &coeffs[c * 5 * bands + p * 10 + s];
					int n = c * 3 + p * 2 + s; /* stable poles: radius < 1 */
					q[0] = 1.0f + 0.03f * n;
					q[2] = -1.2f + 0.1f * n;
					q[4] = 0.5f - 0.04f * n;
					q[6] = 1.5f - 0.1f * n;
					q[8] = -0.8f + 0.03f * n;
				}
		memset(sa, 0, sizeof(sa));
		memset(sb, 0, sizeof(sb));
		int bad = 0;
		for (int block = 0; block < 40; block++) {
			for (int c = 0; c <= CH; c++)
				for (int s = 0; s < SAMPLES_IN_BUFFER; s++)
					a[c][s] = b[c][s] = (block < 20) ? (float)((block * 31 + c * 7 + s * 13) % 29) - 14.0f : 0.0f;
			START_CYCLE_COUNT(t);
			eqProcessBatch(a, on, coeffs, sa, CH, bands);
			STOP_CYCLE_COUNT(ta, t);
			START_CYCLE_COUNT(t);
			for (int c = 0; c < CH; c++)
				if (on[c]) biquad_trans(b[c], &coeffs[c * 5 * bands], &sb[c * 2 * bands], SAMPLES_IN_BUFFER, bands);
			STOP_CYCLE_COUNT(tb, t);
			for (int c = 0; c <= CH; c++)
				for (int s = 0; s < SAMPLES_IN_BUFFER; s++)
					if (fabsf(a[c][s] - b[c][s]) > 1e-4f) bad++;
			for (int i = 0; i < CH * 12 + 4; i++)
				if (fabsf(sa[i] - sb[i]) > 1e-4f) bad++;
		}
		printf("bands=%d errors=%d %s cycles per channel %d (library %d)\n", bands, bad, bad ? "FAILED" : "ok", (int)ta / 2, (int)tb / 2);
		errors += bad;
	}
	return errors;
}
