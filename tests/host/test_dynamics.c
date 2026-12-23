/* SPDX-License-Identifier: GPL-3.0-only */
#include "openaudiodsp/dynamics.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

#define N OPENAUDIODSP_DYNAMICS_BLOCK_SAMPLES

static float in[4][N], out[4][N];
static sDynamicsPair pairs[2];
static bool enabled[4];

static float level(float db) { return 2147483648.0f * powf(10.0f, db * 0.05f); }

/* gain in dB after the envelope has settled */
static float run(int channel, const float inputDb[4], const float* const keys[]) {
    for (int c = 0; c < 4; c++) {
        for (int s = 0; s < N; s++) in[c][s] = (s & 1) ? -level(inputDb[c]) : level(inputDb[c]);
    }
    for (int b = 0; b < 4000; b++) dynamicsProcess(in, out, keys, pairs, enabled, 2);
    return 20.0f * log10f(fabsf(out[channel][N - 1] / in[channel][N - 1]) + 1e-6f);
}

static void near(const char* name, float value, float expected) {
    printf("%-24s %8.3f dB, expected %8.3f dB\n", name, (double)value, (double)expected);
    /* level and gain use fast approximations of log2 and 2^x, together they are accurate to 0.8 dB */
    assert(fabsf(value - expected) < 0.8f);
}

int main(void) {
    setvbuf(stdout, NULL, _IONBF, 0);
    const float loud[4] = {-8.0f, -8.0f, -8.0f, -8.0f};
    const float quiet[4] = {-50.0f, -50.0f, -50.0f, -50.0f};
    const float mixed[4] = {-50.0f, -8.0f, -50.0f, -50.0f};

    /* thresholdDb, direction, slope, kneeDb, limitDb, wet, dry, attack, release, hold, attackOnClose */
    sDynamicsSettings comp = {-20.0f, 1.0f, 0.75f, 0.0f, -100.0f, 1.0f, 0.0f, 0.1f, 0.1f, 2.0f, true};
    sDynamicsSettings gate = {-40.0f, -1.0f, 100.0f, 0.0f, -60.0f, 1.0f, 0.0f, 0.1f, 0.1f, 2.0f, false};
    sDynamicsSettings expander = {-40.0f, -1.0f, 1.0f, 0.0f, -60.0f, 1.0f, 0.0f, 0.1f, 0.1f, 2.0f, false};
    sDynamicsSettings ducker = {-20.0f, 1.0f, 100.0f, 0.0f, -12.0f, 1.0f, 0.0f, 0.1f, 0.1f, 2.0f, true};

    dynamicsInit(pairs, enabled, 4);
    near("disabled", run(0, loud, NULL), 0.0f);

    dynamicsSet(pairs, enabled, 0, true, &comp);
    near("compressor 4:1", run(0, loud, NULL), -9.0f);
    near("neighbour unchanged", run(1, loud, NULL), 0.0f);
    near("compressor below", run(0, quiet, NULL), 0.0f);

    comp.wet = 0.5f; comp.dry = 0.5f;
    dynamicsSet(pairs, enabled, 0, true, &comp);
    near("parallel 50%", run(0, loud, NULL), 20.0f * log10f(0.5f + 0.5f * powf(10.0f, -9.0f / 20.0f)));

    comp.wet = 1.0f; comp.dry = 0.0f;
    dynamicsSet(pairs, enabled, 0, true, &comp);
    dynamicsSet(pairs, enabled, 1, true, &comp);
    near("without link", run(0, mixed, NULL), 0.0f);
    dynamicsSetLink(pairs, 0, true);
    near("with link", run(0, mixed, NULL), -9.0f);

    dynamicsSet(pairs, enabled, 2, true, &gate);
    near("gate open", run(2, loud, NULL), 0.0f);
    near("gate closed", run(2, quiet, NULL), -60.0f);
    dynamicsSet(pairs, enabled, 2, true, &expander);
    near("expander 2:1", run(2, quiet, NULL), -10.0f);

    float key[N];
    const float* keys[4] = {in[0], in[1], in[2], key};
    dynamicsSet(pairs, enabled, 3, true, &ducker);
    for (int s = 0; s < N; s++) key[s] = level(-8.0f);
    near("ducker, key loud", run(3, quiet, keys), -12.0f);
    for (int s = 0; s < N; s++) key[s] = level(-50.0f);
    near("ducker, key quiet", run(3, quiet, keys), 0.0f);

    puts("Dynamics tests passed");
    return 0;
}
