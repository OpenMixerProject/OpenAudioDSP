#ifndef FILTER_OPEN_H
#define FILTER_OPEN_H
#include <sharc.h>
/* Cascaded transposed direct form II sections; the coefficient layout is the one described in
 * OpenAudioDSP src/mixer/audio.c (pairs interleaved, an odd last section on its own). */
static void biquad_trans(float io[], const float __pm c[], float st[], int n, int sections)
{
    for (int k = 0; k < sections; k++) {
        int single = (sections & 1) && k == sections - 1;
        const float __pm *q = c + (single ? 5 * k : 10 * (k / 2) + (k & 1));
        int d = single ? 1 : 2;
        float a0 = q[0], a1 = q[d], a2 = q[2 * d], b1 = q[3 * d], b2 = q[4 * d];
        float w1 = st[2 * k], w2 = st[2 * k + 1];
        for (int i = 0; i < n; i++) {
            float x = io[i], y = a0 * x + w1;
            w1 = a1 * x + b1 * y + w2;
            w2 = a2 * x + b2 * y;
            io[i] = y;
        }
        st[2 * k] = w1;
        st[2 * k + 1] = w2;
    }
}
#endif
