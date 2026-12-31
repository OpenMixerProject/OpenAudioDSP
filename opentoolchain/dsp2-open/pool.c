/* SPDX-License-Identifier: GPL-3.0-only */
/* DSP2 changes effects on the main thread. The rack releases the previous
 * effect before allocating its replacement. Only DeFeedback needs a large slot. */
#include "pool_sizes.h"

static union {
    __f40 alignment;
    unsigned words[8][SMALL_WORDS];
} small;
static union {
    __f40 alignment;
    unsigned words[LARGE_WORDS];
} large;
static unsigned used;

void *malloc(unsigned words)
{
    if (words == LARGE_WORDS && !(used & 256u)) {
        used |= 256u;
        return large.words;
    }
    if (words && words <= SMALL_WORDS) {
        for (unsigned i = 0; i < 8; ++i) {
            if (!(used & (1u << i))) {
                used |= 1u << i;
                return small.words[i];
            }
        }
    }
    return 0;
}

void free(void *p)
{
    if (p == large.words) {
        used &= ~256u;
        return;
    }
    for (unsigned i = 0; i < 8; ++i) {
        if (p == small.words[i]) {
            used &= ~(1u << i);
            return;
        }
    }
}

int __sharc_heap_space_unused(int index)
{
    if (index != 0) return -1;
    int words = (used & 256u) ? 0 : LARGE_WORDS;
    for (unsigned i = 0; i < 8; ++i)
        if (!(used & (1u << i))) words += SMALL_WORDS;
    return words;
}
