// SPDX-License-Identifier: MIT
#pragma once
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
#define RAND_MAX 2147483647
int rand(void);
void srand(unsigned int);
#define heap_space_unused __sharc_heap_space_unused
int __sharc_heap_space_unused(int);
void *malloc(size_t);
void free(void *);
void *calloc(size_t, size_t);
void abort();
#ifdef __cplusplus
}
#endif
