#ifndef BUILTINS_OPEN_H
#define BUILTINS_OPEN_H
#include <sharc.h>
#define section(name) __attribute__((section(name)))
#define NOP() __builtin_nop()
#endif
