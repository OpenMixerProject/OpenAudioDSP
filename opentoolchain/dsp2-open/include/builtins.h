/* Keep the C++ driver's floating-point built-ins. */
#include_next <builtins.h>
#define NOP() __builtin_nop()
