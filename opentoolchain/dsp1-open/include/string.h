#ifndef STRING_OPEN_H
#define STRING_OPEN_H
#include <stddef.h>
/* DM and PM pointers of 32-bit data are the same addresses, so the copies take either. */
static inline void open_memcpy(unsigned d, unsigned s, unsigned n)
{
    int *q = (int *)d;
    const int *p = (const int *)s;
    for (unsigned i = 0; i < n; i++)
        q[i] = p[i];
}
static inline void open_memset(unsigned d, int v, unsigned n)
{
    int *q = (int *)d;
    for (unsigned i = 0; i < n; i++)
        q[i] = v;
}
#define memcpy(d, s, n) open_memcpy((unsigned)(d), (unsigned)(s), (n))
#define memset(d, v, n) open_memset((unsigned)(d), (v), (n))
#endif
