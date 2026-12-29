#ifndef CYCLE_COUNT_OPEN_H
#define CYCLE_COUNT_OPEN_H
/* EMUCLK counts core clock cycles and is readable in user space (PGR "Emulation Cycle Counting"). */
typedef unsigned int cycle_t;
static inline cycle_t open_emuclk(void)
{
    cycle_t c;
    asm volatile("%0 = EMUCLK;" : "=r"(c));
    return c;
}
#define START_CYCLE_COUNT(s) ((s) = open_emuclk())
#define STOP_CYCLE_COUNT(d, s) ((d) = open_emuclk() - (s))
#endif
