import sys

d = sys.argv[1]


def rd(f):
    return open(d + f, encoding="latin1", newline="").read().replace("\r\n", "\n")


def wr(f, t):
    open(d + f, "w", encoding="latin1", newline="\n").write(t)


t = rd("/dsp1.c")
a = "	systemPllInit();\n	systemExternalMemoryInit();\n	systemSruInit();\n"
assert t.count(a) == 1
t = t.replace(
    a,
    "	systemPllInit();\n	systemSruInit();\n	unsigned int pllResult = systemPllCheck();\n	systemExternalMemoryInit();\n",
)
a = "	memset((uint32_t*)cyclemap, 0, sizeof(cyclemap));\n"
assert t.count(a) == 1
t = t.replace(
    a,
    a
    + "	cyclemap[26] = pllResult; // diagnosis: attempt, MHz after the first programming, MHz now; glitches are added\n",
)
a = "int main()\n"
assert t.count(a) == 1
t = t.replace(a, "extern unsigned int systemPllCheck(void);\n\n" + a)
wr("/dsp1.c", t)
t = rd("/system.c")
t += """
#include <cycle_count.h>
#define pDAI_IRPTL_H ((volatile unsigned int *)0x2488)

static void pllWait(int n) { for (int i = 0; i < n; i++) { asm("nop;"); } }

// waits for the next edge of the 48 kHz framesync (reading the register clears the latch)
static bool pllEdge(void) {
	for (int i = 0; i < 2000000; i++) { if (*pDAI_IRPTL_H & DAI_INT_28) return true; }
	return false;
}

// core clock in MHz: cycles in 48 frames = 1 ms; 0 = no framesync
static unsigned int pllMeasure(void) {
	(void)*pDAI_IRPTL_H;
	if (!pllEdge()) return 0;
	cycle_t start; START_CYCLE_COUNT(start);
	for (int i = 0; i < 48; i++) { if (!pllEdge()) return 0; }
	unsigned int cycles; STOP_CYCLE_COUNT(cycles, start);
	return (unsigned int)((float)cycles * 0.001f + 0.5f);
}

// HWR 16-14, second method: everything in one step, post divider after the bypass
static void pllOneStep(void) {
	const unsigned int all = INDIV | PLLM33 | PLLD1 | SDCKR2;
	*pPMCTL = all | PLLBP;
	pllWait(8192);
	*pPMCTL = all;
	pllWait(16);
	*pPMCTL = all | DIVEN;
	pllWait(16);
	*pPMCTL = all;
	pllWait(16);
}

// SPORTs and SDRAM are still off. Returns attempt * 1000000 + first MHz * 1000 + last MHz
unsigned int systemPllCheck(void) {
	*pDAI_IRPTL_PRI |= DAI_INT_28; // latch in DAI_IRPTL_H
	*pDAI_IRPTL_FE |= DAI_INT_28;
	unsigned int first = pllMeasure(), now = first, attempt = 0;
	while (now != 0 && (now < 255 || now > 273) && attempt < 9) {
		attempt++;
		if (attempt & 1) systemPllInit(); else pllOneStep();
		now = pllMeasure();
	}
	*pDAI_IRPTL_FE &= ~DAI_INT_28;
	(void)*pDAI_IRPTL_H;
	asm("BIT CLR IRPTL 0x800;"); // P0I: the first framesync shall start the SPORTs, not an old one
	return attempt * 1000000 + first * 1000 + now;
}
"""
wr("/system.c", t)
