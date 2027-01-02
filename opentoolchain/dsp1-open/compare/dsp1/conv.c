/* How the FLOAT instruction rounds: one asm statement, no compiler involved. */
#include "dsp1.h"
volatile uint32_t cyclemap[CYCLEMAP_SIZE];
void openx32Init(void) {}
static volatile int in[4] = {0x01000001, 0x01000003, 0x7fffffff, 0x0fffffff};
int main(void) {
	for (int i = 0; i < 4; i++) {
		int n = in[i];
		union {
			float f;
			unsigned int u;
		} a, b, c;
		unsigned int m, d;
		a.f = (float)n;
		asm volatile("R1 = %1; F0 = FLOAT R1; %0 = R0;" : "=d"(b.u) : "d"(n) : "r0", "r1");
		asm volatile("R1 = %1; R2 = 0; F0 = FLOAT R1 BY R2; %0 = R0;" : "=d"(c.u) : "d"(n) : "r0", "r1", "r2");
		asm volatile("R1 = %1; F0 = FLOAT R1; F0 = RND F0; %0 = R0;" : "=d"(d) : "d"(n) : "r0", "r1");
		asm volatile("%0 = MODE1;" : "=d"(m));
		printf("%08x C %08x FLOAT %08x FLOAT-BY %08x FLOAT+RND %08x MODE1 %08x\n", n, a.u, b.u, c.u, d, m);
	}
	return 0;
}
