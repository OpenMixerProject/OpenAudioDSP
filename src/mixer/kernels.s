/* SPDX-License-Identifier: GPL-3.0-only
 * Assembler kernels of the mixing engine for the ADSP-213xx and blocks of 8 samples.
 * Copyright 2025-2026 OpenMixerProject
 *
 * They are separate functions and not inline assembler, because the compiler (IPA) cannot see
 * which memory is written by inline assembler. The C files contain the same algorithms in C.
 *
 * C interface (CCES C/C++ Compiler Manual, "C/C++ run-time model"):
 *   parameters in r4, r8, r12, then on the stack dm(1,i6) ...
 *   free registers: r0, r1, r2, r4, r8, r12, all s-registers, i4, i12, i13, m4, m12
 *   all other registers are saved, m5/m13 = 0, m6/m14 = 1, m7/m15 = -1 are constant
 *
 * MODE1 0x200000 (PEYEN) switches SIMD on: every instruction is executed in PEx (r/f registers)
 * and PEy (s registers), memory accesses transfer two words. A change becomes active after one more
 * instruction. MMASK clears these bits during interrupts, so the interrupts stay enabled.
 * All memory accesses go to the internal memory: SIMD does not work with the external SDRAM.
 */

.message/suppress 2547;     // anomaly 09000022 only affects accesses to the external memory

.section/pm seg_pmco;

// void dynamicsKernel(const int* arguments)
//   arguments: input, output, keys, pairs, enabled, pairCount (see dynamics.c)
//
// PEx calculates the even channel and PEy the odd channel of a pair, except in the detector and
// in the gain stage: there one channel after the other is calculated with two samples at once.
// "a <-> s" exchanges a register of PEx with one of PEy to change between both arrangements:
//   f8 = {A0,A1}, f9 = {B0,B1}   -> r9<->s8 ->   f8 = {A0,B0}, f9 = {A1,B1}
//
// All decisions are made with conditional instructions, which every processing element executes
// depending on its own flags. So there are no jumps and the run time is always the same.
//
//   i3 = input   i5 = output   i1 = key pointers   i2 = values of the pair   i0 = enable flags
//   i4, i9 = signals of both detectors   r14 = 0: no key signals   f15 = 1.0
.global _dynamicsKernel;
_dynamicsKernel:
	modify(i7,-19);
	dm(-2,i6)=r3;
	dm(-3,i6)=r5;
	dm(-4,i6)=r6;
	dm(-5,i6)=r7;
	dm(-6,i6)=r9;
	dm(-7,i6)=r10;
	dm(-8,i6)=r11;
	dm(-9,i6)=r13;
	dm(-10,i6)=r14;
	dm(-11,i6)=r15;
	r2=i0;
	dm(-12,i6)=r2;
	r2=i1;
	dm(-13,i6)=r2;
	r2=i2;
	dm(-14,i6)=r2;
	r2=i3;
	dm(-15,i6)=r2;
	r2=i5;
	dm(-16,i6)=r2;
	r2=i9;
	dm(-17,i6)=r2;
	r2=m0;
	dm(-18,i6)=r2;
	r2=m2;
	dm(-19,i6)=r2;

	i4=r4;
	i3=dm(0,i4);
	i5=dm(1,i4);
	r14=dm(2,i4);
	i2=dm(3,i4);
	i0=dm(4,i4);
	r1=dm(5,i4);
	i1=r14;
	r2=2; m4=r2; m12=r2;
	r2=16; m0=r2;
	r2=30; m2=r2;                                          // 2 * DYN_VALUES
	r15=0x3F800000;
	s15=r15;

	lcntr=r1, do (pc,.dynPairsEnd) until lce;
	r0=dm(i0,m6);
	r1=dm(i0,m6);
	r0=r0 or r1, r1=i3;
	if ne jump (pc,.dynEnabled);

	// both channels are switched off: copy the signal
	modify(i2,m2);
	modify(i1,m4);
	r0=i5;
	comp(r0,r1);
	if ne jump (pc,.dynCopy);
	modify(i3,m0);
	modify(i5,m0);
	jump (pc,.dynNext);
.dynCopy:
	bit set mode1 0x200000; nop;
	f0=dm(i3,m4);
	lcntr=7, do (pc,.dynCopyEnd) until lce;
	dm(i5,m4)=f0;
.dynCopyEnd:
	f0=dm(i3,m4);
	dm(i5,m4)=f0;
	bit clr mode1 0x200000; nop;
	jump (pc,.dynNext);

.dynEnabled:
	r2=8;
	r2=r1+r2;
	r14=pass r14;
	if eq jump (pc,.dynNoKey);
	r1=dm(i1,m6);
	r2=dm(i1,m6);
.dynNoKey:
	i4=r1;
	i9=r2;
	bit set mode1 0x200000; nop;

	// detector: sum of the squared samples of both channels
	f4=dm(i4,m4);
	f5=pm(i9,m12);
	f8=f4*f4, f4=dm(i4,m4);
	f9=f5*f5, f5=pm(i9,m12);
	f12=f4*f4, f4=dm(i4,m4);
	f8=f8+f12;
	f12=f5*f5, f5=pm(i9,m12);
	f9=f9+f12;
	f12=f4*f4, f4=dm(i4,m4);
	f8=f8+f12;
	f12=f5*f5, f5=pm(i9,m12);
	f9=f9+f12;
	f12=f4*f4;
	f8=f8+f12;
	f12=f5*f5;
	f9=f9+f12;
	r9<->s8;
	f8=f8+f9, f4=dm(i2,m4);                                // DYN_LINK
	s9=r8;                                                 // SIMD: also r9=s8 -> f9 = sum of the other channel
	f9=f9*f4, f1=dm(i2,m4);                                // DYN_LEVEL_FACTOR
	f8=max(f8,f9);

	// gain computer
	f8=float r8, f13=dm(i2,m4);                            // DYN_LEVEL_OFFSET
	f12=f8*f1, f2=dm(i2,m4);                               // DYN_KNEE_HALF
	f12=f12+f13, f3=dm(i2,m4);                             // DYN_KNEE_FACTOR
	r11=r11-r11, f6=dm(i2,m4);                             // DYN_SLOPE
	f12=max(f12,f11), f7=dm(i2,m4);                        // f12 = over + knee/2   DYN_LIMIT
	f13=f12*f12, f8=dm(i2,m4);                             // DYN_POLARITY
	f9=f12-f2;
	f13=f13*f3, f1=dm(i2,m4);                              // DYN_DECAY_RELEASE
	comp(f9,f2), f2=dm(i2,m4);                             // DYN_DECAY_ATTACK
	if lt f9=pass f13;                                     // inside of the knee
	f9=f9*f6, f3=dm(i2,m4);                                // DYN_HOLD_TICKS
	f9=max(f9,f7), f4=dm(i2,m4);                           // DYN_WET
	r9=trunc f9, f5=dm(i2,m4);                             // DYN_DRY
	r9=r9+r15, f6=dm(i2,m4);                               // f9 = target   DYN_ENVELOPE

	// attack, hold, release: f1 = 1 - coefficient
	f0=f6-f9, f7=dm(i2,m4);                                // f0 = envelope - target   DYN_HOLD_TIMER
	f7=pass f7;
	if gt f1=pass f15;                                     // hold: the envelope is not changed
	f7=f7-f15;
	f7=max(f7,f11);
	f10=f0*f8;
	f10=pass f10;
	if le r1=r2;                                           // attack (register moves do not change the flags)
	if le r7=r3;

	// gain of the first two samples and the factors for the next ones:
	//   gain = offset + ramp,  offset = dry + wet * target,  ramp = wet * (envelope - target) * decay^n
	f2=f1*f1, dm(-2,i2)=f7;                                // f2 = decay^2
	f12=f0*f4;
	f10=f12*f1;
	f11=f12*f2;
	f12=f4*f9;
	f12=f12+f5;                                            // f12 = offset
	f10=f10+f12;
	f11=f11+f12;
	f13=f12*f2;
	f12=f12-f13;                                           // f12 = offset * (1 - decay^2)
	f3=f2*f2;
	f3=f3*f3;
	f0=f0*f3;
	f0=f0+f9;                                              // envelope after 8 samples
	f6=pass f2, dm(-4,i2)=f0;
	f13=pass f12;
	r11<->s10;                                             // f10 = gains of the even, f11 = gains of the odd channel
	r6<->s2;                                               // f2, f6 = decay^2
	r13<->s12;                                             // f12, f13 = offset * (1 - decay^2)

	// gain stage: gain(n+2) = gain(n) * decay^2 + offset * (1 - decay^2)
	f3=pass f10, f4=dm(i3,m4);
	f8=pass f12;
	f5=pass f2;
	f12=f3*f5;
	f10=f3*f4, f3=f8+f12, f4=dm(i3,m4);
	f12=f3*f5, dm(i5,m4)=f10;
	f10=f3*f4, f3=f8+f12, f4=dm(i3,m4);
	f12=f3*f5, dm(i5,m4)=f10;
	f10=f3*f4, f3=f8+f12, f4=dm(i3,m4);
	dm(i5,m4)=f10;
	f10=f3*f4, f4=dm(i3,m4);                               // first samples of the odd channel
	f3=pass f11, dm(i5,m4)=f10;
	f8=pass f13;
	f5=pass f6;
	f12=f3*f5;
	f10=f3*f4, f3=f8+f12, f4=dm(i3,m4);
	f12=f3*f5, dm(i5,m4)=f10;
	f10=f3*f4, f3=f8+f12, f4=dm(i3,m4);
	f12=f3*f5, dm(i5,m4)=f10;
	f10=f3*f4, f3=f8+f12, f4=dm(i3,m4);
	dm(i5,m4)=f10;
	f10=f3*f4;
	dm(i5,m4)=f10;
	bit clr mode1 0x200000;
	nop;                                                   // distance to the end of the loop: otherwise an interrupt
	nop;                                                   // at this position ends the loop too early
.dynNext:
	nop;
	nop;
	nop;
.dynPairsEnd:
	nop;


	r3=dm(-2,i6);
	r5=dm(-3,i6);
	r6=dm(-4,i6);
	r7=dm(-5,i6);
	r9=dm(-6,i6);
	r10=dm(-7,i6);
	r11=dm(-8,i6);
	r13=dm(-9,i6);
	r14=dm(-10,i6);
	r15=dm(-11,i6);
	i0=dm(-12,i6);
	i1=dm(-13,i6);
	i2=dm(-14,i6);
	i3=dm(-15,i6);
	i5=dm(-16,i6);
	i9=dm(-17,i6);
	m0=dm(-18,i6);
	m2=dm(-19,i6);
	i12=dm(m7,i6);
	jump (m14,i12) (db);
	rframe;
	nop;
._dynamicsKernel.end:
	.type _dynamicsKernel,STT_FUNC;

// void biquadKernel(const int* arguments)
//   arguments: see eqProcessBatch() in eq.c
//
// Filters all enabled channels in place with "pairs" x 2 biquads (transposed direct form II):
//
//   y = b0*x + d1        d1 = b1*x + a1*y + d2        d2 = b2*x + a2*y
//
// Like biquad_trans() both biquads of a pair run at the same time: section A in PEx with
// sample n and section B in PEy with the output of section A for sample n-1.
// biquad_trans() saves its registers and checks its parameters for every channel. Here
// the channel loop is part of the kernel, so this is done only once per block.
//
//   coefficients (PM): b0A b0B b1A b1B b2A b2B a1A a1B a2A a2B   (next pair, next channel ...)
//   states (DM):       d1A d1B d2A d2B
//
//   i4 = read samples   i5 = write samples   i3 = first sample of the channel
//   i2 = states         i8 = coefficients    i1 = enable flags
//   f0,f1,f2 = b0,b1,b2   f4,f5 = a1,a2   f6 = x   f3 = y   f12 = d1   f9 = d2
//
// A change of MODE1 becomes active after one more instruction. An interrupt between both instructions
// makes the change active earlier. So this instruction must have the same result in SISD and SIMD.
.global _biquadKernel;
_biquadKernel:
	modify(i7,-19);
	dm(-2,i6)=r3;
	dm(-3,i6)=r5;
	dm(-4,i6)=r6;
	dm(-5,i6)=r7;
	dm(-6,i6)=r9;
	dm(-7,i6)=r10;
	dm(-8,i6)=r11;
	dm(-9,i6)=r13;
	dm(-10,i6)=r14;
	r2=i1;
	dm(-11,i6)=r2;
	r2=i2;
	dm(-12,i6)=r2;
	r2=i3;
	dm(-13,i6)=r2;
	r2=i5;
	dm(-14,i6)=r2;
	r2=i8;
	dm(-15,i6)=r2;
	r2=m0;
	dm(-16,i6)=r2;
	r2=m1;
	dm(-17,i6)=r2;
	r2=m2;
	dm(-18,i6)=r2;
	r2=m8;
	dm(-19,i6)=r2;

	i4=r4;
	i3=dm(0,i4);                                           // samples
	i1=dm(1,i4);                                           // enable flags
	i8=dm(2,i4);                                           // coefficients
	i2=dm(3,i4);                                           // states
	m0=dm(4,i4);                                           // 4 * pairs   (states per channel)
	m8=dm(5,i4);                                           // 10 * pairs  (coefficients per channel)
	m2=dm(6,i4);                                           // samples per block
	m1=dm(7,i4);                                           // samples per block - 1
	r7=dm(8,i4);                                           // pairs
	r1=dm(9,i4);                                           // channels
	r2=2; m4=r2; m12=r2;

	lcntr=r1, do (pc,.eqChannelsEnd) until lce;
	r1=dm(i1,m6);
	r1=pass r1;
	if ne jump (pc,.eqEnabled);
	modify(i8,m8);                                         // channel is switched off
	modify(i2,m0);
	jump (pc,.eqNextChannel);

.eqEnabled:
	bit set mode1 0x200000;
	i4=i3;
	i5=i3;
	lcntr=r7, do (pc,.eqPairsEnd) until lce;

	// load the coefficients and states of both sections
	f12=dm(i2,m4), f0=pm(i8,m12);
	f9=dm(i2,m4), f1=pm(i8,m12);
	f6=dm(i4,m6), f2=pm(i8,m12);                           // x(0)
	f4=pm(i8,m12);
	f8=f0*f6, f5=pm(i8,m12);
	bit clr mode1 0x200000;

	// sample 0: only section A
	f13=f1*f6, f3=f8+f12;                                  // SISD or SIMD: s13 and s3 are not used
	f14=f2*f6, f6=dm(i4,m6);                               // x(1)
	f10=f3*f4, f12=f9+f13;
	f11=f3*f5, f12=f10+f12, f3<->s6;                       // y of section A = x of section B
	f9=f11+f14;
	bit set mode1 0x200000;
	nop;
	f8=f0*f6;

	// samples 1 ... N-1 in section A, samples 0 ... N-2 in section B
	lcntr=m1, do (pc,.eqSamplesEnd) until lce;
	f13=f1*f6, f3=f8+f12;
	f14=f2*f6, f6=dm(i4,m6);
	f10=f3*f4, f12=f9+f13, dm(i5,m6)=s3;                   // also writes f3 to the next sample (overwritten later)
	f11=f3*f5, f12=f10+f12, f3<->s6;
.eqSamplesEnd:
	f8=f0*f6, f9=f11+f14;

	// section A is ready: save its states, then calculate sample N-1 of section B
	f13=f1*f6, f3=f8+f12, dm(-4,i2)=f12;
	f14=f2*f6, dm(-2,i2)=f9;
	f10=f3*f4, f12=f9+f13;
	f11=f3*f5, f12=f10+f12;
	f9=f11+f14;
	bit clr mode1 0x200000;
	nop;
	dm(i5,m6)=s3;
	dm(-3,i2)=s12;
	dm(-1,i2)=s9;
	bit set mode1 0x200000;
	i4=i3;                                                 // same result in SISD and SIMD
.eqPairsEnd:
	i5=i3;

	bit clr mode1 0x200000;
	nop;
.eqNextChannel:
	modify(i3,m2);
	nop;
	nop;
.eqChannelsEnd:
	nop;


	r3=dm(-2,i6);
	r5=dm(-3,i6);
	r6=dm(-4,i6);
	r7=dm(-5,i6);
	r9=dm(-6,i6);
	r10=dm(-7,i6);
	r11=dm(-8,i6);
	r13=dm(-9,i6);
	r14=dm(-10,i6);
	i1=dm(-11,i6);
	i2=dm(-12,i6);
	i3=dm(-13,i6);
	i5=dm(-14,i6);
	i8=dm(-15,i6);
	m0=dm(-16,i6);
	m1=dm(-17,i6);
	m2=dm(-18,i6);
	m8=dm(-19,i6);
	i12=dm(m7,i6);
	jump (m14,i12) (db);
	rframe;
	nop;
._biquadKernel.end:
	.type _biquadKernel,STT_FUNC;

// Both kernels calculate out[0..7] = sum of gain[i] * source_i[0..7] for an even number of sources.
//
// SIMD: PEx calculates the even samples, PEy the odd samples, so there are four sample pairs.
// The four sums stay in f8..f11 / s8..s11 during the whole loop and are written only once at the end.
// "Broadcast" (BDCST9) loads the gain into both processing elements with one access via i9.
// Within one cycle the SHARC multiplies (M), accumulates (A) and loads (L):
//
//   cycle   sum         product     sample pair    gain
//   1       A(i-1, 2)   M(i-1, 3)   L(i, 0)        gain i
//   2       A(i-1, 3)   M(i, 0)     L(i, 1)
//   3       A(i, 0)     M(i, 1)     L(i, 2)
//   4       A(i, 1)     M(i, 2)     L(i, 3)
//
// The C compiler needs 16 cycles per source, as it loads and stores the sums again and again.
// The source pointers are read via i8: DAG1 cannot load and modify index registers in one cycle.
// MMASK clears PEYEN and BDCST9 during an interrupt, so interrupts stay enabled.

// void sumRowsKernel(float* out, const float* rows, const float pm* gain, int pairsOfSources)
// sources are consecutive rows in memory: 4 cycles per source
.global _sumRowsKernel;
_sumRowsKernel:
	modify(i7,-8);
	dm(-2,i6)=r9;
	dm(-3,i6)=r10;
	dm(-4,i6)=r11;
	dm(-5,i6)=r13;
	dm(-6,i6)=r15;
	r2=i9;
	dm(-7,i6)=r2;
	r2=i5;
	dm(-8,i6)=r2;

	i4=r8;
	i9=r12;
	r1=dm(1,i6);
	i5=r4;
	r2=2;
	m4=r2;
	bit set mode1 0x600000; nop;                           // SIMD + broadcast for i9 (active after one cycle)
	r8=r8-r8;
	r9=r9-r9;
	r10=r10-r10;
	r11=r11-r11;
	r12=r12-r12, f0=pm(i9,m14);
	f4=dm(i4,m4);
	r15=r15-r15;
	r12=r12-r12;
	r13=r13-r13;
	// enter the loop as if a source with the gain 0 had been calculated before
	f12=f0*f4, f4=dm(i4,m4);                               // M(0,0)  L(0,1)
	lcntr=r1, do (pc,.sumRowsEnd) until lce;
	f12=f0*f4, f8=f8+f12, f4=dm(i4,m4);                    // A(i,0) M(i,1) L(i,2)
	f12=f0*f4, f9=f9+f12, f4=dm(i4,m4);                    // A(i,1) M(i,2) L(i,3)
	f12=f0*f4, f10=f10+f12, f4=dm(i4,m4), f0=pm(i9,m14);   // A(i,2) M(i,3) L(i+1,0)
	f12=f0*f4, f11=f11+f12, f4=dm(i4,m4);                  // A(i,3) M(i+1,0) L(i+1,1)
	f12=f0*f4, f8=f8+f12, f4=dm(i4,m4);
	f12=f0*f4, f9=f9+f12, f4=dm(i4,m4);
	f12=f0*f4, f10=f10+f12, f4=dm(i4,m4), f0=pm(i9,m14);
.sumRowsEnd:
	f12=f0*f4, f11=f11+f12, f4=dm(i4,m4);
	i4=i5;
	dm(i4,m4)=f8;
	dm(i4,m4)=f9;
	dm(i4,m4)=f10;
	dm(i4,m4)=f11;
	bit clr mode1 0x600000;
	nop; nop;


	r9=dm(-2,i6);
	r10=dm(-3,i6);
	r11=dm(-4,i6);
	r13=dm(-5,i6);
	r15=dm(-6,i6);
	i9=dm(-7,i6);
	i5=dm(-8,i6);
	i12=dm(m7,i6);
	jump (m14,i12) (db);
	rframe;
	nop;
._sumRowsKernel.end:
	.type _sumRowsKernel,STT_FUNC;

// void sumPointersKernel(float* out, const float* const* pointers, const float pm* gain, int pairsOfSources)
// every source has its own pointer: 5 cycles per source
.global _sumPointersKernel;
_sumPointersKernel:
	modify(i7,-8);
	dm(-2,i6)=r9;
	dm(-3,i6)=r10;
	dm(-4,i6)=r11;
	r2=i2;
	dm(-5,i6)=r2;
	r2=i8;
	dm(-6,i6)=r2;
	r2=i9;
	dm(-7,i6)=r2;
	r2=i5;
	dm(-8,i6)=r2;

	i8=r8;
	i9=r12;
	r1=dm(1,i6);
	i5=r4;
	r2=2;
	m4=r2;
	i4=pm(i8,m14);                                         // pointer of source 0
	i2=pm(i8,m14);                                         // pointer of source 1
	bit set mode1 0x600000; nop;
	r8=r8-r8;
	r9=r9-r9;
	r10=r10-r10;
	r11=r11-r11;
	r12=r12-r12;
	f4=dm(i4,m4), f0=pm(i9,m14);                           // L(0,0)
	lcntr=r1, do (pc,.sumPointersEnd) until lce;
	// source i (pointer i4). The pointer of source i+1 is already in i2.
	f12=f0*f4, f4=dm(i4,m4);                               // M(i,0)  L(i,1)
	f12=f0*f4, f8=f8+f12, f4=dm(i4,m4);                    // A(i,0)  M(i,1)  L(i,2)
	f12=f0*f4, f9=f9+f12, f4=dm(i4,m4);                    // A(i,1)  M(i,2)  L(i,3)
	f12=f0*f4, f10=f10+f12, i4=pm(i8,m14);                 // A(i,2)  M(i,3)  pointer of i+2
	f11=f11+f12, f4=dm(i2,m4), f0=pm(i9,m14);              // A(i,3)  L(i+1,0)
	// source i+1 (pointer i2)
	f12=f0*f4, f4=dm(i2,m4);
	f12=f0*f4, f8=f8+f12, f4=dm(i2,m4);
	f12=f0*f4, f9=f9+f12, f4=dm(i2,m4);
	f12=f0*f4, f10=f10+f12, i2=pm(i8,m14);
.sumPointersEnd:
	f11=f11+f12, f4=dm(i4,m4), f0=pm(i9,m14);
	i4=i5;
	dm(i4,m4)=f8;
	dm(i4,m4)=f9;
	dm(i4,m4)=f10;
	dm(i4,m4)=f11;
	bit clr mode1 0x600000;
	nop; nop;


	r9=dm(-2,i6);
	r10=dm(-3,i6);
	r11=dm(-4,i6);
	i2=dm(-5,i6);
	i8=dm(-6,i6);
	i9=dm(-7,i6);
	i5=dm(-8,i6);
	i12=dm(m7,i6);
	jump (m14,i12) (db);
	rframe;
	nop;
._sumPointersKernel.end:
	.type _sumPointersKernel,STT_FUNC;

// void peakKernel(float* vu, const float* rows, int count)
// Updates the peaks of "count" (at least 1) consecutive rows of audioBuffer: vu[i] = max(vu[i], |samples of row i|)
// ATTENTION: the word after the last peak (vu[count]) is overwritten.
// While the kernel is running, vu[] contains intermediate values: do not use it with a buffer that is read by a DMA.
//
// SIMD calculates four sample pairs per row, so both processing elements contain a part of the peak.
// Every SIMD store writes two words, so it destroys the old peak of the next row. Therefore this
// old peak is read before (s11) and moved to the next loop pass (f10).
.global _peakKernel;
_peakKernel:
	modify(i7,-5);
	dm(-2,i6)=r10;
	dm(-3,i6)=r11;
	r2=i5;
	dm(-4,i6)=r2;
	r2=m0;
	dm(-5,i6)=r2;

	i4=r8;
	i5=r4;
	r1=r12;
	r0=2; m4=r0;
	r0=0; m0=r0;
	f10=dm(m0,i5);
	bit set mode1 0x200000; nop;
	f4=dm(i4,m4);
	lcntr=r1, do (pc,.updatePeaksEnd) until lce;
	f8=abs f4, f4=dm(i4,m4);
	f12=abs f4, f4=dm(i4,m4);
	f8=max(f8,f12), f11=dm(m0,i5);                         // s11 = old peak of the next row
	f12=abs f4, f4=dm(i4,m4);
	f8=max(f8,f12);
	f12=abs f4, f4=dm(i4,m4);                              // first samples of the next row
	f8=max(f8,f12);
	s12=r8;                                                // exchange the results of PEx and PEy
	f8=max(f8,f12);
	f8=max(f8,f10);                                        // f10 = old peak (the result of PEy is not used)
	dm(i5,m6)=f8;
	nop;
.updatePeaksEnd:
	s10=r11;                                               // f10 = s11, s10 = f11
	bit clr mode1 0x200000;
	nop; nop;


	r10=dm(-2,i6);
	r11=dm(-3,i6);
	i5=dm(-4,i6);
	m0=dm(-5,i6);
	i12=dm(m7,i6);
	jump (m14,i12) (db);
	rframe;
	nop;
._peakKernel.end:
	.type _peakKernel,STT_FUNC;
