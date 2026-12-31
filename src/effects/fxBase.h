#ifndef __FXBASE_H_
#define __FXBASE_H_

#include "dsp2.h"

enum fxType {
    FX_NONE,
	FX_REVERB,
	FX_CHORUS,
	FX_TRANSIENTSHAPER,
	FX_OVERDRIVE,
	FX_DELAY,
	FX_MULTIBANDCOMPRESSOR,
	FX_DEQ,
	FX_DEFEEDBACK,
	FX_UPMIXER,
	FX_GUITARAMP,
	FX_ROOMCAL,
	FX_TRUEEQ,
	FX_ROOM,

	FX_DEMO
};

class fx {
	public:
		fx(int fxSlot, float* bufIn[], float* bufOut[], int channelMode); // constructor
		void setSampleRate(float sampleRate);
		static void beginBlock(fx* const slots[]);
		virtual void process() = 0;
		virtual void rxData(float data[], int len) = 0;
		virtual fxType getType() = 0;
		virtual ~fx(); // destructor

		// Allocation without C++ exceptions: "new" returns NULL if the heap is full (the slot stays empty).
		// The operator of the library would stop the DSP and needs much more program-memory.
		static void* operator new(size_t size) throw() { return malloc(size); }
		static void operator delete(void* ptr) { free(ptr); }
	protected:
		static int clearWords;
		bool _startup;
		int _fxSlot;
		int _channelMode;
		int _memoryAddress;
		float _sampleRate;
        float* __restrict _bufIn[2];
        float* __restrict _bufOut[2];
		//void clearMemory();
};

#endif /* FXBASE_H_ */
