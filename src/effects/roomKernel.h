#ifndef __ROOMKERNEL_H_
#define __ROOMKERNEL_H_

// Signal-processing of fxRoom without any dependency on the DSP, so it can be tested on a PC (see tests/host/test_room.cpp).
//
// In L/R -> low-cut -> high-cut -> input-delay L/R (contains the predelay)
//               |
//               +-> early reflections: 4 paths (LL, RL, LR, RR) with 8 taps each -> low-pass -> early L/R
//               |
//               +-> 2 allpasses per side -> FDN with 8 lines and householder-matrix -> late L/R
//
// Out = dry * In + width(early * Early + late * Late)
//
// All delay-lines are in the external SDRAM. They are only accessed in blocks of 8 consecutive samples,
// the calculation uses internal buffers.

#define ROOM_BLOCK				8		// samples per block
#define ROOM_LINES				8		// lines of the FDN
#define ROOM_TAPS				32		// 4 paths with 8 early reflections
#define ROOM_SIZE_MIN			0.67f
#define ROOM_SIZE_MAX			1.67f
#define ROOM_PREDELAY_MAX		4800	// samples = 100ms
#define ROOM_DIFFUSION_MAX		0.7f
#define ROOM_GAIN_MAX			0.995f	// limit for the gains of the FDN. The highest useful value is 0.969 (size 0.67, 2.7s)
#define ROOM_FADE_BLOCKS		60		// 10ms fade-out and fade-in when delays are changed

// parameters, see fxRoom.h
#define ROOM_PARAMS				35
enum eRoomParam {
	ROOM_P_SIZE,
	ROOM_P_PREDELAY,
	ROOM_P_DIFFUSION,
	ROOM_P_DRY,
	ROOM_P_EARLY,
	ROOM_P_LATE,
	ROOM_P_WIDTH,
	ROOM_P_LOWCUT,
	ROOM_P_HIGHCUT,
	ROOM_P_SPLIT_LOW,
	ROOM_P_SPLIT_HIGH,
	ROOM_P_GAIN_LOW,							// 8 lines
	ROOM_P_GAIN_MID = ROOM_P_GAIN_LOW + ROOM_LINES,
	ROOM_P_GAIN_HIGH = ROOM_P_GAIN_MID + ROOM_LINES
};

// Ring-buffer in the SDRAM. The length is a multiple of 8, so written blocks never wrap.
// The first block is stored a second time behind the end, so blocks that are read do not wrap either.
typedef struct {
	float* memory;
	int length;
	int pos;		// start of the next written block
	int delay;		// only used for allpasses and FDN
} sRoomLine;

class roomKernel {
	public:
		int init(float* memory);	// returns the number of used words. The caller has to clear this memory before calling process()
		void setParameters(const float data[]);
		void process(const float* inL, const float* inR, float* outL, float* outR);
	private:
		void initLine(sRoomLine* line, int delayMax);
		void updateDelays();

		// arrays have an even length and are placed first: SIMD needs an even address
		float _target[ROOM_PARAMS + 1];		// index = parameter + 1, so the gains of the FDN start at an even index
		float _param[ROOM_PARAMS + 1];		// smoothed values
		float _buf[4 + ROOM_LINES][ROOM_BLOCK]; // everything that depends on variable delays: early L/R, late input L/R, output of the FDN
		float _late[2][ROOM_BLOCK];
		float _sum[ROOM_BLOCK];
		float _temp[ROOM_BLOCK];
		float _stateIn[2][2];				// low-cut, high-cut
		float _stateEarly[2];
		float _stateLine[ROOM_LINES][2];	// split-filters of the FDN
		int _tapDelay[ROOM_TAPS];

		sRoomLine _input[2];
		sRoomLine _allpass[2][2];
		sRoomLine _line[ROOM_LINES];
		float* _memory;						// next free word
		float _size;						// currently used delays
		float _predelay;
		int _predelaySamples;
		int _fade;							// 0 = wet is silent ... ROOM_FADE_BLOCKS = regular operation
};

#endif /* ROOMKERNEL_H_ */
