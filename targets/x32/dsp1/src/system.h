#ifndef __SYSTEM_H__
#define __SYSTEM_H__

#include "dsp1.h"
#include "sharc_board.h"
#include "audio_io.h"

extern int audioTx_tcb[8][BUFFER_COUNT][4];
extern int audioRx_tcb[8][BUFFER_COUNT][4];

// function prototypes
void systemPllInit(void);
void systemExternalMemoryInit(void);
void systemSruInit(void);
void systemSportInit(void);

// direct interrupt functions, see interrupts.s
#pragma interrupt_complete
void misc0ISR(void);
#pragma interrupt_complete
void audioRxISR(void);

#endif
