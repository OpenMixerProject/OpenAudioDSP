#ifndef __SYSTEM_H__
#define __SYSTEM_H__

#include "dsp2.h"
#include "sharc_board.h"
#include "audio_io.h"

extern int pm audioTx_tcb[5][BUFFER_COUNT][4];
extern int pm audioRx_tcb[5][BUFFER_COUNT][4];

#ifdef __cplusplus
extern "C" {
#endif

// function prototypes
void systemPllInit(void);
void systemExternalMemoryInit(void);

void systemPcgInit(void);
void systemSruInit(void);
void systemSpdifTxInit(void);

void systemCrash(void);

// direct interrupt functions, see interrupts.s
#pragma interrupt_complete
void misc0ISR(void);
#pragma interrupt_complete
void audioRxISR(void);
void audioSpdifTxXlrISR(uint32_t iid, void *handlerarg);

#ifdef __cplusplus
}
#endif

#endif
