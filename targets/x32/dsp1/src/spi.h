#ifndef __SPI_H__
#define __SPI_H__

#include "dsp1.h"
#include "comm.h"

extern float pm spiCommData[SPI_DMA_COMMDATA_SIZE];

// set when OMC has read the status data (DSP-version, cyclemap, VU-meters)
extern volatile bool spiStatusSent;

void spiInit(void);
void spiCallback(void);
void spiRxBegin(void);
bool spiRxDataAvailable(void);
bool spiRxCheckOverflow(void);
void spiDmaBegin(unsigned int* buffer, int len, bool receive);
void spiDmaEnd(void);
#pragma interrupt_complete
void spiISR(void); // see interrupts.s
void spiProcessRxData(void);

#endif
