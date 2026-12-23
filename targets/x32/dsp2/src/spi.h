#ifndef __COMMUNICATION_H__
#define __COMMUNICATION_H__

#include "dsp2.h"

#if USE_SPI_TXD_MODE == 0
	extern float pm spiCommData[3];
#elif USE_SPI_TXD_MODE == 1
	extern float pm spiCommData[3];
#elif USE_SPI_TXD_MODE == 2
	extern float pm spiCommData[7];
#endif

// variables and types for SPI-transmitter in Slave-Mode (only USE_SPI_TXD_MODE 0)
typedef struct {
	unsigned int buffer[SPI_TX_BUFFER_SIZE];
	volatile int head; // write-pointer
	volatile int tail; // read-pointer
} sSpiTxRingBuffer;

void spiInit(void);
void spiCallback(void);
void spiRxBegin(void);
bool spiRxDataAvailable(void);
bool spiRxCheckOverflow(void);
void spiDmaBegin(unsigned int* buffer, int len, bool receive);
void spiDmaEnd(void);
#pragma interrupt_complete
extern "C" void spiISR(void);
void spiProcessRxData(void);
void spiPushValueToTxBuffer(unsigned int value);
void spiSendArray(unsigned short classId, unsigned short channel, unsigned short index, unsigned short valueCount, void* values);
void spiSendValue(unsigned short classId, unsigned short channel, unsigned short index, float value);
void spiSendValue_uint32(unsigned short classId, unsigned short channel, unsigned short index, unsigned int value);
//unsigned int spiMasterRxTx(unsigned int data);

#endif
