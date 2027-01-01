/*
    ____                  __   ______ ___
   / __ \                 \ \ / /___ \__ \
  | |  | |_ __   ___ _ __  \ V /  __) | ) |
  | |  | | '_ \ / _ \ '_ \  > <  |__ < / /
  | |__| | |_) |  __/ | | |/ . \ ___) / /_
   \____/| .__/ \___|_| |_/_/ \_\____/____|
         | |
         |_|

  OpenX32 - The OpenSource Operating System for the Behringer X32 Audio Mixing Console
  Copyright 2025 OpenMixerProject
  https://github.com/OpenMixerProject/OpenX32

  This program is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License
  version 3 as published by the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.
*/

#include "spi.h"
#include "sharc_board.h"
#include "comm.h"
#include "rta.h"

/*
	SPI communication with the i.MX25 (OpenMixerControl)
	=====================================================

	Receive:  the SPI-DMA writes every received word into a ring buffer (spiRxRing).
	          A chain of TCBs (one per word) forms a ring, so the DMA runs endlessly
	          without any interrupt (SPI_RX_USE_DMA = 1, see defines.h).
	          One TCB per word is needed because of the 4-word DMA-FIFO: with a larger
	          count, the DMA writes the words in groups of four and the end of a message
	          would wait in the FIFO until the next message arrives.
	          With SPI_RX_USE_DMA = 0 the SPI interrupt writes every word into the same
	          ring buffer (core-mode, like the original implementation). The main loop compares the current DMA write position (IISPI)
	          with its own read position and parses the new words.
	          Before, every single word caused an interrupt.
	Transmit: for the status data the SPI is switched to transmit-DMA. When this DMA
	          has finished (SPI interrupt), the receive-DMA is started again.
*/

#if USE_SPI_TXD_MODE == 0
	#error "USE_SPI_TXD_MODE 0 sends data word by word in the SPI interrupt, but the reception uses DMA now. Use mode 1 or 2."
#endif

// ---- receive ----
unsigned int spiRxRing[SPI_RX_RING_SIZE];	// received words (written by the DMA or by spiISR())
#if SPI_RX_USE_DMA
int spiRx_tcb[SPI_RX_RING_SIZE][4];			// one DMA-TCB per word, chained to a ring
#else
static volatile int spiRxIsrWritePos = 0;	// next position that spiISR() writes
static volatile bool spiRxLost = false;		// spiISR() had to drop a word (ring buffer full)
#endif
static bool spiParserRestart = true;		// discard an incomplete message (receiver restarted)
static int spiRxReadPos = 0;				// next word to parse
static int spiRxLastWritePos = 0;			// last valid write position
static bool spiRxActive = false;			// receiver is running

// ---- transmit ----
#if USE_SPI_TXD_MODE == 1
	float pm spiCommData[3];
#elif USE_SPI_TXD_MODE == 2
	float pm spiCommData[7];
	// setup DMA-chaining
	int spiTx_tcb[2][4]; // 2 buffer
#endif

bool spiTxDmaActive = false;				// SPI is in transmit-DMA mode (status data for OMC)
volatile bool spiTxDmaDone = false;			// set by the SPI interrupt when the transmit-DMA has finished

typedef enum {
	LOOKING_FOR_START_MARKER,
	COLLECTING_PAYLOAD,
	LOOKING_FOR_END_MARKER
} spiParserState;
const unsigned int SPI_START_MARKER = 0x0000002A; // '*'
const unsigned int SPI_END_MARKER = 0x00000023; // '#'

void spiInit(void) {
	// reset all registers
	*pSPIFLG = 0; // flag-register
	*pSPICTL = 0; // spi-control-register
	*pSPIDMAC = 0; // spi-dma-register

	// configure SPI interface as Slave
	*pSPIFLG = DS0EN; // Enable SRU2 output for SPI device-select-0

	#if USE_SPI_TXD_MODE == 2
		// setup DMA-chaining
		// caution: chain-pointer registers must point to the LAST location in the TCB, hence tcb_address + 3
		// 128 bins from RTA
		spiTx_tcb[0][0] = ((int)&spiTx_tcb[1][0] + 3) & OFFSET_MASK; // CPSPI chain-pointer
		spiTx_tcb[0][1] = RTA_DISPLAY_BANDS; // ICSPI internal count
		spiTx_tcb[0][2] = 1; // IMSPI internal modifier
		spiTx_tcb[0][3] = (int)&rta_display[0]; // IISPI internal index

		// closing data (just the final "#")
		spiTx_tcb[1][0] = 0; // CPSPI chain-pointer ("0" ends DMA-chain)
		spiTx_tcb[1][1] = 1; // ICSPI internal count
		spiTx_tcb[1][2] = 1; // IMSPI internal modifier
		spiTx_tcb[1][3] = (int)&spiCommData[6]; // IISPI internal index

		// configure the spiCommData-struct (header and tail of the protocol)
		unsigned int parameter;
		unsigned int _classId;
		unsigned int _channel;
		unsigned int _index;
		unsigned int _valueCount;

		parameter = 0x0000002A; // *
		memcpy(&spiCommData[0], &parameter, sizeof(uint32_t));

		_classId = 's';
		_channel = 'u';
		_index = 0;
		_valueCount = 4 + RTA_DISPLAY_BANDS;
		parameter = (_valueCount << 24) + (_index << 16) + (_channel << 8) + _classId;
		memcpy(&spiCommData[1], &parameter, sizeof(uint32_t));

		parameter = 0x00000023; // #
		memcpy(&spiCommData[6], &parameter, sizeof(uint32_t));
	#endif

#if SPI_RX_USE_DMA
	// Receive-DMA: a ring of TCBs that transfer ONE word each.
	// The SPI-DMA writes data in groups of 4 words into the memory, only the end of a
	// transfer (count) is written immediately. With a count of 1 every received word is
	// written into spiRxRing[] immediately (otherwise the last 1-3 words of a message,
	// e.g. the '#', would wait in the DMA-FIFO until the next message arrives).
	// Caution: chain-pointers point to the LAST location of a TCB (tcb + 3). Without the
	// PCI-bit (bit 19) no interrupt is generated when a TCB is loaded.
	for (int i = 0; i < SPI_RX_RING_SIZE; i++) {
		int next = (i + 1) & (SPI_RX_RING_SIZE - 1);
		spiRx_tcb[i][0] = ((int)&spiRx_tcb[next][0] + 3) & OFFSET_MASK; // CPSPI chain-pointer
		spiRx_tcb[i][1] = 1; // ICSPI internal count: one word
		spiRx_tcb[i][2] = 1; // IMSPI internal modifier
		spiRx_tcb[i][3] = (int)&spiRxRing[i]; // IISPI internal index
	}
#endif

	// start receiving
	spiRxBegin();
}

// Empties the DMA-FIFO and the SPI buffers and clears the (sticky) error flags.
// Needed when the direction changes: received words must not end up in the transmit data.
static void spiFlush(void) {
	*pSPIDMAC = 0;
	#ifdef FIFOFLSH
	*pSPIDMAC = FIFOFLSH; // flush the DMA-FIFO
	*pSPIDMAC = 0;
	#endif
	#if defined(TXFLSH) && defined(RXFLSH)
	*pSPICTL |= TXFLSH | RXFLSH; // flush TXSPI and RXSPI
	*pSPICTL &= ~(TXFLSH | RXFLSH);
	#endif
	#if defined(TUNF) && defined(ROVF)
	*pSPISTAT = TUNF | ROVF; // write-1-to-clear: transmit underflow and receive overflow
	#endif
}

// (Re)starts the reception: SPI in DMA-receive-mode, DMA writes endlessly into spiRxRing[].
// Words that were not parsed yet are discarded.
void spiRxBegin(void) {
	// Step 1: disable SPI-port and DMA
	*pSPICTL &= ~SPIEN;
	*pCPSPI = 0;
	spiFlush();
	*pSPIFLG = DS0EN; // Enable SRU2 output for SPI device-select-0

	spiRxReadPos = 0;
	spiRxLastWritePos = 0;
	spiTxDmaActive = false;
	spiTxDmaDone = false;
	spiParserRestart = true; // an incomplete message from before is discarded

	spiRxActive = true; // set before the SPI is enabled (spiISR() checks it in core-mode)

#if SPI_RX_USE_DMA
	// Step 2: SPI in DMA-transfer-mode (TIMOD2). While we only receive, the slave sends zeros.
	*pSPICTL = ISSEN | MSBF | WL32 | TIMOD2; // InputSlaveSelect | MostSignificantBit First | WordLength=32bit | DMA-TransferMode
	#ifdef SENDZ
	*pSPICTL |= SENDZ; // send zeros when TXSPI is empty
	#endif
	*pSPICTL |= CPHASE | CLKPL; // set SPI_MODE_3
	*pSPICTL |= SPIEN; // enable SPI-interface after one clock-cycle
	*pTXSPI = 0x00000000; // the last transmitted word is repeated when TXSPI is empty: make it zero

	// Step 3: the first word is transferred with the values in the registers (like spiRx_tcb[0]),
	// then the DMA continues with the chain spiRx_tcb[1], [2], ... (see spiInit())
	*pIISPI = (unsigned int)&spiRxRing[0];
	*pCSPI = 1;
	*pIMSPI = 1;

	// Step 4: enable the receive-DMA with chaining, but without interrupts
	*pSPIDMAC = SPIRCV | SPIDEN | SPICHEN;
	*pCPSPI = spiRx_tcb[0][0]; // chain-pointer of the first TCB = address of the second TCB
#else
	// Step 2: core-mode: the SPI interrupt is called for every received word (see spiISR())
	spiRxIsrWritePos = 0;
	spiRxLost = false;
	*pSPICTL = ISSEN | MSBF | WL32; // InputSlaveSelect | MostSignificantBit First | WordLength=32bit
	*pSPICTL |= CPHASE | CLKPL; // set SPI_MODE_3
	*pSPICTL |= SPIEN; // enable SPI-interface after one clock-cycle
	*pTXSPI = 0x00000000; // dummy output
#endif
}

// returns the position in spiRxRing[] that is written next
static int spiRxWritePos(void) {
	if (!spiRxActive) {
		return spiRxLastWritePos; // receiver is stopped: position when it was stopped
	}

#if SPI_RX_USE_DMA
	// IISPI contains the address of the next word. Only the lower 19 bits (OFFSET_MASK) are
	// compared, so it does not matter if the register returns the full address or the offset.
	unsigned int dmaAddress = *pIISPI & OFFSET_MASK;
	unsigned int ringAddress = (unsigned int)&spiRxRing[0] & OFFSET_MASK;
	// sizeof() is 1 on the SHARC (32-bit words are addressed), but 4 in a host test on a PC
	int pos = ((int)dmaAddress - (int)ringAddress) / (int)sizeof(spiRxRing[0]);
	if ((pos < 0) || (pos > SPI_RX_RING_SIZE)) {
		// the DMA is just loading the next TCB: use the last valid position
		return spiRxLastWritePos;
	}
	if (pos == SPI_RX_RING_SIZE) {
		pos = 0; // end of the ring: the next word goes to the beginning
	}
	spiRxLastWritePos = pos;
	return pos;
#else
	// core-mode: spiISR() has written the words
	spiRxLastWritePos = spiRxIsrWritePos;
	return spiRxLastWritePos;
#endif
}

// true if words have been received that are not parsed yet
bool spiRxDataAvailable(void) {
	return spiRxReadPos != spiRxWritePos();
}

// stops the receiver (the received words remain in the ring and can still be parsed)
static void spiRxStop(void) {
	if (spiRxActive) {
		*pSPIDMAC = 0; // stop the receive-DMA
		*pCPSPI = 0;
		*pSPICTL &= ~SPIEN; // no more words (core-mode)
		spiRxWritePos(); // remember the final write position
		spiRxActive = false;
	}
}

// Checks if received words were lost (receive overflow). The current message is broken
// then, so the receiver is restarted (this also clears the error flag). Returns true in this case.
bool spiRxCheckOverflow(void) {
	bool lost = false;
#ifdef ROVF
	lost = spiRxActive && ((*pSPISTAT & ROVF) != 0); // RXSPI was still full when the next word arrived
#endif
#if !SPI_RX_USE_DMA
	lost = lost || spiRxLost; // the ring buffer was full
#endif
	if (lost) {
		spiRxBegin();
	}
	return lost;
}

void spiCallback(void) {
	if (spiTxDmaActive && spiTxDmaDone) {
		// the transmit-DMA is finished: switch back to receive-DMA
		#if USE_SPI_TXD_MODE == 1
			spiDmaEnd();
		#elif USE_SPI_TXD_MODE == 2
			// check if chain-loading still in progress
			if (!(SPICHS & *pSPIDMAC)) {
				spiDmaEnd();
			}
		#endif
	}
}

// Starts the transmission of the status data (OMC reads it as SPI-master).
// "receive" is not used anymore (reception always uses spiRxBegin()).
void spiDmaBegin(unsigned int* buffer, int len, bool receive) {
	// more information in SHARC Processor Hardware Reference 12-36
	(void)receive;

	// Step 1: stop the receiver and disable the SPI-port
	spiRxStop();
	*pSPICTL &= ~SPIEN;
	spiFlush(); // no received words in the DMA-FIFO when transmitting
	spiTxDmaDone = false;
	spiTxDmaActive = true; // switch our processing to transmit-mode

	// Step 2: Write to SPICTL-register to setup DMA-transfer. Important: Enable SPI before enabling DMA
	*pSPICTL = ISSEN | MSBF | WL32 | TIMOD2; // InputSlaveSelect | MostSignificantBit First | WordLength=32bit | DMA-TransferMode
	*pSPICTL |= CPHASE | CLKPL; // set SPI_MODE_3
	*pSPICTL |= SPIEN; // enable SPI-interface after one clock-cycle

	// Step 3: define DMA transmit parameters
	*pIISPI = (unsigned int)buffer; // pointer to (first) buffer
	*pCSPI = len; // number of 32-bit words to transmit from (first) buffer
	*pIMSPI = 1; // Internal memory DMA access modifier

	// Step 4: write to SPIDMAC-register to enable SPI DMA engine
	#if USE_SPI_TXD_MODE == 1
		*pSPIDMAC = INTEN | SPIDEN; // Interrupts enabled | DMA enabled
	#elif USE_SPI_TXD_MODE == 2
		*pSPIDMAC = INTEN | SPIDEN | SPICHEN; // Interrupts enabled | DMA enabled | chaining enabled

		// begin the DMA-chain by writing the chain-pointer for the second DMA
		*pCPSPI = ((unsigned int)&spiTx_tcb[0][0] + 3) & OFFSET_MASK;
	#endif
}

void spiDmaEnd(void) {
	// wait for complete DMA-transfer
	if ((SPIS0 | SPIS1) & *pSPIDMAC) {
       return;
    }
	// wait for TX-buffer to be emptied into shift-register
	if ((TXS & *pSPISTAT)) {
		return;
    }
    // wait for the SPI-shift-register to finish shifting out
	if (!(SPIF & *pSPISTAT)) {
		return;
    }

    spiRxBegin();
}

// direct interrupt function, see interrupts.s
#pragma interrupt_complete
void spiISR(void) {
	if (spiTxDmaActive) {
		// interrupt of the transmit-DMA: the status data has been transmitted completely
		spiTxDmaDone = true;
		return;
	}

#if !SPI_RX_USE_DMA
	// core-mode: this interrupt is called for every received word
	if (RXS & *pSPISTAT) {
		unsigned int rxData = *pRXSPI; // reading RXSPI clears RXS
		if (spiRxActive) {
			int next = (spiRxIsrWritePos + 1) & (SPI_RX_RING_SIZE - 1);
			if (next != spiRxReadPos) {
				spiRxRing[spiRxIsrWritePos] = rxData;
				spiRxIsrWritePos = next;
			} else {
				spiRxLost = true; // ring buffer full: the word is lost
			}
		}
	}
	*pTXSPI = 0x00000000; // dummy output
#endif
}

void spiProcessRxData(void) {
	// check for new valid data in spiRxRing[]
	// we expect a message like:
	// *LPV#
	// * LENGTH PARAMETER VALUE-ARRAY # (each with 32-bit)

	static spiParserState state = LOOKING_FOR_START_MARKER;
	static unsigned int payload[SPI_MAX_RX_PAYLOAD_SIZE];
	static int payloadIdx = 0;
	static unsigned short payloadLength;

	if (spiParserRestart) {
		state = LOOKING_FOR_START_MARKER;
		spiParserRestart = false;
	}

	// The write position is read again for every word: if a command switches the SPI to
	// transmit-mode ('?' 'u'), the receiver stops and the remaining words are still parsed.
	while (spiRxReadPos != spiRxWritePos()) {
		unsigned int data = spiRxRing[spiRxReadPos];
		spiRxReadPos = (spiRxReadPos + 1) & (SPI_RX_RING_SIZE - 1);

		switch (state) {
			case LOOKING_FOR_START_MARKER:
				// check for character '*'
				if (data == SPI_START_MARKER) {
					payloadIdx = 0;
					state = COLLECTING_PAYLOAD;
				}
				break;
			case COLLECTING_PAYLOAD:
				if (payloadIdx == 0) {
					// the current data contains the expected message length
					payloadLength = ((data & 0xFF000000) >> 24) + 1; // '*'   parameter  values       '#'
				}

				// read data
				payload[payloadIdx++] = data;

				if ((payloadIdx == payloadLength) || (payloadIdx == SPI_MAX_RX_PAYLOAD_SIZE)) {
					// payload is complete. Now check the end marker
					state = LOOKING_FOR_END_MARKER;
				}
				break;
			case LOOKING_FOR_END_MARKER:
				// check for character '#'
				if (data == SPI_END_MARKER) {
					// we received a valid payload
					unsigned short classId    = payload[0] & 0x000000FF;
					unsigned short channel    = ((payload[0] & 0x0000FF00) >> 8);
					unsigned short index      = ((payload[0] & 0x00FF0000) >> 16);
					unsigned short valueCount = ((payload[0] & 0xFF000000) >> 24);
					commExecCommand(classId, channel, index, valueCount, &payload[1]); // classId, channel, index, valuecount, values[]
				}
				// without end-marker the message is dropped
				state = LOOKING_FOR_START_MARKER; // reset state
				break;
		}
	}
}

void spiPushValueToTxBuffer(unsigned int value) {
	#if USE_SPI_TXD_MODE == 0
		// check for buffer-overflow
		int next_head = spiTxRingBuffer.head + 1;
		if (next_head >= SPI_TX_BUFFER_SIZE) {
			next_head -= SPI_TX_BUFFER_SIZE;
		}
		if (next_head != spiTxRingBuffer.tail) {
			// no overlow -> store data
			spiTxRingBuffer.buffer[spiTxRingBuffer.head] = value;
			spiTxRingBuffer.head = next_head;
		}else{
			// buffer-overflow -> reject new data
		}
	#endif
}

// following code can be used to send data in SPI-Core-Mode
void spiSendArray(unsigned short classId, unsigned short channel, unsigned short index, unsigned short valueCount, void* values) {
	spiPushValueToTxBuffer(SPI_START_MARKER); // StartMarker = '*'
	unsigned int parameter = ((unsigned int)valueCount << 24) + ((unsigned int)index << 16) + ((unsigned int)channel << 8) + (unsigned int)classId;
	spiPushValueToTxBuffer(parameter);
	for (int i = 0; i < valueCount; i++) {
		spiPushValueToTxBuffer(((unsigned int*)values)[i]);
	}
	spiPushValueToTxBuffer(SPI_END_MARKER); // EndMarker = '#'
}

void spiSendValue(unsigned short classId, unsigned short channel, unsigned short index, float value) {
	spiSendArray(classId, channel, index, 1, &value);
}

void spiSendValue_uint32(unsigned short classId, unsigned short channel, unsigned short index, unsigned int value) {
	spiSendArray(classId, channel, index, 1, &value);
}

/*
// this code can be used to act as SPI-master
// SPI-Master Read/Transmit
unsigned int spiMasterRxTx(unsigned int data) {
	*pTXSPI = data;

	// wait for SPI to finish transmission
	delay(100);
    while (!(SPIF & *pSPISTAT)) {
       NOP();
    }
    while (!(SPIFE & *pSPISTAT)) {
       NOP();
    }
    return *pRXSPI;
}
*/
