/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef DSP2_OPEN_SRU_H
#define DSP2_OPEN_SRU_H
#include "../../dsp1-open/include/sru.h"

/* ADSP-2137x HWR rev 2.2, figs A-17..19, A-25, A-30 and tables
 * A-21..24. Each tuple is (word address, shift, width, source group). */
#define SRU_IN_PCG_EXTA_I  0x2434, 0, 5, A
#define SRU_IN_PCG_EXTB_I  0x2434, 5, 5, A
#define SRU_IN_DIT_CLK_I   0x2432, 10, 5, A
#define SRU_IN_DIT_HFCLK_I 0x2433, 25, 5, A
#define SRU_IN_DIT_DAT_I   0x2444, 0, 6, B
#define SRU_IN_DIT_FS_I    0x2452, 10, 5, C
#define SRU_A_PCG_CLKA_O 0x1C
#define SRU_A_PCG_CLKB_O 0x1D
#define SRU_C_PCG_FSA_O  0x1C
#define SRU_D_DIT_O      0x45

/* Expand the DSP1 tuples once for each input used by the DSP2 route table.
 * A source outside its destination group has no selector and fails to compile. */
#define ROUTE_INPUT(name) ROUTE_EXPAND(name, SRU_IN_##name)
#define ROUTE_EXPAND(...) ROUTE_ENUM(__VA_ARGS__)
#define ROUTE_ENUM(name, reg, shift, width, group) \
    enum { name##_REG = reg, name##_SHIFT = shift, name##_WIDTH = width };
#define SPORT_INPUTS(n) ROUTE_INPUT(SPORT##n##_CLK_I) ROUTE_INPUT(SPORT##n##_FS_I)
SPORT_INPUTS(0) SPORT_INPUTS(1) SPORT_INPUTS(2) SPORT_INPUTS(3)
SPORT_INPUTS(4) SPORT_INPUTS(5) SPORT_INPUTS(6)
ROUTE_INPUT(SPORT1_DA_I) ROUTE_INPUT(SPORT1_DB_I)
ROUTE_INPUT(SPORT3_DA_I) ROUTE_INPUT(SPORT5_DA_I)
ROUTE_INPUT(DAI_INT_28_I)
#define PIN_INPUTS(n) ROUTE_INPUT(DAI_PB##n##_I) ROUTE_INPUT(PBEN##n##_I)
PIN_INPUTS(01) PIN_INPUTS(02) PIN_INPUTS(03) PIN_INPUTS(04) PIN_INPUTS(05)
PIN_INPUTS(06) PIN_INPUTS(07) PIN_INPUTS(08) PIN_INPUTS(09) PIN_INPUTS(10)
PIN_INPUTS(11) PIN_INPUTS(12) PIN_INPUTS(13)
ROUTE_INPUT(PCG_EXTA_I) ROUTE_INPUT(PCG_EXTB_I)
ROUTE_INPUT(DIT_CLK_I) ROUTE_INPUT(DIT_HFCLK_I) ROUTE_INPUT(DIT_DAT_I) ROUTE_INPUT(DIT_FS_I)
ROUTE_INPUT(SPI_MOSI_I) ROUTE_INPUT(SPI_CLK_I) ROUTE_INPUT(SPI_DS_I)
ROUTE_INPUT(DPI_PB02_I) ROUTE_INPUT(DPI_PB07_I) ROUTE_INPUT(DPI_PBEN07_I)
ROUTE_INPUT(DPI_PBEN01_I) ROUTE_INPUT(DPI_PBEN02_I) ROUTE_INPUT(DPI_PBEN03_I) ROUTE_INPUT(DPI_PBEN04_I)
#undef PIN_INPUTS
#undef SPORT_INPUTS
#undef ROUTE_ENUM
#undef ROUTE_EXPAND
#undef ROUTE_INPUT

#define DSP2_SELECT(out, reg, shift, width, group) SRU_##group##_##out
#define DSP2_EXPAND(...) DSP2_SELECT(__VA_ARGS__)
#define DSP2_CODE(out, in) DSP2_EXPAND(out, SRU_IN_##in)
#define sru_mask(out, in) (~(((1u << in##_WIDTH) - 1u) << in##_SHIFT))
#define sru_field(out, in) ((unsigned)DSP2_CODE(out, in) << in##_SHIFT)
/* A PCG cannot feed its own clock input (HWR 11-5). */
#define sru_check(out, in) (DSP2_CODE(out, in) < (1u << in##_WIDTH) && \
    !(in##_REG == 0x2434 && DSP2_CODE(out, in) == 0x1C + in##_SHIFT / 5))
#endif
