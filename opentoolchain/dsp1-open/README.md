# DSP1 (OpenAudioDSP, X32) with open-sharc-toolchain

Own headers, vector table and memory description to build `OpenAudioDSP/targets/x32/dsp1`
with `sharc-cc -mcpu=adsp-2137x`. Register addresses, bits and routing codes come from the
public ADSP-2137x Hardware Reference (rev 2.2) and SHARC Programming Reference (rev 2.4).
Nothing here is taken from CCES.

## Build

```sh
build.sh TOOLCHAIN/target/release OPENAUDIODSP TOOLCHAIN OUT      # OUT/dsp1.elf, OUT/dsp1.ldr
```

`HOT` names the files compiled with `-O2 -finternal-pointers` (default: the signal path), the
others get `-Os`. Code that reaches the SDRAM through a pointer from elsewhere must stay out of
`-finternal-pointers`; the DSP1 files on the default list use internal buffers or absolute SDRAM
addresses, which the compiler recognises.

## Comparison with CCES (`compare/`)

`dsp1/trace.c` drives the whole mixer (`audioProcessData`) with noise and SPI commands and writes
1978 values. `run_cces.py` builds it with the licensed CCES and runs it in the CCES simulator,
`runner` runs the open build in open-sharc-sim, `compare.py` compares the two lists.

| | open | CCES |
|---|---|---|
| values with 24-bit input (`-DINPUT_SHIFT=8`) | all 1978 identical | reference |
| values with 32-bit input | differences up to 1.5e-5 of the column's peak | reference |
| cycles of one audio block (`-DBENCH`), first / second scene | 27736 / 33364 | 22164 / 27794 |
| boot stream | 57 KB | 33 KB |
| `kernels.s`, 463 instructions | same, apart from 20 branch targets the linker fills in | reference |

The differences with 32-bit input come from the simulators, not the compilers: that of CCES cuts
`FLOAT` to 24 bits, the open one rounds as the Programming Reference (11-39) says. Samples whose
lower 8 bits are zero convert exactly either way.

## On the X32

The firmware boots over SPI and runs without audio glitches on the console (load 47 %, CCES 40 %).
It needs `systemPllInit()` to program the PLL in one step: with a separate INDIV step the DSP stayed
at 48 MHz. `tools/pll_check.py SRC` adds a clock measurement against the frame sync to a copy of the
DSP1 sources (needs the one-step or the old `systemPllInit()`), see its comments.

`tools/dsp1.sh` (in WSL) builds and checks everything.
