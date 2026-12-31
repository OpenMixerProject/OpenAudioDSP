# DSP-Project for usage with OpenSource toolchain for the SHARC ADSP21371

DSP1 uses the C compiler. DSP2 also needs the open SHARC C++ tools.

## Preparations
Clone the following repositories:
https://github.com/OpenMixerProject/open-sharc-toolchain
https://github.com/OpenMixerProject/open-sharc-sim

## DSP1

```sh
MSYS_NO_PATHCONV=1 wsl -e bash dsp1-open/tools/dsp1.sh tools    # rebuild the toolchain and simulator
MSYS_NO_PATHCONV=1 wsl -e bash dsp1-open/tools/dsp1.sh          # build DSP1-binary
```

## X32 DSP2

Keep `open-sharc-toolchain` and `open-sharc-sim` in sibling directories.
Use their `combined` branches. DSP2 needs toolchain `4ba0481` or newer for
the paired biquad runtime. To reproduce the measured build, check out
`3c9ffc9` in the toolchain and `713c0ed` in the simulator. Use Rust 1.94,
Python 3 and LLVM 23 (including Clang, development libraries and `llvm-config`)
with the LLVM tools first on `PATH`.

From the toolchain root, build the release tools matching its Git HEAD:

```sh
cargo build --locked --release -p sharc-cc -p sharc-as -p sharc-binutils -p sharc-ldr --bins
make -C tools/sharc-cxx CXX=clang++
```

From the OpenAudioDSP root, with `T` set to the absolute path of that
toolchain checkout:

```sh
out=$(mktemp -d)
bash opentoolchain/dsp2-open/build.sh "$T" "$out"
```

The output directory contains `dsp2.ldr`, `dsp2.elf` and `dsp2.map`.
Leave `MEM` unset. The checked-in `dsp2-open/dsp2.mem` places the RoomCal
constant pool in `CONST` so the virtual tables fit in `TABLES`. It also
keeps the Room kernel in `CODE2`, away from the stack in `BLOCK3`.

The ordered `CODE2` rules came from the toolchain's `scripts/place-stack-hot.py`
using board profiles for rooms, guitar, reverb, band and rack, then a second
pass with `--placed-map` from the first link. Building needs no profile or
private memory map. If the compiler or effects change, recheck placement and
timings before comparing against the measured image.
