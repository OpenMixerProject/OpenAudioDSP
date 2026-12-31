#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-only
set -euo pipefail
# build.sh TOOLCHAIN OUTPUT (LLVM tools on PATH, release binaries matching HEAD)
h=$(cd "$(dirname "$0")" && pwd)
p=$(cd "$h/../.." && pwd)
t=${1:?toolchain root}; out=${2:?output directory}
shift 2
b=$t/target/release
rt=$out/runtime
s=$p/targets/x32/dsp2/src
mkdir -p "$rt/libm"
export RAYON_NUM_THREADS=1 SIR_CLOCK_JOBS=1
rev=$(git -C "$t" rev-parse HEAD)
src=crates/libsharc-rt/src
# The first DSP2 build (1f0d6a5) predates rand.c on the combined branch.
rand=$rev
git -C "$t" cat-file -e "$rev:$src/libc/rand.c" 2>/dev/null || rand=0b276a5a248b5d5cd1930285faeaf16d65577eab
git -C "$t" show "$rand:$src/libc/rand.c" > "$rt/rand.c"
for file in dsp.c libm/{libm.h,trig.c,exp.c,log.c}; do
    git -C "$t" show "$rev:$src/$file" > "$rt/$file"
done
printf 'toolchain %s\nrand %s\n' "$rev" "$rand" > "$rt/revisions"
cpu=-mcpu=adsp-2137x
# dsp2.h declares both counters extern. Match that linkage only in our copy.
sed -E 's/^static uint32_t (cyclesAudio|cyclesMain);.*/uint32_t \1;/' "$s/dsp2.cpp" > "$out/dsp2.cpp"
# The controller needs its first read even if nobody uses the value. Leave a
# cycle for SYSCTL to take effect before the next register access.
sed -e 's/int dummy = \*(int\*)SDRAM_START;/(void)*(volatile int*)SDRAM_START;/' \
    -e 's/\*pSYSCTL |= MSEN;/& NOP();/' "$s/system.cpp" > "$out/system.cpp"
"$b/sharc-as" "$cpu" "$h/../dsp1-open/start.s" -o "$out/start.o"
"$b/sharc-as" "$cpu" "$s/interrupts.s" -o "$out/interrupts.o"
"${CXX_DRIVER:-$t/tools/sharc-cxx/sharc-cxx}" "$cpu" -Os --emit-llvm -DCORE0 -DNDEBUG -DDFB_BOOT_TABLE \
    -I"${DSP2_INCLUDE:-$h/include}" -I"$s" -I"$p/src/effects" -I"$p/include" \
    -I"$p/targets/x32/dsp2/system" -I"$t/tools/sharc-cxx/include" "$@" \
    "$out"/{dsp2,system}.cpp "$s"/{audio_io,comm,spi}.cpp "$p"/src/effects/*.cpp > "$out/program.ll"
support=("$h/../dsp1-open/extra.c" "$rt/rand.c" "$rt/dsp.c")
python3 "$h/pool.py" "$p/src/effects" "$out/program.ll" \
    "${support[@]}" "$rt"/libm/{trig,exp,log}.c > "$out/pool_sizes.h"
# The assembly interrupt vectors are invisible to LLVM's dead-code pass.
opt -internalize-public-api-list=main,audioRxISR,spiISR,misc0ISR \
    -passes='internalize,globaldce,ipsccp,globalopt,function(simplifycfg),globaldce,ipsccp,function(simplifycfg),globaldce' \
    "$out/program.ll" -o "$out/program.bc"
# Each internal SRAM block is smaller than the combined C++ text section.
"${LOWER:-$b/sharc-lower}" "$out/program.bc" | \
    sed -E 's/^(static (void|float|unsigned) ([A-Za-z0-9_]+)\(.*\)[;{])$/__attribute__((section(".text.\3"))) \1/' | \
    awk '
    /^#pragma optimize_for_speed/ {
        pragma = $0
        if (getline <= 0) exit 1
        if (/static void _ZN(12fxDeFeedback7process|11fxDynamicEQ7process|9fxRoomCal(7process|9applyPeqs))Ev\(.*\)\{$/) {
            pragma = "#pragma optimize_for_space"
            count++
        }
        print pragma
    }
    { print }
    END { if (count != 4) { print "Check DSP2 size overrides" > "/dev/stderr"; exit 1 } }
    ' > "$out/program.c"
"$b/sharc-cc" "$cpu" -Os -fdata-sections -c "$out/program.c" -o "$out/program.o"
# Explicit objects let --gc-sections discard unused math functions. Match
# the runtime's strict -O2 settings, including for size-optimized firmware.
for name in trig exp log; do
    "$b/sharc-cc" "$cpu" -O2 -c "$rt/libm/$name.c" -o "$out/$name.o"
done
"$b/sharc-cc" "$cpu" -Os -I"$out" -c "$h/pool.c" -o "$out/pool.o"
"$b/sharc-cc" "$cpu" -Os -nostartfiles --gc-sections -T "${MEM:-$h/dsp2.mem}" \
    -Map "$out/dsp2.map" -e _start "$out"/{start,interrupts,program,trig,exp,log,pool}.o \
    "${support[@]}" -o "$out/dsp2.elf"
"$b/sharc-size" -T "${MEM:-$h/dsp2.mem}" "$out/dsp2.elf"
"$b/sharc-ldr" build "$out/dsp2.elf" -o "$out/dsp2.ldr"
