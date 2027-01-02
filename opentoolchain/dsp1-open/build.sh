#!/bin/bash
# build.sh BINDIR OPENAUDIODSP TOOLCHAIN OUT : builds DSP1 with open-sharc-toolchain
B=$1
P=$2
T=$3
O=$4
H=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$O"
python3 "$H/gen_headers.py"
INC="-I$H/include -I$P/include -I$P/src/mixer -I$P/targets/x32/dsp1/src -I$P/targets/x32/dsp1/system"
CF="-mcpu=adsp-2137x ${FAST--ffast-math} -Dpm=__pm -D__ADSP21000__ -DCORE0 -DNDEBUG -D__PROCESSOR_SPEED__=264000000 "
# The signal path for speed, the rest for size (the program memory is small).
HOT=" ${HOT-audio audio_io dynamics eq fader mixmatrix} "
opt() { case "$HOT" in *" $1 "*) echo "${HOTOPT--O2 -finternal-pointers}" ;; *) echo "-Os" ;; esac; }
MAIN=${MAIN:-$P/targets/x32/dsp1/src/dsp1.c} # another main program, for tests
SRC="$(ls "$P"/src/mixer/*.c "$P"/targets/x32/dsp1/src/*.c | grep -v /dsp1.c) $MAIN $H/extra.c"
M=${MEM:-$H/dsp1.mem}
ok=1
objs=()
cc() {
    "$B/sharc-cc" $CF $(opt "$2") $CFLAGS $INC -fdata-sections -c "$1" -o "$O/$2.o" 2>"$O/$2.log" || {
        echo "FAIL $2: $(head -${ERR:-6} "$O/$2.log")"
        ok=0
    }
    objs+=("$O/$2.o")
}
as() {
    "$B/sharc-as" -mcpu=adsp-2137x $INC "$1" -o "$O/$2.o" 2>"$O/$2.log" || {
        echo "FAIL $2: $(head -${ERR:-6} "$O/$2.log")"
        ok=0
    }
    objs+=("$O/$2.o")
}
as "$H/start.s" start
for f in $SRC; do cc "$f" "$(basename "$f" .c)" & done
wait
# The linker fills block 0 in this order: the signal path first. What is left goes to the blocks
# with the coefficients, the stack and the audio DMA, where code and data wait for each other.
for hot in 1 0; do for f in $SRC; do
    n=$(basename "$f" .c)
    case "$HOT dsp1 " in *" $n "*) h=1 ;; *) h=0 ;; esac
    [ $h = $hot ] && objs+=("$O/$n.o")
    [ -s "$O/$n.o" ] || ok=0
done; done
as "$P/src/mixer/kernels.s" kernels
as "$P/targets/x32/dsp1/src/interrupts.s" interrupts
[ $ok = 1 ] || exit 1
"$B/sharc-cc" -mcpu=adsp-2137x -nostartfiles -T "$M" -Map "$O/dsp1.map" -e _start "${objs[@]}" -o "$O/dsp1.elf" || exit 1
"$B/sharc-size" -T "$M" "$O/dsp1.elf"
"$B/sharc-ldr" build "$O/dsp1.elf" -o "$O/dsp1.ldr"
ls -l "$O/dsp1.ldr"
