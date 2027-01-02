#!/bin/bash
# In WSL: dsp1.sh [tools]
# Builds DSP1 from ../../, checks it in the simulator and writes dsp1-open/out/dsp1.*
# "tools" first copies toolchain and simulator to ~/sharc-dev/w and rebuilds them.
set -o pipefail
H=$(cd "$(dirname "$0")/.." && pwd)
C=$(dirname "$H")
W=~/sharc-dev
T=$W/w/open-sharc-toolchain
O=$W/hw
. $W/env.sh
export CARGO_INCREMENTAL=1 CARGO_PROFILE_RELEASE_DEBUG=0 CARGO_PROFILE_RELEASE_CODEGEN_UNITS=64 CARGO_PROFILE_RELEASE_OPT_LEVEL=1 CARGO_PROFILE_RELEASE_LTO=off
if [ "$1" = tools ]; then
    python3 "$H/tools/sync.py" "$C" $W/w || exit 1
    (cd $T && CARGO_TARGET_DIR=$W/target-new cargo build --offline --release -p sharc-as -p sharc-ld -p sharc-ldr -p sharc-binutils -p sharc-cc 2>&1 | tail -3) || exit 1
    # the runner finds both trees by relative paths
    mkdir -p $W/r/CCES/d/compare
    cp -r "$H/compare/runner" $W/r/CCES/d/compare/
    (cd $W/r/CCES/d/compare/runner && CARGO_TARGET_DIR=$W/target-new cargo build --offline --release 2>&1 | tail -3) || exit 1
fi
rm -f $O/dsp1.elf $O/dsp1.ldr
bash "$H/build.sh" $W/target-new/release "$C/../" $T $O || {
    echo "BUILD FAILED"; exit 1
}
sed -nE 's/^\.bss\.(_audioRxBuf|_audioTxBuf|_cyclemap|_audioRx_tcb|_audioTx_tcb) .*0x([0-9a-f]+) \.\. .*/\1 \2/p' $O/dsp1.map | sort -u >$O/dsp1.sym
(
    cd $O
    timeout 100 $W/target-new/release/live dsp1.elf dsp1.sym 80000 640 2>/dev/null >live.txt
    echo "audio: $(grep '^block' live.txt | tail -1 | grep -o 'audio.*'), output $(grep -o 'out [0-9a-f]*' live.txt | md5sum | cut -c1-8)"
) &
(echo "PMCTL: $(TIME=1 $W/target-new/release/iop $O/dsp1.elf 900000 2>/dev/null | grep '^w 02000' | cut -d' ' -f3,4 | tr '\n' ';')") &
# boots the .ldr word by word through the simulated SPI
(
    X=$T/crates/sharc-ldr/tests
    trap 'rm -f $X/hw_tmp.rs' EXIT
    sed 's/let word_ps: Ps = 1_600_000;/let word_ps: Ps = WORD_PS.load(std::sync::atomic::Ordering::Relaxed) as Ps;/' $X/boot_sim.rs >$X/hw_tmp.rs
    cat "$H/tools/boot_test.rs" >>$X/hw_tmp.rs
    cd $T
    r=$(DSP1=$O PS=3200000 CARGO_TARGET_DIR=$W/target-sim cargo test --offline --locked --profile ci-test -p sharc-ldr --test hw_tmp hw_dsp1 -- --nocapture 2>&1 | grep "sections ok")
    echo "boot: ${r:-FAILED}"
) &
wait
mkdir -p "$H/out"
cp $O/dsp1.{ldr,elf,map} "$H/out/"
sha256sum "$H/out/dsp1.ldr"
