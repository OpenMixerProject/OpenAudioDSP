#!/bin/sh
set -eu

root=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
build=$(mktemp -d "${TMPDIR:-/tmp}/openaudiodsp-host.XXXXXX")
trap 'rm -rf "$build"' EXIT
trap 'exit 1' HUP INT TERM

for kernel in fader dynamics; do
    # CFLAGS intentionally splits into compiler arguments.
    "${CC:-cc}" -std=c99 -pedantic-errors -Wall -Wextra -Werror -Wno-unknown-pragmas \
        ${CFLAGS:--O2} -ffp-contract=off -UNDEBUG -I"$root/include" \
        "$root/src/mixer/$kernel.c" "$root/tests/host/test_$kernel.c" \
        -lm -o "$build/test_$kernel"
    "$build/test_$kernel"
done

"${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror -Wno-unknown-pragmas ${CXXFLAGS:--O2} \
    -I"$root/src/effects" -I"$root/tests/host" "$root/tests/host/test_room.cpp" "$root/src/effects/roomKernel.cpp" \
    -o "$build/test_room"
"$build/test_room"
