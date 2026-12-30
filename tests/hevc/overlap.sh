#!/bin/sh
# Builds overlap.c with both sanitizers and runs its cases side by side.
set -eu
root=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
out="$root/build/tests/hevc/overlap"
mkdir -p "$out"
cd "$root"
for kind in thread address,undefined; do
    xcrun clang -std=gnu11 -O1 -g -fsanitize=$kind -Wall -Wextra -Werror tests/hevc/overlap.c media/hevc/src/engine.c \
        media/hevc/src/pace.c media/hevc/src/kept.c drivers/video/hevc_layout.c -o "$out/${kind%%,*}" -framework CoreFoundation &
done
wait
rm -f "$out"/*.failed
for kind in thread address; do
    for one in plain seek pause close two errors refused late lost size; do
        ( "$out/$kind" $one > "$out/$kind-$one.txt" 2>&1 || touch "$out/$kind-$one.failed" ) &
    done
done
wait
for f in "$out"/*.failed; do [ -e "$f" ] || continue; echo "FAILED ${f##*/}"; head -40 "${f%.failed}.txt"; bad=1; done
[ -z "${bad:-}" ]
sort -u "$out"/thread-*.txt
