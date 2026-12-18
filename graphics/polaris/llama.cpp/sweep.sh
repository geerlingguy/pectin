#!/bin/bash
# Compiles every ggml Metal kernel for the RX 460 on the Mac, without running
# anything, and lists the ones PectinPolaris can't translate yet.
#
#   graphics/polaris/llama.cpp/sweep.sh GGML_SRC
#
# GGML_SRC is a llama.cpp checkout's ggml/src directory (it needs ggml-common.h
# and ggml-metal/). Apple's Metal compiler turns each kernels/*.metal file into
# AIR, as Metal does on the Pi, then pectin-aco --all compiles every kernel in
# it. Needs Xcode and a built build/pectin-aco/pectin-aco.
set -euo pipefail

SRC="${1:?usage: sweep.sh LLAMA_CPP/ggml/src}"
PROJECT="$(cd "$(dirname "$0")/../../.." && pwd)"
ACO="$PROJECT/build/pectin-aco/pectin-aco"
OUT="$PROJECT/build/ggml-sweep"
[ -x "$ACO" ] || { echo "build pectin-aco first (tools/graphics/amdgpu/aco/build.sh)" >&2; exit 1; }
[ -f "$SRC/ggml-common.h" ] && [ -d "$SRC/ggml-metal/kernels" ] || { echo "$SRC is not ggml/src" >&2; exit 1; }
rm -rf "$OUT"
mkdir -p "$OUT"

for f in "$SRC"/ggml-metal/kernels/*.metal; do
    name="$(basename "$f" .metal)"
    case "$name" in
        *_tensor) continue ;;            # needs the tensor API, not offered by PectinPolaris
        fa_common|fa_vec_common) continue ;;  # included by the fa_* files
    esac
    if ! xcrun -sdk macosx metal -std=metal4.0 -I "$SRC" -I "$SRC/ggml-metal" -I "$SRC/ggml-metal/kernels" \
            -c "$f" -o "$OUT/$name.air" 2> "$OUT/$name.metal.log"; then
        echo "Apple's Metal compiler failed on $name.metal (see $OUT/$name.metal.log)"
        if [ -z "${shown:-}" ]; then head -5 "$OUT/$name.metal.log" | sed 's/^/    /'; shown=1; fi
        continue
    fi
    "$ACO" --air "$OUT/$name.air" --all > "$OUT/$name.log" 2>&1 || true
    tail -1 "$OUT/$name.log" | sed "s/^/$name: /"
done

cat "$OUT"/*.log | grep '^FAIL ' > "$OUT/failures.txt" || true
total=$(cat "$OUT"/*.log | grep -c '^OK ' || true)
bad=$(wc -l < "$OUT/failures.txt" | tr -d ' ')

echo
echo "===== Results ====="
echo "Most common reasons (count, reason):"
sed 's/^FAIL [^:]*: //' "$OUT/failures.txt" | sed 's/%[a-zA-Z0-9_.]* = /%x = /' | cut -c1-140 | sort | uniq -c | sort -rn | head -25
echo
echo "RESULT: $total kernels compiled, $bad failed (all failures in build/ggml-sweep/failures.txt)"
