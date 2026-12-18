#!/bin/zsh
# Test steps for llama.cpp on the RX 460, run on the Pi, so that a round from
# the Mac is a short `ssh pectin-pi.local 'zsh pectin-round.sh STEP ARGS'`.
#   watch RANGES        llama-eval-callback with PECTIN_POLARIS_WATCH=RANGES
#   nan [ENV=VAL ...]   llama-eval-callback; NaN tensor count and the first one
#   text [MODEL]        llama-simple, 24 tokens, GPU then CPU
#   simple [ENV=VAL ...] llama-simple on the GPU with those variables; text and driver lines
#   bench [MODEL]       llama-bench pp128/tg64 on the GPU
#   pp [ENV=VAL ...]    llama-bench pp128 only, one repetition, with PECTIN_POLARIS_STATS=1
# MODEL defaults to the Llama 3.2 1B Q8_0 file in ~/llama.cpp.
cd ~/llama.cpp || exit 1
export GGML_METAL_DEVICE_NAME="RX 460" GGML_METAL_SIMDGROUP_REDUCTION=1 GGML_METAL_NO_RESIDENCY=1
model=llama-3.2-1b-q8_0.gguf
step=$1
shift
case $step in
watch)
    PECTIN_POLARIS_WATCH=$1 ./build/bin/llama-eval-callback -m $model -ngl 99 -p "The capital" -n 1 > /tmp/round-watch.log 2>&1
    grep "PectinPolaris\] " /tmp/round-watch.log | head -16 | cut -c1-300
    echo "NaN tensors: $(grep -c 'sum = nan' /tmp/round-watch.log)"
    ;;
nan)
    for kv in "$@"; do export "$kv"; done
    ./build/bin/llama-eval-callback -m $model -ngl 99 -p "The capital" -n 1 > /tmp/round-nan.log 2>&1
    echo "exit $?, NaN tensors: $(grep -c 'sum = nan' /tmp/round-nan.log)"
    grep -B30 -m1 "sum = nan" /tmp/round-nan.log | grep cb_eval | tail -1 | cut -c1-200
    grep "PectinPolaris\] " /tmp/round-nan.log | head -16 | cut -c1-300
    ;;
text)
    [ -n "$1" ] && model=$1
    echo "===== GPU ====="
    ./build/bin/llama-simple -m $model -n 24 -ngl 99 "The capital of France is" 2>/dev/null
    echo
    echo "===== CPU ====="
    ./build/bin/llama-simple -m $model -n 24 -ngl 0 "The capital of France is" 2>/dev/null
    echo
    ;;
simple)
    for kv in "$@"; do export "$kv"; done
    ./build/bin/llama-simple -m $model -n 16 -ngl 99 "The capital of France is" > /tmp/round-simple.log 2>&1
    echo "exit $?"
    grep -a "France" /tmp/round-simple.log | head -2 | cut -c1-200
    grep -a "PectinPolaris\] " /tmp/round-simple.log | head -60 | cut -c1-300
    ;;
pp)
    for kv in "$@"; do export "$kv"; done
    PECTIN_POLARIS_STATS=1 ./build/bin/llama-bench -m $model -ngl 99 -lm none -p 128 -n 0 -r 1 > /tmp/round-pp.log 2>&1
    grep -aE "^\||error|failed|PectinPolaris\]" /tmp/round-pp.log | cut -c1-300
    ;;
bench)
    [ -n "$1" ] && model=$1
    ./build/bin/llama-bench -m $model -ngl 99 -lm none -p 128 -n 64 2>&1 | grep -E "^\||error|failed"
    ;;
*)
    echo "unknown step $step"
    exit 1
    ;;
esac
