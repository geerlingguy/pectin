#!/bin/zsh
# Test steps for llama.cpp on the RX 460, run on the Pi, so that a round from
# the Mac is a short `ssh pectin-pi.local 'zsh pectin-round.sh STEP ARGS'`.
#   watch RANGES        llama-eval-callback with PECTIN_POLARIS_WATCH=RANGES
#   nan [ENV=VAL ...]   llama-eval-callback; NaN tensor count and the first one
#   text [MODEL]        llama-simple, 24 tokens, GPU then CPU
#   simple [ENV=VAL ...] llama-simple on the GPU with those variables; text and driver lines
#   bench [MODEL]       llama-bench pp128/tg64 on the GPU
#   pp [ENV=VAL ...]    llama-bench pp128 only, one repetition, with PECTIN_POLARIS_STATS=1
#   ops OP [PARAMS] [ENV=VAL ...] test-backend-ops -b MTL0 -o OP [-p PARAMS regex]: failures and the summary
#   air                 polaris-metal-test --system with MFCS_DUMP_AIR: simdgroup lines of its kernels' AIR
#   opsair OP NAME      test-backend-ops -o OP with MFCS_DUMP_AIR; allocas and their uses in kernels named *NAME*
#   opspost OP PARAMS NAME [ENV..] test-backend-ops with MFCS_DUMP_AIR_POST: failures, then non-intrinsic uses of
#                       matrices (<64 x T>) and leftover allocas/switches in the post-pass IR of kernels named *NAME*
#   airgrep NAME        allocas, memcpy/memset and matrix loads/stores/phis in /tmp/pectin-air/NAME.ll
#   dump NAME [ENV..]   llama-bench pp128 once; compile stats and code (hex) of kernels named *NAME*
#   final NGL [ENV..]   Jeff's ai-benchmarks run on the 3B Q4_K_M (pp512, pp4096, pg4096+128, tg128, -r 2),
#                       started in the background; log in /tmp/final-nglNGL.log (GPU when NGL > 0)
#   finallog NGL        progress / result table of that run
#   prof pp|tg [MODEL]  per-kernel GPU time (PECTIN_POLARIS_PROFILE=1) for pp512 or tg32, default the 3B Q4_K_M
#   stats pp|tg [MODEL] normal batched run with PECTIN_POLARIS_STATS=1 (time split: upload, record, GPU wait)
#   airpp NAME          AIR of kernels named *NAME* from a 3B pp128 run: blocks, matrix ops, allocas, barriers
#   dumppp NAME         same as dumptg for a pp128 run
#   dumptg NAME         3B Q4_K_M tg4: compile stats of all kernels and the code (hex) of the last *NAME* variant
#   llama-mm            patch ~/llama.cpp for GGML_METAL_SIMDGROUP_MM (once) and rebuild it
# MODEL defaults to the Llama 3.2 1B Q8_0 file in ~/llama.cpp. Any argument of
# the form NAME=VALUE is exported first (e.g. GGML_METAL_SIMDGROUP_MM=1).
cd ~/llama.cpp || exit 1
export PATH="/opt/homebrew/bin:/usr/local/bin:$PATH"   # cmake, for a non-login ssh shell
export GGML_METAL_DEVICE_NAME="Radeon" GGML_METAL_SIMDGROUP_REDUCTION=1 GGML_METAL_NO_RESIDENCY=1
model=llama-3.2-1b-q8_0.gguf
step=$1
shift
args=()
for a in "$@"; do
    case $a in
    [A-Z]*=*) export "$a" ;;
    *) args+=("$a") ;;
    esac
done
set -- "${args[@]}"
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
ops)
    if [ -n "$2" ]; then
        ./build/bin/test-backend-ops -b MTL0 -o $1 -p "$2" > /tmp/round-ops.log 2>&1
    else
        ./build/bin/test-backend-ops -b MTL0 -o $1 > /tmp/round-ops.log 2>&1
    fi
    echo "exit $?"
    grep -a "FAIL" /tmp/round-ops.log | head -20 | cut -c1-250
    grep -aE "tests passed|Backend MTL0|OK$" /tmp/round-ops.log | tail -3 | cut -c1-200
    echo "OK lines: $(grep -ac 'OK' /tmp/round-ops.log), FAIL lines: $(grep -ac 'FAIL' /tmp/round-ops.log)"
    grep -a "PectinPolaris\] \|error\|Assertion" /tmp/round-ops.log | head -10 | cut -c1-300
    ;;
air)
    rm -rf /tmp/pectin-air && mkdir -p /tmp/pectin-air
    MFCS_DUMP_AIR=/tmp/pectin-air ~/polaris-metal-test --system > /tmp/round-air.log 2>&1
    echo "exit $?, files: $(ls /tmp/pectin-air | wc -l)"
    grep -h "simdgroup_matrix" /tmp/pectin-air/simd_matrix.ll | cut -c1-400
    echo "===== simd_matrix body ====="
    sed -n '/^define.*@simd_matrix/,/^}/p' /tmp/pectin-air/simd_matrix.ll | head -120 | cut -c1-300
    ;;
opsair)
    rm -rf /tmp/pectin-air && mkdir -p /tmp/pectin-air
    MFCS_DUMP_AIR=/tmp/pectin-air ./build/bin/test-backend-ops -b MTL0 -o $1 > /tmp/round-opsair.log 2>&1
    echo "exit $?"
    for f in /tmp/pectin-air/*$2*.ll; do
        [ -e "$f" ] || continue
        echo "===== $(basename $f): $(wc -l < $f) lines ====="
        grep -n "alloca" $f | head -20 | cut -c1-250
        for v in $(grep -o "%[A-Za-z0-9_.]* = alloca" $f | cut -d' ' -f1 | head -8); do
            grep -n "$v\b" $f | grep -v "= alloca" | head -6 | cut -c1-250
        done
        break
    done
    ;;
opspost)
    rm -rf /tmp/pectin-post && mkdir -p /tmp/pectin-post
    MFCS_DUMP_AIR_POST=/tmp/pectin-post ./build/bin/test-backend-ops -b MTL0 -o $1 -p "$2" > /tmp/round-opspost.log 2>&1
    echo "exit $?, OK lines: $(grep -ac 'OK' /tmp/round-opspost.log), FAIL lines: $(grep -ac 'FAIL' /tmp/round-opspost.log)"
    for f in /tmp/pectin-post/*$3*.ll; do
        [ -e "$f" ] || continue
        echo "===== $(basename $f): $(wc -l < $f) lines, $(grep -c 'simdgroup_matrix_8x8_load' $f) loads, $(grep -c 'multiply_accumulate' $f) macs, $(grep -c '^[a-zA-Z0-9_.]*:' $f) blocks ====="
        grep -nE "alloca|switch " $f | head -10 | cut -c1-200
        echo "----- <64 x uses outside matrix intrinsics -----"
        grep -nE "<64 x" $f | grep -v "call .*@air.simdgroup_matrix_8x8_\(load\|multiply\|store\|init\)" | grep -v "^[0-9]*:declare" | head -40 | cut -c1-260
        break
    done
    ;;
airgrep)
    f=/tmp/pectin-air/$1.ll
    echo "===== $f: $(wc -l < $f) lines ====="
    grep -nE "alloca|llvm\.mem(cpy|set|move)|load <64|store <64|phi <64|load %\"struct.metal::simdgroup|store %\"struct.metal::simdgroup|select .*<64|insertelement <64|shufflevector <64" $f | head -60 | cut -c1-260
    ;;
dump)
    [ -n "$2" ] && model=$2
    PECTIN_POLARIS_TRACE=1 PECTIN_POLARIS_DUMP=$1 ./build/bin/llama-bench -m $model -ngl 99 -lm none -p 128 -n 0 -r 1 > /tmp/round-dump.log 2>&1
    grep -a "compiled .*$1" /tmp/round-dump.log | sort -u | cut -c1-250
    grep -a "\] DUMP" /tmp/round-dump.log | head -4
    # the last DUMP is the variant compiled for the real dispatch (the first is the 64x1x1 one made at pipeline creation)
    last=$(grep -ac "\] DUMP" /tmp/round-dump.log)
    echo "code of DUMP #$last:"
    awk -v want=$last '/\] DUMP/{n++} n==want && /\] CODE/' /tmp/round-dump.log | sed 's/.*CODE //'
    ;;
prof|stats)
    m=${2:-models/Llama-3.2-3B-Instruct-Q4_K_M.gguf}
    if [ "$1" = tg ]; then t=(-p 0 -n 32); else t=(-p 512 -n 0); fi
    if [ $step = prof ]; then export PECTIN_POLARIS_PROFILE=${PECTIN_POLARIS_PROFILE:-1}; else export PECTIN_POLARIS_STATS=1; fi
    ./build/bin/llama-bench -m $m -ngl 99 -lm none "${t[@]}" -r 1 > /tmp/round-$step.log 2>&1
    echo "exit $?"
    grep -aE "^\||error|failed|PectinPolaris\]" /tmp/round-$step.log | head -45 | cut -c1-260
    ;;
airpp)
    rm -rf /tmp/pectin-air && mkdir -p /tmp/pectin-air
    MFCS_DUMP_AIR=/tmp/pectin-air ./build/bin/llama-bench -m models/Llama-3.2-3B-Instruct-Q4_K_M.gguf -ngl 99 -lm none -p 128 -n 0 -r 1 > /tmp/round-air.log 2>&1
    f=$(ls /tmp/pectin-air/*$1*.ll | head -1)
    echo "===== $f: $(wc -l < $f) lines ====="
    grep -nE 'simdgroup_matrix|^[A-Za-z0-9_.]+:|= phi|alloca|llvm\.mem|addrspace\(3\)\*? [^,]*, align|barrier|^define|ret void|br ' $f | grep -v '^.*declare' | cut -c1-230 | head -${2:-220}
    ;;
dumptg|dumppp)
    if [ $step = dumptg ]; then t=(-p 0 -n 4); else t=(-p 128 -n 0); fi
    PECTIN_POLARIS_TRACE=1 PECTIN_POLARIS_DUMP=$1 ./build/bin/llama-bench -m models/Llama-3.2-3B-Instruct-Q4_K_M.gguf -ngl 99 -lm none "${t[@]}" -r 1 > /tmp/round-dump.log 2>&1
    grep -a "compiled " /tmp/round-dump.log | sed 's/.*compiled //' | sort -u | cut -c1-200
    last=$(grep -ac "\] DUMP" /tmp/round-dump.log)
    grep -a "\] DUMP" /tmp/round-dump.log | tail -1
    awk -v want=$last '/\] DUMP/{n++} n==want && /\] CODE/' /tmp/round-dump.log | sed 's/.*CODE //'
    ;;
llama-mm)
    f=ggml/src/ggml-metal/ggml-metal-device.m
    if ! grep -q GGML_METAL_SIMDGROUP_MM $f; then
        perl -0pi -e 's/(\n(\s*)dev->props\.has_unified_memory = )/\n$2\/\/ GGML_METAL_SIMDGROUP_MM=1: the device has 8x8 simdgroup_matrix operations\n$2if (getenv("GGML_METAL_SIMDGROUP_MM") != NULL) {\n$2    dev->props.has_simdgroup_mm = atoi(getenv("GGML_METAL_SIMDGROUP_MM")) != 0;\n$2}$1/' $f
    fi
    grep -c GGML_METAL_SIMDGROUP_MM $f
    cmake --build build -j4 --target llama-simple llama-bench llama-eval-callback test-backend-ops > /tmp/round-build.log 2>&1
    echo "build exit $?"
    tail -3 /tmp/round-build.log
    ;;
final)
    ngl=${1:-99}
    log=/tmp/final-ngl$ngl.log
    # ngl 0: -dev none keeps every op (incl. big-batch matmul offload) on the CPU
    dev=(); [ "$ngl" = 0 ] && dev=(-dev none)
    nohup ./build/bin/llama-bench -m models/Llama-3.2-3B-Instruct-Q4_K_M.gguf -n 128 -p 512,4096 -pg 4096,128 -ngl $ngl "${dev[@]}" -r 2 > $log 2>&1 < /dev/null &
    echo "started pid $! -> $log"
    ;;
finallog)
    log=/tmp/final-ngl${1:-99}.log
    grep -aE "^\||^build|error|failed|abort" $log
    pgrep -f "llama-bench -m models/Llama-3.2-3B" > /dev/null && echo "(still running)" || echo "(finished)"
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
