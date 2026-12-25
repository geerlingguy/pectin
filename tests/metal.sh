#!/bin/bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
INPUTS="${PECTIN_INPUTS:-$ROOT/inputs}"
B="${1:?pass the signed bundle executable path}"
ARCH="${2:-arm64}"
WORK="$ROOT/build/tests/metal"
[[ "$ARCH" == arm64 ]] || WORK="$WORK/$ARCH"
python3 -B - "$B" <<'PYTEST'
import os, pathlib, sys
image = pathlib.Path(sys.argv[1]).read_bytes()
diagnostics = os.environ.get("PECTIN_GRAPHICS_DIAGNOSTICS", "0") == "1"
for flag in ("off", "trace", "perf_reset", "perf_frames", "present_timing"):
    path = ("/private/tmp/pectin_" + flag).encode() + b"\0"
    if (path in image) != diagnostics:
        sys.exit(f"Unexpected diagnostic flag in driver configuration: {flag}")
PYTEST
principal=$(plutil -extract NSPrincipalClass raw -o - "$(dirname "$B")/../Info.plist")
mkdir -p "$WORK/caps"
cd "$WORK"
for t in bundle_host_test texture_bindings inline_data ahead_host_test client_memory layer_caps_test ycc2p_ivars deferred_test ws_fn_test mip_host_test cs_honest_test fill_host_test copy_host_test tile_host_test ws_air_host_test swz_host_test tt_host_test caps_host_test ms_host_test lay_host_test stitch_refl_test blitall_host_test smp_host_test vst_host_test par_host_test bar_host_test p3_host_test p4_host_test reflection_host_test argument_encoder_host_test; do
  xcrun clang -arch "$ARCH" "-DPECTIN_DEVICE_CLASS=\"$principal\"" -I"$ROOT/graphics/compiler" -I"$ROOT/graphics/v3d" -fobjc-arc -g -framework Foundation -framework Metal -framework IOSurface -framework CoreVideo -framework QuartzCore "$ROOT/tests/metal/$t.m" -o "$t"
done
mkdir -p client
cp client_memory client/WindowServer
cp caps_host_test caps/WindowServer; cp caps_host_test caps/iconservicesagent; cp caps_host_test caps/com.apple.WebKit.GPU
failed=0
run() {
    local name="$1" log
    shift
    log="$name.log"
    if "$@" > "$log" 2>&1 && grep -q PASSED "$log"; then
        echo "PASS $name"
    else
        echo "FAIL $name"
        tail -10 "$log"
        failed=1
    fi
}
for t in bundle_host_test texture_bindings inline_data ahead_host_test client_memory layer_caps_test ycc2p_ivars deferred_test ws_fn_test mip_host_test cs_honest_test fill_host_test copy_host_test tile_host_test ws_air_host_test swz_host_test tt_host_test ms_host_test lay_host_test blitall_host_test smp_host_test vst_host_test par_host_test bar_host_test p3_host_test p4_host_test reflection_host_test argument_encoder_host_test; do run $t ./$t "$B"; done
run caps_app ./caps_host_test "$B"
# WindowServer never runs in Rosetta. Its buffers rely on 16 KiB pages.
[[ "$ARCH" != arm64 ]] || run client_memory_ws ./client/WindowServer "$B"
run caps_ws ./caps/WindowServer "$B"
run caps_isa ./caps/iconservicesagent "$B"
run caps_webkit ./caps/com.apple.WebKit.GPU "$B"
run stitch ./stitch_refl_test "$B" "$INPUTS/tests/fisheye_coreimage.ci.metal"
exit "$failed"
