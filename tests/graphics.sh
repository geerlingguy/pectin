#!/bin/bash
# Exercise the V3D command encoder and compositor without a Pi.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
out="$root/build/graphics/out"
tests="$root/build/tests/graphics"
mkdir -p "$tests/out/test"
cd "$tests"
python3 -B "$root/tests/graphics/test_shaders.py"
for name in packets geometry texture_access transfer integral display damage draw pixels blend fragment_inputs blit layers resources raster arguments desktop diagnostics; do
    xcrun clang -std=c11 -O2 -Wall -Werror -fsanitize=undefined,address \
        -I"$out/generated" -I"$root/graphics/metal" -I"$root/graphics/metal/freestanding" \
        -I"$out/../mesa/src" -I"$out/mesa-build/src/broadcom/cle" "$root/tests/graphics/test_$name.c" -o "$name"
    "./$name"
done
./diagnostics disabled
ROOT="$root/graphics"
OUT="$out"
SDK="$(xcrun --sdk macosx --show-sdk-path)"
source "$ROOT/flags.sh"
read -ra libs < "$out/mesa.libs"
# Compile the command dumper only for the offline tests. Mesa's decoder
# references both packet revisions even on a V3D 7.1 device.
mesa="$out/../mesa/src/broadcom"
decoder=(-include "$root/tests/graphics/clif_output.h" -DWITH_LIBEXPAT)
xcrun clang $CFLAGS "${decoder[@]}" -c "$mesa/cle/v3d_decoder.c" -o decoder.o
xcrun clang $CFLAGS "${decoder[@]}" -c "$mesa/clif/clif_dump.c" -o clif.o
for version in 42 71; do
    xcrun clang $CFLAGS -UV3D_VERSION -DV3D_VERSION="$version" "${decoder[@]}" \
        -c "$mesa/clif/v3dx_dump.c" -o "dump$version.o"
done
xcrun clang $CFLAGS -I"$root/tests/graphics" -c "$root/tests/graphics/command_decoder.c" -o validation.o
xcrun ar rcs libdiagnostics.a validation.o decoder.o clif.o dump42.o dump71.o

# Exercise internal pass and cache operations with an offline GPU.
for name in mip_cache depth_stencil; do
    xcrun clang $CFLAGS -Wl,-dead_strip -fsanitize=address,undefined -fno-sanitize-recover=all \
        "$root/tests/graphics/test_$name.c" -o "$name" "$out/lib/libair2nir.a" \
        "$out/lib/libmfv3d.a" libdiagnostics.a "$out/lib/libpectin_mesa.a" "${libs[@]}" -framework IOKit
    "./$name"
done

# Test the translator's private comparison builder against the V3D optimizer.
llvm_config="${LLVM_CONFIG:-/opt/homebrew/opt/llvm/bin/llvm-config}"
llvm_inc="$("$llvm_config" --includedir)"
xcrun clang $CFLAGS -I"$llvm_inc" -Wl,-dead_strip "$root/tests/graphics/test_unordered.c" \
    -o unordered "$out/lib/libpectin_mesa.a" "${libs[@]}" -framework IOKit
./unordered

# Assemble a synthetic AIR module with the same LLVM used by the driver.
"$("$llvm_config" --bindir)/llvm-as" "$root/tests/graphics/air-unit/clip.ll" -o clip.bc
read -ra llvm_libs < "$out/llvm-static.libs"
# This host-only executable links the local LLVM archives.
xcrun clang $CFLAGS -mmacosx-version-min="$(sw_vers -productVersion)" -Wl,-dead_strip "$root/tests/graphics/test_clip.c" -o clip \
    "$out/lib/libair2nir.a" "$out/lib/libmfv3d.a" libdiagnostics.a "$out/lib/libpectin_mesa.a" \
    "$out/obj/mfcs_zstd_stubs.o" -L"$("$llvm_config" --libdir)" "${llvm_libs[@]}" "${libs[@]}" -framework IOKit
./clip

for name in register_intervals byte_dot v3d71_cl mfws; do
    xcrun clang $CFLAGS -fsanitize=address,undefined -fno-sanitize-recover=all "$root/tests/graphics/test_$name.c" -o "$name" \
        "$out/lib/libmfv3d.a" libdiagnostics.a "$out/lib/libpectin_mesa.a" "${libs[@]}" -framework IOKit
    if [[ "$name" == mfws ]]; then
        python3 -B - <<'REPLAY'
import subprocess
import tempfile
with tempfile.TemporaryDirectory(dir=".") as cache:
    for mode in ("--cold", "--warm"):
        subprocess.run(["./mfws", mode, cache], check=True)
REPLAY
    else
        "./$name"
    fi
done
