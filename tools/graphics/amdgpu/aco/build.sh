#!/bin/bash
# Build pectin-aco, the Metal-kernel compiler for Polaris GPUs, on the Mac.
#
# It is a development tool, not part of the Metal plug-in: Pectin's own
# translator (graphics/compiler/air2nir.c) turns AIR into NIR, and Mesa's ACO
# compiler turns that into GCN 3 code. Mesa is the same pinned 26.3.2 archive
# and patches as third_party/mesa/build.sh plus amd-compiler.patch, unpacked
# and built in build/pectin-aco so the plug-in's Mesa build is not touched.
# LLVM comes from Homebrew (LLVM_CONFIG), as for graphics/build.sh.
set -euo pipefail
PROJECT="$(cd "$(dirname "$0")/../../../.." && pwd)"
HERE="$PROJECT/tools/graphics/amdgpu/aco"
ROOT="$PROJECT/build/pectin-aco"
INPUTS="${PECTIN_INPUTS:-$PROJECT/inputs}"
DEPS="$PROJECT/third_party/mesa"
ARCHIVE="$INPUTS/mesa-26.3.2.tar.xz"
MESA="$ROOT/mesa"
BUILD="$ROOT/mesa-build"
OBJ="$ROOT/obj"
mkdir -p "$ROOT" "$OBJ"

test -f "$ARCHIVE" || { echo "Missing $ARCHIVE (set PECTIN_INPUTS to the prepared inputs directory)" >&2; exit 1; }
hash=$(shasum -a 256 "$ARCHIVE" | cut -d' ' -f1)
test "$hash" = a517285df253e605b5f5cb3ed600c2b2d44540e32ce46aa118d244bec89b103d || { echo "Unexpected Mesa 26.3.2 archive" >&2; exit 1; }
patches=("$DEPS"/patches/{render,register-pressure,byte-dot,amd-compiler}.patch)
revision=$(cat "${patches[@]}" | shasum -a 256 | cut -d' ' -f1)
if [[ ! -f "$MESA/.revision" || "$(cat "$MESA/.revision")" != "$revision" ]]; then
    tmp=$(mktemp -d "$ROOT/.mesa.XXXXXX")
    trap 'rm -rf "$tmp"' EXIT
    tar -xf "$ARCHIVE" -C "$tmp" --strip-components 1
    # The ceiling keeps git from treating the unpacked tree as part of this
    # checkout, which makes `git apply` skip files it considers outside it.
    for patch in "${patches[@]}"; do
        (cd "$tmp" && GIT_CEILING_DIRECTORIES="$ROOT" git apply --whitespace=nowarn -p1 < "$patch")
    done
    echo "$revision" > "$tmp/.revision"
    rm -rf "$MESA" "$BUILD"
    mv "$tmp" "$MESA"
    trap - EXIT
fi

export PYTHONPATH="$INPUTS/pydeps${PYTHONPATH:+:$PYTHONPATH}"
LLVM_CONFIG="${LLVM_CONFIG:-/opt/homebrew/opt/llvm/bin/llvm-config}"
if command -v xcrun >/dev/null; then
    SDK="$(xcrun --sdk macosx --show-sdk-path)"
    CC="$(xcrun -f clang)"
    CXX="$(xcrun -f clang++)"
    export SDKROOT="$SDK"
    ARCH=(-arch arm64 -mmacosx-version-min=15.0 -isysroot "$SDK")
    # HAVE_TSERVER: addrlib's portable build. Without it, __APPLE__ selects
    # headers from Apple's own AMD driver (addrExtDef.h) that Mesa doesn't ship.
    NATIVE="$ROOT/macos-arm64.native"
    cat > "$NATIVE" <<EOF
[binaries]
c = '$CC'
cpp = '$CXX'
objc = '$CC'
ar = '$(xcrun -f ar)'
pkg-config = '/usr/bin/false'
[built-in options]
c_args = ['-arch', 'arm64', '-mmacosx-version-min=15.0', '-isysroot', '$SDK', '-I$DEPS/compat/include', '-DHAVE_TSERVER']
cpp_args = ['-arch', 'arm64', '-mmacosx-version-min=15.0', '-isysroot', '$SDK', '-I$DEPS/compat/include', '-DHAVE_TSERVER']
c_link_args = ['-arch', 'arm64', '-mmacosx-version-min=15.0', '-isysroot', '$SDK']
cpp_link_args = ['-arch', 'arm64', '-mmacosx-version-min=15.0', '-isysroot', '$SDK']
objc_args = ['-arch', 'arm64', '-mmacosx-version-min=15.0', '-isysroot', '$SDK']
objc_link_args = ['-arch', 'arm64', '-mmacosx-version-min=15.0', '-isysroot', '$SDK']
EOF
    NATIVE_ARGS=(--native-file "$NATIVE")
    COMPAT=(-I"$DEPS/compat/include")
else
    CC="${CC:-cc}"
    CXX="${CXX:-c++}"
    ARCH=()
    NATIVE_ARGS=()
    COMPAT=()
fi

# Reconfigure when the native file (compiler flags) changed since the last setup.
config="$(cat "${NATIVE:-/dev/null}" 2>/dev/null; echo "$revision")"
if [ ! -f "$BUILD/build.ninja" ] || [ "${1:-}" = "--reconfigure" ] || [ "$(cat "$BUILD/.pectin-config" 2>/dev/null)" != "$config" ]; then
    rm -rf "$BUILD"
    meson setup "$BUILD" "$MESA" "${NATIVE_ARGS[@]}" --wrap-mode=nodownload \
        -Dbuildtype=debugoptimized -Db_ndebug=true -Damd-compiler=true -Damd-use-llvm=false \
        -Dvulkan-drivers=broadcom -Dgallium-drivers= -Dllvm=disabled -Dplatforms= \
        -Dglx=disabled -Degl=disabled -Dgbm=disabled -Dopengl=false -Dgles1=disabled -Dgles2=disabled \
        -Dvulkan-layers= -Dtools= -Dzstd=disabled -Dexpat=enabled -Dxmlconfig=disabled \
        -Dlibunwind=disabled -Dlmsensors=disabled -Dvalgrind=disabled -Dbuild-tests=false \
        -Dvideo-codecs= -Dperfetto=false
    printf '%s' "$config" > "$BUILD/.pectin-config"
fi
LIBS=(
    src/amd/compiler/libaco.a
    src/amd/common/libamd_common.a
    src/amd/addrlib/libaddrlib.a
    src/compiler/nir/libnir.a
    src/compiler/libcompiler.a
    src/util/libmesa_util.a
    src/util/blake3/libblake3.a
    src/c11/impl/libmesa_util_c11.a
)
ninja -C "$BUILD" "${LIBS[@]}"

# Mesa's own configuration macros, as meson passed them to amd/common.
DEFS=()
while IFS= read -r d; do DEFS+=("$d"); done < <(python3 - "$BUILD/compile_commands.json" <<'PY'
import json, shlex, sys
for e in json.load(open(sys.argv[1])):
    if "src/amd/common/ac_" in e["file"] and e["file"].endswith(".c"):
        args = e.get("arguments") or shlex.split(e["command"])
        print("\n".join(a for a in args if a.startswith("-D")))
        break
PY
)
INC=(
    "${COMPAT[@]}" -I"$PROJECT/graphics/compiler" -I"$PROJECT/graphics/v3d" -I"$PROJECT/tools/graphics/amdgpu"
    -I"$MESA/include" -I"$MESA/src" -I"$MESA/src/compiler" -I"$MESA/src/compiler/nir" -I"$MESA/src/gallium/include"
    -I"$MESA/src/mesa" -I"$MESA/src/amd" -I"$MESA/src/amd/common" -I"$MESA/src/amd/common/nir"
    -I"$MESA/src/amd/compiler" -I"$BUILD/src" -I"$BUILD/src/compiler" -I"$BUILD/src/compiler/nir"
    -I"$BUILD/src/amd/common" -I"$BUILD/src/amd/compiler"
)
LLVM_INC="$("$LLVM_CONFIG" --includedir)"
LLVM_LIB="$("$LLVM_CONFIG" --libdir)"
CFLAGS=("${ARCH[@]}" -O2 -g -std=gnu11 -Wall -Wno-unused-function -Wno-missing-field-initializers "${DEFS[@]}" "${INC[@]}")
"$CC" "${CFLAGS[@]}" -I"$LLVM_INC" -c "$PROJECT/graphics/compiler/air2nir.c" -o "$OBJ/air2nir.o"
"$CXX" "${ARCH[@]}" -O2 -g -std=c++17 -fno-rtti -fno-exceptions -DNDEBUG -I"$LLVM_INC" \
    -c "$PROJECT/graphics/compiler/air2nir_passes.cpp" -o "$OBJ/air2nir_passes.o"
"$CC" "${CFLAGS[@]}" -c "$MESA/src/amd/common/amdgpu_devices.c" -o "$OBJ/amdgpu_devices.o"
"$CC" "${CFLAGS[@]}" -c "$HERE/paco_compile.c" -o "$OBJ/paco_compile.o"
# the RX 580 compositor's kernels: mfws's fragment shaders (graphics/compositor) as compute kernels
"$CC" "${CFLAGS[@]}" -I"$PROJECT/graphics/compositor" -c "$PROJECT/graphics/polaris/mfws_polaris.c" -o "$OBJ/mfws_polaris.o"
# QuartzCore's AIR vertex/fragment shaders as RX 580 compute kernels (graphics/polaris/air_polaris.c)
"$CC" "${CFLAGS[@]}" -I"$PROJECT/graphics/compositor" -c "$PROJECT/graphics/polaris/air_polaris.c" -o "$OBJ/air_polaris.o"
"$CC" "${CFLAGS[@]}" -I"$LLVM_INC" -c "$HERE/pectin_aco.c" -o "$OBJ/pectin_aco.o"
# libpaco.a: the compiler without its command line, for the PectinPolaris
# Metal plug-in (graphics/polaris/build.sh), with the Mesa archives it needs
# listed in mesa.libs.
rm -f "$ROOT/libpaco.a"
"$(command -v xcrun >/dev/null && xcrun -f ar || echo ar)" rcs "$ROOT/libpaco.a" "$OBJ/paco_compile.o" "$OBJ/mfws_polaris.o" "$OBJ/air_polaris.o" "$OBJ/air2nir.o" \
    "$OBJ/air2nir_passes.o" "$OBJ/amdgpu_devices.o"
printf '%s\n' "${LIBS[@]/#/$BUILD/}" > "$ROOT/mesa.libs"
"$CXX" "${ARCH[@]}" -o "$PROJECT/build/pectin-aco/pectin-aco" "$OBJ/pectin_aco.o" "$OBJ/paco_compile.o" "$OBJ/mfws_polaris.o" \
    "$OBJ/air_polaris.o" "$OBJ/air2nir.o" \
    "$OBJ/air2nir_passes.o" "$OBJ/amdgpu_devices.o" "${LIBS[@]/#/$BUILD/}" \
    -L"$LLVM_LIB" $("$LLVM_CONFIG" --link-shared --libs) -Wl,-rpath,"$LLVM_LIB" -lexpat -lz -lpthread -lm
echo "built $ROOT/pectin-aco"
# the RX 580 compositor kernels for common draw kinds: each must compile without scratch
"$ROOT/pectin-aco" --mfws
# the RX 580 AIR draw kernels (QuartzCore-like vertex + fragment shaders): each must compile without scratch
"$ROOT/pectin-aco" --airp
