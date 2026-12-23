#!/bin/bash
# Compile only the Mesa libraries needed by the VideoCore VII driver, for arm64 or x86_64.
set -euo pipefail
ARCH="${1:-arm64}"
PROJECT="$(cd "$(dirname "$0")/../.." && pwd)"
ROOT="$PROJECT/build/graphics"
INPUTS="${PECTIN_INPUTS:-$PROJECT/inputs}"
DEPS="$PROJECT/third_party/mesa"
ARCHIVE="$INPUTS/mesa-26.3.2.tar.xz"
MESA="$ROOT/mesa"
OUT="$ROOT/out"
[[ "$ARCH" == arm64 ]] || OUT="$ROOT/$ARCH"
mkdir -p "$ROOT"
hash=$(shasum -a 256 "$ARCHIVE" | cut -d' ' -f1)
test "$hash" = a517285df253e605b5f5cb3ed600c2b2d44540e32ce46aa118d244bec89b103d || { echo "Unexpected Mesa 26.3.2 archive" >&2; exit 1; }
patches=("$DEPS"/patches/{render,register-pressure,byte-dot,large-shaders}.patch)
revision=$(cat "${patches[@]}" | shasum -a 256 | cut -d' ' -f1)
if [[ ! -f "$MESA/.revision" || "$(cat "$MESA/.revision")" != "$revision" ]]; then
    tmp=$(mktemp -d "$ROOT/.mesa.XXXXXX")
    trap 'rm -rf "$tmp"' EXIT
    tar -xf "$ARCHIVE" -C "$tmp" --strip-components 1
    for patch in "${patches[@]}"; do
        (cd "$tmp" && git apply --whitespace=nowarn -p1 < "$patch")
    done
    echo "$revision" > "$tmp/.revision"
    rm -rf "$MESA" "$ROOT"/*/mesa-build
    mv "$tmp" "$MESA"
    trap - EXIT
fi
BUILD="$OUT/mesa-build"
OUTLIB="$OUT/lib"
SDK="$(xcrun --sdk macosx --show-sdk-path)"
CC="$(xcrun -f clang)"
CXX="$(xcrun -f clang++)"
AR="$(xcrun -f ar)"
export SDKROOT="$SDK"

# Mesa's code generators need mako (+ packaging/yaml). They are vendored, not installed.
export PYTHONPATH="$INPUTS/pydeps${PYTHONPATH:+:$PYTHONPATH}"

mkdir -p "$OUTLIB"
NATIVE="$OUT/macos-arm64.native"
machine=(--native-file "$NATIVE")
cat > "$NATIVE" <<EOF
[binaries]
c = '$CC'
cpp = '$CXX'
objc = '$CC'
ar = '$AR'
pkg-config = '/usr/bin/false'
[built-in options]
c_args = ['-arch', '$ARCH', '-mmacosx-version-min=15.0', '-isysroot', '$SDK', '-I$DEPS/compat/include']
cpp_args = ['-arch', '$ARCH', '-mmacosx-version-min=15.0', '-isysroot', '$SDK', '-I$DEPS/compat/include']
c_link_args = ['-arch', '$ARCH', '-mmacosx-version-min=15.0', '-isysroot', '$SDK']
cpp_link_args = ['-arch', '$ARCH', '-mmacosx-version-min=15.0', '-isysroot', '$SDK']
objc_args = ['-arch', '$ARCH', '-mmacosx-version-min=15.0', '-isysroot', '$SDK']
objc_link_args = ['-arch', '$ARCH', '-mmacosx-version-min=15.0', '-isysroot', '$SDK']
EOF
if [[ "$ARCH" != arm64 ]]; then
    { cat "$NATIVE"; printf '%s\n' '[host_machine]' "system = 'darwin'" "cpu_family = '$ARCH'" "cpu = '$ARCH'" "endian = 'little'"; } > "$OUT/cross"
    machine=(--cross-file "$OUT/cross")
fi

if [ ! -f "$BUILD/build.ninja" ]; then
  rm -rf "$BUILD"
  meson setup "$BUILD" "$MESA" "${machine[@]}" --wrap-mode=nodownload \
    -Dbuildtype=debugoptimized -Db_ndebug=true \
    -Dvulkan-drivers=broadcom -Dgallium-drivers= -Dllvm=disabled -Dplatforms= \
    -Dglx=disabled -Degl=disabled -Dgbm=disabled -Dopengl=false -Dgles1=disabled -Dgles2=disabled \
    -Dvulkan-layers= -Dtools= -Dzstd=disabled -Dexpat=enabled -Dxmlconfig=disabled \
    -Dlibunwind=disabled -Dlmsensors=disabled -Dvalgrind=disabled -Dbuild-tests=false \
    -Dvideo-codecs= -Dperfetto=false
fi

# Only the pieces we need; the v3dv Vulkan driver itself is not built (it needs libdrm).
TARGETS=(
  src/broadcom/libbroadcom_v3d.a
  src/broadcom/compiler/libbroadcom_compiler.a
  src/broadcom/qpu/libbroadcom_qpu.a
  src/broadcom/libbroadcom-v71.a
  src/broadcom/libbroadcom-v42.a
  src/broadcom/cle/libbroadcom_cle.a
  src/broadcom/libv3d_neon.a
  src/compiler/nir/libnir.a
  src/compiler/libcompiler.a
  src/compiler/spirv/libvtn.a
  src/util/libmesa_util.a
  src/util/blake3/libblake3.a
  src/c11/impl/libmesa_util_c11.a
)
ninja -C "$BUILD" "${TARGETS[@]}"

# One fat archive is easier to link into the bundle and the tests.
COMBINED="$OUTLIB/libpectin_mesa.a"
rm -f "$COMBINED"
TMP="$(mktemp -d "$OUT/.ar.XXXXXX")"
i=0
for t in "${TARGETS[@]}"; do
  [ "$t" = "src/broadcom/libbroadcom_v3d.a" ] && continue   # link_whole duplicate of the parts
  i=$((i+1)); d="$TMP/$i"; mkdir -p "$d"
  (cd "$d" && "$AR" x "$BUILD/$t")
  for o in "$d"/*.o; do mv "$o" "$d/${i}_$(basename "$o")"; done
done
# libbroadcom_v3d's own objects (clif_dump, device_info, debug, util)
i=$((i+1)); d="$TMP/$i"; mkdir -p "$d"
(cd "$d" && "$AR" x "$BUILD/src/broadcom/libbroadcom_v3d.a")
for o in "$d"/*.o; do
  case "$(basename "$o")" in
    clif_clif_dump.c.o|common_v3d_device_info.c.o|common_v3d_debug.c.o|common_v3d_util.c.o) mv "$o" "$d/${i}_$(basename "$o")";;
    *) rm -f "$o";;
  esac
done
find "$TMP" -name '*.o' -print0 | xargs -0 "$AR" rcs "$COMBINED"
rm -rf "$TMP"

# Include flags for consumers.
cat > "$OUT/mesa.flags" <<EOF
-I$DEPS/compat/include -I$MESA/include -I$MESA/src -I$MESA/src/broadcom -I$MESA/src/broadcom/cle
-I$MESA/src/compiler/nir -I$MESA/src/gallium/include -I$MESA/src/mesa
-I$BUILD/src -I$BUILD/src/broadcom -I$BUILD/src/broadcom/cle -I$BUILD/src/compiler -I$BUILD/src/compiler/nir
EOF
echo "-lexpat -lz -lc++" > "$OUT/mesa.libs"
echo "OK: $COMBINED ($(du -h "$COMBINED" | cut -f1))"
