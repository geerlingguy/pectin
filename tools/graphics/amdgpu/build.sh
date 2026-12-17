#!/bin/sh
# Build pectin-amdgpu on an Apple silicon Mac (or on the Pi with the Command Line Tools).
# Usage: tools/graphics/amdgpu/build.sh [output]
set -eu
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../../.." && pwd)
out=${1:-"$root/build/pectin-amdgpu"}
mkdir -p "$(dirname "$out")"
xcrun clang++ -std=c++20 -O2 -Wall -Wextra -arch arm64 -mmacosx-version-min=14.0 \
    -I"$here/shim" -I"$root/drivers/pci" \
    "$here/pectin_amdgpu.cpp" "$root/drivers/pci/atom_bios.cpp" \
    -framework IOKit -framework CoreFoundation -o "$out"
codesign -s - -f "$out" >/dev/null 2>&1 || true
echo "built $out"
