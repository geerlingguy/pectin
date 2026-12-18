#!/bin/sh
# Build pectin-amdgpu on an Apple silicon Mac (or on the Pi with the Command Line Tools).
# Usage: tools/graphics/amdgpu/build.sh [output]
set -eu
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../../.." && pwd)
out=${1:-"$root/build/pectin-amdgpu"}
obj=$(mktemp -d)
trap 'rm -rf "$obj"' EXIT
mkdir -p "$(dirname "$out")"
flags="-O2 -Wall -Wextra -arch arm64 -mmacosx-version-min=14.0 -I$here/shim -I$root/drivers/pci -I$here"
xcrun clang++ -std=c++20 $flags -c "$here/pectin_amdgpu.cpp" -o "$obj/main.o"
xcrun clang++ -std=c++20 $flags -c "$root/drivers/pci/atom_bios.cpp" -o "$obj/atom_bios.o"
xcrun clang++ -std=c++20 $flags -c "$here/gfx8.cpp" -o "$obj/gfx8.o"
xcrun clang++ -std=c++20 -fobjc-arc $flags -c "$here/desktop_mac.mm" -o "$obj/desktop.o"
# Power management: Linux v6.18 SMU7 powerplay, fetched (checksummed) on first build.
linux="$root/build/linux-pm-v6.18"
"$here/pm/fetch.sh" "$linux"
amd="$linux/drivers/gpu/drm/amd"
pminc="-I$here/pm/shim -I$here/pm -I$amd/pm/powerplay/inc -I$amd/pm/powerplay/hwmgr -I$amd/pm/powerplay/smumgr \
    -I$amd/include -I$amd/include/asic_reg -I$linux/include"
pmobj=""
for src in "$amd"/pm/powerplay/hwmgr/*.c "$amd"/pm/powerplay/smumgr/*.c "$here"/pm/pectin_pm.c "$here"/pm/pectin_pm_dump.c \
    "$here"/pm/stubs_other.c; do
    o="$obj/pm_$(basename "$src" .c).o"
    xcrun clang -std=gnu11 -O2 -w -arch arm64 -mmacosx-version-min=14.0 $pminc -c "$src" -o "$o"
    pmobj="$pmobj $o"
done
xcrun clang++ -arch arm64 -mmacosx-version-min=14.0 "$obj/main.o" "$obj/atom_bios.o" "$obj/gfx8.o" "$obj/desktop.o" $pmobj \
    -framework IOKit -framework CoreFoundation -framework Foundation -framework CoreGraphics \
    -framework CoreMedia -framework CoreVideo -framework ScreenCaptureKit -o "$out"
codesign -s - -f "$out" >/dev/null 2>&1 || true
echo "built $out"
