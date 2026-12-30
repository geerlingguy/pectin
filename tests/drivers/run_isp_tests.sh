#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root="$here/../.."
objects="${1:?missing kernel object directory}"
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
flags="-Wall -Wextra -Werror -g -fsanitize=address,undefined"
xcrun clang++ -std=c++20 $flags -O2 -I"$root/drivers/video" \
    "$here/isp_tiles_test.cpp" "$root/drivers/video/isp_tiles.cpp" -o "$work/tiles"
xcrun clang $flags -std=c11 -O1 -c "$root/drivers/video/hevc_layout.c" -o "$work/layout.o"
xcrun clang++ -std=c++20 $flags -O1 -I"$root/drivers/video" -I"$root/drivers/gpu" -I"$root/kernel/runtime" \
    -I"$root/platform/bcm2712" -I"$objects" "$here/hevc_convert_test.cpp" "$root/drivers/video/hevc_service.cpp" \
    "$root/drivers/video/isp_tiles.cpp" "$work/layout.o" -o "$work/convert"
"$work/tiles"
"$work/convert"
