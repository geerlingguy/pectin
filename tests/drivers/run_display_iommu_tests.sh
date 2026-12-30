#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root="$here/../.."
objects="${1:?missing kernel object directory}"
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
xcrun clang++ -std=c++20 -Wall -Wextra -Werror -g -O1 -fsanitize=address,undefined \
    -I"$root/drivers/video" -I"$root/drivers/display" -I"$root/kernel/runtime" -I"$root/platform/bcm2712" -I"$objects" \
    "$here/display_iommu_test.cpp" "$root/drivers/display/display_iommu.cpp" "$root/drivers/video/hevc_engine.cpp" -o "$work/check"
for case in display-first decoder-first small-bypass old-unit foreign fault changed; do "$work/check" "$case"; done
