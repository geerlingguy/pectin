#!/bin/sh
# NVRAM on BOOT. Writes only to a temporary directory.
set -eu
cd "$(dirname "$0")/../.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
xcrun clang++ -std=c++20 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined \
    -I"${1:?missing kernel object directory}" -Ikernel/runtime -Iplatform/bcm2712 -Idrivers/nvram -Idrivers/storage \
    -Idrivers/wifi tests/drivers/nvram_host_test.cpp kernel/shim/nvram.cpp drivers/nvram/nvram_controller.cpp -o "$work/nvram"
python3 -B platform/device-tree/nvram.py "$work/nvram.bin"
if python3 -B platform/device-tree/nvram.py "$work/nvram.bin" 2>/dev/null; then exit 1; fi # never replaces one
"$work/nvram" "$work/nvram.bin"
