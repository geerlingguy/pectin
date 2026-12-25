#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root="$here/../.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
xcrun clang++ -std=c++20 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined \
    -I"$root/platform/bcm2712" -I"$root/drivers/wifi" -I"$root/drivers/video" \
    "$here/hevc_identity_test.cpp" -o "$work/identity"
expect() {  # expect <accepted|refused> <device tree> <what>
    [ "$("$work/identity" "$2")" = "$1" ] || { echo "FAIL $3: not $1"; exit 1; }
}
for base in "${2%/*}"/bcm2712*rpi-*.dtb; do expect accepted "$base" "${base##*/}"; done
dtb="$work/other.dtb"
codec=/axi/codec@800000
change() { cp "$1" "$dtb"; shift; fdtput "$@"; }
change "$2" -t s "$dtb" / compatible raspberrypi,4-model-b brcm,bcm2711
expect refused "$dtb" "another chip"
change "$2" -t s "$dtb" / compatible brcm,bcm2712
expect refused "$dtb" "a chip without a board"
change "$2" -t s "$dtb" "$codec" status disabled
expect refused "$dtb" "a disabled decoder"
change "$2" -t x "$dtb" "$codec" interrupts 0 63 4
expect refused "$dtb" "another decoder interrupt"
echo 'PASS HEVC decoder on every BCM2712 board, and on no other'
