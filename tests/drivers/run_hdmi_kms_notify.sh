#!/bin/sh
# Requires Apple silicon for the ARM64 barrier in the mode setter.
set -eu
cd "$(dirname "$0")/../.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
compiler=${CXX:-clang++}
set -- -std=c++20 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined \
    -fno-sanitize-recover=all -Itests/drivers/hdmi_kms_mock -Idrivers/display -Idrivers/audio \
    -Iplatform/bcm2712 tests/drivers/hdmi_kms_notify_test.cpp
"$compiler" "$@" drivers/display/hdmi_kms_bcm2712.cpp -o "$work/check"
"$compiler" "$@" -DPECTIN_KMS_FORCE_REJECTION -o "$work/forced"
for port in 0 1; do
    "$work/check" 82 "$port" -1
    for chip in 83 84; do
        for bank in -1 0 1 2 3 4 5 6 7 8 9; do
            "$work/check" "$chip" "$port" "$bank"
        done
        "$work/forced" "$chip" "$port" -1
    done
done
"$compiler" -std=c++20 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -Idrivers/display \
    tests/drivers/sink_handshake_test.cpp -o "$work/handshake"
"$work/handshake"
echo "PASS HDMI callback rejection, ordering and lock ownership on C0/D0 and both ports"
