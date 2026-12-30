#!/bin/sh
set -eu
cd "$(dirname "$0")/../.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
objects=${1:?missing kernel object directory}
shift
set -- -I"$objects" -Ikernel/runtime -Iplatform/bcm2712
for path in drivers/* drivers/storage/*/ drivers/usb/*/; do
    if test -d "$path"; then set -- "$@" -I"$path"; fi
done
xcrun clang++ -std=c++20 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined \
    "$@" tests/drivers/startup_host_test.cpp -o "$work/startup"
xcrun clang++ -std=c++20 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -DFILLED_SLOT \
    "$@" tests/drivers/startup_host_test.cpp -o "$work/startup-addon"
for scenario in normal unavailable absent disabled wrong; do
    "$work/startup" "$scenario"
    "$work/startup-addon" "$scenario"
done
xcrun clang++ -std=c++20 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined \
    "$@" tests/drivers/rp1_service_test.cpp -o "$work/rp1"
for order in usb board off; do "$work/rp1" "$order"; done
