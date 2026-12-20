#!/bin/sh
set -eu
cd "$(dirname "$0")/../.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
xcrun clang++ -std=c++20 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined \
  -Idrivers/gpio -Idrivers/i2c -Idrivers/spi -Idrivers/serial -Idrivers/wifi -Iplatform/bcm2712 \
  tests/drivers/header_test.cpp -o "$work/header"
"$work/header"
xcrun clang++ -std=c++20 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined \
  -Idrivers/wifi -Iplatform/bcm2712 tests/drivers/header_tree_test.cpp kernel/shim/console.cpp -o "$work/tree"
xcrun clang++ -std=c++20 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined \
  -Idrivers/gpio -Iplatform/bcm2712 tests/drivers/rp1_test.cpp -o "$work/rp1"
"$work/rp1"
firmware=${2:-inputs/firmware/bcm2712-rpi-5-b.dtb}
root=/axi/pcie@1000120000/rp1
for source in "${firmware%/*}"/bcm2712*.dtb; do
    cp "$source" "$work/on"
    for node in serial@30000 i2c@74000 spi@50000; do
        fdtput -t s "$work/on" "$root/$node" status okay
    done
    cp "$work/on" "$work/debug"
    fdtput -t s "$work/debug" /aliases console "$root/serial@30000"
    cp "$work/on" "$work/conflict"
    fdtput -t s "$work/conflict" "$root/serial@3c000" status okay
    cp "$work/on" "$work/miswired"
    fdtput -t x "$work/miswired" "$root/serial@30000" pinctrl-0 0
    cp "$work/on" "$work/disabled"
    fdtput -t s "$work/disabled" /soc@107c000000/serial@7d001000 status disabled
    for target in on debug disabled; do
        fdtput -t s "$work/$target" /chosen bootargs "console=serial0,115200 quiet root=PARTUUID=11111111-2222-3333-4444-555555555555"
    done
    "$work/tree" "$source" "$work/on" "$work/debug" "$work/conflict" "$work/miswired" "$work/disabled"
    echo "PASS ${source##*/} header configuration"
done
