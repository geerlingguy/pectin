#!/bin/sh
# The USB-C port as a USB device and as a USB host. The trees are Raspberry Pi's own, changed the way the firmware applies config.txt and
# cmdline.txt.
set -eu
cd "$(dirname "$0")/../.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
firmware=${2:-inputs/firmware/bcm2712-rpi-5-b.dtb}
for suite in device host port; do
    xcrun clang++ -std=c++20 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined \
        -Idrivers/usb/device -Idrivers/usb/host -Idrivers/wifi -Iplatform/bcm2712 "tests/drivers/usb_${suite}_test.cpp" -o "$work/$suite"
done
"$work/device"
"$work/host"
xcrun clang++ -std=c++20 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined \
    -Wno-c99-designator -Wno-missing-field-initializers -I"${1:?missing kernel object directory}" -Ikernel/runtime \
    -Iplatform/bcm2712 -Idrivers/usb/device -Idrivers/display -Idrivers/ethernet -Idrivers/storage -Idrivers/wifi \
    tests/drivers/usb_service_test.cpp drivers/usb/device/usb_device.cpp -o "$work/service"
"$work/service"
node=/axi/usb@480000
cases=
for source in "${firmware%/*}"/bcm2712*.dtb; do
    tree=$work/${source##*/}
    fdtoverlay -i "$source" -o "$tree.overlay" "${firmware%/*}/overlays/dwc2.dtbo"
    cp "$tree.overlay" "$tree.otg"
    fdtput -t s "$tree.otg" /chosen bootargs "$(fdtget "$source" /chosen bootargs) modules-load=dwc2,g_ether"
    for mode in peripheral host; do
        cp "$tree.otg" "$tree.$mode"
        fdtput -t s "$tree.$mode" $node dr_mode $mode
    done
    cp "$tree.overlay" "$tree.host_only"
    fdtput -t s "$tree.host_only" $node dr_mode host
    cp "$tree.host" "$tree.host_disabled"
    fdtput -t s "$tree.host_disabled" $node status disabled
    cp "$tree.peripheral" "$tree.disabled"
    fdtput -t s "$tree.disabled" $node status disabled
    cp "$tree.otg" "$tree.missing"
    fdtput -r "$tree.missing" $node
    cases="$cases $source:0 $tree.overlay:0 $tree.otg:1 $tree.host:2 $tree.host_only:2 $tree.host_disabled:0"
    cases="$cases $tree.disabled:0 $tree.missing:0 $tree.peripheral:1"
done
"$work/port" $cases
