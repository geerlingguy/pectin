#!/bin/sh
# Host tests for boot_device.cpp (startup drive selection). The firmware FDTs are the real
# Raspberry Pi 5 bcm2712-rpi-5-b.dtb plus the /chosen bootargs and /chosen/bootloader nodes the
# Pi firmware adds at boot (documented properties), compiled with dtc.
#   sh tests/drivers/run_bootdev_tests.sh <kext build dir> <bcm2712-rpi-5-b.dtb>
# Needs Apple clang++ (host) and dtc. Writes only to a temporary directory.
set -u
H=$(cd "$(dirname "$0")" && pwd); SRC=$(dirname "$H")
OBJ=${1:?usage: run_bootdev_tests.sh <kext build dir> <bcm2712-rpi-5-b.dtb>}
DTB=${2:?usage: run_bootdev_tests.sh <kext build dir> <bcm2712-rpi-5-b.dtb>}
W=$(mktemp -d); trap 'rm -rf "$W"' EXIT
/usr/bin/clang++ -std=c++20 -O1 -g -fsanitize=address,undefined -w -I "$SRC/../kernel/runtime" -I "$SRC/../platform/bcm2712" \
    -I "$SRC/../drivers/storage" -I "$SRC/../drivers/storage/nvme" \
    -I "$SRC/../drivers/wifi" -I "$SRC/../drivers/video" -I "$SRC/../drivers/ethernet" -I "$OBJ" \
    "$H/bootdev_host_test.cpp" "$SRC/../drivers/storage/boot_device.cpp" -o "$W/bdtest" || exit 1
dtc -q -I dtb -O dts -o "$W/base.dts" "$DTB" || exit 1
ROOT=d783299b-efe0-43b3-a507-b8c17eda6147
ROOTU=D783299B-EFE0-43B3-A507-B8C17EDA6147
OTHER=471e34f4-86b2-4834-a009-65c6f35fa42a
fw() {  # fw <name> <boot-mode> <bootargs>: firmware FDT as handed to the kernel
  { cat "$W/base.dts"
    printf '/ { chosen { bootargs = "%s";\n  bootloader { boot-mode = <%s>; partition = <1>; tryboot = <0>;\n' "$3" "$2"
    [ "$2" = 4 ] && printf '    usb { usb-version = <3>; route-string = <0>; root-hub-port-number = <2>; lun = <0>; };\n'
    printf '  }; }; };\n'; } > "$W/$1.dts"
  dtc -q -I dts -O dtb -o "$W/$1.dtb" "$W/$1.dts" || exit 1
}
FWARGS="reboot=w coherent_pool=1M 8250.nr_uarts=1 pci=pcie_bus_safe cgroup_disable=memory numa_policy=interleave nvme.max_host_mem_size_mb=0"
fw usb-rec 4 "$FWARGS  console=ttyAMA10,115200 quiet root=PARTUUID=$ROOT"
fw sd-rec 1 "$FWARGS root=PARTUUID=$ROOT"
fw nvme-rec 6 "$FWARGS root=PARTUUID=$ROOT"
fw usb-norec 4 "$FWARGS "
fw sd-norec 1 "$FWARGS "
fw usb-bad 4 "$FWARGS  root=PARTUUID=$ROOT-extra"
fw usb-two 4 "$FWARGS  root=PARTUUID=$OTHER root=PARTUUID=$ROOT"
fw usb-mbr 4 "$FWARGS  root=PARTUUID=6c586e13-02"
cd "$W"
T=./bdtest; fails=0
chk() { if echo "$2" | grep -qE "$3"; then echo "PASS $1"; else echo "FAIL $1"; echo "$2" | sed 's/^/    /'; fails=$((fails+1)); fi; }
nchk() { if echo "$2" | grep -qE "$3"; then echo "FAIL $1"; echo "$2" | sed 's/^/    /'; fails=$((fails+1)); else echo "PASS $1"; fi; }

o=$($T usb-rec.dtb sd:1:- sd:1:$ROOT 2>&1)
chk "firmware boot-mode read" "$o" "booted from USB mass storage \(boot-mode 4\), boot partition 1"
chk "firmware USB boot device read" "$o" "usb-version 3, root-hub-port 2, route 0x0, lun 0"
chk "recorded partition read from bootargs" "$o" "recorded on the boot partition: PARTUUID=$ROOTU -> root-matching installed"
chk "root-matching dictionary for XNU" "$o" "/chosen root-matching = <dict><key>IOProviderClass</key><string>IOMedia</string><key>IOPropertyMatch</key><dict><key>UUID</key><string>$ROOTU</string></dict></dict>"
chk "keystore uses the same match" "$o" "match UUID = $ROOTU"
chk "APFS microSD deferred" "$o" "sd:1:- -> DEFERRED"
chk "cloned startup partition on SD deferred during USB boot" "$o" "sd:1:$ROOT -> DEFERRED"
o=$($T nvme-rec.dtb sd:1:$ROOT 2>&1)
chk "cloned startup partition on SD deferred during NVMe boot" "$o" "sd:1:$ROOT -> DEFERRED"
o=$($T sd-rec.dtb sd:1:$ROOT sd:1:$OTHER sd:0:$ROOT 2>&1)
chk "recorded APFS card early" "$o" "sd:1:$ROOT -> EARLY"
chk "other APFS card deferred" "$o" "sd:1:$OTHER -> DEFERRED"
chk "non-APFS partition with matching GUID deferred" "$o" "sd:0:$ROOT -> DEFERRED"
o=$($T usb-norec.dtb sd:1:- 2>&1)
chk "no record: legacy rd= kept" "$o" "no startup partition recorded, using rd="
nchk "no record: no root-matching" "$o" "root-matching ="
chk "no record: APFS microSD deferred on USB boot" "$o" "sd:1:- -> DEFERRED"
o=$($T sd-norec.dtb sd:1:- sd:0:- 2>&1)
chk "no record, SD boot: APFS card early" "$o" "sd:1:- -> EARLY"
chk "no record, SD boot: non-APFS card deferred" "$o" "sd:0:- -> DEFERRED"
o=$($T - sd:1:- 2>&1)
chk "no firmware-fdt property" "$o" "firmware device tree unavailable: no /chosen firmware-fdt"
chk "no FDT: legacy APFS SD early" "$o" "sd:1:- -> EARLY"
o=$(EMPTY_RANGE=1 $T - 2>&1)
chk "Stage-1 found no FDT in x0" "$o" "handed over no valid FDT in x0"
# Malformed or non-GPT records are ignored, the last valid root= wins.
o=$($T usb-bad.dtb sd:1:- 2>&1)
chk "malformed PARTUUID ignored" "$o" "root=PARTUUID= is not a GPT partition GUID; ignored"
chk "malformed PARTUUID: transport fallback" "$o" "sd:1:- -> DEFERRED"
o=$($T usb-mbr.dtb 2>&1); chk "MBR PARTUUID ignored" "$o" "recorded=0"
o=$($T usb-two.dtb 2>&1); chk "last root= wins" "$o" "PARTUUID=$ROOTU -> root-matching installed"
# Another DT root selector is not overridden.
o=$(DT_BOOT_UUID=1 $T usb-rec.dtb 2>&1)
chk "existing boot-uuid kept" "$o" "already selects root \(boot-uuid\)"
chk "existing boot-uuid: falls back to rd=" "$o" "recorded=0"
# Empty buses have no devices. A declared target has to survive release
# of the firmware buffer, respect status and have a unique bus address.
cat base.dts > devices.dts
cat >> devices.dts <<'DTS'
/ { axi { pcie@1000120000 { rp1 {
    i2c@74000 {
        status = "okay";
        sensor@44 { reg = <0x44>; compatible = "test,sensor"; };
        disabled@45 { reg = <0x45>; compatible = "test,disabled"; status = "disabled"; };
        invalid@78 { reg = <0x78>; compatible = "test,invalid"; };
        a@46 { reg = <0x46>; compatible = "test,a"; };
        b@46 { reg = <0x46>; compatible = "test,b"; };
    };
    spi@50000 {
        status = "okay";
        spidev@0 { status = "disabled"; };
        display@0 { reg = <0>; compatible = "test,display"; spi-max-frequency = <4000000>; spi-cpol; spi-cpha; };
    };
}; }; }; };
DTS
dtc -q -I dts -O dtb -o devices.dtb devices.dts || exit 1
o=$($T devices.dtb 2>&1) || exit 1
chk "declared I2C device" "$o" "target i2c 68 test,sensor"
chk "declared SPI device" "$o" "target spi 0 test,display hz=4000000 mode=3"
nchk "no disabled, duplicate, reserved or generic devices" "$o" "target .* (test,(disabled|invalid|a|b)|spidev)"
# Damaged handover: wrong length, truncated range, corrupted blob (must not read out of bounds).
o=$(BAD_RANGE_LEN=1 $T usb-rec.dtb 2>&1); chk "bad firmware-fdt length" "$o" "wrong size"
o=$(RECORDED_SIZE=0x100 $T usb-rec.dtb 2>&1); chk "truncated FDT rejected" "$o" "firmware device tree unavailable: (unsupported FDT header|FDT blocks out of range)"
o=$(RECORDED_SIZE=0x200000 $T usb-rec.dtb 2>&1); chk "oversized FDT range rejected" "$o" "firmware-fdt range is invalid"
cp usb-rec.dtb corrupt.dtb
sz=$(wc -c < corrupt.dtb)
printf '\377\377\377\377' | dd of=corrupt.dtb bs=1 seek=$((sz / 2)) conv=notrunc 2>/dev/null
o=$($T corrupt.dtb 2>&1); chk "corrupted FDT handled" "$o" "recorded=[01]"
echo "failures: $fails"; exit $fails
