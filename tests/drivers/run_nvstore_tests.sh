#!/bin/sh
# Each process boots against a sparse GPT image with an APFS root and keystore.
#   sh tests/drivers/run_nvstore_tests.sh <kext build dir with vma2_kpi_slots header>
# Needs Apple clang++ (host) and python3. Writes only to a temporary directory.
set -u
H=$(cd "$(dirname "$0")" && pwd); SRC=$(dirname "$H")
OBJ=${1:?usage: run_nvstore_tests.sh <kext build dir, e.g. build/output/work/objects>}
W=$(mktemp -d); trap 'rm -rf "$W"' EXIT
/usr/bin/clang++ -std=c++20 -O1 -g -fsanitize=address,undefined -w -I "$SRC/../kernel/runtime" -I "$SRC/../platform/bcm2712" \
    -I "$SRC/../drivers/storage/sdhci" -I "$SRC/../drivers/storage" -I "$SRC/../drivers/storage/nvme" \
    -I "$SRC/../drivers/ethernet" -I "$SRC/../drivers/display" -I "$SRC/../drivers/nvram" -I "$OBJ" \
    "$H/nvstore_host_test.cpp" "$SRC/../kernel/runtime/keystore_identity.cpp" "$SRC/../kernel/runtime/nvstore_ean.cpp" -o "$W/nvtest" || exit 1
python3 -B - "$H" "$W" <<'PYEOF' || exit 1
from pathlib import Path
import struct
import sys
import uuid
import zlib
sys.path.insert(0, sys.argv[1])
import gpt_fixture as m
total = 32768
nv_type = "F89ABB7A-0FAE-4FDF-8BE8-25943763B01B"
root_id = uuid.UUID("01234567-89ab-cdef-0123-456789abcdef").bytes_le
root = (7, "Arbitrary root display name", m.T_APFS, 2048, 4096, None)
store = (6, "Arbitrary keystore name", nv_type, 40, 2008, None)

def disk_image(name, parts, duplicate_root=False):
    head, tail = m.gpt_blobs(total, parts)
    entries = bytearray(head[1024:])
    entries[6 * 128 + 16:6 * 128 + 32] = root_id
    if duplicate_root:
        entries[7 * 128 + 16:7 * 128 + 32] = root_id
    def fix_header(header):
        header = bytearray(header)
        struct.pack_into("<I", header, 88, zlib.crc32(entries))
        struct.pack_into("<I", header, 16, 0)
        struct.pack_into("<I", header, 16, zlib.crc32(header[:92]))
        return header
    with (Path(sys.argv[2]) / name).open("wb") as file:
        file.truncate(total * 512)
        file.write(head[:512] + fix_header(head[512:1024]) + entries)
        file.seek((total - 33) * 512)
        file.write(entries + fix_header(tail[-512:]))

disk_image("disk.img", [root, store])
disk_image("no-store.img", [root])
boot = [(n, "Arbitrary boot name", "C12A7328-F81F-11D2-BA4B-00A0C93EC93B", first, 1024, None) for n, first in ((1, 8192), (2, 12288))]
disk_image("boot.img", [root, store, *boot])
disk_image("boot-no-store.img", [root, *boot])
disk_image("duplicate-store.img", [root, store, (8, "Duplicate", nv_type, 8192, 2008, None)])
disk_image("duplicate-root.img", [root, store, (8, "Duplicate", m.T_APFS, 8192, 2008, None)], duplicate_root=True)
disk_image("overlap.img", [root, store, (8, "Overlap", m.T_APFS, 80, 200, None)])
PYEOF
cd "$W"
T=./nvtest; fails=0
chk() { if echo "$2" | grep -qE "$3"; then echo "PASS $1"; else echo "FAIL $1"; echo "$2" | sed 's/^/    /'; fails=$((fails+1)); fi; }
cp disk.img t.img
o=$($T t.img read:xrtC save:3:41 save:3:42 2>&1); chk "fresh store, two saves" "$o" "READ xrtC: absent"
o=$($T t.img read:xrtC read:xrtP 2>&1); chk "reboot keeps xrtC" "$o" "READ xrtC: rc=0 size=12288 fill=0x42"
chk "healthy store PectinNVMode persistent" "$o" "prop PectinNVMode=persistent$"
u1=$(echo "$o" | sed -n "s/^uid.*=//p")
o=$($T t.img 2>&1); chk "UID0 key stable across boots" "$o" "$u1"
for n in 1 2 3; do cp t.img c.img; CRASH_AT_WRITE=$n $T c.img save:3:43 >/dev/null 2>&1
  o=$($T c.img read:xrtC read:xrtP 2>&1); chk "power loss at write $n -> consistent" "$o" "READ xrtC: rc=0 size=12288 fill=0x4[23]"; done
cp t.img c.img; for n in 1 2 3 4 5 6; do CRASH_AT_WRITE=$n $T c.img save:2:5$n >/dev/null 2>&1; done
o=$($T c.img read:xrtC 2>&1); chk "6 successive power losses -> still loads" "$o" "READ xrtC: rc=0"
cp t.img c.img; o=$(FAIL_AT_WRITE=1 $T c.img save:3:45 read:xrtC 2>&1); chk "I/O error -> caller gets error, RAM unchanged" "$o" "write P=e00002ca.*|READ xrtC: rc=0 size=12288 fill=0x42"
chk "I/O error -> PectinNVMode persistent-readonly" "$o" "prop PectinNVMode=persistent-readonly"
o=$($T c.img read:xrtC 2>&1); chk "after I/O error disk still has last commit" "$o" "fill=0x42"
o=$(MAC=dc:a6:32:00:00:01 $T t.img read:xrtC save:1:44 2>&1); chk "other board -> volatile, disk untouched" "$o" "VOLATILE.*different board"
o=$(SERIAL=1000000011223344 $T t.img read:xrtC save:1:44 2>&1); chk "other serial -> volatile, disk untouched" "$o" "VOLATILE.*different board"
OTP=0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef
o=$(OTP_KEY=$OTP $T t.img read:xrtC save:1:44 2>&1); chk "OTP tier change -> volatile, disk untouched" "$o" "VOLATILE.*different board"
o=$($T t.img read:xrtC 2>&1); chk "original board still reads its keys" "$o" "fill=0x42"
cp t.img c.img; BA_pectin_nv_rebind=1 MAC=dc:a6:32:00:00:01 $T c.img save:2:44 >/dev/null 2>&1
o=$(MAC=dc:a6:32:00:00:01 $T c.img read:xrtC 2>&1); chk "rebind adopts the new board" "$o" "PERSISTENT.*|fill=0x44"
cp t.img c.img; BA_pectin_nv_rebind=1 OTP_KEY=$OTP $T c.img save:2:46 >/dev/null 2>&1
o=$(OTP_KEY=$OTP $T c.img read:xrtC 2>&1); chk "rebind adopts OTP key tier" "$o" "source=board-otp"
chk "OTP key tier persists data" "$o" "fill=0x46"
cp disk.img c.img; printf 'MALUMNV1' | dd of=c.img bs=1 seek=$((40 * 512)) conv=notrunc 2>/dev/null
o=$($T c.img save:1:48 2>&1); chk "legacy MALUMNV1 partition resets cleanly" "$o" "empty store.*first use"
o=$($T c.img read:xrtC 2>&1); chk "re-initialized PECTNV01 store persists" "$o" "fill=0x48"
o=$(BA_pectin_nv_wait=5 NO_DISK=1 $T t.img read:xrtC save:1:47 read:xrtC 2>&1); chk "no drive -> volatile after timeout" "$o" "VOLATILE.*in time"
o=$(BA_pectin_nv=0 $T t.img 2>&1); chk "pectin_nv=0 -> volatile" "$o" "VOLATILE.*pectin_nv=0"
cp t.img c.img; printf 'Z' | dd of=c.img bs=1 seek=$(( (40 + (2+72)*8) * 512 + 100 )) conv=notrunc 2>/dev/null
o=$($T c.img read:xrtP 2>&1); chk "corrupt slot -> other images kept" "$o" "dropped"

unchanged() {
  if cmp -s "$2" "$3"; then echo "PASS $1 disk unchanged"; else echo "FAIL $1 changed disk"; fails=$((fails+1)); fi
}
reject() {
  title=$1; fixture=$2; expected=$3; shift 3
  cp "$fixture" rejected.img
  o=$(env "$@" "$T" rejected.img save:1:55 2>&1)
  chk "$title" "$o" "VOLATILE.*$expected"
  unchanged "$title" "$fixture" rejected.img
}
reject "whole disk rd rejected" disk.img "complete disk partition" BA_rd=disk37
reject "malformed rd rejected" disk.img "complete disk partition" BA_rd=disk37s7extra
reject "absent rd rejected" disk.img "complete disk partition" BA_rd=
reject "unpublished startup media rejected" disk.img "in time" MATCH_BSD=disk1s2 BA_pectin_nv_wait=5
reject "DT root selector overrides rd" disk.img "device tree overrides" DT_ROOT_MATCHING=1
reject "DT boot UUID overrides rd" disk.img "device tree overrides" DT_BOOT_UUID=1
reject "ambiguous BSD match rejected" disk.img "ambiguous startup media" DUPLICATE_MEDIA=1
reject "ambiguous topology rejected" disk.img "ambiguous provider chain" AMBIGUOUS_PARENT=1
reject "non-GPT provider rejected" disk.img "unexpected or ambiguous provider" BAD_PROVIDER_CHAIN=1
cp disk.img usb.img
o=$(STARTUP_BUS=USB BOOTED_FROM_USB=1 NO_DISK=1 ROOT_PARTUUID=01234567-89ab-cdef-0123-456789abcdef BA_rd= "$T" usb.img save:1:59 2>&1)
chk "Apple USB storage holds the keystore" "$o" "to USB attachment"
chk "USB store mode" "$o" "store mode: PERSISTENT"
o=$(STARTUP_BUS=USB BOOTED_FROM_USB=1 NO_DISK=1 ROOT_PARTUUID=01234567-89ab-cdef-0123-456789abcdef BA_rd= "$T" usb.img read:xrtC 2>&1)
chk "USB persistent after reboot" "$o" "fill=0x59"
reject "USB boot without the probe stays volatile" disk.img "in time" STARTUP_BUS=USB NO_DISK=1 BA_pectin_nv_wait=5
reject "detached Apple USB storage rejected" disk.img "no live startup storage provider" STARTUP_BUS=USB DETACHED_PROVIDER=1
reject "detached provider rejected" disk.img "no live startup storage provider" DETACHED_PROVIDER=1
reject "late provider rejected" disk.img "no live startup storage provider" LATE_PROVIDER=1
reject "invalid IOMedia UUID rejected" disk.img "valid GPT UUID" MEDIA_UUID=invalid
reject "different IOMedia UUID rejected" disk.img "UUID is missing" MEDIA_UUID=FFFFFFFF-0123-4567-89AB-CDEF01234567
reject "duplicate GPT UUID rejected" duplicate-root.img "unique APFS GPT entry"
reject "duplicate keystore type rejected" duplicate-store.img "unique valid keystore partition"
reject "overlapping store rejected" overlap.img "overlaps another partition"
reject "startup disk has no store" no-store.img "startup disk has no keystore"
# A recorded startup partition selects the same IOMedia as XNU, even with a stale rd=.
P=01234567-89ab-cdef-0123-456789abcdef
cp disk.img moved.img
o=$(STARTUP_BUS=SD ROOT_PARTUUID=$P BA_rd= "$T" moved.img save:1:57 2>&1)
chk "initialize from SD" "$o" "store mode: PERSISTENT"
o=$(STARTUP_BUS=NVMe ROOT_PARTUUID=$P BA_rd= "$T" moved.img read:xrtC 2>&1)
chk "same partition now on NVMe" "$o" "to NVMe attachment"
chk "NVMe retains SD installation" "$o" "fill=0x57"
cp disk.img sd.img
o=$(STARTUP_BUS=SD ROOT_PARTUUID=$P BA_rd= "$T" sd.img save:1:58 2>&1)
chk "SD selected" "$o" "to SD attachment"
o=$(STARTUP_BUS=SD ROOT_PARTUUID=$P BA_rd= "$T" sd.img read:xrtC 2>&1)
chk "SD persistent after reboot" "$o" "fill=0x58"
for bus in NVMe SD; do
  cp disk.img c.img
  o=$(STARTUP_BUS=$bus ROOT_PARTUUID=$P BA_rd=disk0s3 MATCH_BSD=disk9s9 DT_ROOT_MATCHING=1 "$T" c.img save:1:56 2>&1)
  chk "$bus PARTUUID overrides stale rd" "$o" "to $bus attachment"
  chk "$bus PARTUUID store mode" "$o" "store mode: PERSISTENT"
  o=$(STARTUP_BUS=$bus "$T" c.img read:xrtC 2>&1)
  chk "$bus retained the write" "$o" "fill=0x56"
done
cp disk.img c.img; o=$(ROOT_PARTUUID=$P BA_rd= "$T" c.img 2>&1); chk "recorded PARTUUID needs no rd" "$o" "store mode: PERSISTENT"
reject "recorded PARTUUID not on any disk" disk.img "in time" ROOT_PARTUUID=FFFFFFFF-0123-4567-89AB-CDEF01234567 BA_pectin_nv_wait=5
reject "recorded PARTUUID ambiguous" disk.img "ambiguous startup media" ROOT_PARTUUID=$P DUPLICATE_MEDIA=1
reject "recorded PARTUUID not the GPT entry" disk.img "UUID is missing" ROOT_PARTUUID=FFFFFFFF-0123-4567-89AB-CDEF01234567 MEDIA_UUID=FFFFFFFF-0123-4567-89AB-CDEF01234567
cp disk.img c.img
o=$(ROOT_PARTUUID=$P ROOT_RESOLVED=disk1s3:100000123 "$T" c.img 2>&1); chk "keystore verified against the actual BSD root" "$o" "keystore is on the startup disk of BSD root disk1s3 \(PARTUUID=$P\)"
o=$(ROOT_PARTUUID=$P ROOT_RESOLVED=disk0s3:100000456 "$T" c.img 2>&1); chk "keystore flags a different BSD root" "$o" "ERROR: keystore was bound .* BSD root disk0s3 is a different IOMedia"
# The note next to the images: the clock's start while an alarm is set.
cp disk.img c.img
o=$("$T" c.img save:1:61 note note:abc123 2>&1); chk "a new store has an empty note" "$o" "NOTE read 1 0$"
o=$("$T" c.img note read:xrtC save:1:62 2>&1); chk "note survives a restart" "$o" "NOTE read 1 abc123"
chk "note leaves the images alone" "$o" "READ xrtC: rc=0 .*fill=0x61"
o=$("$T" c.img note read:xrtC 2>&1); chk "later keystore writes keep the note" "$o" "NOTE read 1 abc123"
o=$(CRASH_AT_WRITE=1 "$T" c.img note:def456 2>&1); o=$("$T" c.img note read:xrtC 2>&1)
chk "power loss while noting keeps a whole note" "$o" "NOTE read 1 (abc123|def456)$"
chk "power loss while noting keeps the images" "$o" "fill=0x62"
o=$(FAIL_AT_WRITE=1 "$T" c.img note:789 note 2>&1); chk "an I/O error is reported" "$o" "NOTE write 0"
o=$(BA_pectin_nv=0 "$T" c.img note:789 note 2>&1); chk "no store, no note" "$o" "NOTE read 0 0"
chk "no store, no note written" "$o" "NOTE write 0"
# NVRAM on the BOOT volume of the startup drive.
cp boot.img c.img
o=$(NVRAM_AT=8192 "$T" c.img 2>&1); chk "NVRAM found on the first EFI volume" "$o" "NVRAM volume 8192\+1024 on NVMe"
if echo "$o" | grep -qE "NVRAM (volume 12288|no file)"; then echo "FAIL NVRAM search went on"; fails=$((fails+1)); fi
o=$(NVRAM_AT=12288 "$T" c.img 2>&1); chk "NVRAM found on the second EFI volume" "$o" "NVRAM volume 12288\+1024 on NVMe"
if echo "$o" | grep -q "NVRAM no file"; then echo "FAIL NVRAM not recognized"; fails=$((fails+1)); fi
o=$("$T" c.img 2>&1); chk "no NVRAM file on any volume" "$o" "NVRAM no file"
o=$("$T" t.img 2>&1); chk "no EFI volume, no NVRAM file" "$o" "NVRAM no file"
o=$(NVRAM_AT=8192 "$T" boot-no-store.img 2>&1); chk "NVRAM without a keystore" "$o" "NVRAM volume 8192"
chk "no keystore next to NVRAM" "$o" "store mode: VOLATILE"
o=$(MAC=dc:a6:32:00:00:01 NVRAM_AT=8192 "$T" c.img 2>&1); chk "NVRAM moves to another board with its drive" "$o" "NVRAM volume 8192"
o=$(MATCH_BSD=disk1s2 BA_pectin_nv_wait=5 "$T" c.img 2>&1); chk "no startup drive, no NVRAM file" "$o" "NVRAM no file"
rm -f t.img c.img
echo "failures: $fails"; exit $fails
