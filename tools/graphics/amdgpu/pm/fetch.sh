#!/bin/sh
# Fetch the Linux v6.18 powerplay sources pectin-amdgpu builds for SMU7 power
# management (MIT licensed; see the headers of the fetched files). Files are
# checked against linux-v6.18.sha256 and cached in the output directory.
# Usage: tools/graphics/amdgpu/pm/fetch.sh OUTPUT_DIR
set -eu
here=$(cd "$(dirname "$0")" && pwd)
out=$1
base=https://raw.githubusercontent.com/torvalds/linux/v6.18
mkdir -p "$out"
while read -r sum path; do
    dest="$out/$path"
    if [ -f "$dest" ] && [ "$(shasum -a 256 "$dest" | cut -d' ' -f1)" = "$sum" ]; then continue; fi
    mkdir -p "$(dirname "$dest")"
    curl -sfL --retry 3 -o "$dest.tmp" "$base/$path"
    got=$(shasum -a 256 "$dest.tmp" | cut -d' ' -f1)
    if [ "$got" != "$sum" ]; then
        echo "checksum mismatch for $path" >&2
        rm -f "$dest.tmp"
        exit 1
    fi
    mv "$dest.tmp" "$dest"
done < "$here/linux-v6.18.sha256"
