#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname "$0")" && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
for suite in controller bridge; do
    xcrun clang++ -std=c++20 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined \
        -I"$here/../../drivers/usb" "$here/usb_${suite}_test.cpp" -o "$tmp/$suite"
    "$tmp/$suite"
done
