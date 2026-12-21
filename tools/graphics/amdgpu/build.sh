#!/bin/sh
# SPDX-License-Identifier: MIT
# Builds pectin-amdgpu from the Windfall submodule (windfall/amdgpu) into build/pectin-amdgpu.
# Usage: tools/graphics/amdgpu/build.sh [output]
set -eu
root=$(cd "$(dirname "$0")/../../.." && pwd)
test -f "$root/windfall/amdgpu/build.sh" || { echo "Missing windfall: git submodule update --init windfall" >&2; exit 1; }
WINDFALL_LINUX_PM="${WINDFALL_LINUX_PM:-$root/build/linux-pm-v6.18}" \
    exec "$root/windfall/amdgpu/build.sh" macos "${1:-$root/build/pectin-amdgpu}"
