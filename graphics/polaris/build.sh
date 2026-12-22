#!/bin/sh
# SPDX-License-Identifier: MIT
# Builds PectinPolaris.bundle and polaris-metal-test from the Windfall submodule (windfall/metal) into
# build/polaris-metal, where kernel/build.py finds the bundle to trust. Run tools/graphics/amdgpu/aco/build.sh first.
set -eu
root=$(cd "$(dirname "$0")/../.." && pwd)
test -f "$root/windfall/metal/build.sh" || { echo "Missing windfall: git submodule update --init windfall" >&2; exit 1; }
WINDFALL_METAL_BUILD="$root/build/polaris-metal" WINDFALL_ACO_BUILD="$root/build/pectin-aco" \
    WINDFALL_COMPOSITOR_INC="$root/graphics/compositor" exec "$root/windfall/metal/build.sh" "$@"
