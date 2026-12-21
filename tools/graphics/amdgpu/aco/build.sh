#!/bin/sh
# SPDX-License-Identifier: MIT
# Builds pectin-aco and libpaco.a from the Windfall submodule (windfall/aco) into build/pectin-aco, with
# Pectin's WindowServer compositor kernels (graphics/compositor's mfws headers).
# Usage: tools/graphics/amdgpu/aco/build.sh [--reconfigure]
set -eu
root=$(cd "$(dirname "$0")/../../../.." && pwd)
test -f "$root/windfall/aco/build.sh" || { echo "Missing windfall: git submodule update --init windfall" >&2; exit 1; }
WINDFALL_ACO_BUILD="$root/build/pectin-aco" WINDFALL_COMPOSITOR_INC="$root/graphics/compositor" \
    PECTIN_INPUTS="${PECTIN_INPUTS:-$root/inputs}" exec "$root/windfall/aco/build.sh" "$@"
