#!/bin/sh
# Mirror the Pi's main display to whichever card output gets a display plugged in.
#   sh desk-auto.sh [--scanout-only] [path to pectin-amdgpu, default ~/pectin-amdgpu]
# Without --scanout-only it falls back to screen capture, which needs Terminal in the GUI
# session (Screen Recording). desk-agent.sh runs it as a login item with --scanout-only.
# It polls hot-plug every few seconds; once a DVI/HDMI port reads HIGH (or answers EDID) it sets
# that port's preferred mode and mirrors until the mirror exits, then goes back to waiting.
set -u
scanout_only=0
if [ "${1:-}" = --scanout-only ]; then scanout_only=1; shift; fi
tool=${1:-$HOME/pectin-amdgpu}
dir=$(dirname "$tool")
name=./$(basename "$tool")
cd "$dir" || exit 1

pick() {
    # Prints the index of the first HDMI/DVI connector with a sink, or nothing.
    sudo "$name" info 2>/dev/null | awk '
        /^Connector [0-9]+:/ { idx = $2; sub(":", "", idx); tmds = ($0 ~ /HDMI|DVI/); mon = ($0 ~ /monitor present/) }
        /HPD pin HIGH/ { if (tmds) { print idx; exit } }
        /HPD pin/ { if (tmds && mon) { print idx; exit } }'
}

last=""
moded="" # connector whose mode is set; a retry after a quick failure keeps it
while :; do
    con=$(pick)
    if [ -z "$con" ]; then
        [ "$last" = waiting ] || echo "$(date '+%H:%M:%S') waiting for a display on an HDMI/DVI port"
        last=waiting
        moded=""
        sleep 3
        continue
    fi
    if [ "$con" != "$moded" ]; then
        echo "$(date '+%H:%M:%S') display on connector $con: setting its preferred mode"
        sudo "$name" modeset --connector "$con" --mode edid || { sleep 5; continue; }
        moded=$con
    fi
    echo "$(date '+%H:%M:%S') mirroring the main display"
    started=$(date +%s)
    # --scanout costs WindowServer nothing; older kernels lack it, so fall back to screen capture.
    if [ $scanout_only = 1 ]; then
        sudo "$name" desktop --fps 60 --scanout
    else
        sudo "$name" desktop --fps 60 --scanout || sudo "$name" desktop --fps 60 --capture-main
    fi
    status=$?
    echo "$(date '+%H:%M:%S') mirror stopped (status $status)"
    last=""
    # A mirror that fails at once usually means gfx-init has not run since boot: wait longer.
    if [ $(( $(date +%s) - started )) -lt 5 ]; then sleep 20; else moded=""; sleep 3; fi
done
