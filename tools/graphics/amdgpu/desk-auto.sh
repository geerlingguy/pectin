#!/bin/sh
# Mirror the Pi's main display to whichever card output gets a display plugged in.
# Run it from Terminal in the GUI session (ScreenCaptureKit needs Screen Recording):
#   sh desk-auto.sh [path to pectin-amdgpu, default ~/pectin-amdgpu]
# It polls hot-plug every few seconds; once a DVI/HDMI port reads HIGH (or answers EDID) it sets
# that port's preferred mode and mirrors until the mirror exits, then goes back to waiting.
set -u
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
while :; do
    con=$(pick)
    if [ -z "$con" ]; then
        [ "$last" = waiting ] || echo "$(date '+%H:%M:%S') waiting for a display on an HDMI/DVI port"
        last=waiting
        sleep 3
        continue
    fi
    echo "$(date '+%H:%M:%S') display on connector $con: setting its preferred mode"
    sudo "$name" modeset --connector "$con" --mode edid || { sleep 5; continue; }
    echo "$(date '+%H:%M:%S') mirroring the main display"
    # --scanout costs WindowServer nothing; older kernels lack it, so fall back to screen capture.
    sudo "$name" desktop --fps 60 --scanout || sudo "$name" desktop --fps 60 --capture-main
    echo "$(date '+%H:%M:%S') mirror stopped (status $?)"
    last=""
    sleep 3
done
