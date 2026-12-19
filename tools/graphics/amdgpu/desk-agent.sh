#!/bin/sh
# Runs desk-auto.sh as a background login item (a LaunchAgent), so the card mirrors the
# Pi's desktop with no Terminal window open:
#   sh desk-agent.sh install [path to pectin-amdgpu, default ~/pectin-amdgpu]
#   sh desk-agent.sh uninstall | restart | status
# The agent uses `desktop --scanout`, which needs no Screen Recording permission, so it
# works outside Terminal. Run `sudo ./pectin-amdgpu gfx-init ...` after each boot as
# before; until then the agent waits. Log: ~/Library/Logs/pectin-desk.log
set -eu
label=org.pectin.desk-mirror
plist=$HOME/Library/LaunchAgents/$label.plist
domain=gui/$(id -u)
here=$(cd "$(dirname "$0")" && pwd)

case ${1:-status} in
install)
    tool=${2:-$HOME/pectin-amdgpu}
    case $tool in /*) ;; *) tool=$(pwd)/$tool ;; esac
    mkdir -p "$HOME/Library/LaunchAgents" "$HOME/Library/Logs" "$HOME/Library/Application Support/pectin"
    script="$HOME/Library/Application Support/pectin/desk-auto.sh"
    cp "$here/desk-auto.sh" "$script"
    cat >"$plist" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>Label</key><string>$label</string>
    <key>ProgramArguments</key>
    <array>
        <string>/bin/sh</string>
        <string>$script</string>
        <string>--scanout-only</string>
        <string>$tool</string>
    </array>
    <key>RunAtLoad</key><true/>
    <key>KeepAlive</key><true/>
    <key>ThrottleInterval</key><integer>10</integer>
    <key>ProcessType</key><string>Interactive</string>
    <key>StandardOutPath</key><string>$HOME/Library/Logs/pectin-desk.log</string>
    <key>StandardErrorPath</key><string>$HOME/Library/Logs/pectin-desk.log</string>
</dict>
</plist>
EOF
    launchctl bootout "$domain/$label" 2>/dev/null || true
    launchctl bootstrap "$domain" "$plist"
    echo "installed $label ($plist)"
    ;;
uninstall)
    launchctl bootout "$domain/$label" 2>/dev/null || true
    rm -f "$plist"
    echo "removed $label"
    ;;
restart)
    launchctl kickstart -k "$domain/$label"
    ;;
status)
    launchctl print "$domain/$label" 2>/dev/null | grep -E '^\s*(state|pid|last exit code) =' || echo "$label is not loaded"
    tail -n 5 "$HOME/Library/Logs/pectin-desk.log" 2>/dev/null || true
    ;;
*)
    echo "usage: $0 install [pectin-amdgpu path] | uninstall | restart | status" >&2
    exit 2
    ;;
esac
