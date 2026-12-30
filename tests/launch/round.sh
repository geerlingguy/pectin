#!/bin/bash
# SPDX-License-Identifier: MIT
# round.sh OUTDIR [ROUNDS]: launches and pane switches on the Pi, second starts only (each app is opened once first).
# Changes nothing but which apps are open. Refuses to overwrite a result.
set -u
D=$(cd "$(dirname "$0")" && pwd) O=${1:?folder for the results} N=${2:-3}
mkdir -p "$O"
[ -e "$O/round.txt" ] && { echo "$O/round.txt exists"; exit 1; }
SETTINGS="/System/Applications/System Settings.app"
APPS=("System Settings|$SETTINGS" "TextEdit|/System/Applications/TextEdit.app" "Calculator|/System/Applications/Calculator.app"
  "Terminal|/System/Applications/Utilities/Terminal.app" "Maps|/System/Applications/Maps.app" "Safari|/Applications/Safari.app")
started() { pgrep -x "$1" | sort; }
# Ends only what this script opened: the apps have to be closed when it starts
quit() { local p; p=$(started "$1"); [ -n "$p" ] && kill $p; sleep 3; }
{
  date -u; sw_vers; uptime; sysctl hw.memsize vm.swapusage vm.loadavg kern.hv_vmm_present; vm_stat
  mount | head -4
  echo "== mg"; "$D/launchtime" mg
  echo "== mg, second process"; "$D/launchtime" mg
  for a in "${APPS[@]}"; do
    name=${a%%|*} path=${a#*|}
    [ -d "$path" ] || { echo "== $name isn't there"; continue; }
    [ -n "$(started "$name")" ] && { echo "== $name is open already, skipped"; continue; }
    for ((i = 0; i <= N; i++)); do echo "== app $name start $i"; "$D/launchtime" app "$name" "$path"; quit "$name"; done
  done
  if [ -z "$(started "System Settings")" ]; then python3 "$D/panes.py" "$N"; quit "System Settings"; fi
  uptime
} 2>&1 | tee "$O/round.txt"
