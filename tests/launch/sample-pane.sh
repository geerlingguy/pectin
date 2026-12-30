#!/bin/bash
# SPDX-License-Identifier: MIT
# sample-pane.sh OUTDIR URL-END [SECONDS]: what System Settings, the pane's new process and WindowServer do while a pane opens
set -u
O=${1:?folder} P=${2:?such as Sound-Settings.extension} S=${3:-8}
mkdir -p "$O"
pgrep -x "System Settings" >/dev/null || { open "/System/Applications/System Settings.app"; sleep 12; }
ps -axo pid,comm >"$O/ps-before.txt"
sudo -n true 2>/dev/null && SUDO="sudo -n" || SUDO=
$SUDO sample "System Settings" "$S" 2 -file "$O/settings.txt" >/dev/null 2>&1 &
$SUDO sample WindowServer "$S" 2 -file "$O/windowserver.txt" >/dev/null 2>&1 &
sleep 0.5
date +%s.%N >"$O/start.txt"
open "x-apple.systempreferences:com.apple.$P"
seen=" "
for ((t = 0; t < S * 10; t++)); do
  while read -r pid comm; do
    case "$seen" in *" $pid "*) continue;; esac
    seen+="$pid "
    grep -q "^ *$pid " "$O/ps-before.txt" && continue
    echo "$t/10 s: $pid $comm" >>"$O/new-processes.txt"
    case "$comm" in *.appex/*) $SUDO sample "$pid" 6 1 -mayDie -file "$O/pane-$pid.txt" >/dev/null 2>&1 & ;; esac
  done < <(ps -axo pid,comm | tail -n +2)
  sleep 0.1
done
wait
ps -axo pid,%cpu,time,comm -r | head -25 >"$O/ps-after.txt"
log show --last 20s --style compact --predicate 'process CONTAINS "Settings" OR process CONTAINS "extension" OR process == "sandboxd" OR process == "runningboardd"' >"$O/log.txt" 2>&1
ls -la "$O"; cat "$O/new-processes.txt"
