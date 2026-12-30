#!/bin/bash
# SPDX-License-Identifier: MIT
# sample-pane.sh OUTDIR PROCESS URL-END [SECONDS]: samples PROCESS from its start while a pane of System Settings opens.
# PROCESS is the pane's own process, such as Sound, or "System Settings", which has to run already.
set -u
O=${1:?folder} P=${2:?process} U=${3:?such as Sound-Settings.extension} S=${4:-6}
mkdir -p "$O"
F="$O/$(echo "$P" | tr ' ' '-')-$(date +%H%M%S).txt"
if pgrep -x "$P" >/dev/null; then sudo -n /usr/bin/sample "$P" "$S" 1 -file "$F" >/dev/null 2>&1 &
else sudo -n /usr/bin/sample "$P" "$S" 1 -wait -mayDie -file "$F" >/dev/null 2>&1 & fi
sleep 1.5
date +%s.%N
open "x-apple.systempreferences:com.apple.$U"
wait
ls -la "$F"
