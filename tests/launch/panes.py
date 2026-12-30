#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# panes.py [ROUNDS [PANE...]]: times System Settings panes without reading the screen, which SSH may not do.
# For each visit: when the pane's process is first seen, and when the CPU use of System Settings and all its
# extensions settles (the last tick with at least 15% of a core, then 1.5 s below that). Only opens panes.
import subprocess, sys, time

PANES = ["Sound-Settings.extension", "Displays-Settings.extension", "Network-Settings.extension",
         "Battery-Settings.extension", "Appearance-Settings.extension", "Wallpaper-Settings.extension",
         "settings.Storage", "SystemProfiler.AboutExtension"]
ROUNDS = int(sys.argv[1]) if len(sys.argv) > 1 else 3
PANES = sys.argv[2:] or PANES
LIMIT = 30


def snap():
    out = subprocess.run(["ps", "-axo", "pid=,time=,comm="], capture_output=True, text=True).stdout
    found = {}
    for line in out.splitlines():
        f = line.split(None, 2)
        if len(f) == 3:
            seconds = 0.0
            for part in f[1].replace("-", ":").split(":"):
                seconds = seconds * 60 + float(part)
            found[int(f[0])] = (seconds, f[2])
    return time.monotonic(), found


def group(comm):
    if comm.endswith("/System Settings"):
        return "settings"
    if ".appex/" in comm:
        return "extensions"
    return "windowserver" if comm.endswith("/WindowServer") else None


subprocess.run(["open", "/System/Applications/System Settings.app"])
time.sleep(12)
for visit in range(ROUNDS + 1):
    for pane in PANES:
        _, before = snap()
        start = last_t = quiet_from = time.monotonic()
        last, seen, new = before, set(), []
        used = {"settings": 0.0, "extensions": 0.0, "windowserver": 0.0}
        subprocess.Popen(["open", "x-apple.systempreferences:com.apple." + pane])
        while True:
            time.sleep(0.05)
            t, now = snap()
            busy = 0.0
            for pid, (cpu, comm) in now.items():
                g = group(comm)
                if not g:
                    continue
                delta = max(cpu - last[pid][0] if pid in last else cpu, 0)
                used[g] += delta
                if g != "windowserver":
                    busy += delta
                if g == "extensions" and pid not in before and pid not in seen:
                    seen.add(pid)
                    new.append("%s %.2f" % (comm.rsplit("/", 1)[1], t - start))
            if busy / max(t - last_t, 0.01) >= 0.15:
                quiet_from = t
            last_t, last = t, now
            if t - start > 3 and t - quiet_from > 1.5 or t - start > LIMIT:
                break
        print("%-32s visit %d settled %5.2f s%s, CPU: settings %.2f extensions %.2f windowserver %.2f s, new: %s" % (
            pane, visit, quiet_from - start, " (cut off)" if t - start > LIMIT else "", used["settings"],
            used["extensions"], used["windowserver"], ", ".join(new) or "none"), flush=True)
        time.sleep(1)
