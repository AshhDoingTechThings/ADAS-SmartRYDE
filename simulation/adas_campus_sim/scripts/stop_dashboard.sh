#!/usr/bin/env bash
# Stop the processes started by scripts/start_dashboard.sh (and a scenario run started from the
# dashboard if the backend could not clean it up itself).
#
#   ./scripts/stop_dashboard.sh [--keep-sim]
#
# Only process groups recorded in dashboard/runtime/pids/ are signalled, and only after checking
# that the group still runs the expected command (protection against PID reuse). No pattern-based
# pkill is used. Order: SIGINT (graceful), then SIGTERM, then SIGKILL.
set -o pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUNTIME="${ADAS_DASHBOARD_RUNTIME_DIR:-$WS/dashboard/runtime}"
PIDS="$RUNTIME/pids"
KEEP_SIM=0
[ "${1:-}" = "--keep-sim" ] && KEEP_SIM=1

say() { printf '[dashboard] %s\n' "$*"; }

group_matches() {                  # $1 = pgid, $2 = marker: any member's command line contains the marker
  local pg="$1" marker="$2" pid
  for pid in $(pgrep -g "$pg" 2>/dev/null); do
    ps -o command= -p "$pid" 2>/dev/null | grep -qF -- "$marker" && return 0
  done
  return 1
}

stop_group() {                     # $1 = name
  local file="$PIDS/$1.pgid" pg marker i
  [ -f "$file" ] || return 0
  pg="$(sed -n 1p "$file")"
  marker="$(sed -n 2p "$file")"
  if [ -z "$pg" ] || ! kill -0 -- "-$pg" 2>/dev/null; then
    say "$1: not running"
    rm -f "$file"
    return 0
  fi
  if [ -n "$marker" ] && ! group_matches "$pg" "$marker"; then
    say "$1: process group $pg no longer runs '$marker' - leaving it alone"
    rm -f "$file"
    return 0
  fi
  for sig in INT TERM KILL; do
    kill "-$sig" -- "-$pg" 2>/dev/null || break
    for ((i = 0; i < 60; i++)); do
      kill -0 -- "-$pg" 2>/dev/null || break 2
      sleep 0.25
    done
  done
  if kill -0 -- "-$pg" 2>/dev/null; then
    say "$1: process group $pg is still alive"
    return 1
  fi
  say "$1: stopped (process group $pg)"
  rm -f "$file"
}

# Backend first: on SIGINT it stops its own scenario run (if any) by process group.
stop_group frontend
stop_group backend
# Scenario run left behind by a backend that died abruptly (the backend writes this file).
if [ -f "$RUNTIME/scenario.pgid" ]; then
  printf '%s\ncampus_sim.launch.py\n' "$(head -n1 "$RUNTIME/scenario.pgid")" > "$PIDS/scenario.pgid"
  rm -f "$RUNTIME/scenario.pgid"
  stop_group scenario
fi
if [ "$KEEP_SIM" = 0 ]; then stop_group sim; else say "sim: kept running (--keep-sim)"; fi
exit 0
