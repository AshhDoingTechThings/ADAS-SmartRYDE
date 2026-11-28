#!/usr/bin/env bash
# Run ONE scenario headless (no Gazebo GUI, no RViz) and print its verdict.
#   scripts/run_scenario.sh <scenario> [extra launch args, e.g. gui:=true rviz:=true]
# Report: test_results/scenarios/<scenario>.json   Log: test_results/logs/<scenario>.log
# (no "set -u": conda activation hooks reference unset variables)
WS="$(cd "$(dirname "$0")/.." && pwd)"
SCEN="${1:?usage: run_scenario.sh <scenario> [launch args]}"; shift || true
. "$WS/scripts/env.sh" >/dev/null || exit 2
mkdir -p "$WS/test_results/scenarios" "$WS/test_results/logs"
"$WS/scripts/stop_sim.sh" >/dev/null 2>&1
rm -f "$WS/test_results/scenarios/$SCEN.json"
echo "[run_scenario] $SCEN ..."
timeout 1500 ros2 launch adas_gazebo_bringup campus_sim.launch.py scenario:="$SCEN" gui:=false rviz:=false \
  exit_after_scenario:=true results_dir:="$WS/test_results/scenarios" "$@" > "$WS/test_results/logs/$SCEN.log" 2>&1
"$WS/scripts/stop_sim.sh" >/dev/null 2>&1
if [ -f "$WS/test_results/scenarios/$SCEN.json" ]; then
  python3 - "$WS/test_results/scenarios/$SCEN.json" <<'PY'
import json, sys
r = json.load(open(sys.argv[1]))
print(f"[run_scenario] {r['scenario']}: {'PASS' if r['passed'] else 'FAIL'}  (sim {r['metrics']['sim_duration_s']} s, wall {r['metrics']['wall_duration_s']} s)")
for c in r["checks"]:
    print(f"   [{'PASS' if c['passed'] else 'FAIL'}] {c['name']}: {c['value']}  ({c['threshold'] or ''})")
sys.exit(0 if r["passed"] else 1)
PY
else
  echo "[run_scenario] $SCEN: NO REPORT (see test_results/logs/$SCEN.log)"; exit 2
fi
