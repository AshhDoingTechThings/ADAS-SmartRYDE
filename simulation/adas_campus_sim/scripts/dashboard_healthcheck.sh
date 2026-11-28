#!/usr/bin/env bash
# Health check for ADAS-SmartRYDE Mission Control.
#
#   ./scripts/dashboard_healthcheck.sh [--require-ros] [--streams]
#
# Exit codes: 0 backend healthy (and, with --require-ros, the simulator is connected),
#             1 backend unreachable, 2 backend up but ROS/simulator not connected (--require-ros).
HOST="${ADAS_DASHBOARD_HOST:-127.0.0.1}"
PORT="${ADAS_DASHBOARD_PORT:-8765}"
BASE="http://$HOST:$PORT"
REQUIRE_ROS=0 STREAMS=0
for arg in "$@"; do
  case "$arg" in
    --require-ros) REQUIRE_ROS=1 ;;
    --streams) STREAMS=1 ;;
    *) echo "usage: $0 [--require-ros] [--streams]" >&2; exit 64 ;;
  esac
done

health="$(curl -fsS --max-time 3 "$BASE/api/health")" || { echo "[health] backend UNREACHABLE at $BASE"; exit 1; }
snapshot=""
[ "$STREAMS" = 1 ] && snapshot="$(curl -fsS --max-time 3 "$BASE/api/telemetry/snapshot")"

python3 - "$health" "$snapshot" "$REQUIRE_ROS" <<'PY'
import json, sys
h = json.loads(sys.argv[1])
print(f"[health] backend   ok  v{h['version']}  uptime {h['uptime_s']:.0f} s  ws clients {h['websocket_clients']}"
      f"  frontend {'served' if h['frontend_served'] else 'not built (dev server?)'}")
print(f"[health] ROS 2     {h['ros']['state']:<11} {h['ros']['detail']}")
print(f"[health] Gazebo    {'connected' if h['gazebo']['connected'] else 'offline':<11} {h['gazebo']['detail']}")
print(f"[health] outputs   simulation only, hardware outputs enabled = {h['hardware_outputs_enabled']}")
if sys.argv[2]:
    s = json.loads(sys.argv[2])
    for st in s["streams"]:
        rate = f"{st['rate_hz']:.1f} Hz" if st["rate_hz"] else "-"
        print(f"           {st['status']:<8} {st['topic']:<42} {rate}")
    print(f"[health] safety    {s['safety']['state']}   nav2 {s['navigation']['status']}   "
          f"perception {'available' if s['perception']['available'] else s['perception']['reason'] or 'n/a'}")
sys.exit(2 if sys.argv[3] == "1" and h["ros"]["state"] != "connected" else 0)
PY
