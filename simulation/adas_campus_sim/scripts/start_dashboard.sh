#!/usr/bin/env bash
# ADAS-SmartRYDE Mission Control launcher (simulation only).
#
#   cd ~/ADAS-SmartRYDE/simulation/adas_campus_sim
#   source scripts/env.sh
#   ./scripts/start_dashboard.sh [--with-sim] [--gui] [--max-speed M] [--dev] [--no-browser]
#
#   (default)     production mode: builds the frontend if needed; the FastAPI backend serves it
#                 at http://127.0.0.1:8765
#   --dev         also run the Vite dev server (hot reload) at http://127.0.0.1:5173
#   --with-sim    also start the existing Gazebo simulation (campus_sim.launch.py, rviz:=false),
#                 refused if a simulator is already running
#   --gui         with --with-sim: open the Gazebo GUI as well
#   --max-speed M with --with-sim: speed cap in m/s for Nav2, the drive chain and the safety
#                 supervisor (default 0.5 from vehicle_dimensions.yaml, the validated value;
#                 at most hard_max_speed = 3.0)
#   --no-browser  do not open a browser window
#
# Every process started here runs in its own process group; its group id is recorded in
# dashboard/runtime/pids/ and scripts/stop_dashboard.sh stops exactly those groups.
# Logs: dashboard/runtime/logs/. (No "set -u": conda activation hooks use unset variables.)
set -eo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUNTIME="${ADAS_DASHBOARD_RUNTIME_DIR:-$WS/dashboard/runtime}"
LOGS="$RUNTIME/logs"
PIDS="$RUNTIME/pids"
FRONTEND="$WS/dashboard/frontend"
BACKEND="$WS/dashboard/backend"
HOST="${ADAS_DASHBOARD_HOST:-127.0.0.1}"
PORT="${ADAS_DASHBOARD_PORT:-8765}"
DEV=0 WITH_SIM=0 GUI=false OPEN_BROWSER=1 MAX_SPEED=""

while [ $# -gt 0 ]; do
  case "$1" in
    --dev) DEV=1 ;;
    --with-sim) WITH_SIM=1 ;;
    --gui) GUI=true ;;
    --max-speed) MAX_SPEED="${2:-}"; shift ;;
    --max-speed=*) MAX_SPEED="${1#*=}" ;;
    --no-browser) OPEN_BROWSER=0 ;;
    -h|--help) sed -n '2,25p' "$0"; exit 0 ;;
    *) echo "unknown option: $1 (see --help)" >&2; exit 2 ;;
  esac
  shift
done
if [ -n "$MAX_SPEED" ]; then
  [ "$WITH_SIM" = 1 ] || { echo "--max-speed needs --with-sim (or pass max_speed:= to your own ros2 launch)" >&2; exit 2; }
  python3 -c "import sys; v=float(sys.argv[1]); sys.exit(0 if 0 < v <= 3.0 else 1)" "$MAX_SPEED" 2>/dev/null \
    || { echo "--max-speed must be a number in (0, 3.0] m/s, got '$MAX_SPEED'" >&2; exit 2; }
fi

say()  { printf '[dashboard] %s\n' "$*"; }
fail() { printf '[dashboard] ERROR: %s\n' "$*" >&2; exit 1; }

# Each background job gets its own process group (job control), so it can be stopped as a unit.
set -m

pgid_alive() { kill -0 -- "-$1" 2>/dev/null; }
running_from_pidfile() {           # $1 = pid file -> 0 if its process group is still alive
  [ -f "$1" ] || return 1
  local pg; pg="$(head -n1 "$1")"
  [ -n "$pg" ] && pgid_alive "$pg"
}
start_group() {                    # $1 = name, $2 = log file, $3 = marker for stop_dashboard.sh, rest = command
  local name="$1" log="$2" marker="$3"; shift 3
  nohup "$@" >>"$log" 2>&1 &
  local pg=$!
  printf '%s\n%s\n' "$pg" "$marker" > "$PIDS/$name.pgid"
  say "started $name (process group $pg) - log: ${log#"$WS"/}"
}
wait_http() {                      # $1 = url, $2 = seconds
  local i
  for ((i = 0; i < $2 * 4; i++)); do
    curl -fsS -o /dev/null --max-time 1 "$1" 2>/dev/null && return 0
    sleep 0.25
  done
  return 1
}

# 1. project root ------------------------------------------------------------------------------
[ -f "$WS/config/dashboard_topics.yaml" ] && [ -d "$BACKEND/adas_dashboard" ] && [ -f "$FRONTEND/package.json" ] \
  || fail "not an ADAS-SmartRYDE simulation workspace: $WS"
mkdir -p "$LOGS" "$PIDS"

# 2. ROS 2 Jazzy -------------------------------------------------------------------------------
[ "${ROS_DISTRO:-}" = "jazzy" ] || fail "ROS 2 Jazzy is not sourced. Run: source scripts/env.sh"
python3 -c "import rclpy, nav2_msgs.action, vision_msgs.msg" 2>/dev/null \
  || fail "rclpy / ROS message packages not importable from python3. Run: source scripts/env.sh"
[ -d "$WS/install/adas_gazebo_bringup" ] || say "warning: workspace not built (colcon build) - simulator/scenarios unavailable"

# 3. backend dependencies -----------------------------------------------------------------------
python3 -c "import fastapi, uvicorn, pydantic, websockets, numpy, yaml, PIL" 2>/dev/null \
  || fail "backend dependencies missing. Install into the ROS environment: python3 -m pip install -e '$BACKEND'"

# 4. Node.js / npm ------------------------------------------------------------------------------
command -v node >/dev/null && command -v npm >/dev/null || fail "Node.js >= 20.19 and npm are required"
node -e 'const [a,b]=process.versions.node.split(".").map(Number); process.exit(a>20||(a===20&&b>=19)?0:1)' \
  || fail "Node.js $(node --version) is too old (need >= 20.19)"

# 5. frontend dependencies, only when needed ----------------------------------------------------
if [ ! -d "$FRONTEND/node_modules" ] || [ "$FRONTEND/package-lock.json" -nt "$FRONTEND/node_modules/.package-lock.json" ]; then
  say "installing frontend dependencies (npm ci) ..."
  (cd "$FRONTEND" && npm ci --no-fund --no-audit) >>"$LOGS/npm.log" 2>&1 || fail "npm ci failed - see $LOGS/npm.log"
fi

# refuse duplicates ------------------------------------------------------------------------------
running_from_pidfile "$PIDS/backend.pgid" && fail "dashboard already running (stop it with scripts/stop_dashboard.sh)"
if command -v lsof >/dev/null && lsof -nP -iTCP:"$PORT" -sTCP:LISTEN >/dev/null 2>&1; then
  fail "port $PORT is already in use"
fi

# optional: the existing Gazebo simulation --------------------------------------------------------
if [ "$WITH_SIM" = 1 ]; then
  if running_from_pidfile "$PIDS/sim.pgid"; then
    say "simulation started by an earlier dashboard session is still running - reusing it"
  elif timeout 10 ros2 node list 2>/dev/null | grep -qx "/safety_supervisor"; then
    say "a simulator is already running (found /safety_supervisor) - not starting a second one"
  else
    start_group sim "$LOGS/sim.log" "campus_sim.launch.py" \
      ros2 launch adas_gazebo_bringup campus_sim.launch.py gui:="$GUI" rviz:=false ${MAX_SPEED:+max_speed:="$MAX_SPEED"}
    [ -n "$MAX_SPEED" ] && say "speed cap: $MAX_SPEED m/s (Nav2, drive chain and safety supervisor)"
    if [ -n "$MAX_SPEED" ] && python3 -c "import sys; sys.exit(0 if float(sys.argv[1]) > 0.5 else 1)" "$MAX_SPEED"; then
      say "WARNING: only 0.5 m/s is validated. At 1.5 m/s pedestrian_crossing failed (0.002 m clearance):"
      say "         see test_results/speed_study/README.md"
    fi
  fi
fi

# frontend build (production mode) ----------------------------------------------------------------
if [ "$DEV" = 0 ]; then
  if [ ! -f "$FRONTEND/dist/index.html" ] || [ -n "$(find "$FRONTEND/src" "$FRONTEND/index.html" -newer "$FRONTEND/dist/index.html" -print -quit)" ]; then
    say "building frontend (npm run build) ..."
    (cd "$FRONTEND" && npm run build) >>"$LOGS/build.log" 2>&1 || fail "frontend build failed - see $LOGS/build.log"
  fi
fi

# backend ----------------------------------------------------------------------------------------
cd "$BACKEND"
ADAS_SIM_WS="$WS" ADAS_DASHBOARD_HOST="$HOST" ADAS_DASHBOARD_PORT="$PORT" ADAS_DASHBOARD_RUNTIME_DIR="$RUNTIME" \
  start_group backend "$LOGS/backend.log" "adas_dashboard" python3 -m adas_dashboard
wait_http "http://$HOST:$PORT/api/health" 30 || fail "backend did not become healthy - see $LOGS/backend.log"
URL="http://$HOST:$PORT/"

# frontend dev server ------------------------------------------------------------------------------
if [ "$DEV" = 1 ]; then
  cd "$FRONTEND"
  ADAS_DASHBOARD_BACKEND="http://$HOST:$PORT" start_group frontend "$LOGS/frontend.log" "vite" npx vite --host 127.0.0.1 --port 5173 --strictPort
  wait_http "http://127.0.0.1:5173/" 30 || fail "Vite dev server did not start - see $LOGS/frontend.log"
  URL="http://127.0.0.1:5173/"
fi

say "Mission Control: $URL   (SIMULATION ONLY - real hardware outputs disabled)"
say "health: scripts/dashboard_healthcheck.sh    stop: scripts/stop_dashboard.sh"
if [ "$OPEN_BROWSER" = 1 ]; then
  if command -v open >/dev/null; then open "$URL"; elif command -v xdg-open >/dev/null; then xdg-open "$URL" >/dev/null 2>&1 || true; fi
fi
