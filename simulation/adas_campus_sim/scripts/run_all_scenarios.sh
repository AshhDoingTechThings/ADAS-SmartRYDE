#!/usr/bin/env bash
# Run every scenario headless, one after another, and write test_results/SCENARIO_SUMMARY.md
WS="$(cd "$(dirname "$0")/.." && pwd)"
SCENARIOS=${*:-"clear_road pedestrian_crossing pedestrian_standing parked_vehicle barrier_narrowing tight_junction lidar_loss stale_camera stale_odometry localization_loss estop_reset destination_reached"}
for s in $SCENARIOS; do "$WS/scripts/run_scenario.sh" "$s"; done
python3 "$WS/scripts/summarise_results.py"
