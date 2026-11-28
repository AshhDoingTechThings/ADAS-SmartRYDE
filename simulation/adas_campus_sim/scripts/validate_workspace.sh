#!/usr/bin/env bash
# One-shot validation: environment, build, unit/static tests, map checks, YOLO checkpoint.
# Does NOT start Gazebo; use scripts/run_all_scenarios.sh for the integration scenarios.
WS="$(cd "$(dirname "$0")/.." && pwd)"; cd "$WS"
. "$WS/scripts/env.sh" || exit 2
fail=0
step() { echo; echo "=== $1"; }
step "versions";  echo "ROS_DISTRO=$ROS_DISTRO"; gz sim --versions; python --version
step "colcon build"; colcon build --event-handlers console_cohesion- 2>&1 | tail -3 || fail=1
. "$WS/install/setup.bash" 2>/dev/null || . "$WS/install/setup.zsh"
step "colcon test"; colcon test --event-handlers console_cohesion- > /dev/null 2>&1; colcon test-result --all | tail -4 || fail=1
step "workspace guard tests"; python -m pytest -q tests || fail=1
step "map validation"; python scripts/validate_map.py | tail -2 || fail=1
step "SDF validity"; gz sdf -k worlds/vjit_campus_provisional.sdf || fail=1
for m in models/scenario_objects/*/model.sdf; do gz sdf -k "$m" >/dev/null || { echo "invalid $m"; fail=1; }; done
step "YOLO checkpoint"; python scripts/inspect_yolo_checkpoint.py assets/yolo/campus_yolov8n_train4_best.pt \
  --data assets/yolo/roboflow_v3_data.yaml --json test_results/audit/yolo_train4.json 2>/dev/null | \
  python -c "import json,sys; d=json.load(sys.stdin); print('loads', d['loads'], 'task', d.get('task'), 'classes', d.get('num_classes'), 'names_match_yaml', d.get('names_match_dataset_yaml'))" || fail=1
echo; [ $fail -eq 0 ] && echo "VALIDATION PASSED" || echo "VALIDATION FAILED"; exit $fail
