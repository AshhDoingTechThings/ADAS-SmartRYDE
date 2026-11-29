#!/usr/bin/env bash
# Run every scenario headless, one after another, and write test_results/SCENARIO_SUMMARY.md
WS="$(cd "$(dirname "$0")/.." && pwd)"
# Default: every scenario in config/scenarios.yaml, in file order (safety regression + pedestrian behaviour).
DEFAULT=$(. "$WS/scripts/env.sh" >/dev/null && python -c "import yaml;print(' '.join(yaml.safe_load(open('$WS/config/scenarios.yaml'))['scenarios']))")
SCENARIOS=${*:-$DEFAULT}
for s in $SCENARIOS; do "$WS/scripts/run_scenario.sh" "$s"; done
python3 "$WS/scripts/summarise_results.py"
