# Test plan and results

All tests are simulation-only or offline. No physical vehicle movement, GPIO, steering, accelerator or brake
actuation was involved. Dates: 2026-11-29, branch `feature/vision-pilot-integration`, Apple M4, macOS, RoboStack
ROS 2 Jazzy, Gazebo Harmonic 8.10.

## 1. Regression suite (existing ADAS-SmartRYDE checks)

No ROS package, configuration, model, map, world or UI file changed in this work, so the "before" and "after" code of
the running stack is identical. The suite was run once on the feature branch:

| Check | Command | Result |
|---|---|---|
| colcon build | `scripts/validate_workspace.sh` | 6 packages finished |
| ROS package tests | colcon test | **62 tests, 0 errors, 0 failures, 0 skipped** |
| Workspace guard tests (no GPIO/PWM/serial/CAN, hygiene) | `pytest tests` | **10 passed** |
| Map validation | `scripts/validate_map.py` | **ALL CHECKS PASSED** |
| World / model SDF validity | `gz sdf -k` | **valid** |
| YOLO train4 checkpoint | `scripts/inspect_yolo_checkpoint.py` | loads, 21 classes, names match the dataset YAML; file unchanged (git clean) |
| Perception validation tools | `pytest perception_validation/tests` | **19 passed** |
| Dashboard backend | `pytest` (rclpy available), `ruff`, `mypy --strict` | **155 passed**, ruff clean, mypy clean (37 files) |
| Dashboard frontend | `npm run typecheck`, `lint`, `test`, `vite build` | typecheck 0 errors, lint clean, **41 / 41 tests**, build OK |
| Safety scenarios (headless Gazebo, 0.5 m/s) | `scripts/run_scenario.sh <name>` | see below |

### Safety scenarios re-run

| Scenario | Checks | Key results | Verdict |
|---|---|---|---|
| `estop_reset` | 22 / 22 pass | stopped after E-stop, **latched (no motion)**, arming refused during E-stop, reset → DISARMED, no motion until re-armed, goal reached 0.44 m from target, max speed 0.501 m/s | **PASS** |
| `stale_camera` | 21 / 21 pass | **SENSOR_FAULT latched quickly**, vehicle stopped, reset refused while stale, still latched after recovery, reset accepted after recovery, goal reached 0.46 m, max speed 0.500 m/s | **PASS** |
| `pedestrian_crossing` | 16 / 16 pass | yielded to the pedestrian, **min ground-truth clearance 2.20 m**, stayed on the drivable area, max speed 0.504 m/s | **PASS** |

The full 12-scenario suite was not re-run because no code on the scenario path changed; the three scenarios above
exercise the supervisor's E-stop latch, sensor-staleness fault and protective stop. The committed scenario reports
under `test_results/scenarios/` were restored after the runs, so the branch does not change them.

## 2. New tests (calibration module)

`simulation/adas_campus_sim/calibration/tests/test_ground_homography.py`: **14 passed**; also run in CI
(perception-validation job), together with a check that `sim_camera_ground_homography.yaml` is regenerated
identically from `config/sensors.yaml`.

| Test | What it proves |
|---|---|
| analytic vs independent pinhole projection | the analytic homography matches a direct camera projection to 1e-6 px |
| cross-check with the audit harness | ground point 5 m ahead of the bumper → pixel (320, 305.1), identical in both implementations |
| horizon rejection | pixels at or above the horizon raise instead of returning a bogus point |
| exact recovery with statistics | 7-point fit recovers H; RMS and leave-one-out ≈ 0 |
| 4-point fit hides a 40 cm error, 6 points reveal it | the reason the adaptation requires redundancy |
| degenerate layouts (collinear, coincident) | rejected |
| fewer than 4 points | rejected |
| undistortion | with strong barrel distortion, the corrected fit has < 1 mm RMS while the naive fit does not |
| rescaling + aspect guard | rescaled H is consistent; mismatched aspect ratios rejected |
| blind zone | nearest visible ground of the simulated camera is 3.6–3.8 m from the rear axle |
| end-to-end synthetic checkerboards | rendered boards are detected, sorted and fitted; check points within 5 cm |
| YAML record round-trip + CLI analytic | status `SIMULATION ONLY`, camera height 1.60 m, matrix identical |
| CLI fit | measured-points CSV → record with RMS and leave-one-out |

Lint: `ruff check --line-length 120 --select E,F,W,I,B,UP,SIM calibration vision_pilot_audit/tools` clean.

## 3. Vision Pilot model validation (offline, isolated venv)

[`tools/vp_model_eval.py`](tools/vp_model_eval.py) → [`reports/model_validation.json`](reports/model_validation.json).

| Required item | Result |
|---|---|
| Model load | all 6 load on CPU and CoreML (CoreML splits graphs into partitions, e.g. 13 for AutoSpeed fp32 and 163 for AutoSpeed int8; unsupported nodes stay on CPU) |
| Input dimensions | as in MODEL_ANALYSIS.md; wrong shapes rejected by ONNX Runtime |
| Output structure | verified against the C++ decoding; two defects found (double sigmoid; `h_vector` not a probability) |
| CPU latency (fp32) | AutoSpeed 23.6 ms, AutoSteer 17.7 ms, AutoDrive 28.7 ms (median of 10) |
| CoreML latency (fp32) | 10.4 / 10.3 / 12.7 ms |
| int8 | slower than fp32 on CPU (38.7 / 27.2 / 48.1 ms); CoreML int8 AutoSpeed fails at run time |
| CUDA / TensorRT | not available on this machine – not tested |
| FPS | sequential fp32 CPU ≈ 14 Hz; Vision Pilot runs the three models in parallel |
| Memory | peak RSS growth per session 0.2–346 MB (largest for CoreML int8 compilation) |
| Confidence behaviour | AutoSpeed scores compressed to [0.5, 0.73] by the double sigmoid |
| Empty-result behaviour | AutoSpeed: no detections on blank/noise frames; AutoDrive: still outputs a distance (14–50 m) with low presence p; AutoSteer: 13 valid rows on a black frame → valid path in the fusion replica |
| Invalid-output handling | NaN input propagates through AutoSteer (CPU); the C++ has no finiteness checks |
| Separation from YOLOv8 | models run in a separate venv; train4 untouched; outputs not combined |

## 4. Tests required before any future Vision Pilot adapter (not built now)

| Area | Test |
|---|---|
| Model load | missing weights / missing onnxruntime → `UNAVAILABLE` status, rest of the stack unaffected |
| Input format | rgb8/bgr8 conversion, stamp propagation, resolution vs calibration record |
| Output format | single sigmoid; ranges; finiteness; typed, stamped messages |
| Invalid / empty output | empty arrays never mean "road clear"; NaN/inf rejected and counted |
| Stale camera | image age > threshold → `DEGRADED`, outputs withdrawn |
| Blank/covered camera | uniform/black frame detector → no path published |
| Lost model process | node death detected by Mission Control; no effect on Nav2 or the supervisor |
| High latency | latency > budget → `DEGRADED` |
| Confidence below threshold | no output, not a default value |
| Model disagreement | YOLOv8 / LiDAR / Vision Pilot disagreement counters reported, never fused away |
| ROS disconnect | gateway shows `UNAVAILABLE`; nothing else changes |
| Supervisor protective stop | unaffected by any adapter output (no topic connection) |
| E-stop latched | remains latched; adapter has no service or topic that can reset it |
| Workspace guard | adapter imports no GPIO/PWM/serial/CAN library (existing `tests/test_workspace_safety.py`) |
