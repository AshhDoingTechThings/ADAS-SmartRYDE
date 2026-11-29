# Integration assessment

Categories (from the brief): **REUSE AS-IS · ADAPT · WRAP THROUGH ROS 2 · USE ONLY IN OPTIONAL CARLA SIMULATION ·
STUDY AS REFERENCE · DO NOT USE.** ADAS-SmartRYDE is a 0.5 m/s campus golf cart with Nav2 as the primary planner and
an independent safety supervisor as the final authority; it is not a highway L2 car.

## The seven conditions for implementing anything

| Component | 1 source understood | 2 licence verified | 3 deps compatible/isolatable | 4 I/O understood | 5 meaningful campus use | 6 no safety bypass | 7 testable without actuation | Decision |
|---|---|---|---|---|---|---|---|---|
| Ground-homography calibration (`Calibration/`) | ✔ | ✔ Apache-2.0 | ✔ numpy/OpenCV | ✔ | ✔ needed before any camera metric use | ✔ offline tool | ✔ | **implemented (adapted)** |
| AutoSpeed / AutoSteer / AutoDrive models | ✔ (incl. two output defects) | ✘ weights **unverified** | ✔ onnxruntime (isolatable) | ✔ | ✘ not shown: highway viewpoint and range; blank-frame behaviour unsafe | ✔ if observe-only | ✔ | **not implemented** |
| Fusion (particle filters) | ✔ | ✔ | ✔ | ✔ | ✘ fixed dt, fail-unsafe defaults | ✔ if observe-only | ✔ | not implemented |
| Planning (IDM + Ipopt MPC) | ✔ | ✔ (+EPL-2.0 deps) | ✘ C++/Ipopt, not macOS | ✔ | ✘ duplicates Nav2/RPP; defects F6–F8 | ✘ outputs commands | ✔ | **do not use** |
| ROS 2 vehicle/camera bridge | ✔ | ✔ | ✔ | ✔ | ✘ untyped Float64 commands | ✘ bypasses supervisor | ✔ | **do not use** |
| CARLA bridge | ✔ | ✔ (+MIT msgs) | ✘ no CARLA on M4 / Jetson | ✔ | ✘ highway towns, passenger car | n/a (sim) | ✔ | optional, not now |

Condition 2 (weights) and 5 (campus use) fail for the models, so per the brief **no ROS 2 package
(`adas_vision_pilot_bridge`) and no Mission Control page were created**: there is no working, meaningful ROS
integration to display. The proposed shape of a future observe-only adapter is documented in
[INTEGRATION_ARCHITECTURE.md](INTEGRATION_ARCHITECTURE.md).

## Component decisions

| Vision Pilot component | Category | Reason (with sources) |
|---|---|---|
| **AutoSpeed** (`models/weights/autospeed_*.onnx`, `models/src/auto_speed.cpp`) | **STUDY AS REFERENCE** (research-only evaluation) | Classifies *lane relevance* (CIPO levels 1–3), not pedestrians/vehicles; distance only via a flat-ground homography; double-sigmoid bug (`auto_speed.cpp:133`); zero detections on campus images; weights' licence unverified |
| **AutoSteer** (`autosteer_*.onnx`, `auto_steer.cpp`, `lateral_fusion.cpp`) | **STUDY AS REFERENCE** | 64-row ego-path regression is a useful idea for unmarked campus roads, but `h_vector` is not a probability, a black frame yields a valid path, and there is no campus evaluation data |
| **AutoDrive** (`autodrive_*.onnx`, `auto_drive.cpp`) | **DO NOT USE** (for the cart) | Sees only the 15–150 m band (rows 179–222 of the cart camera); unbounded distance head; outputs distances for blank frames; int8 and fp32 disagree strongly |
| **FCW** (`planning.cpp:118-121`) | **STUDY AS REFERENCE** | A threshold on the planner's own deceleration request, not a perception-based warning; ADAS-SmartRYDE's supervisor already has a caution corridor and stop zone from LiDAR/ultrasonics |
| **AEB** (`planning.cpp:122-125`) | **DO NOT USE** | Warning label only; no independent braking path. ADAS-SmartRYDE's protective stop is the real equivalent and stays the only authority |
| **LKAS / lateral MPC** (`lateral_planning.cpp`) | **DO NOT USE** | Duplicates Nav2 RPP; Ipopt status unchecked; passenger-car parameters (±0.442 rad, L confusion) |
| **LDW** (`planning.cpp:104-115`) | **STUDY AS REFERENCE** | \|CTE\| > 0.5 m against a camera path; the cart's road-edge monitoring is the keep-out mask + ground-truth checks in simulation |
| **ISA** | **DO NOT USE** | Not implemented beyond a configured `speed_limit`; the cart's speed cap is `max_speed` (0.5 m/s) end-to-end |
| **ACC** (IDM, `longitudinal_planning.cpp`) | **STUDY AS REFERENCE** (future option only) | Δv sign inconsistency (F6) and unclamped output; any future following behaviour would be specified against the supervisor |
| **Autopilot** (whole loop, `app/vision_pilot.cpp`) | **DO NOT USE** | Would replace Nav2 and bypass the supervisor; no arbitration, no stale-input handling |
| **Camera calibration** (`Calibration/*.py`) | **ADAPT** → done | Adapted into `simulation/adas_campus_sim/calibration/` with redundancy, residuals, undistortion, analytic model and tests |
| **ONNX Runtime engine** (`modules/engine`) | **STUDY AS REFERENCE** | Python `onnxruntime` is the right route on macOS/Jetson if models are ever wrapped; the C++ engine adds nothing for ADAS-SmartRYDE |
| **ROS 2 interface** (`middleware_interfaces`) | **DO NOT USE** | Untyped `Float64` commands, no timestamps, reliable image QoS, global `rclcpp::shutdown()` in a destructor |
| **CARLA bridge** (`Simulation/CARLA/ROS2`) | **USE ONLY IN OPTIONAL CARLA SIMULATION** (not now) | Requires Linux x86_64 + NVIDIA; watchdog broken; useful only for separate highway-perception experiments |
| **Zenoh / SODA.Sim** | **DO NOT USE** | Broken in this checkout (missing directories/submodule) / targets v0.9 |
| **Logger** (`modules/logging`) | **STUDY AS REFERENCE** | Good allocation-free design; ADAS-SmartRYDE is Python/rclpy and does not need it |
| **Particle filters** (`safety_guardian/fusion`) | **STUDY AS REFERENCE** | Log-weight systematic resampling is sound; fixed dt and fail-unsafe validity are not |
| **WebRTC streaming** | **DO NOT USE** | Security findings S1/S2; Mission Control already streams over its own backend |
| **Heuristic occupancy view** | **DO NOT USE** | Draws every detection as a car; debugging only |
| **Docker images** | **DO NOT USE** | x86_64/root/xhost; ADAS-SmartRYDE runs natively (RoboStack / apt) |
| **MISRA CodeQL workflow** | **STUDY AS REFERENCE** | A good pattern for a future C++ component; not applicable to the Python stack |

## Highway-specific vs transferable

| Highway-specific | Potentially transferable to the campus |
|---|---|
| AutoDrive (15–150 m band, D_MAX 150 m, Zenseact viewpoint) | Ground-plane calibration procedure (done) |
| AutoSpeed CIPO-level classes (lanes) | Ego-path-as-row-offsets idea (AutoSteer) for unmarked roads – would need campus training data |
| IDM with 33.3 m/s limit, μ = 0.2 curvature cap | Particle-filter smoothing pattern with explicit dt |
| MPC tuned for passenger-car wheelbase and ±25° wheel angle | Two-frame temporal cue idea (AutoDrive) – needs a campus-specific model |
| 50–55° camera, windscreen mount, 1–3° pitch | Logging design (allocation-free) for a future C++ node |

## What changed in ADAS-SmartRYDE

* **New:** `simulation/adas_campus_sim/calibration/` (module, NOTICE, README, simulated-camera homography record,
  14 tests), `simulation/adas_campus_sim/docs/CAMERA_CALIBRATION.md`, this `vision_pilot_audit/` folder.
* **Modified:** `.gitignore` (ignore `vision_pilot/`), `.github/workflows/ci.yml` (calibration tests in the existing
  perception-validation job).
* **Unchanged:** all six ROS 2 packages, Nav2 configuration, safety supervisor, YOLOv8 train4 checkpoint, Mission
  Control, maps, worlds, scenarios.
