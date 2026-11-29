# Vision Pilot: architecture as implemented

Audited commit `8980119f` (v1.2-129). All references are `vision_pilot/<path>:<line>`. This describes what the code
does, which in several places differs from the README and the website.

## 1. Execution sequence (one thread of control)

```text
main()                                                        VisionPilot/app/vision_pilot.cpp
 ├─ load_vision_pilot_config()  vision_pilot.conf (+ _ros2 / _test)    (the --config resolver at
 │                                                                      vision_pilot_config.hpp:71 is never called)
 ├─ source: ROS 2 topic | V4L2 device | video file                     vision_pilot.cpp:60-82
 ├─ vehicle: VehicleRos2Interface | CanInterface (stub) | FileInterface
 ├─ OnnxEngine (cpu|cuda|tensorrt) → InferencePipeline (3 sessions)    vision_pilot.cpp:110-111
 ├─ Planner(speed_limit, L)                                            vision_pilot.cpp:112
 ├─ H = load_matrix("H.yaml") (relative path config/ or /usr/share)    vision_pilot.cpp:127
 └─ loop:
     frame ← camera.get_latest_frame()              (empty → sleep 5 ms; no staleness/timestamp check)
     preprocess(frame) → warped (BEV via C) , resized (2:1 top-crop → 1024×512)   image_preprocessor.cpp:10-22
     pipeline.process(warped, resized)                                            inference.cpp:147-212
        ├─ needs 2 frames (prev, curr)  → AutoDrive(prev_warped, curr_warped)    [std::async]
        ├─ AutoSteer(resized)                                                    [std::async]
        ├─ AutoSpeed(resized)                                                    [std::async]
        ├─ LongitudinalFusion.update(AutoDrive, AutoSpeed)   (dt not passed → fixed 0.10 s)   inference.cpp:207
        └─ LateralFusion.update(AutoSteer, AutoDrive)        (dt not passed → fixed 0.10 s)   inference.cpp:208
     ego_v ← vehicle.read()                         (ROS: last Float64, initial 0.0; CAN stub: always 0.0)
     plan ← planner.compute_plan(cte, epsi, κ, ego_v, has_cipo, cipo_v, cipo_dist)   vision_pilot.cpp:170
     vehicle.write(plan.steering[1], plan.acceleration)                               vision_pilot.cpp:188
     visualize(...)  → returns false ⇒ main() returns 1                              vision_pilot.cpp:193-197
```

There is **no arbitration layer** between the planner and `vehicle_interface->write()`: no command limits, no
validity gate, no watchdog, no stale-input check and no disagreement handling. The "Safety Guardian" directory holds
the fusion filters and the planner; it is not a monitor.

## 2. Modules

| Module | Path | What the code does |
|---|---|---|
| config | `modules/config` | `key = value` parser; requires `speed_limit`, `L`; loads ROS/test files conditionally |
| common | `modules/common` | `Plan {acceleration, steering[], warnings[]}`, `Warning {FCW, AEB, LLDW, RLDW}`, `find_config` |
| sensing/camera_interface | V4L2 (MJPG, FPS only, resolution not set) and video file reader |
| sensing/image_preprocessing | `warpPerspective(C)` to 1024×512 BEV; 2:1 top crop + resize |
| sensing/vehicle_interface | `CanInterface` **stub** (`read()` returns 0.0 at `can_interface.cpp:7`, `write()` no-op); speed-log file reader |
| middleware_interfaces/ros2 | camera subscriber (reliable QoS depth 1, header discarded) and vehicle bridge (`std_msgs/Float64` in/out) |
| engine | ONNX Runtime session factory; CPU sessions with graph optimisation disabled; TensorRT engine cache in `/tmp` |
| models | AutoDrive / AutoSteer / AutoSpeed wrappers and the two-frame pipeline |
| safety_guardian/fusion | longitudinal particle filter (500 particles), lateral polynomial RANSAC + two particle filters (300 each) |
| safety_guardian/planning | IDM longitudinal + Ipopt/CppAD spatial MPC lateral; warning flags |
| visualization | OpenCV HUD, debug display, optional heuristic "occupancy" panel, optional WebRTC server |
| logging | MISRA-oriented lock-free logger; optional Rerun `.rrd` recorder |

## 3. Data flow by quantity

### Longitudinal (`longitudinal_fusion.cpp`)
1. AutoSpeed boxes of class 1 (CIPO level 1) and 2 (level 2, possible cut-in); bottom-centre projected through
   `H_resized` (ground-plane assumption) → Euclidean ground distance (`project_dist`, :171-176).
2. AutoDrive distance `150·(1 − d)` is used only when `sigmoid(flag_logit) ≥ 0.40` (:56-83), with noise 1.5–8 m.
3. Particle filter `[distance, velocity]`, constant velocity, **dt = 0.10 s always** (the caller never passes dt).
4. If neither network confirms a target, the estimate is returned as **`valid = true, distance = 150 m`** (:65-74) –
   the same output whether the road is clear or both models failed.
5. Output: `distance_m`, `velocity_ms` (relative, negative = closing), `distance_stddev_m`, `cut_in_detected`.

### Lateral (`lateral_fusion.cpp`)
1. AutoSteer `xp[i]` (64 rows `linspace(0, 511)`) kept where `h_vector[i] ≥ 0.5` (:188), projected to ground,
   kept for 0.5–120 m.
2. Quadratic RANSAC (80 iterations, 0.20 m, ≥ 12 inliers, |CTE| ≤ 3 m); CTE and yaw at the nearest inlier, curvature
   = median over 3–25 m.
3. CTE/yaw particle filter is predicted and updated **only when the path fit is valid**; once initialised,
   `est.valid = true` on every later frame (:104-127), even if no path is seen again – the last state is reported as
   current indefinitely.
4. Curvature filter fuses path curvature and AutoDrive `curvature_raw × 0.21`.

### Planning (`planning.cpp`, `longitudinal_planning.cpp`, `lateral_planning.cpp`)
* IDM acceleration with a curvature speed cap `sqrt(μg/|κ|)`, μ = 0.2. `delta_v = cipo_v`
  (`longitudinal_planning.cpp:20`): the caller passes the fused **relative** velocity (negative when closing,
  `vision_pilot.cpp:164`), or `speed_limit` (absolute) for a free road, while the planner test passes the lead's
  **absolute** speed. Standard IDM uses Δv = v_ego − v_lead. The approach term therefore has the wrong sign for a
  closing target in production, which reduces braking when it is most needed.
* Acceleration is **not clamped** anywhere before `write()`; the CARLA bridge comment records a −50 m/s² request.
* Spatial MPC: 20 steps, steering ±0.442 rad, Ipopt with a 15 ms CPU budget (`lateral_planning.cpp:213`); the
  solver status is never checked and `solution.x` is returned regardless (:222-226).
* `KAPPA_MAX = tan(0.4363)/L` uses `L` (documented as front-axle-to-CoG) as the wheelbase (`planning.cpp:34`).
* Planner `dt = 0.05 s` (50 Hz) while the camera loop defaults to 10 Hz.
* **Warnings:** LLDW/RLDW when |CTE| > 0.5 m (:104-115). **FCW when the requested acceleration is −5…−3 m/s², AEB when
  it is below −5 m/s²** (:118-126). These are labels on the planner's own output. There is no perception-level
  time-to-collision and no separate emergency path.

## 4. Differences from the published description

| Published claim | Implementation |
|---|---|
| "Safety Guardian … where the two paths disagree, the conservative interpretation wins" (website) | Weighted particle-filter fusion; no disagreement detection, no minimum-distance rule |
| AEB "applies braking automatically" | A warning enum set from the planner's acceleration; braking is whatever IDM requested |
| ISA "map-based" (website) | `speed_limit` from config, shown on the HUD; no map data, no sign detection anywhere |
| "Commands go out over CAN via vehicle.dbc" | `vehicle.dbc` is empty; `CanInterface` is a stub |
| Software requirements "traced to" | `Functional_Safety/SOFTWARE_REQUIREMENTS.md` contains only a title |
| AutoSpeed input is letterboxed (`auto_speed.hpp`) | Plain top-crop + resize (`image_preprocessor.cpp`) |
| Steering output `[δ0, δ0, δ1, …]` (`planning.hpp`) | `[δ0 … δ18]`; `main` sends `steering[1]`, the Rerun log records `steering[0]` |
| Module READMEs: `./VisionPilot 1 /dev/video0 10 1 8080` | `main()` parses only `--debug-viz` |
| WebRTC on 127.0.0.1 with libsoup (README) | Boost.Beast on 0.0.0.0 |

## 5. Simulation integrations

* **CARLA ROS 2** (`Simulation/CARLA/ROS2`): spawn script in synchronous mode at exactly 10 Hz
  (`fixed_delta_seconds = 0.1`, matching the filters' fixed dt); speed publisher (`/vehicle/speed` from the actor's
  snapshot); control publisher converting steering + acceleration into `AckermannDriveStamped`
  (target speed = v + 2 s·a). Its watchdog is commented out and would crash if enabled (`control_pub_` undefined);
  its declared acceleration limits are unused.
* **CARLA Zenoh**: depends on `VisionPilot/Middleware_Recipes/` and a submodule that are not in this checkout; uses
  different models (SceneSeg, DomainSeg, Scene3D, EgoLanes). Not buildable here.
* **SODA.Sim**: targets the Vision Pilot **0.9** configuration format; incompatible with this code.
