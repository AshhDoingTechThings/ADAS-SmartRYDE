# Recommendations

## Final rating per component

| Component | Rating | One-line reason |
|---|---|---|
| Ground-plane camera calibration (`Calibration/`) | **INTEGRATE NOW** – done (adapted) | Apache-2.0, pure OpenCV/NumPy, needed for any camera metric work; improved with redundancy, residuals and undistortion |
| Calibration procedure / camera mounting guidance | **INTEGRATE NOW** – done (as `docs/CAMERA_CALIBRATION.md`) | Turned into a measurement procedure for the IMX477 with acceptance criteria |
| AutoSteer model (ego path) | **RESEARCH ONLY** | Interesting for unmarked roads, but blank-frame path hallucination, undocumented `h` semantics, no campus data, weights' licence unverified |
| AutoSpeed model (CIPO levels) | **RESEARCH ONLY** | Lane-relevance classes, not object types; double-sigmoid defect; no detections on campus imagery |
| AutoDrive model | **DO NOT INTEGRATE** | Highway range band (15–150 m) outside the cart's working range; unbounded distance; outputs for blank frames |
| ONNX Runtime as an inference route | **KEEP OPTIONAL** | Works on M4 (CPU/CoreML fp32); the natural route if a future campus model is exported to ONNX |
| Particle-filter fusion | **RESEARCH ONLY** (study as reference) | Sound resampling; fixed dt and fail-unsafe validity |
| IDM / ACC | **RESEARCH ONLY** (future option) | Δv sign inconsistency, unclamped output |
| Lateral MPC / LKAS / Autopilot loop | **DO NOT INTEGRATE** | Duplicates Nav2; bypasses the supervisor; Ipopt status unchecked |
| FCW / LDW logic | **RESEARCH ONLY** | Thresholds on planner output / camera CTE; the supervisor already covers the cart's needs |
| AEB, ISA | **DO NOT INTEGRATE** | Not real functions in this code (labels / static config) |
| ROS 2 camera/vehicle interfaces | **DO NOT INTEGRATE** | Untyped commands without timestamps; supervisor bypass |
| CARLA ROS 2 bridge | **KEEP OPTIONAL** (separate Linux/NVIDIA host only) | Not runnable on M4 or Jetson; never in the main launch |
| Zenoh / SODA.Sim integrations | **DO NOT INTEGRATE** | Broken in this checkout / targets v0.9 |
| WebRTC streaming | **DO NOT INTEGRATE** | Unauthenticated listener on 0.0.0.0 (S1/S2) |
| Logger, MISRA CodeQL workflow | **RESEARCH ONLY** (reference) | Good patterns for a future C++ node; not needed in a Python stack |
| Docker images | **DO NOT INTEGRATE** | x86_64, root, `xhost +local:docker` |

## Prioritised plan

1. **Choose and measure the real camera** (next engineering milestone). Pick the IMX477 lens for the cart's needs,
   fix the sensor mode, mount it, run [`docs/CAMERA_CALIBRATION.md`](../simulation/adas_campus_sim/docs/CAMERA_CALIBRATION.md)
   (intrinsics → ≥ 6-point ground homography with residuals → 3-point verification) and update
   `config/sensors.yaml` with measured values. This is a prerequisite for every camera-based capability, Vision Pilot
   or not.
2. **Resolve weight provenance** before any further model work: read the `auto_speed`, `auto_steer` and
   `auto_drive` repositories' licences and dataset terms, and record them in
   [LICENSE_AND_PROVENANCE.md](LICENSE_AND_PROVENANCE.md).
3. **Collect campus evaluation data** using the existing
   [`CAPTURE_PROTOCOL.md`](../simulation/adas_campus_sim/test_results/real_world_yolo/CAPTURE_PROTOCOL.md), adding
   GNSS and odometry, so that any path model (AutoSteer or a campus-trained successor) can be measured against
   ground truth.
4. **Only then** consider the observe-only adapter of
   [INTEGRATION_ARCHITECTURE.md](INTEGRATION_ARCHITECTURE.md): blank-frame detector, stamp/age checks, single sigmoid,
   explicit `DEGRADED` state, read-only Mission Control page, no command path.
5. **Upstream reports (optional, courtesy):** the double sigmoid (`auto_speed.cpp:133`), the IDM Δv convention
   (`longitudinal_planning.cpp:20`), the fail-unsafe fusion defaults, the unchecked Ipopt status, the black-frame
   path, the Zenoh heap overflow and the WebRTC listener are defects worth reporting to the Vision Pilot maintainers.
   (Not done here: posting to an external project needs your decision.)

## What not to do

* Do not copy Vision Pilot's C++ loop, planner or ROS bridges into ADAS-SmartRYDE.
* Do not let any Vision Pilot output reach `/nav/cmd_vel`, `/vehicle/ackermann_cmd_request`, the supervisor's
  command input or the vehicle interface.
* Do not use the sample `H.yaml` or the simulated-camera record for real hardware.
* Do not add CARLA to `campus_sim.launch.py` or replace Gazebo.
* Do not treat the README's "productionizable and safety certifiable" wording as evidence of anything.
