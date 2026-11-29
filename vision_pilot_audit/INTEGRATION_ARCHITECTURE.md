# Integration architecture

## What is integrated now

```text
            real or simulated camera image  (offline, calibration time only)
                         │
                         ▼
   calibration/ground_homography.py  ──►  H (pixel → base_footprint ground, m) + residual report (YAML)
                         │
                         ▼
       (no runtime consumer today – metric distance is still never derived from camera boxes)
```

The running ADAS-SmartRYDE stack is **unchanged**:

```text
camera ─► yolo_detector (train4) ─► /perception/detections, /perception/image_annotated      (observe only)
LiDAR, ultrasonic, odometry, AMCL ─► Nav2 (Smac Hybrid-A*, RPP) ─► /nav/cmd_vel
      ─► ackermann_command_adapter ─► /vehicle/ackermann_cmd_request
      ─► safety_supervisor (FINAL AUTHORITY: E-stop latch, sensor staleness, stop zone, caution corridor)
      ─► /vehicle/ackermann_cmd ─► vehicle_interface_sim (own watchdog) ─► Gazebo cart
```

## The architecture proposed in the brief – and why it is not built yet

The brief's diagram puts Vision Pilot (AutoSpeed, AutoSteer, AutoDrive) beside YOLOv8 as a second perception
branch feeding a fusion layer. Its own rule is to build that only after confirming the interfaces and meeting all
seven conditions. Conditions 2 (weight licence) and 5 (meaningful campus use) fail
([INTEGRATION_ASSESSMENT.md](INTEGRATION_ASSESSMENT.md)), so neither the bridge package nor the fusion layer nor the
Mission Control page exists. Building them now would mean wrapping models whose outputs are not meaningful for the
cart's camera and range, and displaying them would invite misreading.

## Design for a future observe-only adapter (when the conditions are met)

If campus-relevant weights with verified licences become available (or Vision Pilot's models are retrained on campus
data), the adapter must have this shape. The table is a specification, not an implementation.

```text
/camera/image_raw ──► adas_vision_pilot_bridge (rclpy, onnxruntime, OBSERVE ONLY)
                        ├─ input watchdog: stamp age, frame rate, blank/uniform-frame detector
                        ├─ preprocessing from the measured H (calibration/ YAML), never H.yaml
                        ├─ one adapter per model (separate sessions, separate timing)
                        ├─ output sanity: finiteness, ranges, single sigmoid, h_vector semantics
                        └─ publishes typed, stamped, explicitly-invalidatable messages
                                   │
                                   ▼
             Mission Control "Vision Pilot" page (read-only, labelled SIMULATION / OFFLINE REPLAY)
             comparison with YOLOv8 detections and LiDAR obstacles; disagreement counters
                                   ✗  no path to Nav2, the supervisor's command input or the vehicle interface
```

| Topic (proposed) | Type | Frame | Units | Rate | Validity / failure state |
|---|---|---|---|---|---|
| `/vision_pilot/status` | `std_msgs/String` (JSON, transient local) | — | — | 1 Hz | `UNAVAILABLE` (no weights / onnxruntime), `DEGRADED` (stale or blank input, high latency), `RUNNING`; model load results, latency, frame age |
| `/vision_pilot/in_path_objects` | `vision_msgs/Detection2DArray` | `camera_optical_frame`, input image stamp | pixels | camera rate | header stamp = image stamp; `class_id` = `CIPO_L1/L2/L3/OTHER`; scores single-sigmoid; empty array ≠ "road clear" |
| `/vision_pilot/ego_path` | `nav_msgs/Path` | `base_footprint`, image stamp | m | camera rate | only rows with explicit validity; empty path when the blank-frame detector fires or fewer than N rows; never extrapolated |
| `/vision_pilot/diagnostics` | `diagnostic_msgs/DiagnosticArray` | — | ms, Hz | 1 Hz | per-model latency, provider, NaN counts, rejection counts |

No AutoDrive topic is proposed for the cart (wrong range band); no command topic of any kind.

Rules carried over from the brief and enforced by design: Nav2 stays primary; LiDAR and YOLOv8 stay available;
outputs are independently observable; nothing reaches actuators; missing/stale/invalid output becomes an explicit
`DEGRADED` state; disagreement is reported, not fused away; no command is accepted because a model is confident.

## CARLA

CARLA is **optional and not integrated**. It needs a Linux x86_64 host with an NVIDIA GPU (no macOS build; the
server is not supported on the Jetson). It could serve separate highway-perception experiments with Vision Pilot's
own bridge. Gazebo Harmonic remains the primary campus simulator; the CARLA bridge must never be added to
`campus_sim.launch.py`.
