# Compatibility matrix: Vision Pilot vs ADAS-SmartRYDE

ADAS-SmartRYDE versions are taken from the repository, not the brief: ROS 2 Jazzy (RoboStack on macOS, apt on
Ubuntu 24.04 CI), Gazebo Harmonic, Nav2, `robot_localization`, Python 3.12 in the `adas_sim` environment, OpenCV 5.0
(conda), ultralytics YOLOv8 (train4 checkpoint), camera simulated at 640×480, `horizontal_fov_rad: 1.20`
(placeholder), mounted 1.60 m above the road, pitched 8° down (`config/sensors.yaml`).

Legend: **OK** works as is · **ADAPT** works with changes · **ISOLATE** only in a separate environment ·
**NO** not possible / not supported · **UNTESTED** not verified here.

## Operating systems

| Platform | Vision Pilot C++ app | Vision Pilot models (ONNX) | Evidence |
|---|---|---|---|
| macOS, Apple Silicon M4 | **NO**: GNU-ld flags (`--disable-new-dtags`, `--allow-shlib-undefined`), `libonnxruntime.so` import, V4L2 camera, Linux-only Docker images | **OK** with `onnxruntime` 1.32.0 (CPU, CoreML for fp32) | measured in this audit |
| Ubuntu 24.04 x86_64 | **OK** (upstream CI builds CPU, Docker GPU/CPU) | OK | upstream CI and Dockerfiles; not built here |
| NVIDIA Jetson Orin Nano Super (aarch64, JetPack) | **ADAPT/UNTESTED**: CPU path possible (NuGet `linux-arm64` CPU ONNX Runtime; `Dockerfile.cpu` handles arm64); the GPU path is x86_64-only (`runtimes/linux-x64` in `Dockerfile`), and Jetson needs a JetPack-specific ONNX Runtime/TensorRT build that is not provided | UNTESTED | no Jetson available; the README's "3–5 INT8 TOPs" budget is unverified |
| Docker | x86_64 GPU image (CUDA 13), CPU image (amd64/arm64), run as root | — | no Docker on this machine |

## ROS 2

| Aspect | Vision Pilot | ADAS-SmartRYDE | Verdict |
|---|---|---|---|
| Distribution | Jazzy (Dockerfiles, CI action); Humble in stale module READMEs | Jazzy | OK |
| Build | ament_cmake declared, plain CMake underneath; colcon detected via env var | colcon, ament_cmake + ament_python | ADAPT (no `ament_package()`) |
| Camera input | `sensor_msgs/Image` on `/camera/image`, QoS **reliable**, depth 1, converted to BGR8, header discarded | `/camera/image_raw` rgb8 640×480, 10 Hz | ADAPT (topic remap; QoS must match the publisher; timestamps lost) |
| Vehicle speed | `std_msgs/Float64 /vehicle/speed`, best-effort | `nav_msgs/Odometry /wheel/odometry`, `/odometry/filtered` | ADAPT (converter needed) |
| Commands out | `std_msgs/Float64 /vehicle/steering_cmd` (tyre angle) and `/vehicle/throttle_cmd` (acceleration), no header | single contract `AckermannDriveStamped /vehicle/ackermann_cmd_request` gated by the safety supervisor | **NO for control**: would bypass Nav2 and the supervisor |
| TF | none used | full REP-105 tree | — |
| Services / actions | none | `/safety/*` Trigger, `navigate_to_pose` action | — |
| Executor | `rclcpp::spin` in a background thread per interface; the camera destructor calls the global `rclcpp::shutdown()` | rclpy nodes | ADAPT |
| Message types | only `std_msgs` and `sensor_msgs` (no custom messages; `carla_msgs` only for CARLA) | `vision_msgs/Detection2DArray`, `ackermann_msgs`, `nav_msgs` | — |

## C++ / CMake

| Item | Vision Pilot | ADAS-SmartRYDE | Verdict |
|---|---|---|---|
| Standard | C++17 | Python packages only (+ ament_cmake description/bringup) | — |
| Compiler | GCC 13 (CI) | Clang (macOS), GCC (Ubuntu CI) | NO on macOS for the app |
| CMake | ≥ 3.22.1 | available | OK |
| Eigen / Ipopt / CppAD | required (planning) | absent | ISOLATE (EPL-2.0) |
| OpenCV | distro 4.x | conda 5.0 | UNTESTED with 5.x |
| ONNX Runtime C++ | 1.32.0 | absent | ISOLATE |
| CUDA / TensorRT | CUDA 13, TRT 10 | none on M4 | NO on M4 |

## Python

| Item | Verdict |
|---|---|
| Python version | Vision Pilot tools run on 3.12/3.13 (tested 3.13 in venv); ADAS-SmartRYDE `adas_sim` is 3.12 → OK |
| Ultralytics / PyTorch | Not used by Vision Pilot at runtime (ONNX only). No conflict with the train4 YOLOv8 pipeline |
| `onnxruntime` | not in `adas_sim`; would be a new dependency (MIT) |
| rclpy | not used by Vision Pilot's core (C++ rclcpp); CARLA bridge nodes are rclpy |

## Simulators

| Item | Finding | Verdict |
|---|---|---|
| Gazebo Harmonic | No Vision Pilot support | A topic adapter would be needed |
| CARLA 0.9.16 (UE4) / 1.0 (UE5) | Linux x86_64 server with an NVIDIA GPU (Docker `--runtime=nvidia`); no macOS build; CARLA's native `--ros2` publishes sensors; bridge nodes need the matching `carla` Python wheel | **NO on M4**; **NO on Jetson** (server needs a desktop-class x86 GPU host) |
| CARLA ROS 2 bridge | Vision Pilot's own small bridge (not `carla_ros_bridge`); Ackermann control; topic names `/carla/hero/*` | Not compatible with Gazebo topics |
| Synchronous 10 Hz | CARLA runs at exactly 10 Hz to match the fusion's fixed dt | Gazebo camera is 10 Hz (placeholder), so the rate matches, but sim time vs wall time differs |

## Camera: Vision Pilot requirement vs the cart

| Parameter | Vision Pilot (README, `Sensing/README.md`) | ADAS-SmartRYDE | Match |
|---|---|---|---|
| Sensor | automotive GMSL2, 1–2 MP | Arducam IMX477 (12.3 MP, 4056×3040, 1.55 µm, active width 6.29 mm), lens **not yet chosen** | ADAPT: run a binned/scaled mode, e.g. 2028×1520 (3.1 MP) or a 1920×1080 output, and confirm the chosen mode keeps the full sensor width |
| Horizontal FOV | 50–55° ("wider is not suitable") | placeholder 1.20 rad = 68.8° (simulated) | **NO** at the placeholder; a 50–55° HFOV on the full IMX477 width needs a focal length of about **6.0–6.7 mm** (pinhole estimate, distortion ignored); 68.8° corresponds to about 4.6 mm |
| Resolution in sim | — | 640×480 (0.3 MP) | below spec |
| Mount height / pitch | windscreen camera; pitch 1–3° (cars), 10–15° (shuttles, buses) | 1.60 m, 8° down | between the two recommendations; must be calibrated |
| Frame rate | 10 Hz design | 10 Hz (placeholder) | OK |
| Lens distortion | not modelled (homography only) | unknown lens | must be calibrated and undistorted first |
| Ground band used by AutoDrive | 15–150 m | rows 179–222 of 480 in the simulated camera; nearest visible ground 1.67 m ahead of the bumper | **NO** for the cart's 0–15 m working range |

Every number for the real camera must be measured on the actual lens and mount
([`docs/CAMERA_CALIBRATION.md`](../simulation/adas_campus_sim/docs/CAMERA_CALIBRATION.md)); Vision Pilot's sample
`H.yaml` (OpenLane, 1920×1080) must never be used for it.

## Inference hardware (this machine)

| Provider | Available | Result |
|---|---|---|
| ONNX Runtime CPU | yes | all six models run; fp32 18–29 ms per model |
| CoreML (Apple Neural Engine / GPU via ONNX Runtime) | yes | fp32 10–13 ms; int8 AutoSpeed fails at run time; int8 others slower than CPU |
| Apple MPS | not an ONNX Runtime provider | — |
| CUDA / TensorRT | no NVIDIA GPU | UNTESTED |
| Jetson acceleration | no device | UNTESTED |
