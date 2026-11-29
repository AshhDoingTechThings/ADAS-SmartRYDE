# Dependency audit

Machine-readable list: [`reports/dependency_inventory.json`](reports/dependency_inventory.json). Sources:
`VisionPilot/CMakeLists.txt`, module `CMakeLists.txt` files, `package.xml`, both Dockerfiles, the CI setup action,
the CARLA/SODA package manifests and the Zenoh `justfile`.

## Build system

| Item | Value | Comment |
|---|---|---|
| Language | C++17, CMake ≥ 3.22.1, default `Release` (-O3) | the CMake comment documents a 24× preprocessing speed-up versus an unoptimised build |
| ROS packaging | `package.xml` format 3, `ament_cmake` build type | `CMakeLists.txt` never calls `find_package(ament_cmake)` or `ament_package()`; it detects colcon through the `COLCON` environment variable instead |
| Python at build time | `Python3_EXECUTABLE` forced to `/usr/bin/python3` (`CMakeLists.txt:61`) | the build runs `scripts/find_homography_C_matrix.py` to generate `homography_C_matrix.yaml` |
| Linker | `--disable-new-dtags`, `--allow-shlib-undefined` | GNU-ld-only flags: the app does not link with Apple ld |
| Network during build | FetchContent of Eigen 5.0.0 from gitlab.com (plain CMake builds) and the Rerun SDK zip (if enabled) | the Rerun URL has no checksum; Eigen is pinned by tag, not commit |
| Packaging | CPack DEB with CUDA 13 / TensorRT 10 runtime dependencies | |

## Runtime dependencies

| Dependency | Version | Required | Present in ADAS-SmartRYDE |
|---|---|---|---|
| ONNX Runtime | 1.32.0 (NuGet, SHA-256 pinned) or `onnxruntime_vendor` | yes | no (tested only in an isolated venv) |
| OpenCV | distro | yes | yes |
| Eigen, Ipopt, CppAD | distro / FetchContent | yes (planning) | no |
| Boost, nlohmann/json, GStreamer + webrtcbin, libnice, libsrtp | distro | WebRTC only | no |
| CUDA 13, cuDNN 9, TensorRT 10 | NVIDIA apt | GPU providers | no |
| ROS 2 Jazzy (rclcpp, sensor_msgs, std_msgs, cv_bridge, image_transport) | apt | ROS mode | yes (RoboStack) |
| Rerun SDK 0.34.1 | FetchContent | optional | no |

## Pinning and supply chain

| Item | State |
|---|---|
| ONNX Runtime NuGet packages | pinned version **and** SHA-256 (Dockerfiles, CI action, README) |
| CodeQL bundle and MISRA packs (CI) | checksums verified |
| Docker base images (`nvcr.io/nvidia/cuda:13.0.0-…`, `ubuntu:24.04`) | tags, not digests |
| apt packages | unpinned |
| `pip3 install opencv-python numpy` in Docker | unpinned, `--break-system-packages` |
| ROS apt key | fetched from `raw.githubusercontent.com/ros/rosdistro/master` at build time |
| GitHub Actions | mixed: `dorny/paths-filter` pinned to a commit SHA; `actions/checkout@v6`, `ruby/setup-ruby@v1`, reusable workflows `@main` / `@v1` by tag/branch |
| Zenoh path | `numpy==1.21.6`, `pygame==2.1.3`, `carla==0.9.14` on Python 3.7; ONNX Runtime 1.22 and libtorch from user-supplied paths |

## Effect on ADAS-SmartRYDE

Running the models needs only `onnxruntime` (MIT) plus OpenCV and NumPy, which ADAS-SmartRYDE already has. The
planner would add Ipopt/CppAD (EPL-2.0) and a C++ build that does not link on macOS. Nothing from the dependency set
was added to the ADAS-SmartRYDE environment: model evaluation ran in a throw-away virtual environment
(`onnx 1.23.2`, `onnxruntime 1.32.0`, `opencv-python-headless 5.1.0`, `numpy 2.5.5`, `pillow 13.0.0`).
