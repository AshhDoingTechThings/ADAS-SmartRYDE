# Security audit

Scope: every script, Dockerfile, CMake file, CI workflow, network listener and model loader in `vision_pilot/`.
Nothing was executed except: the ONNX models loaded by ONNX Runtime and the `onnx` parser (after confirming they are
plain protobuf graphs with no external data or custom operators), and read-only `git` commands. No script, build,
Docker image or simulator from Vision Pilot was run.

## Findings

| # | Severity | Location | Finding | Relevance to ADAS-SmartRYDE |
|---|---|---|---|---|
| S1 | High | `modules/visualization/include/visualization/webrtc_stream.hpp:29`, `src/webrtc_stream.cpp:447-569` | WebRTC/HTTP/WebSocket server binds **0.0.0.0:8080** (the comment says "localhost"; the README says 127.0.0.1). No authentication, no TLS, no WebSocket `Origin` check (any web page open in a browser on the network can connect), newest client silently takes over the stream | not adopted |
| S2 | Medium | `webrtc_stream.cpp:471` | One **detached thread per TCP connection**, unbounded (connection flood); threads hold a raw `this` and can outlive `stop()`/destruction (use-after-free) | not adopted |
| S3 | Medium | `Simulation/CARLA/Zenoh/carla_video_pubsub/*.cpp:146-152` (and `carla_segment_subscriber.cpp`, `carla_run_model.cpp`) | CDR image decoder copies `height × step` bytes into a buffer sized `height × width × channels`; `step` is network-controlled and checked only against the payload length, so a crafted sample **overflows the heap**. Zenoh default config with open peer discovery | not adopted (experimental, not buildable here) |
| S4 | Medium | `VisionPilot/docker/run.sh:165` | `xhost +local:docker` grants **every** local container access to the X display (keystroke capture / screen read) | not adopted |
| S5 | Medium | `docker/Dockerfile`, `Dockerfile.cpu` | Containers run as **root** (no `USER`); GPU image sets `NVIDIA_DRIVER_CAPABILITIES=…display,graphics`; `run.sh` adds `--network host` for ROS 2 and mounts `/dev/dri` | not adopted |
| S6 | Low | `modules/engine/include/engine/onnx_engine.hpp:20`, `config/vision_pilot.conf` | TensorRT engine cache in world-writable `/tmp/visionpilot_trt_cache`; a local user can pre-place a crafted engine file that is then deserialised | not adopted |
| S7 | Low | `modules/models/src/inference.cpp:71-80`, `common/src/utils.cpp:3-12` | Weights and config resolved from **relative paths** (`modules/models/weights/`, `config/`) before `/usr/share/visionpilot`: running from an attacker-controlled working directory loads attacker files | not adopted |
| S8 | Low | `CMakeLists.txt:61-69` | Build executes a Python script with a forced `/usr/bin/python3`; FetchContent downloads Eigen (tag) and the Rerun SDK zip (no checksum) at configure time | not adopted |
| S9 | Low | Docker, CI | Base images by tag, apt/pip unpinned, ROS key fetched from a mutable URL, some actions/reusable workflows referenced by branch (`@main`) | process note |
| S10 | Low | `.github/workflows/semantic-pull-request.yaml` | `pull_request_target` calling an external reusable workflow `@v1` (runs with repository secrets on fork PRs) – a title linter, but the pattern needs care | process note |
| S11 | Info | `Simulation/SODA.Sim/ros2_gstreamer`, launch file | Arbitrary GStreamer pipeline string from a ROS parameter (`gst_parse_launch`); README recommends `chmod 666 /dev/video10` | not adopted |
| S12 | Info | `modules/safety_guardian/fusion/src/{longitudinal,lateral}_fusion.cpp` (debug branches) | Uninitialised stack buffers passed as the logger's *format string*, then logged again: reads uninitialised memory when `fusion.debug = true` | not adopted |

## Checked and clean

* **Secrets:** no credentials, tokens, keys or passwords in any file or in `.git/config`
  (`detect-private-key` is also part of their pre-commit). The `Media/Email.jpg` image shows a maintainer contact
  address (published upstream); it is not reproduced here.
* **Model files:** ONNX protobuf only; no pickle, no PyTorch checkpoints, no external data, no custom op domains.
  Loading them cannot execute embedded code.
* **Git hooks:** only git's inactive `.sample` templates.
* **Shell scripts** (`docker/build.sh`, `run.sh`, `justfile`): `set -euo pipefail` in the Docker scripts; port values
  validated; arguments quoted; no `eval`, no download-and-execute.
* **Python tools:** `calc_front_camera_homography.py`, `scale_H.py`, `find_homography_C_matrix.py`,
  `config_carla.py`: no network access, no subprocess, no `eval`/`pickle`; file I/O only in the working directory.
* **Website:** static Jekyll; the only third-party resources are Google Fonts, shields.io badges and click-to-load
  Google Drive iframes; `site.js` uses no external scripts.

## Handling in this audit

* `vision_pilot/` (including its `.git` with 519 MB of history) is listed in the outer `.gitignore`. No nested
  repository metadata, weights, media or build output is committed.
* The local clone's reflog contains the local user's identity; it is inventoried but not reproduced.
* The only adopted code (calibration) performs no network or subprocess calls and reads only explicit file paths.
