# Licence and provenance

## Repository

| Item | Finding |
|---|---|
| Upstream | `https://github.com/autowarefoundation/vision_pilot`, branch `main`, commit `8980119f` (`git describe`: v1.2-129, 2026-11-28) |
| Local state | Clean clone: `git status` empty, git index 241 entries = 241 working-tree files. Nothing added or modified locally |
| `LICENSE` | Apache License 2.0. Identical (ignoring blank lines / trailing spaces) to the Apache-2.0 text shipped with `ament_package`. The appendix copyright line is left as the template placeholder |
| `NOTICE` | **None** |
| Per-file headers | **None** in first-party source. Only the three OSRF ament test templates carry an Apache-2.0 header |
| `package.xml` | `vision_pilot`: Apache License 2.0; CARLA packages: Apache License 2.0; `carla_msgs`: **MIT** |
| `DISCLAIMER.md` | Autoware Foundation no-warranty and indemnity terms in addition to Apache-2.0 |

Apache-2.0 permits commercial use, modification and redistribution and includes an express patent licence from
contributors (section 3), terminated for a party that sues over patents in the work. Obligations when
redistributing: include the licence, keep attribution notices, and state significant changes (section 4). There is no
copyleft in the first-party code.

## Third-party material inside the repository

| Path | Origin | Licence | Note |
|---|---|---|---|
| `Simulation/CARLA/ROS2/src/carla_msgs/` | derived from `carla-simulator/ros-carla-msgs` | MIT (package.xml) | The MIT licence text and copyright notice are **not included**, which MIT requires on redistribution |
| `carla_vehicle_speed_publisher/test/*.py` | OSRF ament templates | Apache-2.0 (headers) | standard |
| `.clang-format`, `CPPLINT.cfg` | modified from `ament/ament_lint` | Apache-2.0 | config only |
| `CODE_OF_CONDUCT.md` | Contributor Covenant 2.1 (adapted) | as published by the Contributor Covenant | policy text |
| `modules/visualization` (WebRTC) | acknowledges a blog post as inspiration | — | no copied code identified |
| `.git/hooks/*.sample` | git templates | git's licence | not source, never copied |

## Model weights

| Question | Answer from the evidence in this checkout |
|---|---|
| Are the weights distributed under Apache-2.0? | **Claimed** by `README.md` ("including AI model weights … Apache 2.0") and the website. The ONNX files themselves contain no licence, author, version or provenance metadata |
| Who trained them, on what data? | Not documented here. The README points to `auto_speed`, `auto_steer` and `auto_drive` repositories, which were not part of this checkout and were not audited |
| Datasets referenced | **OpenLane** (sample data, default `H.yaml`) and the **Zenseact Open Dataset** (the fixed model-view homography `V` is "Zenseact Open Dataset"). Whether either was used for *training*, and under which dataset licence terms, is not stated |
| Status | **UNVERIFIED.** The code licence does not establish the weight licence or the data rights behind them |

Consequence: the weights must not be redistributed by ADAS-SmartRYDE, and must not be relied on for anything beyond
local research evaluation, until the model repositories' licences and dataset terms have been read and recorded.
This audit does **not** copy any weight file.

## Dependencies with licence implications

Full list: [`reports/dependency_inventory.json`](reports/dependency_inventory.json). Points that matter for reuse:

* **Ipopt and CppAD are EPL-2.0** (CppAD alternatively GPL-2.0-or-later). The planning module links them. EPL-2.0 is
  weak, file-level copyleft: modifications to those libraries must be released under EPL-2.0. Linking is permitted.
* **GStreamer `plugins-ugly`** (installed in the Docker runtime images) contains GPL and patent-encumbered codecs.
* **CUDA, cuDNN, TensorRT** are proprietary NVIDIA software under their EULAs; the GPU Docker image redistributes them.
* **CARLA** code is MIT with CC-BY assets; the **Unreal Engine** it runs on has its own EULA.
* ONNX Runtime (MIT), OpenCV (Apache-2.0), Eigen (MPL-2.0), Boost (BSL-1.0), nlohmann/json (MIT), Rerun
  (MIT/Apache-2.0) and ROS 2 (mostly Apache-2.0) impose only notice requirements.

These licences are as published by each project and known to the auditor; they were not re-fetched during this
offline audit.

## What ADAS-SmartRYDE takes

| Item | Licence | How it is honoured |
|---|---|---|
| Algorithms from `Calibration/calc_front_camera_homography.py` and `Calibration/scale_H.py` (adapted, ~60 lines' worth) | Apache-2.0 | [`simulation/adas_campus_sim/calibration/NOTICE`](../simulation/adas_campus_sim/calibration/NOTICE) records origin, commit, copyright holder, licence and the changes; module docstring repeats it |
| Numerical constants (`V`, canonical ground points, ImageNet statistics, decoding constants) in the audit harness | Apache-2.0 | attributed in [`tools/vp_model_eval.py`](tools/vp_model_eval.py) |
| Model weights, C++ modules, Docker files, CARLA bridge | — | **not copied** |

The `vision_pilot/` checkout itself stays outside version control (`.gitignore`), unchanged.
