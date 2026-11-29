# Vision Pilot audit and selective integration

Read-only audit of **Vision Pilot** (`github.com/autowarefoundation/vision_pilot`, commit `8980119f`, v1.2-129,
checked out locally as `vision_pilot/` and kept out of version control), assessed against ADAS-SmartRYDE: a 0.5 m/s
campus golf cart on ROS 2 Jazzy, Gazebo Harmonic and Nav2, with an independent safety supervisor as the final
authority. Simulation only; no physical output was enabled at any point.

**Outcome in one paragraph.** Every one of the 272 files was inventoried, and all 22,939 text lines were read
(0 unreviewed). The six ONNX models were inspected and run. Vision Pilot is a well-engineered highway research stack.
It is not a certified or certifiable-as-shipped system: the safety documentation is a draft scope with three
title-only files, and the code has fail-unsafe defaults, a double-sigmoid defect, an IDM sign inconsistency,
an unchecked optimiser and no arbitration before actuation. Its models are tuned to passenger-car viewpoints and
15–150 m ranges, and the weights' licence and data provenance are unverified. **Only the ground-plane camera
calibration met all seven integration conditions**; it was adapted into
[`simulation/adas_campus_sim/calibration/`](../simulation/adas_campus_sim/calibration/README.md) with tests and a
calibration procedure. No ROS 2 package, Mission Control page or CARLA integration was created, because no
compatible, meaningful, licence-clean interface exists for them yet.

## Documents

| Document | Content |
|---|---|
| [FILE_INVENTORY.csv](FILE_INVENTORY.csv) | every file: path, type, size, SHA-256, lines, category, party, review status, reviewed ranges, licence, importance, candidate, notes |
| [FILE_REVIEW_STATUS.md](FILE_REVIEW_STATUS.md) | completeness counts and how each file type was reviewed |
| [SOURCE_ARCHITECTURE.md](SOURCE_ARCHITECTURE.md) | execution sequence and data flow as implemented; differences from the published description |
| [MODEL_ANALYSIS.md](MODEL_ANALYSIS.md) | AutoSpeed / AutoSteer / AutoDrive: schemas, pre/post-processing, defects, latency, behaviour on campus and degenerate inputs |
| [LICENSE_AND_PROVENANCE.md](LICENSE_AND_PROVENANCE.md) | code, weights, datasets, third-party pieces, obligations |
| [DEPENDENCY_AUDIT.md](DEPENDENCY_AUDIT.md) | build system, runtime dependencies, pinning |
| [COMPATIBILITY_MATRIX.md](COMPATIBILITY_MATRIX.md) | macOS M4, Ubuntu, Jetson, Docker, ROS 2, C++, Python, simulators, camera, inference hardware |
| [SECURITY_AUDIT.md](SECURITY_AUDIT.md) | 12 findings (WebRTC listener, Zenoh heap overflow, xhost, root containers, …) |
| [SAFETY_AND_CERTIFICATION_AUDIT.md](SAFETY_AND_CERTIFICATION_AUDIT.md) | work products present/absent; behaviour under 12 degraded-input conditions |
| [INTEGRATION_ASSESSMENT.md](INTEGRATION_ASSESSMENT.md) | category per component, the seven-condition check, what changed |
| [INTEGRATION_ARCHITECTURE.md](INTEGRATION_ARCHITECTURE.md) | what is integrated; specification of a future observe-only adapter |
| [TEST_PLAN.md](TEST_PLAN.md) | tests run, regression results, tests required for any future adapter |
| [RECOMMENDATIONS.md](RECOMMENDATIONS.md) | final rating per component, prioritised plan, what not to do |
| [reports/](reports/) | `model_inspection.json`, `model_validation.json`, `dependency_inventory.json`, `binary_inventory.json`, `audit_summary.json` |
| [tools/](tools/) | `build_inventory.py`, `inspect_models.py`, `vp_model_eval.py` (reproduce everything above) |

## Answers to the integration questions

| # | Question | Answer |
|---|---|---|
| 1 | Files found | **272** (241 working-tree files + 31 git metadata files) |
| 2 | Files fully read and reviewed | **223** (all 211 non-git text files incl. 6 empty, plus 12 small git text files); 35 more reviewed by inspection/metadata (6 ONNX models inspected and executed, 24 images, 5 git binaries); 14 git sample hooks classified |
| 3 | Textual source lines reviewed | **22,939 of 22,939** |
| 4 | Lines or files left unreviewed | **None** (0 unreviewed lines; 0 unreadable files). The declared Zenoh submodule is not checked out upstream, so there is nothing to review |
| 5 | Major modules | config, common, sensing (camera, preprocessing, vehicle), middleware (ROS 2 camera/vehicle), engine (ONNX Runtime), models (3 wrappers + pipeline), safety_guardian/fusion (particle filters), safety_guardian/planning (IDM + Ipopt MPC), visualization (HUD, debug, occupancy, WebRTC), logging (MISRA logger, Rerun); plus calibration scripts, CARLA/Zenoh/SODA bridges, Docker, CI, website |
| 6 | What the models do in code | **AutoSpeed:** YOLO-style detector of *in-path relevance levels* (CIPO L1/L2/L3/other), distance only via a flat-ground homography. **AutoSteer:** 64 lateral positions at fixed image rows (soft-argmax) plus a SiLU "height" head used as a validity mask; fused by quadratic RANSAC into CTE, yaw, curvature. **AutoDrive:** two consecutive BEV frames → distance (Relu, decoded 150·(1−d) m), curvature (Tanh × 0.21), in-path presence logit |
| 7 | Formats and weights | 6 ONNX files (opset 18; one opset 20), fp32 and int8 (QDQ) for each model, 8.2–10.6 M parameters, produced by PyTorch 2.10/2.11; no metadata, no external data, no custom ops |
| 8 | Input/output schemas | AutoSpeed `[B,3,512,1024]` RGB/255 → `[B,8,10752]`; AutoSteer `[B,3,512,1024]` RGB/255 → 2× `[B,1,64,1]`; AutoDrive 2× `[B,3,512,1024]` ImageNet-normalised BEV → 3× `[B,1]` (details in MODEL_ANALYSIS.md) |
| 9 | Licences | Code: Apache-2.0 (verified; no NOTICE, no file headers); `carla_msgs`: MIT (licence text missing); weights: Apache-2.0 **claimed, unverified** (no metadata, training data undocumented); deps include EPL-2.0 (Ipopt, CppAD), LGPL/GPL GStreamer plugins, NVIDIA proprietary runtimes |
| 10 | ROS 2 Jazzy? | The C++ app targets Jazzy and builds on Ubuntu 24.04 (upstream CI). Its ROS interface uses untyped `Float64` commands and must not be connected to ADAS-SmartRYDE's command chain |
| 11 | Alongside Gazebo Harmonic? | Not directly: no Gazebo support. Topic adapters would be needed, and only an observe-only use would be acceptable |
| 12 | CARLA optional or required? | **Optional** (closed-loop demos only); not needed for open-loop or ROS use |
| 13 | Apple M4? | The **C++ application does not build** (GNU-ld flags, `.so` import, V4L2). The **models run**: ONNX Runtime CPU 18–29 ms, CoreML 10–13 ms (fp32); int8 slower, int8 AutoSpeed fails on CoreML |
| 14 | Jetson Orin Nano Super? | **Untested.** The CPU path is plausible (arm64 NuGet ONNX Runtime); the GPU path in the repo is x86_64-only and Jetson needs a JetPack ONNX Runtime/TensorRT build. CARLA cannot run there |
| 15 | Camera compatible with the IMX477 setup? | **Not as configured.** Vision Pilot needs 50–55° HFOV at 1–2 MP; the simulated placeholder is 68.8° at 0.3 MP; the real lens is not chosen yet (≈ 6.0–6.7 mm focal length would give 50–55° on the full IMX477 width). AutoDrive's 15–150 m band falls on rows 179–222 of the simulated image |
| 16 | Reusable components | Ground-plane calibration (adapted). ONNX Runtime as an inference route (optional) |
| 17 | Must be adapted | Calibration (done). AutoSteer/AutoSpeed would need campus data, defect fixes and an observe-only wrapper before any use |
| 18 | Must not be integrated | Planner (IDM/MPC), autopilot loop, AEB/ISA, ROS command bridge, AutoDrive (for the cart), WebRTC, Docker images, Zenoh/SODA integrations |
| 19 | New ROS 2 packages | **None** (conditions not met; see INTEGRATION_ASSESSMENT.md) |
| 20 | Existing ADAS-SmartRYDE code modified | `.gitignore` (ignore `vision_pilot/`) and `.github/workflows/ci.yml` (calibration tests). New: `simulation/adas_campus_sim/calibration/`, `simulation/adas_campus_sim/docs/CAMERA_CALIBRATION.md`, this folder. No ROS package, configuration, model or UI change |
| 21 | Complete existing test suite passed? | **Yes** locally: colcon build (6 packages), colcon test 62/62, workspace guard tests 10/10, map validation, SDF validity, YOLO checkpoint load, perception validation 19/19, dashboard backend 155/155 (+ ruff, mypy), frontend typecheck, lint, 41/41 tests, production build; three safety scenarios re-run (see TEST_PLAN.md) |
| 22 | New CI checks pass? | Calibration lint + 14 tests + record-freshness check pass locally; the GitHub Actions result is reported with the pull request |
| 23 | Commit and branch | branch `feature/vision-pilot-integration` (from `main`); commits listed in the final report |
| 24 | Safety/certification evidence present | A **draft** SEooC scope (which excludes perception and AI models) and a report-only MISRA scan. No HARA, safety goals, ASIL, requirements, safety mechanisms, traceability, verification evidence, SOTIF, AI-safety or cybersecurity work products |
| 25 | Next engineering milestone | **Choose, mount and calibrate the real IMX477 camera** with `docs/CAMERA_CALIBRATION.md` and record measured intrinsics, mount and ground homography; in parallel resolve the model-weight provenance |

## Reproduce

```bash
# inventory (any Python 3)
python3 vision_pilot_audit/tools/build_inventory.py vision_pilot vision_pilot_audit
# models (isolated venv: pip install onnx onnxruntime opencv-python-headless numpy pillow)
python vision_pilot_audit/tools/inspect_models.py vision_pilot/VisionPilot/modules/models/weights vision_pilot_audit/reports/model_inspection.json
python vision_pilot_audit/tools/vp_model_eval.py --weights vision_pilot/VisionPilot/modules/models/weights \
    --sim-image simulation/adas_campus_sim/screenshots/sim_camera.png \
    --photos simulation/real_world_data/vjit_green_campus_pdf/photos --out vision_pilot_audit/reports/model_validation.json
```

`vision_pilot/` must be a clean clone of the upstream repository at commit `8980119f`; it is not committed here.
