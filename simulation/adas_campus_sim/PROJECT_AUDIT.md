# Project audit — ADAS Campus Cruise simulation MVP

Audit date: 2026-11-27. Everything below was observed on this machine; nothing is copied from earlier reviews without re-checking.

## 1. Machine

| Item | Finding |
|---|---|
| OS | macOS 27.3 (build 26C5047e), Darwin, **arm64** |
| CPU / GPU | Apple M4, 10 cores, integrated GPU (Metal 4) |
| RAM | 16 GB |
| Disk | internal APFS volume: 45 GB free before the install, ~33 GB after; historic project drive: NTFS, **mounted read-only**, 123 GB free |
| Python (system) | Homebrew 3.13.7 (also 3.11, 3.12) |
| ROS 2 / Gazebo before the audit | **none installed**; no Docker; Miniforge (conda + mamba) present; VirtualBox 7.2.6 present (not used) |
| Git | the historic project folder is **not a git repository** (only the vendored `carla/` clone is) |

### Stack chosen and installed (user-approved)

ROS 2 Jazzy needs Ubuntu 24.04 for official binaries. On this Apple Silicon Mac the supported native route is **RoboStack** (ROS 2 built for conda-forge). It was installed into an isolated conda environment `adas_sim` after the user approved it: no `sudo`, 4.4 GB, removable with `conda env remove -n adas_sim`.

| Component | Version |
|---|---|
| ROS 2 | **Jazzy** (`ros-jazzy-ros-base` 0.11.0, RoboStack `robostack-jazzy` channel) |
| Gazebo | **Gazebo Sim 8.10.0 = Harmonic** (gz-rendering 8.2.2, ogre-next 2.3.3, sdformat 14.8.0) — the documented Jazzy↔Harmonic pairing |
| ros_gz | 1.0.x (bridge, sim, create) |
| Nav2 | 1.3.13 (Smac Hybrid-A\*, Regulated Pure Pursuit, AMCL, map server, keep-out filter) |
| robot_localization | 3.8.3 |
| slam_toolbox | 2.8.5 |
| RViz2 | 14.1.24 |
| Python (env) | 3.12.16, numpy 2.5.5, OpenCV 5.0.0 |
| Ultralytics / PyTorch | 8.4.220 / 2.14.1 (CPU + Apple MPS available), torchvision 0.29.2 |

**Jetson split:** the simulation host runs Jazzy and Harmonic on macOS. The Jetson Orin Nano's JetPack image is a separate target. The ROS 2 packages here are plain `rclpy` and standard messages, so they are portable, but the Jetson's Ubuntu/ROS 2 pairing must be confirmed against the current JetPack release before deployment (see `docs/HARDWARE_BRINGUP_PLAN.md`).

### macOS-specific findings (verified)

1. **Headless rendering sensors work.** A `gz sim -s` server renders `gpu_lidar` and `camera` through Metal. Verified with a test box: LiDAR range 2.54 m against an expected 2.5 m, and 320×240 RGB frames.
2. **Gazebo GUI and server must be separate processes** on macOS. The launch file starts `gz sim -s` and `gz sim -g` separately.
3. **Fast-DDS shared memory fails** (`open_and_lock_file failed`), and under full load 640×480 images were dropped over default UDP. Fix: `config/fastdds_udp_large_buffers.xml` (UDP only, 4 MB buffers), exported by `scripts/env.sh`. Setting `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` overrides that profile and brings the image loss back, so it must not be set (verified).
4. The project drive is **read-only NTFS**, so the workspace was created on the internal disk (user decision); since the GitHub migration it lives at `~/ADAS-SmartRYDE/simulation/adas_campus_sim`. The original project is untouched, and the model weights were *copied*.

## 2. Historic repository (`ADAS-Campus_Cruise` PyCharm project on the read-only NTFS drive)

Total 3.7 GB, of which about 3.3 GB is two unmodified CARLA clones (`carla/` has a clean `git status`; `carla-ue4-dev/` is the same content with CRLF line endings plus one user file, `testinggg.py`). No project-specific CARLA work exists, so CARLA was not used.

### AI assets found

| Asset | Path | Status |
|---|---|---|
| **Best detector (train4)** | `runs/runs/runs/detect/train4/weights/best.pt` | Copied to `assets/yolo/campus_yolov8n_train4_best.pt` (sha256 `4f85d97f…5358`). **Loads** in the current env; task=`detect`; **21 classes**; trained at 640 px for 50 epochs from `yolov8n.pt` on 2024-11-17 with ultralytics 8.3.32; dry inference OK. Historic metrics (from its `results.csv`): mAP50 0.615, mAP50-95 0.480, recall 0.645 — historical numbers on its own validation split, not a real-world guarantee. |
| train3 detector | `runs/detect/train3/weights/best.pt` | Copied (sha256 `91544b51…99f6`); 22 classes (dataset v1). Superseded. |
| Dataset v3 (matches train4) | Roboflow export `ADAS campus_cruise.v3i.yolov8.zip` (user's Downloads folder; not copied) | 622 train / 172 val / 67 test images, Roboflow workspace `narsing`, project `adas-campus_cruise` v3, CC BY 4.0. `data.yaml` copied to `assets/yolo/roboflow_v3_data.yaml`. **Class names match train4 exactly** (checked programmatically). |
| Dataset v1 | Roboflow export `ADAS campus_cruise.v1i.yolov8.zip` (not copied) | 259/69/18 images, 22 classes (matches train3). |
| Classes (train4, read from the checkpoint) | — | A-BLOCK, B-BLOCK, BARRIERS, BASKETBALL-COURT, C-BLOCK, C-BLOCK-PATH, CANTEEN, CC-ROAD, D-BLOCK, DIVIDER, DIVIDER-2, DIVIDER-3, E-BLOCK, FOOTPATH, N-BLOCK, OBSTACLE-PERSON, OBSTACLE-VEHICLE, POSTERS, ROAD-2, ROADS, S-BLOCK |
| Segmentation weights | — | **None found.** Road segmentation is therefore an interface only (see `docs/ARCHITECTURE.md`). |

Full inspection output: `test_results/audit/yolo_train4.json`, `yolo_train3.json`.

### Code reviewed and reuse decisions (nothing executed that could touch hardware)

| File | Finding | Reused how |
|---|---|---|
| `detect.py` | working webcam YOLO viewer | Same `ultralytics.YOLO` predict pattern used in `adas_perception_bridge/yolo_detector_node.py` |
| `runs/detect/obstacle.py` | best previous visualisation (road overlay, person boxes, path-centre line) | Annotated-image output idea reused; **box-centre path following deliberately not reused** for control |
| `runs/path.py`, `pathline.py` | box-centre averaging | Not reused (not robust road geometry) |
| `mock2final.py`, `mockfinal.py`, `mock_gpio.py` | mock-GPIO prototypes; obstacle branch was a no-op | Concept (simulation without hardware) kept; replaced by a proper ROS interface with **no GPIO code at all** |
| `final_script.py` | broken (`model.names.index`, `results.show()` on a list, `'C-BLOCK PATH'` typo, Windows path, blocking ultrasonic loop) | Not reused. Lessons applied: class names from `model.names` dict; no blocking sensor reads; configurable paths |
| `runs/ADAS.PY` | crashes (`probs`/`labels` misuse, class list missing CANTEEN) | Not reused |
| `carla-ue4-dev/testinggg.py` | 2-pin GPIO sketch | Not reused |

### Campus mapping assets searched

Searched the whole user profile on the NTFS drive for `.geojson .osm .kml .kmz .shp .tif .dwg .dxf .qgz .sdf .urdf .world .pcd .bag` and campus/VJIT-named files.

| Found | Assessment |
|---|---|
| `~/Downloads/hhhhh/Untitled project.kml` (2024-11-21) | One unlabelled, hand-drawn Google Earth polygon with 13 vertices near 17.3456 N, 78.3240 E, about 73 m × 300 m, self-overlapping (looks like a traced route). **Not a survey**, no names, widths or buildings, and unconfirmed as VJIT. Copied to `maps/source/` and converted with `scripts/import_kml.py` to demonstrate the GPS→ENU pipeline. **Not used to build the world.** |
| `~/OneDrive/Documents/vjit datasets/*.png` (7 files, 2024-09-06) | Google Maps satellite **screenshots**: not georeferenced, no scale, and Google's terms forbid deriving map data from them. Not usable as a geometry source. |
| `~/Downloads/VJIT Campus.mp4` (37 MB) | Campus video; not a map. Could later feed an orthophoto or SfM workflow, but not georeferenced. |
| `~/Downloads/hhhhh/dundee_college_constitution_road_campus.glb` | A different campus (Dundee). Irrelevant. |

**Conclusion: no genuine, georeferenced VJIT map exists on this machine.** A clearly labelled **PROVISIONAL blockout** was built (`maps/provisional_campus_layout.geojson`), and `MAP_DATA_REQUIRED.md` lists exactly what is needed.

## 3. Missing inputs (blocking an accurate VJIT twin or real-vehicle work)

1. A georeferenced campus map: drone orthophoto, site plan or GeoJSON/KML of road centrelines and widths, building footprints and heights, plus a surveyed datum point (`MAP_DATA_REQUIRED.md`).
2. Donor-cart measurements: wheelbase, track, wheel radius, mass and CoM, steering ratio and limit, motor/controller and voltage (`docs/HARDWARE_BRINGUP_PLAN.md` §2).
3. Final sensor mounting geometry and real sensor datasheets for the purchased units.
4. Segmentation-labelled road data, if road segmentation is wanted.
5. Real-world validation data for the YOLO model on the target camera (IMX477).

## 4. Machine limitations

* 16 GB RAM: the full stack (Gazebo with 6 rendering sensors, Nav2, AMCL, EKF, YOLO at 2 Hz, RViz) runs, with the simulation at roughly 0.85–1.0× real time headless.
* No NVIDIA GPU, so TensorRT/CUDA paths cannot be tested here. YOLO runs on CPU (MPS is available as an option).
* Screen recording and screenshots of the GUI depend on macOS screen-capture permission; see `screenshots/README.md`.
