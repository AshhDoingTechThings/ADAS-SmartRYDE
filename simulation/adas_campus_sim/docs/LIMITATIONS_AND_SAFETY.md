# Limitations and safety

## Read this first
* **The campus is PROVISIONAL — NOT AN ACCURATE VJIT MAP.** No georeferenced VJIT data was available. Roads, buildings, hedges, poles, names and distances are placeholders. A-BLOCK and C-BLOCK are labelled placeholder boxes, not the real buildings.
* **The golf cart model is PROVISIONAL.** Dimensions, mass, steering limits and actuator behaviour are typical-class guesses. The physics is not validated against the real cart.
* **Simulated sensors are not real sensors.** No simulated output may be described as real hardware data.
* **The safety supervisor is a simulation-only software state machine. It is NOT a certified safety system** and cannot be copied into a real vehicle without independent hardware safety engineering: a hard-wired E-stop, an independent mechanical brake, a power-loss-safe throttle return, an MCU watchdog, and a functional-safety analysis.
* **Physical outputs are disabled by design.** No package imports GPIO/PWM/serial/CAN libraries (enforced by `tests/test_workspace_safety.py`); `HARDWARE_OUTPUT_ENABLED = False`; `vehicle_interface_sim` refuses `hardware_output:=true`.

## Known limitations of the MVP

| Area | Limitation |
|---|---|
| World | Flat ground, primitive shapes; no slopes, speed breakers, curbs, rain, night or glare. Hedges and lamp posts were *added as placeholders* because the first blockout was too sparse for 2D LiDAR localization. |
| Vehicle dynamics | Kinematic-style joint-velocity drive on DART; no tyre-slip model, no motor or battery model; brake and throttle are simulated actuator positions, not pedal mechanics. |
| LiDAR | One 2D plane at 0.6 m. Objects lower (curbs, small animals, lying objects) or higher (overhanging branches, open truck tailgates) are invisible to it. Rear sector occluded (±120° FOV). Not a 3D sensor. |
| Ultrasonics | Modelled as narrow multi-ray lidars; real ultrasonic cross-talk, specular misses and temperature effects are not modelled. Beam width is a placeholder. |
| Localization | AMCL on a 2D map; long featureless stretches cause drift (observed and documented). After retuning, AMCL is consistent but peak errors of **~0.8–1.0 m** still occur mid-route in feature-poor hedge corridors and at corners (measured against ground truth). GNSS published but not fused; world datum is a placeholder. |
| Perception | YOLO model trained on ~860 real images (train/val/test) from Nov 2024. In simulation it sees rendered primitives: **domain gap**, so detections are not meaningful. No road segmentation model exists. Metric distance is never derived from 2D boxes. |
| Planning / control | Hybrid-A\* forward-only (DUBIN); no reversing manoeuvres, three-point turns or lane discipline (keep-left). Pedestrians are not predicted; obstacles are treated geometrically. **Regulated Pure Pursuit cuts the inside of junction turns: body corners overhang the road edge by up to ~0.7 m** (axle centres stay within 0.2 m), measured by `stayed_on_drivable_area`. Road edges (keep-out) constrain the planner only, not the controller's collision check. The provisional junctions were given 6 m corner fillets. |
| Safety supervisor | Stop zone uses the *requested* steering angle (arc), plus a steering-independent near-field guard and a caution corridor speed cap. No object tracking or prediction. Ultrasonic rear sensor is not used for forward motion. Protective-stop thresholds are tuning values, not derived from a hazard analysis. |
| Pedestrian scenario | The scripted pedestrian does not react to the cart, so it can walk into a stopped cart; real people behave differently, but no claim about real interaction is made. |
| Performance | Laptop real-time factor ≈ 0.85–1.0 headless; YOLO throttled to 2 Hz on CPU. |
| Platform | Developed and tested on macOS Apple Silicon (RoboStack). Ubuntu 24.04 + apt `ros-jazzy-*` is the reference platform (README §Ubuntu); on Ubuntu the Fast-DDS UDP profile is unnecessary. |

## Sensor model sources (for the placeholder/datasheet tags in `config/sensors.yaml`)

| Sensor | Values used | Source to verify against |
|---|---|---|
| Slamtec RPLIDAR A1M8 | 0.15–12 m, 5.5 Hz typical, ≤ 1° resolution, 8000 samples/s, 2D | Slamtec RPLIDAR A1 datasheet: https://www.slamtec.com/en/Lidar/A1Spec |
| DFRobot A02YYUW | 3–450 cm range, ~100 ms response; beam angle **placeholder** | DFRobot wiki SKU SEN0311: https://wiki.dfrobot.com/A02YYUW%20Waterproof%20Ultrasonic%20Sensor%20SKU:%20SEN0311 |
| Sony IMX477 (Arducam / RPi HQ) | 4056×3040 native (simulated at 640×480); FOV lens-dependent **placeholder** | Arducam IMX477 documentation: https://docs.arducam.com/ |
| BNO085/BNO086 | noise values **placeholder** | CEVA/Bosch BNO08x datasheet |
| GNSS (basic) | 1.5 m σ horizontal **placeholder** | receiver datasheet once selected |

Values were taken from the vendor documents above as remembered at implementation time; links were not re-fetched during this offline build, so verify them against the units actually purchased.

## Before any real-vehicle test
Follow `docs/HARDWARE_BRINGUP_PLAN.md`. In particular: measure the cart, fit the independent hardware safety layer, size actuators from measured forces (servo "kg" ratings are torque in kg·cm), never connect Jetson GPIO to motor or servo loads, never rely on ultrasonics alone, and test only at walking pace in a closed area with a safety driver.
