# Hardware bring-up plan (from simulation to the real cart)

> **Status: plan only.** Nothing in this workspace drives real hardware. Every step below that touches the vehicle needs a qualified person's mechanical and electrical safety review first. The simulated safety supervisor is **not** a certified safety system and must not be copied directly into the real vehicle.

## 1. Order of work

1. **Measure the donor cart** (§2) and update `config/vehicle_dimensions.yaml`. Then re-run `scripts/validate_workspace.sh` and all scenarios. The turning radius, footprint and planner radius all derive from these values.
2. **Survey the campus** (`MAP_DATA_REQUIRED.md`), generate the real world and maps, and re-run all scenarios on them. Check LiDAR feature density along every route (the provisional campus showed AMCL drifting where nothing was within 12 m).
3. **Bench-test sensors** on the Jetson: camera, RPLIDAR, IMU, GNSS and ultrasonics publish the *same topics, types and frames* as the simulation (`docs/TOPICS_AND_TF.md`), so the autonomy stack runs unchanged.
4. **Independent hardware safety layer first:** hard-wired, latching E-stop chain; independent mechanical brake; power-loss-safe throttle return; MCU watchdog. Validate it *before* any actuator is connected to software.
5. **Actuators on a stand** (wheels off the ground), driven only by the STM32/ESP32 safety MCU, which receives `/vehicle/ackermann_cmd`-equivalent setpoints from the Jetson over a checked link (e.g. CAN or UART with CRC and sequence counter), and enforces its own limits and timeouts.
6. **Manual-mode driving** at walking pace in a closed area with a safety driver, using the hardware E-stop. Log everything (rosbag) and replay it against the simulation.
7. **Autonomous mode** only in a closed, marked area, at walking pace, with a safety driver and a spotter, after a written risk assessment.

## 2. Measurements needed before integration (replace every placeholder)

| Quantity | Why | How |
|---|---|---|
| Wheelbase, front and rear track | Ackermann geometry, footprint | tape between hub centres |
| Wheel rolling radius (loaded) | odometry scale | mark tyre, roll 10 revolutions, measure distance |
| Overall length, width, height, overhangs | footprint, sensor mounts | tape |
| Mass, axle loads, CoM height | braking and dynamics | corner scales / weighbridge |
| Steering ratio, lock-to-lock angle, max wheel angles (inner/outer) | steering limits, turning radius | angle gauge at full lock; turning circle on the ground |
| **Steering effort**: torque at the steering column (static, on the actual surface, loaded) | sizing the geared DC motor + encoder | torque wrench / spring scale on the wheel rim — **do not assume an actuator torque before this is measured** |
| Brake pedal force and travel to full braking; throttle pedal force/travel; how the throttle returns on its own | sizing brake/throttle actuators; fail-safe design | force gauge; ruler |
| Traction motor, controller model, battery voltage, existing interlocks (key, F/N/R, seat switch, tow mode) | interfacing without bypassing factory safety | inspection + manual |
| Max speed, acceleration, braking distance at 5/10 km/h | supervisor limits, stop-zone headway | GNSS logger / video on a measured strip |

> **Servo-sizing warning:** hobby servo ratings such as "60 kg" are torque ratings in **kg·cm**, not a lifting capacity. A "60 kg·cm" servo produces about 5.9 N·m at a 1 cm arm and only 0.6 kg of force at a 10 cm arm. Size brake and throttle actuators from the measured pedal force × travel, with margin, and have them reviewed.

## 3. Compute and electrical architecture (target)

* **Jetson Orin Nano Super 8 GB:** perception, localization, Nav2. It runs no real-time actuator loops, and **Jetson GPIO never drives motor or servo loads directly**.
* **STM32/ESP32 safety MCU:** steering-motor position loop with encoder feedback, brake/throttle actuator position loops with feedback, watchdog (stop if no valid setpoint for ~100–200 ms), hard limits, E-stop input. It owns the actuators.
* **Motor drivers** sized for the measured loads, with current limiting; fused power distribution.
* **Hard-wired E-stop** that removes actuator and traction power independently of all software; the mechanical brake must still work with power removed.
* Sensors: RPLIDAR A1M8 (USB), IMX477 (CSI; verify the driver for the JetPack version), BNO085 (I²C/UART), GNSS (UART), 4× A02YYUW (UART, to the MCU or Jetson). **Ultrasonics are never the sole safety sensor.**

## 4. Software porting checklist

* Replace `vehicle_interface_sim` with a hardware bridge node that publishes the same feedback topics (`/vehicle/steering_angle`, `/vehicle/throttle_position`, `/vehicle/brake_position`) from real encoders and position sensors. Keep the MCU as the authority on limits.
* Replace `wheel_odometry` with real encoder input (same `/wheel/odometry` contract).
* Remove `sensor_fault_injector` (test tool) and remap raw driver topics directly to `/scan`, `/camera/image_raw`, `/wheel/odometry`.
* Re-tune AMCL motion-noise alphas and EKF covariances from logged real data.
* Re-validate the YOLO model on IMX477 footage from the actual mounting position, at several times of day. Consider TensorRT export for the Orin, and train a road **segmentation** model if lane-free road following is needed.
* Confirm the Jetson's ROS 2 distribution / Ubuntu pairing for the installed JetPack release. The packages here use only `rclpy` and standard messages, so they port easily.
* Add `navsat_transform_node` only after a surveyed datum exists, and RTK if centimetre GNSS is required.
