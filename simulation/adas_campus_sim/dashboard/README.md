# ADAS-SmartRYDE Mission Control

Browser operator dashboard for the ADAS-SmartRYDE **ROS 2 Jazzy / Gazebo Harmonic** golf-cart simulation.

> **SIMULATION ONLY — REAL HARDWARE OUTPUTS DISABLED.** Gazebo is still the physics engine and ROS 2 still carries all messages. The dashboard only *subscribes* to simulator topics. It can write in exactly two ways: the safety supervisor's `std_srvs/Trigger` services and Nav2's `NavigateToPose` action. It cannot publish velocity, Ackermann, steering, throttle, brake or joint commands (the backend's ROS node has no publishers, and tests enforce this). It is not a certified vehicle-control system.

![Mission Control](../screenshots/dashboard/01_mission_control.png)

## Quick start

```bash
cd ~/ADAS-SmartRYDE/simulation/adas_campus_sim
source scripts/env.sh                  # ROS 2 Jazzy (RoboStack conda env) + workspace
python3 -m pip install -e dashboard/backend   # once: FastAPI, uvicorn, pydantic, websockets
./scripts/start_dashboard.sh           # -> http://127.0.0.1:8765
```

| Option | Effect |
|---|---|
| *(none)* | Production mode. Builds the frontend if `src/` is newer than `dist/`; FastAPI serves it and the API at **http://127.0.0.1:8765** |
| `--with-sim` | Also starts the existing simulation (`campus_sim.launch.py rviz:=false`). Refused if a simulator is already running (`/safety_supervisor` in the graph) |
| `--gui` | With `--with-sim`, also opens the Gazebo GUI |
| `--max-speed M` | With `--with-sim`, sets the speed cap in m/s for the whole drive chain: Nav2's target speed, the command adapter, the simulated vehicle interface and the safety supervisor. Default 0.5 (`vehicle_dimensions.yaml`, the speed the scenario suite was validated at); maximum `hard_max_speed` = 3.0. Same as `ros2 launch … max_speed:=M`. **Only 0.5 m/s is validated.** At 1.5 m/s `pedestrian_crossing` failed with 0.002 m clearance ([speed study](../test_results/speed_study/README.md)) |
| `--dev` | Also runs the Vite dev server (hot reload) at **http://127.0.0.1:5173**, which proxies `/api` and `/ws` to the backend |
| `--no-browser` | Do not open a browser |

```bash
./scripts/dashboard_healthcheck.sh [--require-ros] [--streams]   # exit 0 ok, 1 backend down, 2 ROS not connected
./scripts/stop_dashboard.sh [--keep-sim]                         # stops only what start_dashboard.sh started
```

To run the simulator yourself instead of using `--with-sim`, start it in another terminal, e.g. `ros2 launch adas_gazebo_bringup campus_sim.launch.py gui:=false rviz:=false`. The dashboard connects as soon as the nodes appear.

`start_dashboard.sh` checks the project root, ROS 2 Jazzy (`ROS_DISTRO`, `import rclpy`), the backend dependencies and Node.js ≥ 20.19. It runs `npm ci` only when `node_modules` is missing or older than `package-lock.json`, refuses to start a second instance, writes logs to `dashboard/runtime/logs/` and records each process group in `dashboard/runtime/pids/`. `dashboard/runtime/` is git-ignored.

## Views

| View | What it shows (all from live ROS data unless in replay) |
|---|---|
| **Mission Control** | Campus map with cart footprint, Nav2 plan, LiDAR returns, goal and trail; camera; YOLO detections; safety state; vehicle telemetry; warnings; tabs for timeline, Nav2 feedback, stream health, scenario results and ROS/backend errors |
| **Digital Twin** | Three.js scene built from the campus GeoJSON and `vehicle_dimensions.yaml`. The cart is placed from TF `map→base_footprint`; also plan, LiDAR and goal. Visualisation only |
| **Perception** | YOLO-annotated (or raw) camera stream, `/perception/detections`, model status from `/perception/status`, perception stream health |
| **Navigation** | Pick a waypoint, click a road on the map or type x/y/yaw. The backend validates the target, then it is sent to `NavigateToPose` after confirmation. Also cancel, Nav2 feedback and navigation events |
| **Safety Center** | Supervisor state, reasons, stop-zone distance, AMCL σ, sensor ages, ultrasonics; Arm / Disarm / Reset / E-STOP (each confirmed); supervisor state reference |
| **Scenario Lab** | Run one allow-listed scenario at a time, with a live log, a safe stop, every recorded report (PASS/FAIL checks, metrics, trajectory map, log), side-by-side comparison and "Open in replay" |
| **Sensor Diagnostics** | Health of every subscribed topic (status, rate, age, source stamp), LiDAR polar view, ultrasonic, IMU/GNSS (placeholder datum), `/diagnostics`, speed/steering/obstacle charts |
| **Campus Reference** | The 14 real VJIT campus photos and video frames from the 2024 project (12 Nov 2024) with the train4 model's boxes drawn at the time, plus train4's metrics, precision–recall curve and confusion matrix. Labelled as historical real-world reference: not live data, not simulation, labels are predictions, and there is no GPS or scale, so it does not change the provisional map |
| **System / About** | Architecture, limitations and the live interface map from `/api/capabilities` |

Screenshots of every view: [`../screenshots/dashboard/`](../screenshots/dashboard/).

## Architecture

```text
Gazebo Harmonic ──ros_gz_bridge──► ROS 2 graph (EKF, AMCL, Nav2, YOLO bridge, safety supervisor, …)
                                            │  subscriptions (+ Trigger services, NavigateToPose action)
                                            ▼
                    dashboard/backend  (FastAPI + rclpy, 127.0.0.1:8765)
   rclpy EventsExecutor thread ── writes ──► StateStore (thread-safe, latest value + receipt time)
                                                    │ read at fixed rates (event loop)
                                                    ▼
                      TelemetryBroadcaster ──► WebSocketManager (bounded per-client queues)
                                                    │ /ws/live (JSON)          REST /api/*
                                                    ▼                              ▲
                    dashboard/frontend (React 19, Vite, TypeScript, Tailwind 4, Zustand, Recharts, Three.js)
```

* **Threading.** rclpy runs in its own thread with a private context (no global signal handlers). ROS callbacks only convert messages and write into the `StateStore` under a short lock. They never touch asyncio or a socket. Service and action futures are handed to the event loop with `call_soon_threadsafe`. The executor is rclpy's `EventsExecutor`: at the simulator's ~1 kHz aggregate message rate (`/clock` alone is ~500 Hz) it measured about 10 % CPU, against about 85 % for `MultiThreadedExecutor`. Set `ADAS_DASHBOARD_EXECUTOR=multithreaded` to switch.
* **Telemetry.** One snapshot is sent at 10 Hz. LiDAR (≤ 5 Hz, ≤ 480 points, transformed to `map` via TF), camera JPEGs (≤ 5 Hz, ≤ 640 px wide, ≤ 256 KiB) and the Nav2 plan (≤ 400 points) are sent only when new. Each client has a bounded drop-oldest queue, so a slow browser cannot stall the backend or ROS.
* **No invented data.** Each stream reports `ok` / `stale` / `missing`, based on the wall-clock time since its last message and its `stale_after_s` from the config. A stale or missing stream's values are `null` and the UI shows "—" or an explicit empty state. Event-driven topics (`/plan`, goal feedback/status, `/safety/state`, `/amcl_pose`) never go stale; they are gated on their publisher node being alive instead.
* **Frontend link.** The WebSocket reconnects with exponential backoff (1 s → 15 s, with jitter). Every incoming message is validated, and live data is cleared as soon as the link drops or goes quiet for 3 s.

## ROS 2 interface map

The single authoritative list is [`config/dashboard_topics.yaml`](../config/dashboard_topics.yaml). Every name in it was taken from the launch file and node sources and checked against the running graph.

| Dashboard data | ROS interface | Type |
|---|---|---|
| Vehicle pose (map) | TF `map → base_footprint` (`/tf`, `/tf_static`) | tf2 |
| Speed, yaw rate, odom pose | `/odometry/filtered` | nav_msgs/Odometry |
| Wheel odometry | `/wheel/odometry` | nav_msgs/Odometry |
| Localization σ | `/amcl_pose` | geometry_msgs/PoseWithCovarianceStamped |
| LiDAR | `/scan` | sensor_msgs/LaserScan |
| Camera | `/camera/image_raw`, `/perception/image_annotated` | sensor_msgs/Image |
| YOLO results / status | `/perception/detections`, `/perception/status` | vision_msgs/Detection2DArray, std_msgs/String (JSON) |
| Ultrasonic | `/ultrasonic/ultrasonic_{front_left,front_center,front_right,rear}` | sensor_msgs/Range |
| IMU / GNSS | `/imu/data`, `/gps/fix` | sensor_msgs/Imu, sensor_msgs/NavSatFix |
| Steering, throttle, brake, speed command (feedback only) | `/vehicle/{steering_angle,steering_command,throttle_position,brake_position,speed_command}` | std_msgs/Float32 |
| Nav2 plan, feedback, goal status | `/plan`, `/navigate_to_pose/_action/feedback`, `/navigate_to_pose/_action/status` | nav_msgs/Path, NavigateToPose_FeedbackMessage, action_msgs/GoalStatusArray |
| Nav2 lifecycle health, EKF diagnostics | `/diagnostics` | diagnostic_msgs/DiagnosticArray |
| Safety state / status / stop | `/safety/state`, `/safety/status`, `/safety/stop_active` | std_msgs/String, String (JSON), Bool |
| Gazebo connection, sim time | `/clock` | rosgraph_msgs/Clock |
| **Arm** | `/safety/arm_autonomous` | std_srvs/Trigger (service call) |
| **Disarm** | `/safety/disarm` | std_srvs/Trigger |
| **E-stop** | `/safety/estop` | std_srvs/Trigger |
| **Reset E-stop** | `/safety/reset` | std_srvs/Trigger |
| **Navigation goal** | `/navigate_to_pose` (frame `map`) | nav2_msgs/NavigateToPose (action client) |

`/safety/arm_manual` is deliberately not exposed, because manual driving needs the keyboard teleop. "ROS connected" means the simulator nodes `safety_supervisor` and `gz_bridge` are in the graph.

## API

OpenAPI docs: http://127.0.0.1:8765/docs. Every POST takes a JSON body, so cross-site form posts cannot reach it.

| Method & path | Purpose |
|---|---|
| `GET /api/health` | Backend, ROS (`unavailable` / `starting` / `no_peers` / `connected`), Gazebo, WebSocket clients |
| `GET /api/capabilities` | Interface map, rates, scenario-runner availability, replay report count |
| `GET /api/vehicle/status`, `/api/sensors/status`, `/api/navigation/status`, `/api/safety/status` | Typed status with stream health |
| `GET /api/telemetry/snapshot`, `/api/events`, `/api/camera/{camera,camera_annotated}.jpg` | Full snapshot, timeline, latest live frame |
| `GET /api/map`, `/api/map/layers/{occupancy,keepout}.png` | GeoJSON, raster metadata (origin/resolution from the map_server YAML), waypoints, vehicle and sensor geometry |
| `POST /api/navigation/goal/validate` | `{waypoint}` or `{x, y, yaw}` → checked against the keep-out mask (fully drivable within 0.7 m) and the static map |
| `POST /api/navigation/goal` | Same body plus `confirm: true` → `NavigateToPose`. 422 invalid target, 428 not confirmed, 503 ROS unavailable |
| `POST /api/navigation/cancel` | Cancels the dashboard's own active goal |
| `POST /api/safety/{arm,disarm,estop,reset-estop}` | Trigger services. `arm` and `reset-estop` need `confirm: true` (428 otherwise). Returns 200 with the supervisor's answer (`success` may be false), or 503 if the service could not be reached |
| `GET /api/scenarios` | Catalog (from `config/scenarios.yaml`) and current run status, including why starting is disabled |
| `POST /api/scenarios/{name}/start`, `/stop` | Allow-listed names only, `confirm: true`. One run at a time; 409 while another run or a simulator is active |
| `GET /api/scenarios/runs/current/log`, `/api/scenarios/results`, `/api/scenarios/results/{source}/{id}` | Run log tail, report list, one report |
| `WS /ws/live` | Server push: `hello`, `telemetry`, `scan`, `camera`, `plan`, `event`. The client may only send `{"type":"ping"}` |

The TypeScript contract ([`frontend/src/types/api.ts`](frontend/src/types/api.ts)) mirrors the Pydantic schemas. `backend/tests/test_contract.py` checks field-by-field that the two stay identical.

## Scenario Lab

* The browser sends only a scenario **name**. It must be a key of `config/scenarios.yaml` and is turned into a fixed argv: `ros2 launch adas_gazebo_bringup campus_sim.launch.py scenario:=<name> gui:=<bool> rviz:=false exit_after_scenario:=true results_dir:=<runtime>/scenario_runs/<run id>`. There is no shell, and no browser-supplied path or argument.
* A run is refused while another run is active, or while simulator nodes this service did not start are in the ROS graph.
* Each run starts in a new process group. Stop sends SIGINT to that group, then SIGTERM and SIGKILL only if needed. Name-pattern kills (`pkill -f`) are never used. Wall-clock limit: 1500 s, the same as `scripts/run_scenario.sh`.
* Committed reports (`test_results/scenarios`, the 2026-11-28 archive, the `destination_reached` investigation) are read-only. Dashboard runs write to `dashboard/runtime/scenario_runs/`.

## Replay mode

Choose **Replay** in the sidebar, or **Open in replay** on a report. The banner reads **REPLAY MODE — RECORDED DATA** and the map shows **RECORDED GROUND TRUTH**. Replay reproduces only what scenario reports contain: the ground-truth pose every ~0.5 s, the last Nav2 plan, supervisor state transitions, spawned obstacles and the runner log. Camera, detections and sensor views say "not recorded". All live controls are disabled. The **E-STOP stays available** on purpose (its dialog warns that it acts on the live simulator), because a simulator may still be running while you browse recordings. With neither live data nor a loaded report, the views show disconnected or empty states.

## Security

* Listens on 127.0.0.1 by default. A non-loopback `ADAS_DASHBOARD_HOST` is refused unless `ADAS_DASHBOARD_ALLOW_REMOTE=1`.
* `Host` header allow-list (DNS-rebinding protection). POST requests and WebSocket upgrades must come from the same origin or the Vite dev origin. CORS is restricted to `http://127.0.0.1:5173` and `http://localhost:5173`.
* No secrets, no database, no shell execution from requests. Every request body is a strict Pydantic model; unknown fields are rejected.
* WebSocket: at most 8 clients, inbound messages limited to 4 KiB and ping only, connection closed after 5 invalid messages; uvicorn `ws_max_size` is 64 KiB.

## Configuration

| Variable | Default | |
|---|---|---|
| `ADAS_DASHBOARD_HOST` / `ADAS_DASHBOARD_PORT` | `127.0.0.1` / `8765` | Backend bind address |
| `ADAS_DASHBOARD_ENABLE_ROS` | `1` | `0` runs without rclpy (all commands then fail explicitly) |
| `ADAS_DASHBOARD_EXECUTOR` | `events` | `multithreaded` for rclpy's MultiThreadedExecutor |
| `ADAS_DASHBOARD_RUNTIME_DIR` | `dashboard/runtime` | Logs, PID files, dashboard scenario runs |
| `ADAS_DASHBOARD_CORS_ORIGINS` | the two Vite dev origins | Comma-separated |
| `ADAS_DASHBOARD_LOG_LEVEL` | `INFO` | JSON-lines logs |
| `VITE_API_BASE` (frontend build) | same origin | Absolute backend URL, if not served by the backend |

Telemetry rates, image limits, stale thresholds and the goal clearance radius live in `config/dashboard_topics.yaml`.

## Testing

```bash
source scripts/env.sh
(cd dashboard/backend && ruff check . && mypy adas_dashboard && python -m pytest)   # 155 tests (5 need rclpy)
(cd dashboard/frontend && npm run typecheck && npm run lint && npm test && npm run build)  # 41 tests
# with the dashboard running (production build):
(cd dashboard/frontend && npm run test:e2e)            # Playwright smoke tests, local Google Chrome
# live integration against a running simulator (arms the simulated cart, sends a goal, E-stops):
python3 dashboard/backend/integration/live_integration.py --phase live
# stop the simulator, then:
python3 dashboard/backend/integration/live_integration.py --phase disconnected
```

**Backend tests (pytest):** API health and capabilities; ROS-disconnected mode; WebSocket greeting, ping, validation, origin check, capacity and cleanup; bounded queues; telemetry serialization; missing/stale stream behaviour; message converters; goal validation against the real keep-out mask; safety service errors and refusals; scenario allowlist and argv; one-run-at-a-time; process-group cleanup including grandchildren; static guards (no publishers, no actuator messages, no hardware libraries, no shell); TypeScript contract. The rclpy tests start the real gateway on a private `ROS_DOMAIN_ID` (87), so they never touch a running simulator.

**Frontend tests (Vitest + React Testing Library):** app shell and notice; live connection status; disconnected state and reconnection; malformed messages; replay mode labelling and disabled controls; stale-stream warnings; goal input validation and the confirm-before-send flow; E-stop confirmation, cancel and failure reporting; missing and stale camera; empty, populated and unavailable YOLO results; backoff; message guards; store behaviour; the Campus Reference notice, gallery, lightbox and that every listed image file exists.

**Live integration (2026-11-28, headless Gazebo, macOS):** 10/10 checks passed, recorded in [`../test_results/dashboard/live_integration.json`](../test_results/dashboard/live_integration.json): ROS connection; live telemetry (62 snapshots in 6 s, odometry ~30 Hz); the served map identical to the files `map_server` loads; LiDAR updates in the `map` frame; camera availability; a truthful empty YOLO result; arming reflected from the supervisor; a Nav2 goal accepted with decreasing `distance_remaining`; E-stop latched and re-arm refused; an explicit `no_peers` / Gazebo-offline state after the simulator was stopped. A Scenario Lab `clear_road` run started from the dashboard **passed 13/13 checks**, and stopping a `lidar_loss` run mid-way removed all 24 processes of its group.

## Failure modes

| Symptom | Meaning / action |
|---|---|
| Red "Backend disconnected" banner, pills show `no backend` | The backend is not running or not reachable. Run `scripts/dashboard_healthcheck.sh`; start with `scripts/start_dashboard.sh`. The frontend retries with backoff |
| ROS 2 `unavailable` | rclpy could not be imported or initialised. Start the backend after `source scripts/env.sh` |
| ROS 2 `no simulator` (`no_peers`) | rclpy is running but `safety_supervisor` / `gz_bridge` are not in the graph. Start the simulation (or `--with-sim`) |
| Gazebo `offline`, streams STALE | `/clock` stopped: Gazebo crashed, paused or was stopped. Live values turn to "—" |
| Camera "unavailable" | `/camera/image_raw` missing or stale (e.g. during the `stale_camera` scenario) |
| "YOLO unavailable" | `/perception/status` reports the reason (missing weights, Ultralytics not installed) |
| "No detections in the latest processed frame" | The model's real output: the checkpoint was trained on real photos and sees little in Gazebo renders |
| Goal rejected | The target is not fully inside the keep-out mask's drivable area within 0.7 m, is on a static obstacle, or lies outside the map |
| Arm refused | The supervisor's interlocks, e.g. "cannot arm from EMERGENCY_STOP": reset first, or check sensor faults / localization |
| Scenario "Run" disabled | Its reason is shown, e.g. a simulator is already running, `ros2` is not on PATH, or the workspace is not built |
| "3D view unavailable" | No WebGL in this browser or VM. The 2D map shows the same data |
| `start_dashboard.sh`: port in use / already running | Run `scripts/stop_dashboard.sh`, or set `ADAS_DASHBOARD_PORT` |

## Limitations

* Simulation dashboard only, with the same limits as the simulator: a **provisional placeholder campus**, unmeasured cart dimensions, a placeholder GNSS datum, YOLO with a large sim-to-real domain gap, and a software safety supervisor that is **not certified**.
* Replay is limited to what scenario reports record (no sensor streams, no Nav2 feedback).
* Feedback from goals sent by other clients (RViz, scenarios) is shown, but only the dashboard's own goals can be cancelled from it.
* Closing the browser or stopping the backend does not cancel an active Nav2 goal (same as RViz). The supervisor keeps gating motion.
* Tested on macOS (Apple Silicon, RoboStack). Ubuntu: backend and frontend unit tests run in CI; the live integration has not been run on Ubuntu.
* No authentication. The dashboard relies on loopback-only binding and must not be exposed to a network.
