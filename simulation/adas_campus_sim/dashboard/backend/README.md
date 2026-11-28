# adas_dashboard — Mission Control backend

FastAPI + rclpy gateway between the ROS 2 simulation and the browser. Simulation only: the ROS node has no publishers. The only write paths are the safety supervisor's Trigger services and Nav2's `NavigateToPose` action. See [`../README.md`](../README.md) for the full dashboard documentation.

## Run

```bash
cd ~/ADAS-SmartRYDE/simulation/adas_campus_sim
source scripts/env.sh                         # rclpy + ROS message packages
python3 -m pip install -e "dashboard/backend[dev]"
cd dashboard/backend && python3 -m adas_dashboard        # http://127.0.0.1:8765  (docs: /docs)
```

Normally it is started by `scripts/start_dashboard.sh`. Without a sourced ROS environment it still starts, reports `ros.state = "unavailable"`, and every command fails with that reason.

## Layout

| Module | Responsibility |
|---|---|
| `config/interfaces.py` | Strict model of `config/dashboard_topics.yaml` (topics, types, QoS, stale thresholds, services, action, assets, rates) |
| `config/settings.py` | Environment settings, loopback enforcement, Host/Origin policy |
| `ros_node.py` | `DashboardNode`: typed subscriptions from the config, TF buffer (map→base_footprint, map→laser_frame), Trigger clients, NavigateToPose client, graph and endpoint polling on a steady clock |
| `ros_converters.py` | Pure message → dict conversions (duck-typed, unit-testable without ROS) |
| `ros_executor.py` | `RosGateway` (private rclpy context, EventsExecutor thread, rclpy-future → asyncio bridge), `UnavailableGateway`, `Gateway` protocol |
| `state_store.py` | Thread-safe latest-value store with per-stream health (ok/stale/missing, rate, age, source stamp) and the event timeline |
| `services/telemetry_builder.py` | Builds typed snapshots. Values of stale streams become `None` |
| `services/telemetry_broadcaster.py` | Fixed-rate fan-out of snapshot/scan/camera/plan/event messages, stream-health transition events |
| `websocket_manager.py` | Client registry, bounded drop-oldest queues, inbound validation (ping only) |
| `services/map_service.py` | GeoJSON, map_server rasters (PGM → PNG), waypoints, vehicle/sensor geometry, drivable-area check |
| `services/navigation_service.py` | Goal validation (waypoint allowlist, keep-out mask, static map, distance) and sending |
| `services/safety_service.py` | Trigger calls with confirmation rules; supervisor answers are passed through verbatim |
| `services/scenario_service.py`, `process_runner.py`, `results_service.py` | Allow-listed scenario runs in their own process group, safe stop, report index (no user-supplied paths) |
| `api/*` | Routers: system, vehicle/sensors, navigation, safety, scenarios, map, `/ws/live` |
| `main.py` | App factory, lifespan, Host/Origin guard, CORS, SPA static serving |

## Checks

```bash
ruff check .                 # lint (incl. bandit-style S rules)
mypy adas_dashboard          # strict typing
python -m pytest             # 153 tests; tests marked `ros` need rclpy and are skipped otherwise
python3 integration/live_integration.py --phase live          # needs a running simulator
python3 integration/live_integration.py --phase disconnected  # after stopping it
```
