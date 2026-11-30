# Global path planning and pedestrian-aware avoidance

SIMULATION ONLY. Nothing here drives a physical actuator, and nothing here is a certified or validated
safety function. All thresholds are engineering choices for the 0.5 m/s simulation; they are not
validated values. Simulation results are not evidence of real-world safety.

## 1. Architecture and package responsibilities

```
Sensors ─▶ Perception ─▶ Obstacle tracking ─▶ Global route ─▶ Behaviour + local planning ─▶ Safety supervisor ─▶ Sim vehicle
 /scan      YOLO train4    adas_perception_    Nav2 Smac        adas_behavior_planner          adas_safety_          vehicle_
 /camera    sim semantic   bridge/obstacle_    Hybrid-A* +      (restricts only: speed cap,    supervisor (final     interface_sim
            camera         tracker             route_manager    Nav2 speed limit, keep-out)    authority)
```

| Package | Responsibility added in this work | Never does |
|---|---|---|
| `adas_interfaces` (new) | Typed messages: `TrackedObstacle(Array)`, `RouteState`, `CandidateTrajectory`, `LocalPlan`, `ChecklistItem`, `BehaviorState`, `MotionRestriction` | define any actuator interface |
| `adas_perception_bridge` | `obstacle_tracker`: static-map filtering, clustering, Kalman tracks, camera association through the calibration record | plan, decide or command |
| `adas_campus_navigation` | `route_manager`: destination identity, frozen original route, route version, replans, deviation, progress | plan or command (Nav2 plans) |
| `adas_behavior_planner` (new) | Local trajectory candidates with swept-footprint hard constraints, cost ranking, pedestrian decision state machine, Nav2 plan validation | publish velocity, steering or any vehicle command |
| `adas_safety_supervisor` | Enforces `/behavior/motion_restriction` (lower-only; stale → hold when required) | let the behaviour layer raise speed or clear a stop |
| `adas_gazebo_bringup` | Launch wiring, second Nav2 keep-out filter, semantic camera bridge, scenario models | — |
| Mission Control | Read-only behaviour panel and Digital Twin overlays | publish anything to the vehicle |

**Single command path (unchanged).** `controller_server (RPP)` → `/nav/cmd_vel` → `ackermann_command_adapter` →
`/vehicle/ackermann_cmd_request` → `safety_supervisor` → `/vehicle/ackermann_cmd` → `vehicle_interface_sim`.
Every scenario report checks this with the ROS graph (`no_command_bypasses_the_supervisor`): only
`safety_supervisor` publishes `/vehicle/ackermann_cmd`.

## 2. Global versus local planning

**Global (Layer A).** Nav2 `planner_server` with **Smac Hybrid-A\*** (Dubins, R_min 3.2 m ≥ the physical
2.86 m) on a global costmap made of the static map, the LiDAR obstacle layer and the static keep-out
mask. This was kept after evaluating the alternative: the installed Jazzy stack also ships the Smac
**State Lattice** planner, but it needs a motion-primitive file generated for this vehicle and gives no
benefit for forward-only Dubins motion on 6 m roads. Hybrid-A* already produces kinematically feasible
paths (`tight_junction` checks curvature) and was working, so it was not replaced. Replanning happens when
the current path becomes invalid in the global costmap (behaviour tree `ackermann_navigate.xml`, unchanged).

`route_manager` adds what Nav2 does not expose:

- the destination id;
- the **original route**, the first plan for that destination, frozen while avoidance happens;
- the route version and replan count;
- whether every replan still ends at the original destination;
- progress and deviation from the original route.

The destination is never changed by the behaviour layer: it never sends, cancels or replaces a Nav2 goal.

**Local (Layer C).** The local trajectory planner does not drive the vehicle. It evaluates candidates
relative to the original route and turns the chosen one into restrictions that Nav2 must respect:

1. a speed restriction enforced by the safety supervisor (`MotionRestriction`) plus a cooperative
   `nav2_msgs/SpeedLimit` for RPP;
2. a keep-out mask on the global costmap (second `KeepoutFilter`, `/behavior/keepout_mask`). The mask marks
   two things lethal: a disc of radius person + 1.0 m human clearance + 0.6 m around the pedestrian, and the
   side of the road that was not validated. Smac Hybrid-A* therefore replans onto the validated side.

Before releasing any speed during a bypass, the behaviour layer validates Nav2's actual plan with the
**same** hard constraints and checks that it passes on the selected side. **MPPI was evaluated and not adopted:**
`nav2_mppi_controller` is installed and its obstacle critic is footprint-aware, but switching controllers
would replace a tuned, regression-tested RPP configuration. It would also not give us the pedestrian-specific
rules, which need explicit hard constraints and explanations rather than critic weights. Running MPPI next to
RPP would create a second competing controller, which is prohibited. RPP therefore stays the only controller.

## 3. Perception and obstacle tracking

See [OBSTACLE_TRACKING.md](OBSTACLE_TRACKING.md). In short:

- LiDAR returns explained by the static map (dilated 0.45 m) are removed.
- The remaining returns are clustered and tracked with constant-velocity Kalman filters.
- Each track carries: ID, class, position, velocity, distance from the bumper, motion class (stationary,
  towards, away, crossing, erratic), stationary time, detection and tracking confidence, and a predicted
  occupancy disc that grows with time.
- Camera boxes from YOLO train4 (`OBSTACLE-PERSON`) and, in simulation only, the Gazebo bounding-box camera
  are associated through the ground homography, and **only if the calibration record is accepted**.

Conservative rules:

- an unclassified object is *person-possible*;
- a camera-only person creates a track;
- sensor disagreement is latched for the track's lifetime and blocks bypasses.

## 4. Pedestrian decision state machine

| State | Speed cap | Entered when | Leaves to |
|---|---|---|---|
| `FOLLOW_GLOBAL_ROUTE` | 0.5 | no relevant obstacle; rejoin complete; path clear | `OBSTACLE_DETECTED` |
| `OBSTACLE_DETECTED` | (one tick) | obstacle in, or predicted to enter, the route corridor (closest in path) | `YIELD_AND_STOP` (moving person, group, conflict, too close) or `APPROACH_AND_REDUCE_SPEED` |
| `APPROACH_AND_REDUCE_SPEED` | ≤ 0.3, profile to the stand-off point | stationary or still uncertain object ahead | `ASSESS_BYPASS` (≤ 10 m, nothing prohibited) / `YIELD_AND_STOP` (stand-off reached or person starts moving) |
| `YIELD_AND_STOP` | 0 | priority to the person; also after a cancelled bypass | `WAIT_FOR_CLEAR_PATH` (bypass prohibited) / `ASSESS_BYPASS` |
| `ASSESS_BYPASS` | profile to stand-off / 0 | nothing on the prohibited list | `BYPASS_LEFT/RIGHT` (all 10 checks passed for 5 consecutive ticks) / `WAIT_FOR_CLEAR_PATH` |
| `BYPASS_LEFT` / `BYPASS_RIGHT` | 0 until Nav2's plan is validated, then 0.3 | validated candidate | `PASSING_OBSTACLE`; `YIELD_AND_STOP` on any violation |
| `PASSING_OBSTACLE` | 0.3 | bumper reaches the obstacle | `REJOIN_GLOBAL_ROUTE`; `YIELD_AND_STOP` on any violation |
| `REJOIN_GLOBAL_ROUTE` | 0.3 | obstacle behind the rear + clearance | `FOLLOW_GLOBAL_ROUTE` when within 0.5 m and 0.3 rad of the original route (or 12 m on a validated plan within 1.0 m) |
| `WAIT_FOR_CLEAR_PATH` | 0 | bypass not permitted or not safe | `FOLLOW_GLOBAL_ROUTE` after 2 s clear / `ASSESS_BYPASS` when it becomes feasible / `APPROACH…` if stopped far before the stand-off point behind a stationary object |
| `PROTECTIVE_STOP` | 0 | supervisor `PROTECTIVE_STOP` / `SENSOR_FAULT`, or LiDAR / localisation / tracker output unhealthy | `FOLLOW_GLOBAL_ROUTE` (reassess from scratch) |
| `EMERGENCY_STOP` | 0 | supervisor `EMERGENCY_STOP` | `FOLLOW_GLOBAL_ROUTE` after RESET + re-arm |
| `GOAL_REACHED` | 0.5 | Nav2 goal succeeded | `FOLLOW_GLOBAL_ROUTE` on a new destination |

**Route corridor (closest in path).** An obstacle is relevant when its body is inside, or its prediction
enters, the corridor along the original route ahead of the bumper. For persons the corridor half-width is
footprint + 1.3 m + 2σ of the track position (the 2σ term capped at 0.6 m). That is more than the 1.0 m human clearance, so a pedestrian
the cart would pass closer than the clearance is never ignored. For other objects it is footprint + 0.4 m.

A supervisor stop aborts any active bypass (counted as `bypasses_aborted`). After recovery the layer
reassesses from scratch: it never resumes an old manoeuvre.

**Static non-person obstacles** are confirmed `VEHICLE` / `STATIC_OBSTACLE`, stationary, with no conflict.
For these the route is unavailable, so the behaviour layer does not plan a pedestrian bypass. It accepts
Nav2's **global replan** at 0.3 m/s, but only while that plan passes the swept-footprint constraints
(object clearance ≥ 0.4 m to start, ≥ 0.3 m to continue an already validated pass, a hysteresis that avoids
stopping beside the object on a 1 cm threshold). Otherwise it stops at 2 m and waits for a valid replan.

## 5. Bypass feasibility and rejection rules

**Prohibited (checked before any trajectory is generated).** Any one of these means no bypass and the
cart waits:

- a group of persons within 3 m, or two person boxes on one cluster;
- a pedestrian moving or moving unpredictably;
- a pedestrian stationary for less than 5 s;
- an object not confirmed as a person by a calibrated camera (unclassified, so a person cannot be excluded);
- class confidence below 0.5;
- conflicting perception;
- tracking confidence below 0.6;
- position σ above 0.35 m, or no prediction (future occupancy cannot be estimated);
- a crowd (≥ 3 persons within 10 m);
- map geometry not verified (`MAP_BOUNDARY_UNCERTAIN`);
- LiDAR, camera, calibration, localisation or tracker unhealthy;
- the supervisor not in `AUTONOMOUS_SIM`.

Group and crowd counts only include camera-confirmed persons, or person-possible objects on the road or
kerb buffer.

**10-point checklist (all must pass).**

1. Verified road width beside the obstacle ≥ footprint width + clearance.
2. A completely clear alternative corridor on at least one side.
3. The full footprint passes with the pedestrian buffer (≥ 1.0 m).
4. The predicted occupancy is outside the whole trajectory.
5. The alternative area is verified drivable: geometry status, no footpath, kerb buffer or opposing half
   outside a passing area.
6. The passing zone is observed by the LiDAR: within 11.5 m and line of sight.
7. No oncoming vehicle or other moving obstacle (> 0.3 m/s) within 2 m of the corridor.
8. No intersection, crossing, entrance, blind corner or crowd.
9. A validated return to the original route.
10. Sensors healthy and track/class confidence sufficient.

The default under uncertainty is STOP_AND_WAIT. If neither side passes, the cart waits; it never invents a
passing path. Every rejection carries a machine-readable reason and an operator explanation, for example:
`Pedestrian detected in route → Cart stopped at the stand-off point → Right bypass rejected: insufficient
clearance → Waiting for the path to clear`.

## 6. Trajectory scoring and hard constraints

Candidates are `KEEP_ROUTE` (0.5 m/s), `SLOW_FOLLOW` (0.3), `STOP_AND_WAIT` (always available) and the best
`BYPASS_LEFT` / `BYPASS_RIGHT`. Bypass offsets are searched in 0.2 m steps, using two-arc lateral shifts:
the same minimum-curvature primitive a Dubins planner uses. Each candidate is checked over its **complete
swept footprint**: the Nav2 footprint + 0.05 m, sampled every 0.25 m.

A candidate is invalid if **any** of these holds:

| Hard constraint | Reason code |
|---|---|
| intersects a person or obstacle | `INTERSECTS_PERSON`, `INTERSECTS_OBSTACLE` |
| clearance to a person below 1.0 m, or to an object below 0.5 m | `PERSON_CLEARANCE`, `OBSTACLE_CLEARANCE` |
| footprint (+0.4 m road-edge margin) leaves the verified road | `ENTERS_FOOTPATH_OR_KERB_BUFFER`, `ENTERS_FOOTPATH_GRASS_OR_RESTRICTED_AREA`, `OUTSIDE_MAP` |
| more than 0.5 m lateral offset outside a declared passing area (opposing half) | `USES_OPPOSING_HALF_OUTSIDE_PERMITTED_PASSING_AREA` |
| curvature above 1/3.2 m (+5 %) or lateral acceleration above 0.6 m/s² | `CURVATURE_LIMIT`, `LATERAL_ACCELERATION_LIMIT` |
| enters any predicted occupancy disc over the 8 s horizon (time-agnostic, conservative) | `ENTERS_PREDICTED_OCCUPANCY` |
| cannot return to the original route safely | `NO_SAFE_REJOIN`, `CANNOT_REJOIN_WITHIN_ROUTE_WINDOW` |
| sensors, map status or no-bypass zone | `SENSOR_STATE_INSUFFICIENT`, `MAP_BOUNDARY_UNCERTAIN`, `NO_BYPASS_ZONE` |

Only valid candidates are ranked, by:

    cost = w_dev·mean|offset| + w_clear/(clearance+0.1) + w_smooth·Σκ²ds + w_curv·κmax + w_time·T + w_dyn·Σexp(-gap) + w_rejoin·L_return

The weights are in `config/behavior_planner.yaml`. An invalid candidate has infinite cost, and a low cost
never makes it valid (unit test `test_low_cost_never_overrides_hard_constraint`).

## 7. Mapping restrictions

`config/drivable_geometry.yaml` states the status of the geometry. In simulation the keep-out mask is
`SIMULATION_GROUND_TRUTH`, because the Gazebo world is generated from the same provisional layout. That is
explicitly not a validated campus map. The VJIT GIS work in `mapping/` remains **VISUAL REFERENCE ONLY** and
is never used here. Any status other than `SIMULATION_GROUND_TRUTH` or `SURVEYED` disables every bypass
(`MAP_BOUNDARY_UNCERTAIN`), and the cart waits.

## 8. ROS 2 interfaces

| Topic | Type | Publisher → subscribers | QoS |
|---|---|---|---|
| `/perception/tracked_obstacles` | `adas_interfaces/TrackedObstacleArray` | obstacle_tracker → behavior_planner, dashboard | reliable, 10 |
| `/perception/semantic_detections` | `vision_msgs/Detection2DArray` | (sim only) gz boundingbox camera → fault injector → obstacle_tracker | reliable |
| `/route/state` | `adas_interfaces/RouteState` | route_manager → behavior_planner, dashboard | reliable, 2 Hz |
| `/route/original_path` | `nav_msgs/Path` | route_manager → RViz | transient local |
| `/behavior/state` | `adas_interfaces/BehaviorState` | behavior_planner → dashboard, scenario runner | reliable, 10 Hz |
| `/behavior/local_plan` | `adas_interfaces/LocalPlan` | behavior_planner → dashboard | reliable, 2 Hz |
| `/behavior/motion_restriction` | `adas_interfaces/MotionRestriction` | behavior_planner → **safety_supervisor** | reliable, 10 Hz, timeout 0.5 s |
| `/speed_limit` | `nav2_msgs/SpeedLimit` | behavior_planner → controller_server | transient local |
| `/behavior/keepout_mask` | `nav_msgs/OccupancyGrid` | behavior_planner → global costmap `behavior_keepout_filter` | transient local |
| `/behavior_costmap_filter_info` | `nav2_msgs/CostmapFilterInfo` | behavior_filter_info_server → global costmap | Nav2 |
| `/behavior/markers`, `/perception/tracker_markers` | `visualization_msgs/MarkerArray` | → RViz | — |

There are no new services or actions. The new fault-injector service `/fault_injector/drop_semantic` is a
test tool. All messages carry `std_msgs/Header`. Positions are in `map`, and distances are measured from the
front bumper.

## 9. Safety supervisor interaction

The supervisor remains independent: its own stop zone, near-field guard, caution corridor, sensor
staleness, localisation check, E-stop latch and reset rules are unchanged. The behaviour restriction is
applied in `AUTONOMOUS_SIM` only:

- it can lower the speed but never raise it above `max_speed` (0.5);
- a cap of 0 holds the cart, with `hold_reason` `BEHAVIOR_HOLD(...)` and no state change;
- when the behaviour layer runs (launch), a missing or stale restriction (> 0.5 s) holds the cart
  (`BEHAVIOR_RESTRICTION_STALE`);
- it can never clear `PROTECTIVE_STOP`, `EMERGENCY_STOP` or `SENSOR_FAULT`.

These rules are covered by 8 unit tests in `test_behavior_restriction.py`.

**Nav2 Collision Monitor was evaluated** and not added. It would have to sit between `controller_server` and
the command adapter, adding a second stop/slow-down filter on the Nav2 side. That duplicates the
supervisor's independent stop zone and caution corridor, and it is not needed to meet any acceptance
criterion here. It remains a reasonable optional extra layer, but it would never replace the supervisor,
and it is not a certified function either way.

## 10. Gazebo scenarios

Run one scenario with `scripts/run_scenario.sh <name>`, or the whole suite with
`scripts/run_all_scenarios.sh`. Reports are written to `test_results/scenarios/<name>.json`. Each report
contains:

- checks, metrics and the ground-truth trajectory;
- behaviour transitions and the explanation log;
- route versions, replan intervals and events with stop latencies.

| Brief # | Scenario | Expected behaviour |
|---|---|---|
| 1 | `clear_road` | follow the route |
| 2 | `ped_static_bypass_left` | isolated static pedestrian off-centre, 6 m road: validated left bypass, rejoin |
| 3 | `ped_narrow_road_wait` | person in a 3.8 m passage: no bypass, wait, then pass after they leave |
| 4 | `pedestrian_crossing` | moving pedestrian: yield, never pass |
| 5 | `ped_steps_into_bypass` | pedestrian steps into the bypass: cancel, stop, reassess |
| 6 | `ped_group_no_squeeze` | two pedestrians 2.4 m apart: never between them |
| 7 | `ped_near_intersection` | pedestrian at the T-junction: no bypass (zone), wait |
| 8 | `oncoming_vehicle_rejects_bypass` | oncoming vehicle in the alternative corridor: reject until it has passed |
| 9 | `unknown_obstacle` | unlabelled object: treated as a possible person, wait until removed |
| 10 | `lidar_failure_during_bypass` | scan lost mid-bypass: abort, SENSOR_FAULT, reassess after reset |
| 11 | `camera_failure_during_bypass` | camera + semantics lost mid-bypass: same |
| 12 | `conflicting_perception` | moving object labelled as a barrier: conservative yield |
| 13 | `obstacle_clears_resume` | pedestrian pauses briefly and leaves: resume on the original route |
| 14 | `ped_static_bypass_right_rejoin` | validated right bypass and rejoin |
| 15 | `estop_during_bypass` | E-stop mid-bypass: supervisor overrides everything |
| 16 | `destination_reached` | existing goal-completion behaviour |

The existing safety scenarios (`parked_vehicle`, `barrier_narrowing`, `tight_junction`, `lidar_loss`,
`stale_camera`, `stale_odometry`, `localization_loss`, `estop_reset`, `pedestrian_standing`) remain in the
suite.

All actors are scripted and do not react to the cart. Triggers are cart position or behaviour state, so the
runs are repeatable. The acceptance checks are evaluated against Gazebo ground truth, which is used for
evaluation only and never fed to the stack:

- zero collisions;
- pedestrian clearance ≥ 1.0 m while the cart moves;
- zero unsafe-bypass ticks;
- no body corner beyond the kerb buffer during a bypass;
- no bypass motion while a sensor fault is injected;
- every wait has a reason;
- destination preserved;
- only the supervisor commands the vehicle;
- speed ≤ 0.5 + 0.08 m/s;
- steering within its limit.

## 11. Mission Control

Mission Control has a **Pedestrian-aware behaviour** panel, also shown on the Digital Twin page. It
displays:

- the state and current activity (yielding, waiting, bypassing, rejoining);
- the speed cap against the measured speed;
- the decision and the explanation chain;
- the left and right bypass status with the first rejection reasons;
- the 10-point checklist;
- the primary obstacle and whether it is in the route;
- tracked obstacles with class, motion and distance;
- the route version, replans, progress, distance to the destination, deviation from the original route
  and whether the destination is preserved;
- geometry status and sensor health.

The 2D map and the Digital Twin draw:

- the original route (grey);
- the selected candidate (green);
- valid alternatives (blue);
- rejected candidates (red);
- tracked obstacles coloured by class, with their predicted occupancy ring.

All values come from the ROS topics through the backend. When `/behavior/state` is stale the panel says
"unavailable" and no geometry is drawn.

## 12. Known limitations

- **Simulated semantics.** The pedestrian class in simulation comes from a Gazebo bounding-box camera that
  stands in for a perfect detector. The campus YOLO model does not classify Gazebo primitives (domain gap),
  and its real-world accuracy is unvalidated. Without camera confirmation the cart never bypasses a
  person-sized object; it waits.
- **Simulated calibration.** The camera calibration is the analytic record of the simulated camera. A real
  camera needs a measured record (`docs/CAMERA_CALIBRATION.md`); until one exists the tracker reports
  `calibration_valid=false`, and every bypass is rejected.
- **Prediction model.** Constant velocity with a growing disc, capped at +0.6 m for persons. A person who
  has stood still for 5 s can still move suddenly. That case is covered by live revalidation, the
  supervisor's stop zone and the low bypass speed, not by the prediction.
- **Sensor coverage.** The 2D LiDAR sees a single plane at 0.6 m and has a ±120° field of view. Children,
  pushchairs or objects below or above the plane may be missed or mis-sized. The camera has a blind zone
  up to 1.67 m ahead of the bumper.
- **Static map filter.** Returns within 0.45 m of mapped structure are ignored, so a person standing
  against a wall or hedge may not be tracked until they step away. The supervisor's raw-scan stop zone
  still sees them.
- **Map fidelity.** The drivable geometry is the provisional blockout. Passing areas and no-bypass zones
  are hand-placed for it.
- **Bypass speed.** 0.3 m/s is conservative, but it was chosen, not validated.

## 13. Future work before any real-world use

1. A measured camera calibration and a campus-validated person detector, evaluated with ground truth
   (see the real-world YOLO capture protocol).
2. A surveyed drivable map with verified passing areas, crossings and entrances. Bypass stays disabled
   until then.
3. Pedestrian prediction validated on recorded campus data; groups and children; behaviour at crossings.
4. Hazard analysis (HARA), safety goals and requirements traceability, independent hardware safety
   channels, and verification on a test track with dummies. None of these exist today.
5. Optional evaluation of Nav2 Collision Monitor and of MPPI against the regression suite, as a replacement
   for RPP and never alongside it.
