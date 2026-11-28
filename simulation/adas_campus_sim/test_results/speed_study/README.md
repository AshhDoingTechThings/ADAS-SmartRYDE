# Speed study: `max_speed:=1.5` (2026-11-28, macOS, headless Gazebo)

The `max_speed:=` launch argument now sets the speed cap for the whole drive chain (Nav2 target speed, command adapter, simulated vehicle interface, safety supervisor). The scenario suite in `../scenarios/` was validated at the default **0.5 m/s**. These two reports were produced at **1.5 m/s** with the unchanged supervisor configuration, using `ros2 launch adas_gazebo_bringup campus_sim.launch.py scenario:=<name> max_speed:=1.5 exit_after_scenario:=true`.

| Scenario | Verdict | Finding (Gazebo ground truth) |
|---|---|---|
| `pedestrian_crossing` | **FAIL 12/16** | The supervisor entered PROTECTIVE_STOP only when the pedestrian was 0.95 m inside the stop zone (t = 34.4 s). The cart stopped (from 1.5 m/s) with its bumper on the crossing line, inside the scripted pedestrian's path. The pedestrian, which does not react, then walked into the stationary cart: minimum clearance 0.002 m (limit 0.25 m), cart pushed about 0.15 m while stopped. The goal was not reached |
| `destination_reached` | **FAIL 14/16** | Stayed on the drivable area (axle excursion 0.0 m, body-corner overhang 0.63 m on 1.7 % of poses). AMCL error reached 1.01 m near (41.9, 52.9), and a protective stop left the cart 3.6 m short of the goal |

An earlier dashboard drive of the full A_BLOCK_GATE → C_BLOCK_DROPOFF route at 1.5 m/s did succeed (72 s, 0.08 m from the goal by the AMCL estimate, no safety events). That run had no pedestrian, and it had no ground-truth checks.

**Cause.** The supervisor's look-ahead geometry is fixed (`caution_length` 4 m, `zone_max_length` 4 m, `caution_speed` 0.25 m/s), which suited 0.5 m/s. At 1.5 m/s the cart covers those 4 m in under 3 s, so it slows too late for an obstacle entering from the side. Localization (AMCL) also degrades at higher speed.

**Status.** Only 0.5 m/s is validated. Speeds above it need the supervisor's caution corridor and stop zone scaled with speed, and the full suite re-run at that speed.
