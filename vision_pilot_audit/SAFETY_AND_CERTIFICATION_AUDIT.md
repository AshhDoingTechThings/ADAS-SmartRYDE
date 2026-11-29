# Safety and certification audit

The README calls Vision Pilot "a productionizable and safety certifiable implementation" for "series production
passenger cars". This audit checks which safety work products actually exist and whether the implementation behaves
safely when its inputs degrade. **Conclusion: no certification evidence exists; Vision Pilot is research software.**

## Safety work products present

| Work product (ISO 26262 / ISO 21448 / ISO/PAS 8800 / ISO 21434) | Present? | Evidence |
|---|---|---|
| Item definition / SEooC scope | **Draft** | `Functional_Safety/SAFETY_ELEMENT_OUT_OF_CONTEXT.md` (194 lines) – scope, boundary, interfaces, assumptions of use, intended Part 6/8 scope |
| Safety plan | **No** | `SAFETY_PLAN.md` = title only |
| Hazard analysis and risk assessment (HARA) | **No** | not present |
| Safety goals, ASIL allocation | **No** | not present |
| Functional / technical safety requirements | **No** | `SOFTWARE_REQUIREMENTS.md` = title only |
| Safety mechanisms, diagnostic coverage | **No** | no runtime monitor, watchdog, plausibility check or degraded mode in the code |
| Fault injection | **No** | none |
| Freedom from interference | **No** | not analysed; visualization runs inside the control loop |
| Traceability | **No** | no requirement IDs anywhere in code or tests |
| Verification evidence (unit/integration tests with pass criteria) | **No** | tests are interactive OpenCV demos with no assertions; CI only builds |
| Safety metrics | **No** | `SAFETY_METRICS.md` = title only |
| Coding guideline compliance | **Partial, report-only** | MISRA C++:2023 CodeQL scan, findings never fail CI; `.github/codeql/README.md` itself states it is *not compliance evidence*; deviations recorded in `coding-standards.xml` |
| SOTIF (ISO 21448) analysis | **No** | listed as future work in the SEooC |
| AI safety (ISO/PAS 8800) | **No** | future work; no dataset documentation, no model evaluation, no uncertainty |
| Cybersecurity (ISO/SAE 21434) | **No** | see [SECURITY_AUDIT.md](SECURITY_AUDIT.md) |

The SEooC draft is explicit that **"Perception Software" and "AI models" are outside the SEooC** (section 4) and
that the safety argument assumes "accurate perception of objects and road elements … by upstream perception
components". So even the intended scope excludes AutoSpeed, AutoSteer and AutoDrive: the parts that decide what is
in front of the vehicle.

## Behaviour under degraded inputs (from code and measurements)

| # | Condition | What Vision Pilot does | Where |
|---|---|---|---|
| F1 | Both models fail (exceptions) | Errors logged at INFO, `valid = false`; longitudinal fusion then reports **valid, 150 m (clear road)** | `auto_*.cpp`, `longitudinal_fusion.cpp:65-74` |
| F2 | Camera black / covered | AutoSteer gives 13 rows with h ≥ 0.5; the replicated lateral fusion accepts a **valid path** (CTE −0.02 m) | measured, `MODEL_ANALYSIS.md` |
| F3 | Path lost after being seen | CTE/yaw filter stops updating but `valid` stays true: **stale lateral state reported as current** | `lateral_fusion.cpp:76-127` |
| F4 | Camera stops delivering frames | Loop sleeps 5 ms and waits; the last command stays wherever the downstream holds it; no timeout, no stop | `vision_pilot.cpp:130-136` |
| F5 | Speed topic stale | Last value (initially 0.0) used forever; at 0 m/s the MPC returns zero steering | `vehicle_ros2_interface.cpp`, `lateral_planning.cpp:134-137` |
| F6 | Closing on a lead vehicle | IDM uses Δv = `cipo_v` with the relative velocity's sign convention → the approach term shrinks when closing | `longitudinal_planning.cpp:20`, `vision_pilot.cpp:164` |
| F7 | Phantom CIPO | Unbounded deceleration request; CARLA bridge comment records −50 m/s² | `carla_control_publisher_node.py:13` |
| F8 | Ipopt fails or times out (15 ms) | Unchecked; returns whatever `solution.x` holds | `lateral_planning.cpp:213-226` |
| F9 | Frame rate ≠ 10 Hz | Filters still integrate with dt = 0.10 s; velocity estimates scale wrongly | `inference.cpp:207-208` |
| F10 | Visualization fails | `main()` returns 1: the control process exits | `vision_pilot.cpp:193-197` |
| F11 | WebRTC pipeline stalls | `appsrc block=true` inside the control loop can block command output | `webrtc_stream.cpp:602, 639` |
| F12 | AutoSpeed confidence | Double sigmoid makes the effective threshold ≈ 0.405 and compresses scores to [0.5, 0.73] | `auto_speed.cpp:133` |

"AEB" and "FCW" are labels on the planner's requested acceleration (`planning.cpp:118-126`), not independent safety
functions. There is no arbitration between planner and actuator interface, and no independent monitor of any kind.

## Position for ADAS-SmartRYDE

* Every Vision Pilot component is treated as **research / simulation-candidate** material, never as a safety
  function and never with control authority.
* ADAS-SmartRYDE keeps its existing chain unchanged: Nav2 → command adapter → **safety supervisor (final authority,
  latched E-stop, sensor-staleness faults, LiDAR/ultrasonic stop zone)** → simulated vehicle interface with its own
  watchdog. Physical outputs stay disabled (`HARDWARE_OUTPUT_ENABLED = False`, enforced by
  `tests/test_workspace_safety.py`).
* The defect list above is the reason the planner, the fusion and the ROS command bridge are rated
  **DO NOT INTEGRATE** ([INTEGRATION_ASSESSMENT.md](INTEGRATION_ASSESSMENT.md)). Any future observe-only use of the
  models must handle F1–F3 and F9 explicitly (see [INTEGRATION_ARCHITECTURE.md](INTEGRATION_ARCHITECTURE.md)).
* Nothing in this task touched GPIO, steering, accelerator or brake actuators, or vehicle motion.
