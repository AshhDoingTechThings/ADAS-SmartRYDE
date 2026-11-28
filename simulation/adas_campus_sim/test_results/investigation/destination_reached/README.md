# Investigation: `destination_reached` (full A-BLOCK → C-BLOCK placeholder route)

**Original failure** (2026-11-28 suite, archived verbatim in `../../archive/2026-11-28_final_suite/`):
goal reached, but `stayed_on_drivable_area` FAILED: the rear-axle centre went 0.40 m outside the road edge
(limit 0.3 m) on the right turn from SPUR-ROAD onto NORTH-ROAD.

## Method
Two diagnostic metrics were added to the scenario runner (from Gazebo ground truth):
`max_localization_error_m` (AMCL estimate vs truth) and cross-track error to the Nav2 plan, from both the
true pose and the estimated pose. A separate run logged EKF odometry, AMCL pose and ground truth every 0.5 s.

## Findings
1. **Odometry is good:** EKF dead-reckoning drift ~1 % of distance travelled.
2. **AMCL was overconfident:** with 240 beams, σ_hit 0.15 and z_hit 0.8, the reported σ was 0.07–0.19 m
   while the real error reached 0.85–0.95 m at that corner. The particle cloud collapsed, then lagged along
   feature-poor hedge corridors.
3. **The corner had no roadside structure:** its hedges had been cut back when the 6 m fillet was added.
4. **Hard road edges stranded the cart:** after a small excursion the planner reported "Start occupied" and
   could not replan (one run stuck 33 m from the goal until the timeout).
5. **Goal-tolerance stack-up:** Nav2 xy tolerance 0.6 m (on the *estimate*) + ~0.5 m localisation error near
   the goal ≈ 1.0 m true error, right at the scenario limit.

## Changes (each verified in simulation; none of the scenario thresholds were changed)
| Change | Evidence |
|---|---|
| Hedge continued around the SPUR-NORTH corner fillet (consistent with every other road edge) | axle excursion 0.40 → 0.20 m |
| AMCL beam model less peaky: max_beams 60, σ_hit 0.2, z_hit 0.5, z_rand 0.5 | in a logged run only 12/494 samples had error > 2σ (estimate became consistent) |
| Graded keep-out mask: 0.6 m non-lethal buffer band (cost 49) outside the road, lethal beyond | verified in the live costmap (road 0 / band 49 / beyond 100); no more "Start occupied" strandings |
| Nav2 `xy_goal_tolerance` 0.6 → 0.35 m; Smac `tolerance` 1.0 → 0.25 m | final distance 1.00–1.05 m → 0.71–0.75 m |

## Runs of the full route during the investigation (same scenario, same thresholds)
| Run | Configuration | Verdict | final dist [m] | max axle off-road [m] | max localisation error [m] |
|---|---|---|---|---|---|
| orig | 2026-11-28 suite | FAIL | 0.78 | **0.40** | n/a |
| 1 | + corner hedge | PASS | 0.92 | 0.20 | 0.86 |
| 2 | + corner hedge | FAIL | **1.04** | 0.20 | 1.08 |
| 3 | + corner hedge | FAIL | **1.09** | 0.20 | 1.12 |
| — | + AMCL retune (logged run) | stuck at junction ("Start occupied") | — | — | 0.70 |
| — | + graded keep-out (3 runs) | 1 stuck (timeout), 2 PASS (0.998, 0.952) | | | 0.75–1.0 |
| 4–6 | same | FAIL ×3 | **1.03 / 1.05 / 1.00** | 0.28 / 0.20 / 0.20 | 0.71–0.93 |
| 7 | + goal tolerances | **PASS** | 0.73 | 0.00 | 0.80 |
| 8 | + goal tolerances | **PASS** | 0.71 | 0.00 | 0.77 |
| 9 | + goal tolerances | **PASS** | 0.75 | 0.20 | 0.97 |

Reports of runs 7–9 are in this folder. The result of the final full suite is in `../../SCENARIO_SUMMARY.md`.

## Still open
* Peak AMCL error mid-route is still ~0.8–1.0 m in feature-poor stretches; the scenario passes because the
  safety-relevant ground-truth checks hold, not because localization is good. GNSS/RTK fusion or richer
  features are needed on the real campus.
* Junction body-corner overhang (up to ~0.7–0.85 m) remains a Regulated Pure Pursuit limitation.
