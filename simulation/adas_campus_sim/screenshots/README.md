# Screenshots and figures

Everything here comes from the **simulation** on the **PROVISIONAL campus — NOT an accurate VJIT map**.

| File pattern | What it is | How it was made |
|---|---|---|
| `<scenario>_topdown.png` | Top-down plot of a scenario run: keep-out (green-grey = not drivable), static obstacles (black), roads (light), ground-truth trajectory coloured by safety state, spawned obstacles (red), last Nav2 plan (blue), start (blue dot), goal (red star) | `python scripts/plot_scenario.py test_results/scenarios/<scenario>.json`, a plot of the recorded Gazebo ground truth, **not** a GUI capture |
| `gui_rviz_*.png` | RViz2 dashboard window during a run | `screencapture -l <window id>` of the RViz window only |
| `gui_gazebo_*.png` | Gazebo GUI window during a run | `screencapture -l <window id>` of the Gazebo window only |
| `sim_camera.png` | Simulated IMX477 camera frame | `python scripts/save_topic_images.py` |
| `sim_yolo.png` | Same frame after the historic campus YOLOv8n (train4) | `python scripts/save_topic_images.py`. Expect few or no detections: the model was trained on real photographs, and Gazebo primitives are a large domain gap |

**Dates.** The `gui_*.png` and `sim_*.png` captures were taken on 2026-11-28 during the standing-pedestrian scenario, *before* the migration-time fixes (graded keep-out, AMCL retune, goal tolerances). They still show the same stack and the same behaviour (the PROTECTIVE_STOP for a pedestrian). The `*_topdown.png` plots come from the final suite run in the repository. The window title bar of the RViz captures was cropped because it showed a local absolute path.
