# Camera ground-plane calibration

`ground_homography.py` computes and checks the homography *H* that maps a front-camera pixel to a point on the
road (x forward, y left, metres, `base_footprint` frame). It is the one component adopted from the Vision Pilot
audit (see [`../../../vision_pilot_audit/`](../../../vision_pilot_audit/README.md) and [`NOTICE`](NOTICE)).

**Nothing in the running stack uses it.** Obstacle avoidance still uses LiDAR geometry only, and metric distance is
never derived from camera boxes ([`docs/ARCHITECTURE.md`](../docs/ARCHITECTURE.md)). It exists so that a real
camera can be calibrated with measured, checkable accuracy before any camera-based distance is considered.

| File | Content |
|---|---|
| `ground_homography.py` | intrinsics model, analytic *H* from mount pose, least-squares fit from ≥ 4 measured points with residuals and leave-one-out error, lens undistortion, checkerboard-centre detection, rescaling, YAML records |
| `sim_camera_ground_homography.yaml` | *H* of the **simulated** camera, derived from the placeholder values in `config/sensors.yaml` (status `SIMULATION ONLY`) |
| `tests/` | 14 unit tests (numpy + OpenCV) |

```bash
cd simulation/adas_campus_sim && source scripts/env.sh
python3 -m calibration.ground_homography analytic --out calibration/sim_camera_ground_homography.yaml
python3 -m calibration.ground_homography fit --points measured_points.csv --image-size 1920 1080 --out camera_H.yaml
python3 -m pytest calibration/tests
```

The procedure for the real IMX477 camera is in [`docs/CAMERA_CALIBRATION.md`](../docs/CAMERA_CALIBRATION.md).

## What the simulated camera can see

From the analytic model (640 × 480, 68.8° horizontal / 54.3° vertical FOV, 1.60 m high, 8° down):

* the nearest visible road point is **3.72 m ahead of the rear axle = 1.67 m ahead of the front bumper**; anything
  closer to the bumper is outside the image;
* a point 5 m ahead of the bumper is at row 305 of 480.
