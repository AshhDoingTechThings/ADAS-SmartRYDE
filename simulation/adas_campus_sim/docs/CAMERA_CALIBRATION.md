# Front camera calibration (IMX477): procedure

Purpose: obtain the camera's **intrinsics, lens distortion and ground-plane homography** from measurements on the
real cart, with a stated accuracy, before any camera-based distance or path estimate is considered. This is a
measurement procedure only: no vehicle motion, no actuators, no autonomy.

Tools: [`calibration/ground_homography.py`](../calibration/README.md) (adapted from Vision Pilot's calibration
script, see [`calibration/NOTICE`](../calibration/NOTICE)) and OpenCV's standard intrinsic calibration.

**Never use** Vision Pilot's sample `H.yaml` (OpenLane, 1920×1080, a different camera) or the simulated-camera record
`calibration/sim_camera_ground_homography.yaml` for real hardware.

## 0. Decide the camera configuration first

| Item | Record | Note |
|---|---|---|
| Lens | make, model, focal length | not yet chosen. A 50–55° horizontal FOV on the full IMX477 width (6.29 mm) needs about 6.0–6.7 mm focal length (pinhole estimate); the simulated placeholder (68.8°) corresponds to about 4.6 mm. Pick by the cart's needs (near-field coverage vs range), then **measure** the FOV |
| Sensor mode | output resolution, binning, crop | confirm the mode keeps the full sensor width (e.g. 2028×1520 binned); a cropped mode narrows the FOV |
| Mount | x, y, z from `base_footprint`; pitch, roll, yaw | update `config/sensors.yaml` with measured values; rigid bracket, no vibration play |
| Focus | fixed, locked | any focus change invalidates the calibration |

## 1. Intrinsics and distortion (workbench)

1. Print a checkerboard (e.g. 9×6 inner corners, 25 mm squares) on rigid board; measure the square size with calipers.
2. Capture 25–40 sharp images covering the whole image, all corners and edges, tilted ±30°, at 0.5–2 m.
3. Run `cv2.calibrateCamera` (or `ros2 run camera_calibration cameracalibrator`). Keep the camera matrix and the
   distortion coefficients.
4. **Acceptance:** RMS reprojection error < 0.5 px; check that straight lines are straight after `cv2.undistort`.

## 2. Ground-plane homography (on the cart, parked, power to the drive system OFF)

1. Park on flat, level paving; record the location. Chock the wheels; keep the drive system powered down.
2. Mark `base_footprint` on the ground: the point directly below the rear-axle centre.
3. Lay **at least 6** targets (printed 4×4 checkerboards, see Vision Pilot's `Calibration/checkerboard-bw-4x4.png`, or
   painted crosses) across the visible road area: near and far, left and right. The simulated camera sees nothing
   closer than 1.67 m ahead of the bumper, so the real near field must be checked before placing targets.
4. Measure each target centre (x forward, y left) from `base_footprint` with a tape and a set-square or a total
   station; record the measurement uncertainty.
5. Capture one undistorted image (or pass the intrinsics so points are undistorted in the fit).
6. Write `points.csv` with columns `u,v,x,y` (pixel, metres) and run:

   ```bash
   cd simulation/adas_campus_sim && source scripts/env.sh
   python3 -m calibration.ground_homography fit --points points.csv --image-size <W> <H> --out camera_ground_H.yaml
   ```

7. **Acceptance:** RMS residual ≤ 0.05 m and leave-one-out RMS ≤ 0.10 m over the measured range. A large
   leave-one-out error with a small RMS means one target is mis-measured: re-measure it rather than dropping it.
8. **Verification:** place 3 additional targets that were not used in the fit, at 2, 5 and 10 m; compare predicted
   and measured positions. Report the errors per distance.

## 3. Record and limits

* Store `camera_ground_H.yaml` with the lens, mode, mount, date and residuals; it is valid only for that exact
  configuration. Re-calibrate after any bracket, lens, focus or tyre-pressure change.
* A homography assumes a **flat road**. Campus slopes, kerbs and speed breakers break it; the error grows with
  distance and with camera pitch changes under braking.
* Box bottoms of pedestrians and vehicles only touch the road when fully visible; occluded or cut-off boxes give wrong
  distances. Camera-derived distance must therefore never replace LiDAR/ultrasonic distance in the safety supervisor.
