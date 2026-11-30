# Obstacle tracking (adas_perception_bridge/obstacle_tracker)

SIMULATION ONLY. The tracker turns LiDAR geometry and camera semantics into tracked obstacles for the
behaviour planner. It never plans, decides or commands.

## Pipeline (every LiDAR scan, about 5.5 Hz)

1. **Scan to map frame.** Points use the LiDAR mount from `config/sensors.yaml`, and the
   `map → base_footprint` transform at the scan stamp (AMCL + EKF).
2. **Static filter.** Returns on the static occupancy map (`maps/provisional_map/campus_map.yaml`), dilated
   by `static_margin` = 0.45 m, are removed, together with returns beyond `roi_range` = 12 m.
3. **Clustering.** Consecutive returns closer than 0.35 m form one cluster, with a minimum of 2 points.
   Scan-adjacent clusters that lie on one straight line (gap ≤ 1.0 m, residual ≤ 0.12 m) are re-joined:
   a wall or barrier seen at grazing incidence otherwise breaks into person-sized pieces. Each cluster gets
   its centroid, enclosing radius, convex hull and observed extent.
4. **Association.** Greedy nearest neighbour, closest pairs first. The gate is 1.2 m + 0.5 s × speed
   (+1.5 m for camera-only tracks).
5. **Kalman filter.** Constant velocity, with state `[x, y, vx, vy]`, process noise 1.0 m/s² and
   measurement noise 0.08 m + 0.05 × min(extent, 3 m). Small clusters are corrected for the visible-arc bias
   (centre pushed 0.8 r back along the sensor ray), so a static person does not "move" as the cart drives
   past. When the observed outline changes (more of a car or barrier becomes visible: > 0.10 m for large
   clusters, > 0.25 m for person-sized ones), the velocity is reset instead of reading the centroid jump as
   motion. Leaving `STATIONARY` needs 1.5 × the stationary threshold (hysteresis).
6. **Track management.** A track is published after 3 hits. A LiDAR track is deleted 1.5 s after LiDAR last
   saw it; a camera-only track is kept alive by the camera. An unassociated cluster that continues an edge of
   a large tracked object (within 0.5 m of its current or previous outline and 0.2 m of the edge line) is a
   fragment of that object and joins its outline instead of becoming a new, unclassified track.
7. **Motion class:**
   - `STATIONARY` below 0.2 m/s (0.5 m/s for objects larger than 1.2 m, whose outline drifts while the cart
     passes), with continuous stationary time;
   - `ERRATIC` when the mean heading change exceeds 1.2 rad/s;
   - otherwise `MOVING_TOWARDS`, `MOVING_AWAY` or `CROSSING`, relative to the vehicle;
   - `UNKNOWN` while the track is young.
8. **Prediction.** Positions every 0.5 s up to 8 s. The occupancy radius is body radius + 2σ +
   min(rate·t, cap). Persons use a rate of ≥ 0.3 m/s capped at +0.6 m; objects use +0.3 m.
   A stationary person keeps a growing disc, because standing still is not proof that they will stay still.
9. **Confidence.** Detection confidence is the fraction of the recent scans that observed the track.
   Tracking confidence combines detection confidence, age and covariance.

## Camera association (only with a valid calibration)

Two camera sources feed the tracker:

| Source | Topic | Class names |
|---|---|---|
| YOLOv8 train4 (`CAMERA_YOLO`) | `/perception/detections` | `OBSTACLE-PERSON`, `OBSTACLE-VEHICLE`, `BARRIERS` (other classes ignored) |
| Simulated semantic camera (`CAMERA_SIM_SEMANTIC`), sim only | `/perception/semantic_detections` | Gazebo labels 1/2/3, mapped to the same names |

Each track's outline (hull) is projected into the image with the inverse of the ground homography record.
A box matches when the projected horizontal span overlaps the box (±25 px); this also works for a long
barrier that is partly out of frame. A vehicle or barrier box labels every consistent cluster (a car side
split in pieces). A person box labels its best match and other person-sized clusters, never the barrier or
car the person stands next to. If the box bottom is not
clipped by the image border, the foot row must also lie inside the band that corresponds to ±30 % range
error. Matched boxes add class evidence. Evidence decays (60 s half-life) only while the object is in the camera's view and no box confirms it; out of view (close range, beside or behind the cart) a confirmed class is kept. Contradicting camera evidence raises a conflict immediately.

`load_calibration` accepts the record only if all of the following hold:

- the file exists;
- the matrix is a finite, invertible 3×3;
- its `status` starts with an entry of `accepted_calibration_status`;
- the image size matches;
- any reported fit RMS is ≤ 0.10 m.

The simulation launch accepts `SIMULATION ONLY`, which is exact for the simulated camera only. On real
hardware a measured record is required. Otherwise `calibration_valid=false`, no camera association
happens, and the behaviour layer rejects every bypass.

## Conservative rules

- **No camera confirmation → `UNKNOWN`, `person_possible=true`.** A missing camera detection never turns
  an object into "not a person".
- **Camera person without LiDAR → camera-only track.** Its position σ is 30 % of the range; it snaps to
  LiDAR geometry once seen.
- **Disagreement → `sensor_conflict`, latched for the track's lifetime** once the track is mature (≥ 2 s,
  ≥ 6 observations). Examples: a static label on a moving person-sized object; a person label on a cluster wider than 1.2 m; two person boxes on one cluster (group);
  competing classes. A mislabelled object that stops moving is still not trusted as static.
- **Input health.** `lidar_ok`, `camera_ok`, `localization_ok` and `calibration_valid` are published with
  every array. Unhealthy inputs never remove obstacles; they make the behaviour layer stop or wait.

## Tuning and tests

Parameters are in `config/obstacle_tracker.yaml`. There are 19 unit tests in
`src/adas_perception_bridge/test/test_obstacle_tracking.py`, covering:

- clustering, hull and static filter;
- confirmation and deletion;
- stationary, crossing, towards and erratic motion;
- calibration acceptance rules;
- association with valid and invalid calibration;
- the camera-only person;
- the latched conflict;
- the group flag;
- arbitrary ego poses.

## Limitations

- A 2D LiDAR plane at 0.6 m means small or low objects may be missed.
- A person standing within 0.45 m of mapped structure is filtered until they step away. The supervisor's
  raw-scan stop zone still sees them.
- Localisation error above about 0.4 m can leave static structure unfiltered. Group and crowd rules
  therefore count only camera-confirmed persons, or person-possible objects on the road or kerb.
- A constant-velocity prediction cannot anticipate intent.
