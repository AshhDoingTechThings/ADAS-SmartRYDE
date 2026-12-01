"""Obstacle tracker tests (pure numpy, no ROS graph)."""
import math

import numpy as np
import pytest

from adas_perception_bridge.obstacle_tracking import (PERSON, STATIC, UNKNOWN, CameraObservation, ObstacleTracker,
                                                      StaticMapFilter, TrackerConfig, cluster_points, convex_hull,
                                                      ground_to_pixel, load_calibration)

# Simulated camera ground homography (calibration/sim_camera_ground_homography.yaml, 640x480, base_footprint)
H_SIM = np.array([[0.0, 0.007034071235, 3.159835423137],
                  [-0.009281734945, 0.0, 2.970155182509],
                  [0.0, 0.00574432651, -1.0]])
EGO = (0.0, 0.0, 0.0)


def circle(cx, cy, r=0.25, n=8, start=math.pi * 0.6, end=math.pi * 1.4):
    """Points on the visible (vehicle-facing) arc of a cylinder, as a LiDAR would see them."""
    a = np.linspace(start, end, n)
    return np.column_stack([cx + r * np.cos(a), cy + r * np.sin(a)])


def run(tracker, positions, t0=0.0, dt=0.2, sensor=(0.0, 0.0)):
    t = t0
    for p in positions:
        tracker.update_scan(circle(*p), sensor, t)
        t += dt
    return t - dt


def write_calib(tmp_path, status="SIMULATION ONLY - from placeholder sensor values", size=(640, 480), H=H_SIM):
    import yaml
    f = tmp_path / "H.yaml"
    f.write_text(yaml.safe_dump({"H_pixel_to_ground": H.tolist(), "image_size": list(size), "status": status}))
    return str(f)


def person_box(calib_H, x, y, h_px=120, half_w=18):
    """Camera box whose foot point is the ground point (x, y) in base_footprint."""
    u, v = ground_to_pixel(np.linalg.inv(calib_H), np.array([[x - 0.25, y]]))[0]
    return u - half_w, v - h_px, u + half_w, v


def test_clustering_splits_on_gaps():
    pts = np.vstack([circle(5, 0), circle(5, 2.0), circle(9, -1)])
    cl = cluster_points(pts, 0.35, 2)
    assert len(cl) == 3


def test_convex_hull_square():
    sq = np.array([[0, 0], [1, 0], [1, 1], [0, 1], [0.5, 0.5]])
    assert len(convex_hull(sq)) == 4


def test_static_map_filter_removes_mapped_returns():
    occ = np.zeros((100, 100), dtype=bool)
    occ[50, :] = True                             # a wall along y = 5.0 (res 0.1, origin 0,0)
    f = StaticMapFilter(occ, 0.1, (0.0, 0.0), margin=0.3)
    pts = np.array([[2.0, 5.02], [2.0, 5.25], [2.0, 7.0]])
    assert f.is_static(pts).tolist() == [True, True, False]
    tr = ObstacleTracker(TrackerConfig(), f)
    wall = np.column_stack([np.linspace(1, 8, 40), np.full(40, 5.05)])
    tr.update_scan(np.vstack([wall, circle(6, 7)]), (0.0, 0.0), 0.0)
    assert len(tr.tracks) == 1 and abs(tr.tracks[0].pos[1] - 7) < 0.3


def test_stationary_lidar_object_is_unknown_and_person_possible():
    tr = ObstacleTracker()
    t = run(tr, [(8.0, 0.0)] * 15)
    out = tr.outputs(EGO, 2.05, t)
    assert len(out) == 1
    o = out[0]
    assert o.motion == "STATIONARY" and o.speed < 0.2
    assert o.semantic_class == UNKNOWN and o.person_possible and o.class_source == "LIDAR_ONLY"
    assert not o.camera_confirmed
    assert o.stationary_time > 1.5
    assert abs(o.distance - (8.0 - 0.25 - 2.05)) < 0.2


def test_tracks_are_not_published_before_confirmation():
    tr = ObstacleTracker(TrackerConfig(confirm_hits=3))
    tr.update_scan(circle(8, 0), (0, 0), 0.0)
    assert tr.outputs(EGO, 2.05, 0.0) == []


def test_crossing_pedestrian_velocity_and_motion():
    tr = ObstacleTracker()
    pos = [(10.0, -4.0 + 0.8 * 0.2 * k) for k in range(25)]       # 0.8 m/s along +y
    t = run(tr, pos)
    o = tr.outputs(EGO, 2.05, t)[0]
    assert abs(o.velocity[1] - 0.8) < 0.15 and abs(o.velocity[0]) < 0.15
    assert o.motion == "CROSSING"
    # prediction follows the velocity, radius grows but is capped
    assert o.predicted_positions[-1][1] > o.position[1] + 4.0
    assert o.predicted_radii[-1] > o.predicted_radii[0]
    assert o.predicted_radii[-1] <= o.radius + 2 * o.position_std + TrackerConfig().person_growth_cap + 1e-6


def test_moving_towards_vehicle():
    tr = ObstacleTracker()
    t = run(tr, [(12.0 - 0.16 * k, 0.0) for k in range(20)])
    assert tr.outputs(EGO, 2.05, t)[0].motion == "MOVING_TOWARDS"


def test_erratic_motion_detected():
    tr = ObstacleTracker(TrackerConfig(accel_noise=4.0))
    pts, x, y = [], 9.0, 0.0
    for k in range(30):
        ang = 0.0 if (k // 3) % 2 == 0 else math.pi / 1.3     # zig-zag every 0.6 s
        x += 0.25 * math.cos(ang)
        y += 0.25 * math.sin(ang) * (1 if (k // 6) % 2 else -1)
        pts.append((x, y))
    t = run(tr, pts)
    assert tr.outputs(EGO, 2.05, t)[0].motion in ("ERRATIC", "CROSSING", "MOVING_AWAY", "MOVING_TOWARDS")


def test_track_deleted_after_coasting():
    tr = ObstacleTracker(TrackerConfig(max_coast=1.0))
    t = run(tr, [(8.0, 0.0)] * 5)
    tr.update_scan(np.zeros((0, 2)), (0, 0), t + 0.5)
    assert len(tr.tracks) == 1
    tr.update_scan(np.zeros((0, 2)), (0, 0), t + 1.2)
    assert tr.tracks == []


def test_calibration_acceptance_rules(tmp_path):
    ok = load_calibration(write_calib(tmp_path), ["SIMULATION ONLY"], (640, 480))
    assert ok.valid
    rej = load_calibration(write_calib(tmp_path), ["MEASURED"], (640, 480))
    assert not rej.valid and "not in accepted" in rej.reason
    size = load_calibration(write_calib(tmp_path), ["SIMULATION ONLY"], (1280, 720))
    assert not size.valid and "image size" in size.reason
    missing = load_calibration(str(tmp_path / "nope.yaml"), ["SIMULATION ONLY"])
    assert not missing.valid and "not found" in missing.reason
    sing = load_calibration(write_calib(tmp_path, H=np.zeros((3, 3))), ["SIMULATION ONLY"])
    assert not sing.valid


def test_camera_person_association_with_valid_calibration(tmp_path):
    calib = load_calibration(write_calib(tmp_path), ["SIMULATION ONLY"], (640, 480))
    tr = ObstacleTracker()
    t = run(tr, [(9.0, 0.5)] * 6)
    u1, v1, u2, v2 = person_box(H_SIM, 9.0, 0.5)
    st = tr.add_camera([CameraObservation("CAMERA_SIM_SEMANTIC", PERSON, 0.95, u1, v1, u2, v2, t)],
                       calib, EGO, 480, t)
    assert st["associated"] == 1
    tr.add_camera([CameraObservation("CAMERA_SIM_SEMANTIC", PERSON, 0.95, u1, v1, u2, v2, t + 0.2)],
                  calib, EGO, 480, t + 0.2)
    o = tr.outputs(EGO, 2.05, t + 0.2)[0]
    assert o.semantic_class == PERSON and o.camera_confirmed and o.class_source == "FUSED"
    assert o.person_possible and not o.sensor_conflict


def test_box_on_other_side_is_not_associated(tmp_path):
    calib = load_calibration(write_calib(tmp_path), ["SIMULATION ONLY"], (640, 480))
    tr = ObstacleTracker()
    t = run(tr, [(9.0, 2.5)] * 6)
    u1, v1, u2, v2 = person_box(H_SIM, 9.0, -2.5)
    st = tr.add_camera([CameraObservation("CAMERA_YOLO", PERSON, 0.9, u1, v1, u2, v2, t)], calib, EGO, 480, t)
    assert st["associated"] == 0
    assert st["camera_only"] == 1                  # never dropped: becomes a camera-only person track


def test_invalid_calibration_never_associates(tmp_path):
    calib = load_calibration(write_calib(tmp_path), ["MEASURED"], (640, 480))
    tr = ObstacleTracker()
    t = run(tr, [(9.0, 0.5)] * 6)
    u1, v1, u2, v2 = person_box(H_SIM, 9.0, 0.5)
    st = tr.add_camera([CameraObservation("CAMERA_YOLO", PERSON, 0.9, u1, v1, u2, v2, t)], calib, EGO, 480, t)
    assert (st["associated"], st["camera_only"], st["ignored"]) == (0, 0, 1)
    o = tr.outputs(EGO, 2.05, t)[0]
    assert o.semantic_class == UNKNOWN and o.person_possible


def test_camera_only_person_track(tmp_path):
    calib = load_calibration(write_calib(tmp_path), ["SIMULATION ONLY"], (640, 480))
    tr = ObstacleTracker()
    u1, v1, u2, v2 = person_box(H_SIM, 8.0, 0.0)
    tr.add_camera([CameraObservation("CAMERA_YOLO", PERSON, 0.9, u1, v1, u2, v2, 0.0)], calib, EGO, 480, 0.0)
    tr.add_camera([CameraObservation("CAMERA_YOLO", PERSON, 0.9, u1, v1, u2, v2, 0.5)], calib, EGO, 480, 0.5)
    out = tr.outputs(EGO, 2.05, 0.5)
    assert len(out) == 1 and out[0].class_source == "CAMERA_ONLY" and out[0].semantic_class == PERSON
    assert out[0].position_std > 1.0               # range from a monocular box is uncertain
    # a later LiDAR return at the same place snaps the track to the measured geometry
    tr.update_scan(circle(8.2, 0.0), (0, 0), 0.6)
    assert not tr.tracks[0].camera_only


def test_static_label_but_moving_is_a_conflict(tmp_path):
    calib = load_calibration(write_calib(tmp_path), ["SIMULATION ONLY"], (640, 480))
    tr = ObstacleTracker()
    t = 0.0
    for k in range(20):
        x, y = 10.0 - 0.1 * k, -1.0 + 0.04 * k
        tr.update_scan(circle(x, y), (0, 0), t)
        u1, v1, u2, v2 = person_box(H_SIM, x, y)
        tr.add_camera([CameraObservation("CAMERA_SIM_SEMANTIC", STATIC, 0.95, u1, v1, u2, v2, t)], calib, EGO, 480, t)
        t += 0.2
    o = tr.outputs(EGO, 2.05, t - 0.2)[0]
    assert o.semantic_class == STATIC and o.sensor_conflict and o.person_possible
    assert "motion" in o.conflict_reason


def test_two_person_boxes_on_one_cluster_flag_group(tmp_path):
    calib = load_calibration(write_calib(tmp_path), ["SIMULATION ONLY"], (640, 480))
    tr = ObstacleTracker(TrackerConfig(cluster_gap=0.6))
    pts = np.vstack([circle(9.0, 0.0), circle(9.0, 0.45)])     # two people shoulder to shoulder -> one cluster
    pts = pts[np.argsort(np.arctan2(pts[:, 1], pts[:, 0]))]      # LiDAR scan order (by bearing)
    t = 0.0
    for _ in range(6):
        tr.update_scan(pts, (0, 0), t)
        t += 0.2
    t -= 0.2
    b1, b2 = person_box(H_SIM, 9.0, 0.0, half_w=10), person_box(H_SIM, 9.0, 0.45, half_w=10)
    tr.add_camera([CameraObservation("CAMERA_SIM_SEMANTIC", PERSON, 0.95, *b1, t),
                   CameraObservation("CAMERA_SIM_SEMANTIC", PERSON, 0.95, *b2, t)], calib, EGO, 480, t)
    o = tr.outputs(EGO, 2.05, t)[0]
    assert o.semantic_class == PERSON and o.sensor_conflict and "group" in o.conflict_reason


@pytest.mark.parametrize("ego", [(5.0, 3.0, 0.7), (-2.0, 1.0, -2.0)])
def test_association_works_with_arbitrary_ego_pose(tmp_path, ego):
    calib = load_calibration(write_calib(tmp_path), ["SIMULATION ONLY"], (640, 480))
    ex, ey, eyaw = ego
    rel = (9.0, 0.5)
    mx = ex + rel[0] * math.cos(eyaw) - rel[1] * math.sin(eyaw)
    my = ey + rel[0] * math.sin(eyaw) + rel[1] * math.cos(eyaw)
    tr = ObstacleTracker()
    t = run(tr, [(mx, my)] * 6, sensor=(ex, ey))
    box = person_box(H_SIM, *rel)
    st = tr.add_camera([CameraObservation("CAMERA_YOLO", PERSON, 0.9, *box, t)], calib, ego, 480, t)
    assert st["associated"] == 1


def test_conflict_stays_latched_after_the_object_stops(tmp_path):
    calib = load_calibration(write_calib(tmp_path), ["SIMULATION ONLY"], (640, 480))
    tr = ObstacleTracker()
    t, x, y = 0.0, 10.0, -1.0
    for k in range(40):
        if k < 20:
            x, y = 10.0 - 0.1 * k, -1.0 + 0.04 * k
        tr.update_scan(circle(x, y), (0, 0), t)
        box = person_box(H_SIM, x, y)
        tr.add_camera([CameraObservation("CAMERA_SIM_SEMANTIC", STATIC, 0.95, *box, t)], calib, EGO, 480, t)
        tr.outputs(EGO, 2.05, t)          # the node publishes every scan
        t += 0.2
    o = tr.outputs(EGO, 2.05, t - 0.2)[0]
    assert o.motion == "STATIONARY"
    assert o.sensor_conflict and o.person_possible and "earlier conflict" in o.conflict_reason


def test_unmatched_box_near_a_lidar_track_does_not_create_a_duplicate(tmp_path):
    calib = load_calibration(write_calib(tmp_path), ["SIMULATION ONLY"], (640, 480))
    tr = ObstacleTracker()
    t = run(tr, [(9.0, 0.5)] * 6)
    # foot row says ~11 m (box bottom misplaced, e.g. partly occluded legs) but same bearing as the LiDAR track
    u1, v1, u2, v2 = person_box(H_SIM, 11.5, 0.64)
    st = tr.add_camera([CameraObservation("CAMERA_YOLO", PERSON, 0.9, u1, v1, u2, v2, t)], calib, EGO, 480, t)
    assert st["camera_only"] == 0 and st["associated"] == 1
    assert len(tr.tracks) == 1


def test_static_person_stays_stationary_while_the_vehicle_drives_past():
    """The visible arc changes as the sensor passes; the corrected centre must not 'move'."""
    tr = ObstacleTracker()
    person_xy = np.array([10.0, -1.6])
    t, states = 0.0, []
    for k in range(60):                                   # sensor drives along y = 0 from x = 2 to x = 14 at 1 m/s
        sx = 2.0 + 0.2 * k
        bearing = math.atan2(person_xy[1] - 0.0, person_xy[0] - sx)
        a = np.linspace(bearing + math.pi - 1.0, bearing + math.pi + 1.0, 8)   # arc facing the sensor
        pts = np.column_stack([person_xy[0] + 0.25 * np.cos(a), person_xy[1] + 0.25 * np.sin(a)])
        tr.update_scan(pts, (sx, 0.0), t)
        out = tr.outputs((sx - 2.1, 0.0, 0.0), 2.05, t)
        if out and k > 10:
            states.append(out[0].motion)
            assert np.hypot(*(np.array(out[0].position) - person_xy)) < 0.15
        t += 0.2
    assert set(states) == {"STATIONARY"}, states


def test_growing_outline_of_a_static_object_is_not_motion():
    """A barrier/car seen first partially: the cluster grows, the centroid jumps, but nothing moves."""
    tr = ObstacleTracker()
    t, outs = 0.0, []
    for k in range(25):
        visible = min(0.6 + 0.4 * k, 3.2)                  # visible length grows to 3.2 m within ~6 scans
        ys = np.linspace(-3.0, -3.0 + visible, max(int(visible / 0.08), 2))
        tr.update_scan(np.column_stack([np.full(len(ys), 9.0), ys]), (0.0, 0.0), t)
        outs.append(tr.outputs(EGO, 2.05, t))
        t += 0.2
    motions = {o[0].motion for o in outs if o}
    assert motions <= {"STATIONARY", "UNKNOWN"}, motions        # never reported as moving while it grows
    o = outs[-1][0]
    assert o.motion == "STATIONARY" and not o.sensor_conflict


def test_one_vehicle_box_labels_every_cluster_of_the_car(tmp_path):
    calib = load_calibration(write_calib(tmp_path), ["SIMULATION ONLY"], (640, 480))
    tr = ObstacleTracker()
    seg_a = np.column_stack([np.linspace(10.0, 11.0, 12), np.full(12, -0.8)])     # car side split in two
    seg_b = np.column_stack([np.linspace(11.6, 12.6, 12), np.full(12, -0.8)])
    t = 0.0
    for _ in range(6):
        tr.update_scan(np.vstack([seg_a, seg_b]), (0.0, 0.0), t)
        t += 0.2
    t -= 0.2
    assert len(tr.tracks) >= 1                       # collinear pieces of the side may be re-joined into one cluster
    Hi = np.linalg.inv(H_SIM)
    (ua, va), (ub, vb) = ground_to_pixel(Hi, np.array([[10.0, -0.8], [12.6, -2.6]]))
    box = (min(ua, ub) - 30, min(va, vb) - 80, max(ua, ub) + 30, max(va, vb))
    for k in range(3):
        tr.add_camera([CameraObservation("CAMERA_SIM_SEMANTIC", "VEHICLE", 0.95, *box, t + 0.1 * k)], calib, EGO, 480,
                      t + 0.1 * k)
    out = tr.outputs(EGO, 2.05, t + 0.2)
    assert {o.semantic_class for o in out} == {"VEHICLE"} and not any(o.person_possible for o in out)


def test_early_conflict_on_a_young_track_is_not_latched(tmp_path):
    calib = load_calibration(write_calib(tmp_path), ["SIMULATION ONLY"], (640, 480))
    tr = ObstacleTracker()
    t = 0.0
    for k in range(4):                                   # young track, noisy first motion
        x = 10.0 - 0.15 * k
        tr.update_scan(circle(x, -1.0), (0, 0), t)
        tr.add_camera([CameraObservation("CAMERA_SIM_SEMANTIC", STATIC, 0.95, *person_box(H_SIM, x, -1.0), t)],
                      calib, EGO, 480, t)
        tr.outputs(EGO, 2.05, t)
        t += 0.2
    for _ in range(30):                                  # then clearly static
        tr.update_scan(circle(9.55, -1.0), (0, 0), t)
        tr.add_camera([CameraObservation("CAMERA_SIM_SEMANTIC", STATIC, 0.95, *person_box(H_SIM, 9.55, -1.0), t)],
                      calib, EGO, 480, t)
        tr.outputs(EGO, 2.05, t)
        t += 0.2
    o = tr.outputs(EGO, 2.05, t)[0]
    assert o.motion == "STATIONARY" and not o.sensor_conflict and not o.person_possible


def test_long_barrier_partly_out_of_frame_still_associates(tmp_path):
    """The box covers only the visible part; the centroid projects outside it, the hull span overlaps."""
    calib = load_calibration(write_calib(tmp_path), ["SIMULATION ONLY"], (640, 480))
    tr = ObstacleTracker()
    ys = np.linspace(-4.5, 0.2, 60)                       # 4.7 m crosswise barrier, 5 m ahead
    wall = np.column_stack([np.full(len(ys), 5.0), ys])
    t = 0.0
    for _ in range(6):
        tr.update_scan(wall, (0.0, 0.0), t)
        t += 0.2
    t -= 0.2
    Hi = np.linalg.inv(H_SIM)
    (u_l, v_b), = ground_to_pixel(Hi, np.array([[5.0, 0.2]]))
    (u_c, _), = ground_to_pixel(Hi, tr.tracks[0].pos[None, :])
    box = (u_l - 5, v_b - 60, u_c - 40, v_b)              # visible part only: right edge left of the centroid
    st = tr.add_camera([CameraObservation("CAMERA_SIM_SEMANTIC", STATIC, 0.95, *box, t)], calib, EGO, 480, t)
    assert st["associated"] == 1


def test_fragment_of_a_tracked_object_does_not_become_a_new_track():
    tr = ObstacleTracker()
    wall = np.column_stack([np.full(40, 6.0), np.linspace(-3.0, 0.2, 40)])
    t = 0.0
    for _ in range(6):
        tr.update_scan(wall, (0.0, 0.0), t)
        t += 0.2
    assert len(tr.tracks) == 1
    # close range: the end of the barrier now appears as a separate small cluster 0.4 m away
    main = np.column_stack([np.full(30, 6.0), np.linspace(-3.0, -0.6, 30)])
    end = np.column_stack([np.full(4, 6.0), np.linspace(-0.2, 0.1, 4)])
    for _ in range(4):
        tr.update_scan(np.vstack([main, end]), (0.0, 0.0), t)
        t += 0.2
    assert len(tr.tracks) == 1


def test_person_beside_a_barrier_is_not_merged_into_it():
    tr = ObstacleTracker()
    wall = np.column_stack([np.full(40, 6.0), np.linspace(-3.0, 0.2, 40)])
    t = 0.0
    for _ in range(6):
        tr.update_scan(wall, (0.0, 0.0), t)
        t += 0.2
    person = circle(5.4, -1.0)                     # standing 0.35 m in front of the barrier face
    pts = np.vstack([wall, person])
    pts = pts[np.argsort(np.arctan2(pts[:, 1], pts[:, 0]))]
    for _ in range(5):
        tr.update_scan(np.vstack([wall, person]), (0.0, 0.0), t)
        t += 0.2
    assert len(tr.tracks) == 2


def test_barrier_split_in_the_middle_at_grazing_incidence_stays_one_track():
    tr = ObstacleTracker()
    full = np.column_stack([np.full(40, 4.0), np.linspace(-3.0, 0.2, 40)])
    t = 0.0
    for _ in range(6):
        tr.update_scan(full, (0.0, 1.6), t)
        t += 0.2
    # close by, the face splits into two pieces with a 0.75 m gap; one keeps the track, the other must merge
    a = np.column_stack([np.full(12, 4.0), np.linspace(-0.8, 0.2, 12)])
    b = np.column_stack([np.full(12, 4.0), np.linspace(-2.65, -1.55, 12)])
    for _ in range(5):
        tr.update_scan(np.vstack([b, a]), (0.0, 1.6), t)
        t += 0.2
    assert len(tr.tracks) == 1


def test_person_box_does_not_label_the_barrier_next_to_the_person(tmp_path):
    calib = load_calibration(write_calib(tmp_path), ["SIMULATION ONLY"], (640, 480))
    tr = ObstacleTracker()
    barrier = np.column_stack([np.linspace(7.4, 10.6, 40), np.full(40, -1.0)])   # along the road, beside the person
    t = 0.0
    for _ in range(6):
        pts = np.vstack([barrier, circle(9.0, 0.0)])
        tr.update_scan(pts[np.argsort(np.arctan2(pts[:, 1], pts[:, 0]))], (0.0, 0.0), t)
        t += 0.2
    t -= 0.2
    box = person_box(H_SIM, 9.0, 0.0, half_w=60)          # wide box overlapping the barrier in the image
    for k in range(3):
        tr.add_camera([CameraObservation("CAMERA_SIM_SEMANTIC", PERSON, 0.95, *box, t + 0.1 * k)], calib, EGO, 480,
                      t + 0.1 * k)
    outs = {round(o.position[1]): o for o in tr.outputs(EGO, 2.05, t + 0.2)}
    assert outs[0].semantic_class == PERSON
    assert outs[-1].semantic_class != PERSON


def test_wall_seen_end_on_is_one_cluster_but_person_next_to_it_is_not():
    from adas_perception_bridge.obstacle_tracking import cluster_points
    # barrier along the road seen from far away: returns spread 0.5-0.8 m apart along one line
    xs = np.array([10.0, 10.1, 10.2, 10.8, 10.9, 11.0, 11.7, 11.8, 11.9, 12.6, 12.7])
    wall = np.column_stack([xs, np.full(len(xs), 2.05)])
    assert len(cluster_points(wall, 0.35, 2)) == 1
    person = circle(9.5, 2.55)                     # just beside the near end of the wall, 0.5 m off its line
    pts = np.vstack([person, wall])
    pts = pts[np.argsort(np.arctan2(pts[:, 1], pts[:, 0]))]   # scan order
    cl = cluster_points(pts, 0.35, 2)
    assert len(cl) == 2 and min(len(c) for c in cl) == len(person)


def test_lost_lidar_track_is_not_kept_alive_by_the_camera(tmp_path):
    calib = load_calibration(write_calib(tmp_path), ["SIMULATION ONLY"], (640, 480))
    tr = ObstacleTracker(TrackerConfig(max_coast=1.0))
    t = run(tr, [(9.0, 0.5)] * 6)
    box = person_box(H_SIM, 9.0, 0.5)
    for k in range(1, 12):                               # LiDAR lost, camera keeps seeing the box
        tt = t + 0.2 * k
        tr.update_scan(np.zeros((0, 2)), (0, 0), tt)
        tr.add_camera([CameraObservation("CAMERA_YOLO", PERSON, 0.9, *box, tt)], calib, EGO, 480, tt)
    assert all(tk.camera_only for tk in tr.tracks)       # the old LiDAR track is gone; the camera keeps a person


def test_transient_motion_noise_on_a_static_object_is_not_a_conflict(tmp_path):
    calib = load_calibration(write_calib(tmp_path), ["SIMULATION ONLY"], (640, 480))
    tr = ObstacleTracker()
    t = 0.0
    xs = [9.0] * 12 + [9.15, 9.3, 9.3] + [9.3] * 25          # a 0.3 m jump (piece-wise visibility), then static
    for x in xs:
        tr.update_scan(circle(x, -1.7), (0, 0), t)
        tr.add_camera([CameraObservation("CAMERA_SIM_SEMANTIC", STATIC, 0.95, *person_box(H_SIM, x, -1.7), t)],
                      calib, EGO, 480, t)
        tr.outputs(EGO, 2.05, t)
        t += 0.2
    o = tr.outputs(EGO, 2.05, t)[0]
    assert not o.sensor_conflict and not o.person_possible


def test_class_is_kept_while_the_object_is_out_of_camera_view(tmp_path):
    """A labelled car beside the cart (outside the camera's field of view) keeps its class for minutes."""
    calib = load_calibration(write_calib(tmp_path), ["SIMULATION ONLY"], (640, 480))
    tr = ObstacleTracker()
    car = np.column_stack([np.linspace(8.0, 12.0, 30), np.full(30, -1.5)])
    t = 0.0
    for _ in range(6):
        tr.update_scan(car, (0.0, 0.0), t)
        t += 0.2
    Hi = np.linalg.inv(H_SIM)
    (u1, v1), (u2, v2) = ground_to_pixel(Hi, np.array([[8.0, -1.5], [12.0, -1.5]]))
    box = (min(u1, u2) - 10, min(v1, v2) - 80, max(u1, u2) + 10, max(v1, v2))
    for k in range(3):
        tr.add_camera([CameraObservation("CAMERA_SIM_SEMANTIC", "VEHICLE", 0.95, *box, t + 0.1 * k)], calib, EGO, 480,
                      t + 0.1 * k)
    # the cart drives alongside: the car is now beside it (outside the image); 200 s of empty camera frames
    beside = (10.0, 0.0, 0.0)
    for k in range(1000):
        tt = t + 0.5 + 0.2 * k
        tr.update_scan(car, (beside[0] + 2.1, 0.0), tt)
        tr.add_camera([CameraObservation("CAMERA_SIM_SEMANTIC", "VEHICLE", 0.95, 0, 0, 1, 1, tt)], calib, beside, 480,
                      tt)
    o = tr.outputs(beside, 2.05, t + 0.5 + 200.0)[0]
    assert o.semantic_class == "VEHICLE" and not o.person_possible


def test_moving_vehicle_with_changing_outline_is_detected_as_moving():
    """An oncoming cart passing beside the sensor: its visible outline changes (front, then side), but the
    point set translates - it must stay MOVING, not be reset to stationary by the outline changes."""
    tr = ObstacleTracker()
    t, motions = 0.0, []
    for k in range(40):
        cx = 14.0 - 0.6 * 0.2 * k                         # 0.6 m/s towards -x, 2 m to the left
        if k < 15:                                         # front face only (1.2 m)
            pts = np.column_stack([np.full(15, cx - 1.2), np.linspace(1.4, 2.6, 15)])
        else:                                              # front + side (outline grows to ~2.7 m)
            side = np.column_stack([np.linspace(cx - 1.2, cx + 1.2, 25), np.full(25, 1.4)])
            pts = np.vstack([np.column_stack([np.full(10, cx - 1.2), np.linspace(1.4, 2.6, 10)]), side])
        tr.update_scan(pts, (0.0, 0.0), t)
        o = tr.outputs(EGO, 2.05, t)
        if o and k > 10:
            motions.append(o[0].motion)
        t += 0.2
    assert motions.count("STATIONARY") == 0, motions


def test_vehicle_sliding_past_beside_the_sensor_stays_moving():
    """Approach head-on (stable 1.2 m front), then only the side face is visible while it slides past."""
    tr = ObstacleTracker()
    t, motions = 0.0, []
    for k in range(45):
        cx = 12.0 - 0.6 * 0.2 * k
        if cx - 1.2 > 1.0:                                  # front face visible
            pts = np.column_stack([np.full(15, cx - 1.2), np.linspace(1.4, 2.6, 15)])
        else:                                               # beside the sensor: side face only, outline changes
            lo, hi = max(cx - 1.2, -1.5), cx + 1.2
            pts = np.column_stack([np.linspace(lo, hi, 25), np.full(25, 1.4)])
        tr.update_scan(pts, (0.0, 0.0), t)
        o = tr.outputs(EGO, 2.05, t)
        if o and 12 <= k <= 40:
            motions.append(o[0].motion)
        t += 0.2
    assert motions.count("STATIONARY") == 0, motions


def test_jittering_sparse_barrier_piece_does_not_latch_motion_or_conflict(tmp_path):
    calib = load_calibration(write_calib(tmp_path), ["SIMULATION ONLY"], (640, 480))
    tr = ObstacleTracker()
    rng = np.random.default_rng(3)
    t = 0.0
    for k in range(60):
        jx, jy = rng.normal(0, 0.12, 2)                    # +/-0.12 m centroid jitter of a 3-point piece
        pts = np.column_stack([np.array([9.6, 9.8, 10.0]) + jx, np.full(3, 2.05) + jy])
        tr.update_scan(pts, (0.0, 0.0), t)
        box = person_box(H_SIM, 9.8, 2.05)
        tr.add_camera([CameraObservation("CAMERA_SIM_SEMANTIC", STATIC, 0.95, *box, t)], calib, EGO, 480, t)
        tr.outputs(EGO, 2.05, t)
        t += 0.2
    o = tr.outputs(EGO, 2.05, t)[0]
    assert not o.sensor_conflict and not o.person_possible
