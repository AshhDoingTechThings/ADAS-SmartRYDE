"""Unit tests for calibration.ground_homography (numpy + OpenCV only; no ROS, no hardware)."""

from __future__ import annotations

import math
from pathlib import Path

import cv2
import numpy as np
import pytest

from calibration import ground_homography as gh

WS = Path(__file__).resolve().parents[2]
SIM = gh.CameraIntrinsics.from_hfov(640, 480, 1.20)
MOUNT = (1.45, 0.0, 1.60)  # base_footprint frame: x from rear axle, z above the road
PITCH = 0.14


def project(intr, mount, pitch, ground_xy):
    """Independent pinhole projection of ground points (no homography) for cross-checking."""
    out = []
    for x, y in ground_xy:
        dx, dy, dz = x - mount[0], y - mount[1], -mount[2]
        zc = dx * math.cos(pitch) - dz * math.sin(pitch)  # along the optical axis
        yc = -dx * math.sin(pitch) - dz * math.cos(pitch)  # down
        xc = -dy  # right
        out.append((intr.fx * xc / zc + intr.cx, intr.fy * yc / zc + intr.cy))
    return np.array(out)


def test_analytic_matches_independent_projection():
    H = gh.analytic_ground_homography(SIM, MOUNT, PITCH)
    ground = np.array([[3.0, 0.0], [5.0, 1.5], [8.0, -2.0], [15.0, 0.5]])
    np.testing.assert_allclose(gh.ground_to_pixel(H, ground), project(SIM, MOUNT, PITCH, ground), atol=1e-6)
    np.testing.assert_allclose(gh.pixel_to_ground(H, gh.ground_to_pixel(H, ground)), ground, atol=1e-9)


def test_cross_check_with_vision_pilot_audit_harness():
    # vp_model_eval.py: a ground point 5 m ahead of the front bumper lands at pixel (320, 305.1).
    # The bumper is 2.05 m ahead of the rear axle (body_length 2.40 - rear_overhang 0.35).
    H = gh.analytic_ground_homography(SIM, MOUNT, PITCH)
    u, v = gh.ground_to_pixel(H, [[2.05 + 5.0, 0.0]])[0]
    assert u == pytest.approx(320.0, abs=0.05)
    assert v == pytest.approx(305.1, abs=0.1)


def test_pixel_above_horizon_is_rejected():
    H = gh.analytic_ground_homography(SIM, MOUNT, PITCH)
    with pytest.raises(ValueError, match="horizon"):
        gh.pixel_to_ground(H, [[320.0, 10.0]])


def test_fit_recovers_exact_homography_with_statistics():
    H = gh.analytic_ground_homography(SIM, MOUNT, PITCH)
    ground = np.array([[3, -1.5], [3, 1.5], [5, -1.5], [5, 1.5], [8, 0.0], [12, -2.0], [12, 2.0]], float)
    fit = gh.fit_ground_homography(gh.ground_to_pixel(H, ground), ground)
    assert fit.n_points == 7
    assert fit.rms_m < 1e-6 and fit.loo_rms_m is not None and fit.loo_rms_m < 1e-5
    np.testing.assert_allclose(fit.H, H, rtol=1e-5, atol=1e-8)


def test_exact_four_point_fit_hides_errors_but_redundancy_reveals_them():
    H = gh.analytic_ground_homography(SIM, MOUNT, PITCH)
    ground = np.array([[3, -1.5], [3, 1.5], [6, -1.5], [6, 1.5], [9, 0.0], [12, 1.0]], float)
    px = gh.ground_to_pixel(H, ground)
    bad = ground.copy()
    bad[1] += [0.40, 0.0]  # one tape measurement 40 cm off
    four = gh.fit_ground_homography(px[:4], bad[:4])
    assert four.rms_m < 1e-6 and four.loo_rms_m is None  # 4 points: the error is invisible
    six = gh.fit_ground_homography(px, bad)
    assert six.max_m > 0.05 and six.loo_rms_m > 0.1  # 6 points: it shows up


@pytest.mark.parametrize(
    "ground",
    [
        [[3, 0], [4, 0], [5, 0], [6, 0]],  # collinear
        [[3, 0], [3.01, 0.0], [3.0, 0.01], [3.01, 0.01]],  # coincident
    ],
)
def test_degenerate_layouts_rejected(ground):
    H = gh.analytic_ground_homography(SIM, MOUNT, PITCH)
    g = np.array(ground, float)
    with pytest.raises(ValueError, match="degenerate"):
        gh.fit_ground_homography(gh.ground_to_pixel(H, g), g)


def test_too_few_points_rejected():
    with pytest.raises(ValueError, match="at least 4"):
        gh.fit_ground_homography(np.zeros((3, 2)), np.array([[3, 0], [5, 1], [6, -1]], float))


def test_undistortion_improves_fit_on_distorted_lens():
    dist = (-0.30, 0.10, 0.0, 0.0, 0.0)  # strong barrel distortion, wide lens
    intr = gh.CameraIntrinsics(SIM.width, SIM.height, SIM.fx, SIM.fy, SIM.cx, SIM.cy, dist)
    H = gh.analytic_ground_homography(SIM, MOUNT, PITCH)
    ground = np.array([[3, -2], [3, 2], [5, -2.5], [5, 2.5], [8, -3], [8, 3], [12, 0]], float)
    ideal = gh.ground_to_pixel(H, ground)
    norm = (ideal - [SIM.cx, SIM.cy]) / [SIM.fx, SIM.fy]
    pts3 = np.column_stack([norm, np.ones(len(norm))])
    distorted, _ = cv2.projectPoints(pts3, np.zeros(3), np.zeros(3), SIM.matrix, np.array(dist))
    distorted = distorted.reshape(-1, 2)
    naive = gh.fit_ground_homography(distorted, ground)
    corrected = gh.fit_ground_homography(distorted, ground, intr)
    assert corrected.rms_m < 1e-3 < naive.rms_m


def test_scale_homography_and_aspect_guard():
    H = gh.analytic_ground_homography(SIM, MOUNT, PITCH)
    H2 = gh.scale_homography(H, (640, 480), (1280, 960))
    p = gh.ground_to_pixel(H, [[6.0, 1.0]])
    np.testing.assert_allclose(gh.pixel_to_ground(H2, p * 2), [[6.0, 1.0]], atol=1e-9)
    with pytest.raises(ValueError, match="aspect"):
        gh.scale_homography(H, (640, 480), (1024, 512))


def _render_checkerboards(intr, H, centres, square=0.25):
    """Render 4x4 checkerboards lying on the road into the camera image (inverse mapping through H)."""
    u, v = np.meshgrid(np.arange(intr.width), np.arange(intr.height))
    img = np.full((intr.height, intr.width), 110, np.uint8)
    h = np.stack([u.ravel(), v.ravel(), np.ones(u.size)], 1) @ H.T
    below = h[:, 2] > 1e-9
    gx = np.full(u.size, np.nan)
    gy = np.full(u.size, np.nan)
    gx[below], gy[below] = h[below, 0] / h[below, 2], h[below, 1] / h[below, 2]
    flat = img.ravel()
    for cx, cy in centres:
        i = np.floor((gx - cx) / square + 2.0)
        j = np.floor((gy - cy) / square + 2.0)
        inside = (i >= 0) & (i < 4) & (j >= 0) & (j < 4)
        flat[inside] = np.where(((i[inside] + j[inside]) % 2) == 0, 20, 235)
        # white margin around each board, as on a printed sheet
        margin = (np.abs(gx - cx) < 2.6 * square) & (np.abs(gy - cy) < 2.6 * square) & ~inside
        flat[margin] = 235
    return cv2.GaussianBlur(flat.reshape(img.shape), (3, 3), 0)


def test_end_to_end_synthetic_checkerboards():
    intr = gh.CameraIntrinsics.from_hfov(1280, 960, 1.20)  # 2x the sim resolution, same lens
    H = gh.analytic_ground_homography(intr, MOUNT, PITCH)
    # nearest visible ground is x ~3.7 m (camera 1.6 m high, 8 deg down, ~54 deg vertical FOV)
    centres = [(4.4, 1.1), (4.4, -1.1), (6.0, 1.4), (6.0, -1.4)]
    img = _render_checkerboards(intr, H, centres)
    found = gh.sort_corners(gh.detect_checkerboard_centres(img))
    # sort_corners: top row = farther boards; left in the image = +y (left of the vehicle)
    ground = np.array([[6.0, 1.4], [6.0, -1.4], [4.4, 1.1], [4.4, -1.1]])
    fit = gh.fit_ground_homography(np.array(found), ground)
    check = np.array([[5.2, 0.0], [7.0, 0.8]])
    err = np.linalg.norm(gh.pixel_to_ground(fit.H, gh.ground_to_pixel(H, check)) - check, axis=1)
    assert err.max() < 0.05, err


def test_near_field_blind_zone_of_simulated_camera():
    # bottom image row -> nearest visible ground point (documents the camera blind zone ahead of the bumper)
    H = gh.analytic_ground_homography(SIM, MOUNT, PITCH)
    x_near = gh.pixel_to_ground(H, [[SIM.cx, SIM.height - 0.5]])[0][0]
    assert 3.6 < x_near < 3.8  # ~1.7 m ahead of the front bumper (bumper at x = 2.05 m)


def test_record_roundtrip_and_cli_analytic(tmp_path):
    out = tmp_path / "h.yaml"
    assert (
        gh.main(
            [
                "analytic",
                "--sensors",
                str(WS / "config/sensors.yaml"),
                "--vehicle",
                str(WS / "config/vehicle_dimensions.yaml"),
                "--out",
                str(out),
            ]
        )
        == 0
    )
    H, rec = gh.read_record(out)
    assert rec["status"].startswith("SIMULATION ONLY")
    assert rec["camera_height_m"] == pytest.approx(1.60)
    np.testing.assert_allclose(H, gh.analytic_ground_homography(SIM, MOUNT, PITCH), rtol=1e-9, atol=1e-12)


def test_cli_fit(tmp_path):
    H = gh.analytic_ground_homography(SIM, MOUNT, PITCH)
    ground = np.array([[3, -1.5], [3, 1.5], [5, -1.5], [5, 1.5], [9, 0.5]], float)
    px = gh.ground_to_pixel(H, ground)
    csv = tmp_path / "pts.csv"
    csv.write_text("u,v,x,y\n" + "\n".join(f"{a},{b},{c},{d}" for (a, b), (c, d) in zip(px, ground, strict=True)))
    out = tmp_path / "fit.yaml"
    assert gh.main(["fit", "--points", str(csv), "--image-size", "640", "480", "--out", str(out)]) == 0
    _, rec = gh.read_record(out)
    assert rec["rms_m"] < 1e-4 and rec["leave_one_out_rms_m"] is not None
