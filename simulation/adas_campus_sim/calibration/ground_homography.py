"""Ground-plane homography for the front camera: pixel (u, v) <-> ground point (x forward, y left) [m].

Adapted from Vision Pilot's calibration tooling (Apache-2.0, (c) Autoware Foundation):
  vision_pilot/Calibration/calc_front_camera_homography.py  - checkerboard-centre detection and corner sorting
  vision_pilot/Calibration/scale_H.py                       - rescaling a homography to another resolution
See NOTICE in this directory. Changes made for ADAS-SmartRYDE:
  * any number (>= 4) of measured ground points, solved by least squares instead of an exact 4-point fit,
    with per-point residuals in metres, RMS error and a leave-one-out check (an exact fit hides measurement errors);
  * rejection of degenerate layouts (collinear or nearly coincident points);
  * optional lens undistortion from a camera matrix and distortion coefficients before the fit;
  * an analytic homography from camera intrinsics and mount pose (for the simulated camera, or as a prior);
  * exceptions instead of sys.exit, and a YAML record that states how the matrix was obtained.

Frame convention (REP-103): the ground frame is the vehicle frame on the road surface, x forward, y left. In
ADAS-SmartRYDE that is ``base_footprint`` (below the rear-axle centre); Vision Pilot uses the front bumper instead,
which is only an x offset. Nothing here is used by the running stack: metric distance is still never derived from
camera boxes (docs/ARCHITECTURE.md). This module is a measured, testable calibration tool for later use.
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np
import yaml

MIN_POINTS = 4


# --------------------------------------------------------------------------------------------- camera model
@dataclass(frozen=True)
class CameraIntrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    distortion: tuple[float, ...] = field(default_factory=tuple)

    @classmethod
    def from_hfov(cls, width: int, height: int, hfov_rad: float) -> CameraIntrinsics:
        """Ideal pinhole with square pixels (how Gazebo's camera sensor is defined)."""
        if not 0.0 < hfov_rad < math.pi:
            raise ValueError("horizontal FOV must be in (0, pi)")
        fx = (width / 2.0) / math.tan(hfov_rad / 2.0)
        return cls(width, height, fx, fx, width / 2.0, height / 2.0)

    @property
    def matrix(self) -> np.ndarray:
        return np.array([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]])

    @property
    def hfov_deg(self) -> float:
        return math.degrees(2.0 * math.atan(self.width / (2.0 * self.fx)))


def undistort_pixels(pixels: np.ndarray, intr: CameraIntrinsics | None) -> np.ndarray:
    """Map distorted pixel coordinates to the ideal pinhole image (same camera matrix)."""
    pts = np.asarray(pixels, dtype=np.float64).reshape(-1, 2)
    if intr is None or not intr.distortion or not any(intr.distortion):
        return pts
    und = cv2.undistortPoints(
        pts.reshape(-1, 1, 2), intr.matrix, np.asarray(intr.distortion, np.float64), P=intr.matrix
    )
    return und.reshape(-1, 2)


# --------------------------------------------------------------------------------------------- homographies
def analytic_ground_homography(
    intr: CameraIntrinsics,
    mount_xyz: tuple[float, float, float],
    pitch_down_rad: float,
    yaw_rad: float = 0.0,
    roll_rad: float = 0.0,
) -> np.ndarray:
    """H (pixel -> ground) for a pinhole camera at ``mount_xyz`` (ground frame, z = height above the road).

    pitch_down_rad > 0 tilts the optical axis towards the road; yaw is about z (left positive), roll about the
    optical axis. Valid only for a flat road and an undistorted image.
    """
    x, y, z = mount_xyz
    if z <= 0.0:
        raise ValueError("camera must be above the ground plane")
    cp, sp = math.cos(pitch_down_rad), math.sin(pitch_down_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    fwd = np.array([cp * cy, cp * sy, -sp])
    right = np.array([sy, -cy, 0.0])
    down = np.cross(fwd, right)
    if roll_rad:
        cr, sr = math.cos(roll_rad), math.sin(roll_rad)
        right, down = cr * right + sr * down, -sr * right + cr * down
    R = np.vstack([right, down, fwd])  # ground -> optical frame (x right, y down, z forward)
    C = np.array([x, y, z])
    G = intr.matrix @ np.column_stack([R[:, 0], R[:, 1], -R @ C])  # ground (x, y, 1) -> pixel
    # inv(G) maps a visible ground pixel to w = 1/depth > 0; keep that sign when normalising
    return _normalise(np.linalg.inv(G))


def _normalise(H: np.ndarray) -> np.ndarray:
    """Scale so |H[2,2]| = 1 without changing the sign that makes visible ground points have w > 0."""
    s = abs(H[2, 2]) if abs(H[2, 2]) > 1e-12 else np.linalg.norm(H)
    return H / s


def pixel_to_ground(H: np.ndarray, pixels: np.ndarray) -> np.ndarray:
    pts = np.asarray(pixels, dtype=np.float64).reshape(-1, 2)
    h = np.column_stack([pts, np.ones(len(pts))]) @ H.T
    if np.any(h[:, 2] <= 1e-12):
        raise ValueError("pixel at or above the horizon has no ground intersection")
    return h[:, :2] / h[:, 2:3]


def ground_to_pixel(H: np.ndarray, ground: np.ndarray) -> np.ndarray:
    g = np.asarray(ground, dtype=np.float64).reshape(-1, 2)
    h = np.column_stack([g, np.ones(len(g))]) @ np.linalg.inv(H).T
    return h[:, :2] / h[:, 2:3]


def _check_layout(ground: np.ndarray) -> None:
    if len(ground) < MIN_POINTS:
        raise ValueError(f"need at least {MIN_POINTS} ground points, got {len(ground)}")
    centred = ground - ground.mean(axis=0)
    sv = np.linalg.svd(centred, compute_uv=False)
    if sv[-1] < 0.05 * max(sv[0], 1e-9) or sv[0] < 0.5:
        raise ValueError("degenerate point layout: points are (nearly) collinear or too close together")


def _orient(H: np.ndarray, pixels_on_ground: np.ndarray) -> np.ndarray:
    """A solved homography has an arbitrary sign; choose the one where the measured (visible) points have w > 0."""
    w = np.column_stack([pixels_on_ground, np.ones(len(pixels_on_ground))]) @ H[2]
    return _normalise(-H if np.median(w) < 0 else H)


@dataclass
class FitResult:
    H: np.ndarray
    residuals_m: np.ndarray  # per point, |ground_measured - H(pixel)|
    rms_m: float
    max_m: float
    loo_rms_m: float | None  # leave-one-out prediction RMS (needs >= 5 points)
    n_points: int


def fit_ground_homography(pixels: np.ndarray, ground: np.ndarray, intr: CameraIntrinsics | None = None) -> FitResult:
    """Least-squares homography from >= 4 pixel/ground correspondences, with error statistics."""
    px = undistort_pixels(pixels, intr)
    g = np.asarray(ground, dtype=np.float64).reshape(-1, 2)
    if len(px) != len(g):
        raise ValueError("pixels and ground points differ in count")
    _check_layout(g)
    H, _ = cv2.findHomography(px, g, method=0)
    if H is None:
        raise ValueError("homography solve failed")
    H = _orient(H, px)
    res = np.linalg.norm(pixel_to_ground(H, px) - g, axis=1)
    loo = None
    if len(g) >= MIN_POINTS + 1:
        errs = []
        for i in range(len(g)):
            m = np.arange(len(g)) != i
            Hi, _ = cv2.findHomography(px[m], g[m], method=0)
            Hi = _orient(Hi, px[m])
            errs.append(float(np.linalg.norm(pixel_to_ground(Hi, px[i : i + 1])[0] - g[i])))
        loo = float(np.sqrt(np.mean(np.square(errs))))
    return FitResult(H, res, float(np.sqrt(np.mean(res**2))), float(res.max()), loo, len(g))


def scale_homography(H: np.ndarray, from_size: tuple[int, int], to_size: tuple[int, int]) -> np.ndarray:
    """H for the same camera at another resolution (same aspect ratio). From scale_H.py, with a tolerance."""
    fw, fh = from_size
    tw, th = to_size
    if abs(fw / fh - tw / th) > 1e-6:
        raise ValueError("aspect ratios differ; rescaling would need a crop, not a scale")
    s = tw / fw
    return H @ np.diag([1.0 / s, 1.0 / s, 1.0])


# --------------------------------------------------------------------------------------------- checkerboards
def sort_corners(centres: list[np.ndarray]) -> list[np.ndarray]:
    """Top-left, top-right, bottom-left, bottom-right (from calc_front_camera_homography.sort_corners)."""
    pts = sorted(centres, key=lambda p: float(p[1]))
    tl, tr = sorted(pts[:2], key=lambda p: float(p[0]))
    bl, br = sorted(pts[2:], key=lambda p: float(p[0]))
    return [tl, tr, bl, br]


def detect_checkerboard_centres(
    image: np.ndarray, count: int = 4, pattern: tuple[int, int] = (3, 3)
) -> list[np.ndarray]:
    """Centres of ``count`` 4x4 checkerboards (3x3 inner corners) on the road, sub-pixel.

    Iterative detection with masking, as in calc_front_camera_homography.find_4x4_checkerboard_centers.
    Raises instead of exiting when fewer boards are found.
    """
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image.copy()
    radius = max(gray.shape) // 20
    centres = []
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    for i in range(count):
        ok, corners = cv2.findChessboardCorners(
            gray, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
        )
        if not ok:
            raise ValueError(f"found only {i} of {count} checkerboards")
        corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
        c = corners[len(corners) // 2].reshape(2)
        centres.append(c)
        cv2.circle(gray, (int(c[0]), int(c[1])), radius, 255, -1)
    return centres


# --------------------------------------------------------------------------------------------- records
def write_record(
    path: Path,
    H: np.ndarray,
    image_size: tuple[int, int],
    method: str,
    status: str,
    frame: str = "base_footprint",
    extra: dict | None = None,
) -> None:
    rec = {
        "H_pixel_to_ground": [[round(float(v), 12) + 0.0 for v in row] for row in H],
        "image_size": [int(image_size[0]), int(image_size[1])],
        "ground_frame": frame,
        "convention": "pixel (u right, v down) -> ground (x forward, y left) [m], flat road, undistorted image",
        "method": method,
        "status": status,
    }
    if extra:
        rec.update(extra)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(rec, sort_keys=False))


def read_record(path: Path) -> tuple[np.ndarray, dict]:
    rec = yaml.safe_load(Path(path).read_text())
    return np.asarray(rec["H_pixel_to_ground"], dtype=np.float64), rec


def sim_camera_from_config(sensors_yaml: Path) -> tuple[CameraIntrinsics, tuple[float, float, float], float]:
    """Intrinsics and mount of the simulated camera from config/sensors.yaml (mount relative to base_link)."""
    cam = yaml.safe_load(Path(sensors_yaml).read_text())["camera"]
    intr = CameraIntrinsics.from_hfov(int(cam["width"]), int(cam["height"]), float(cam["horizontal_fov_rad"]))
    mx, my, mz, _roll, pitch, _yaw = (float(v) for v in cam["mount"])
    return intr, (mx, my, mz), pitch


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    a1 = sub.add_parser("analytic", help="homography of the SIMULATED camera from config files")
    a1.add_argument("--sensors", type=Path, default=Path("config/sensors.yaml"))
    a1.add_argument("--vehicle", type=Path, default=Path("config/vehicle_dimensions.yaml"))
    a1.add_argument("--out", type=Path, required=True)
    a2 = sub.add_parser("fit", help="homography from measured points (CSV: u,v,x,y)")
    a2.add_argument("--points", type=Path, required=True)
    a2.add_argument("--image-size", type=int, nargs=2, required=True)
    a2.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)

    if a.cmd == "analytic":
        intr, (mx, my, mz), pitch = sim_camera_from_config(a.sensors)
        wheel_r = float(yaml.safe_load(a.vehicle.read_text())["vehicle"]["wheel_radius"])
        # sensors.yaml mount z is relative to base_link (wheel-centre height); base_footprint is on the ground
        H = analytic_ground_homography(intr, (mx, my, mz + wheel_r), pitch)
        write_record(
            a.out,
            H,
            (intr.width, intr.height),
            "analytic pinhole from config/sensors.yaml",
            "SIMULATION ONLY - from placeholder sensor values; NOT a calibration of real hardware",
            extra={
                "hfov_deg": round(intr.hfov_deg, 2),
                "camera_height_m": round(mz + wheel_r, 3),
                "pitch_down_deg": round(math.degrees(pitch), 2),
            },
        )
        print(f"wrote {a.out}")
        return 0
    data = np.loadtxt(a.points, delimiter=",", skiprows=1, ndmin=2)
    fit = fit_ground_homography(data[:, :2], data[:, 2:4])
    write_record(
        a.out,
        fit.H,
        tuple(a.image_size),
        f"least-squares fit, {fit.n_points} measured points",
        "MEASURED - check residuals before use",
        extra={
            "rms_m": round(fit.rms_m, 4),
            "max_residual_m": round(fit.max_m, 4),
            "leave_one_out_rms_m": None if fit.loo_rms_m is None else round(fit.loo_rms_m, 4),
            "residuals_m": [round(float(r), 4) for r in fit.residuals_m],
        },
    )
    print(f"wrote {a.out}: rms {fit.rms_m:.3f} m, max {fit.max_m:.3f} m, loo {fit.loo_rms_m}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
