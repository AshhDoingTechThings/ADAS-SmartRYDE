#!/usr/bin/env python3
# ruff: noqa: E501  (audit data tables and file paths)
"""Offline, read-only evaluation of the Vision Pilot ONNX models (AutoSpeed, AutoSteer, AutoDrive).

The Vision Pilot C++ application cannot be built on macOS (GNU-ld flags, V4L2, .so imports), so this script
re-implements its pre- and post-processing in Python, line by line, and runs the shipped ONNX files with ONNX
Runtime. Every replicated step names the C++ source it mirrors. Nothing is trained, nothing is modified, no vehicle
or ROS interface is touched.

Numerical constants marked [VP] are copied from Vision Pilot (Apache-2.0, (c) Autoware Foundation):
  V and CANONICAL_WORLD_PTS  - VisionPilot/scripts/find_homography_C_matrix.py
  ImageNet MEAN/STD           - VisionPilot/modules/models/src/inference.cpp
  D_MAX, CURV_SCALE, CIPO_MIN - VisionPilot/modules/safety_guardian/fusion/src/*.cpp

Usage (isolated venv with onnxruntime; see vision_pilot_audit/TEST_PLAN.md):
  python vp_model_eval.py --weights <vision_pilot>/VisionPilot/modules/models/weights \
      --sim-image screenshots/sim_camera.png [--photos <dir>] --out reports/model_validation.json
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import platform
import resource
import statistics
import time
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort

# ---------------------------------------------------------------------------------------------------- constants [VP]
NET_W, NET_H = 1024, 512
MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)
V = np.array(
    [
        [0.00209514907, -0.000941721466, -9.24906396],
        [0.00662758637, -0.000352940531, -3.33396502],
        [0.000120077371, -0.00411343505, 1.0],
    ],
    np.float64,
)
CANONICAL_WORLD_PTS = np.array([[15, 5, 1], [150, 5, 1], [15, -5, 1], [150, -5, 1]], np.float64)
D_MAX = 150.0
CURV_SCALE = 0.21
CIPO_PROB_MIN = 0.40
AUTOSPEED_CONF, AUTOSPEED_IOU = 0.6, 0.45


# ---------------------------------------------------------------------------------------------------- geometry
def analytic_ground_homography(
    width: int, height: int, hfov_rad: float, cam_height_m: float, pitch_down_rad: float, cam_x_behind_bumper_m: float
) -> np.ndarray:
    """H: raw pixel (u, v) -> ground (X forward of front bumper, Y left) [m], Vision Pilot's convention.

    Pinhole, no distortion (Gazebo camera). World origin on the ground below the front-bumper centre.
    """
    fx = (width / 2.0) / math.tan(hfov_rad / 2.0)
    K = np.array([[fx, 0, width / 2.0], [0, fx, height / 2.0], [0, 0, 1]])
    th = pitch_down_rad
    fwd = np.array([math.cos(th), 0.0, -math.sin(th)])
    right = np.array([0.0, -1.0, 0.0])
    down = np.cross(fwd, right)
    R = np.vstack([right, down, fwd])  # world -> optical (x right, y down, z forward)
    C = np.array([-cam_x_behind_bumper_m, 0.0, cam_height_m])
    G = K @ np.column_stack([R[:, 0], R[:, 1], -R @ C])  # ground (X, Y, 1) -> pixel
    H = np.linalg.inv(G)
    return H / H[2, 2]


def vp_C_from_H(H: np.ndarray) -> np.ndarray:
    """Mirror of find_homography_C_matrix(): raw pixel -> 1024x512 'model view' pixel."""
    uv = np.linalg.inv(H) @ CANONICAL_WORLD_PTS.T
    uv = (uv[:2] / uv[2]).T
    pq = np.linalg.inv(V) @ CANONICAL_WORLD_PTS.T
    pq = (pq[:2] / pq[2]).T
    C, _ = cv2.findHomography(uv.astype(np.float32), pq.astype(np.float32), method=0)
    return C


def canonical_rows(H: np.ndarray) -> list[float]:
    """Image rows where the canonical 15 m and 150 m ground points fall (shows how much of the frame AutoDrive uses)."""
    uv = np.linalg.inv(H) @ CANONICAL_WORLD_PTS.T
    return [round(float(v), 1) for v in (uv[1] / uv[2])]


# ---------------------------------------------------------------------------------------------------- preprocessing
def top_crop_2_1(img: np.ndarray) -> np.ndarray:
    """common/utils.hpp compute_top_crop_2_1 + image_preprocessor.cpp."""
    h, w = img.shape[:2]
    top = max(0, int(round(h - w / 2.0)))
    return cv2.resize(img[top:], (NET_W, NET_H), interpolation=cv2.INTER_LINEAR)


def warp_bev(img: np.ndarray, C: np.ndarray) -> np.ndarray:
    """image_preprocessor.cpp: warpPerspective(C, 1024x512, INTER_LINEAR, BORDER_REFLECT_101)."""
    return cv2.warpPerspective(img, C, (NET_W, NET_H), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT_101)


def chw_01(bgr: np.ndarray) -> np.ndarray:
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    return np.ascontiguousarray(rgb.transpose(2, 0, 1)[None])


def chw_imagenet(bgr: np.ndarray) -> np.ndarray:
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    return np.ascontiguousarray(((rgb - MEAN) / STD).transpose(2, 0, 1)[None])


# ---------------------------------------------------------------------------------------------------- postprocessing
def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-x))


def nms(boxes: np.ndarray, scores: np.ndarray, iou_thr: float) -> list[int]:
    order = list(np.argsort(-scores))
    keep = []
    while order:
        i = order.pop(0)
        keep.append(i)
        rest = []
        for j in order:
            xx1, yy1 = max(boxes[i, 0], boxes[j, 0]), max(boxes[i, 1], boxes[j, 1])
            xx2, yy2 = min(boxes[i, 2], boxes[j, 2]), min(boxes[i, 3], boxes[j, 3])
            inter = max(0.0, xx2 - xx1) * max(0.0, yy2 - yy1)
            a = (boxes[i, 2] - boxes[i, 0]) * (boxes[i, 3] - boxes[i, 1])
            b = (boxes[j, 2] - boxes[j, 0]) * (boxes[j, 3] - boxes[j, 1])
            if inter / (a + b - inter + 1e-6) <= iou_thr:
                rest.append(j)
        order = rest
    return keep


def decode_autospeed(out: np.ndarray, double_sigmoid: bool) -> list[dict]:
    """auto_speed.cpp post_process. double_sigmoid=True reproduces the shipped C++ (sigmoid on already-sigmoid scores)."""
    t = out[0]  # [C, N]
    cls = t[4:]
    probs = sigmoid(cls) if double_sigmoid else cls
    best = probs.argmax(0)
    bestp = probs.max(0)
    m = bestp >= AUTOSPEED_CONF
    cx, cy, w, h = t[0, m], t[1, m], t[2, m], t[3, m]
    boxes = np.stack([cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2], 1) if m.any() else np.zeros((0, 4))
    scores, classes = bestp[m], best[m]
    keep = nms(boxes, scores, AUTOSPEED_IOU) if len(scores) else []
    return [
        dict(box=[round(float(v), 1) for v in boxes[k]], score=round(float(scores[k]), 4), class_id=int(classes[k]))
        for k in keep
    ]


# ---------------------------------------------------------------------------------------------------- runtime
def session(path: str, provider: str) -> ort.InferenceSession:
    so = ort.SessionOptions()
    # inference.cpp/onnx_engine.cpp: CPU sessions use ORT_DISABLE_ALL; mirror it for the CPU provider.
    so.graph_optimization_level = (
        ort.GraphOptimizationLevel.ORT_DISABLE_ALL
        if provider == "CPUExecutionProvider"
        else ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    )
    return ort.InferenceSession(path, so, providers=[provider])


def timed(sess, feeds, runs: int):
    names = [o.name for o in sess.get_outputs()]
    for _ in range(2):
        sess.run(names, feeds)
    ts = []
    out = None
    for _ in range(runs):
        t0 = time.perf_counter()
        out = sess.run(names, feeds)
        ts.append((time.perf_counter() - t0) * 1000)
    return out, {
        "median_ms": round(statistics.median(ts), 1),
        "min_ms": round(min(ts), 1),
        "max_ms": round(max(ts), 1),
        "runs": runs,
    }


def rss_mb() -> float:
    r = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    return round(r / (1024 * 1024) if platform.system() == "Darwin" else r / 1024, 1)


def describe_autosteer(xp: np.ndarray, hv: np.ndarray) -> dict:
    xp, hv = xp.reshape(-1), hv.reshape(-1)
    return {
        "xp_min": round(float(xp.min()), 4),
        "xp_max": round(float(xp.max()), 4),
        "h_min": round(float(hv.min()), 4),
        "h_max": round(float(hv.max()), 4),
        "waypoints_h_ge_0_5": int((hv >= 0.5).sum()),
        "rows": int(hv.size),
    }


def h_resized(H_raw: np.ndarray, raw_w: int, raw_h: int) -> np.ndarray:
    """inference.cpp set_H_resized: H x T, T maps the 1024x512 crop back to raw pixels."""
    top = max(0, int(round(raw_h - raw_w / 2.0)))
    T = np.array([[raw_w / 1024.0, 0, 0], [0, (raw_h - top) / 512.0, top], [0, 0, 1]])
    return H_raw @ T


def lateral_fusion_replica(xp: np.ndarray, hv: np.ndarray, H_res: np.ndarray, seed: int = 0) -> dict:
    """lateral_fusion.cpp project_waypoints + fit_ransac (80 iters, 0.20 m, >=12 inliers, |cte|<=3 m, CTE at x_min)."""
    xp, hv = xp.reshape(-1), hv.reshape(-1)
    pts = []
    for i in range(64):
        if hv[i] < 0.5:
            continue
        u, v = xp[i] * 1024.0, i * 511.0 / 63.0
        w = H_res @ np.array([u, v, 1.0])
        x, y = w[0] / w[2], w[1] / w[2]
        if 0.5 <= x <= 120.0:
            pts.append((x, y))
    out = {"projected_points": len(pts), "path_valid": False}
    if len(pts) < 3:
        return out
    P = np.array(pts)
    rng = np.random.default_rng(seed)
    best = P
    if len(P) > 3:
        best_n = 0
        for _ in range(80):
            s = P[rng.choice(len(P), 3, replace=False)]
            try:
                c = np.polyfit(s[:, 0], s[:, 1], 2)
            except Exception:  # noqa: BLE001
                continue
            inl = P[np.abs(np.polyval(c, P[:, 0]) - P[:, 1]) < 0.20]
            if len(inl) > best_n:
                best_n, best = len(inl), inl
    if len(best) < 3:
        return out
    a2, b, c0 = np.polyfit(best[:, 0], best[:, 1], 2)
    xmin = float(best[:, 0].min())
    cte = a2 * xmin * xmin + b * xmin + c0
    out.update(
        inliers=int(len(best)),
        x_range_m=[round(xmin, 1), round(float(best[:, 0].max()), 1)],
        cte_m=round(float(cte), 3),
        yaw_rad=round(float(math.atan(2 * a2 * xmin + b)), 4),
    )
    out["path_valid"] = bool(len(best) >= 12 and abs(cte) <= 3.0)
    return out


def describe_autodrive(d, c, f) -> dict:
    d, c, f = float(d.reshape(-1)[0]), float(c.reshape(-1)[0]), float(f.reshape(-1)[0])
    p = 1 / (1 + math.exp(-f))
    return {
        "dist_raw": round(d, 4),
        "distance_m_vp_formula": round(D_MAX * (1 - d), 2),
        "curvature_raw": round(c, 4),
        "curvature_1pm": round(c * CURV_SCALE, 5),
        "flag_logit": round(f, 3),
        "cipo_prob": round(p, 4),
        "cipo_confirmed_p_ge_0_4": p >= CIPO_PROB_MIN,
        "dist_raw_outside_0_1": not (0.0 <= d <= 1.0),
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--weights", required=True)
    ap.add_argument("--sim-image", required=True)
    ap.add_argument("--photos", help="directory of real campus photos (local only; only aggregate numbers are written)")
    ap.add_argument("--runs", type=int, default=10)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()

    providers = [p for p in ("CPUExecutionProvider", "CoreMLExecutionProvider") if p in ort.get_available_providers()]
    report = {
        "runtime": {
            "onnxruntime": ort.__version__,
            "providers_available": ort.get_available_providers(),
            "machine": platform.machine(),
            "system": platform.system(),
            "python": platform.python_version(),
        },
        "method": "Python re-implementation of Vision Pilot pre/post-processing (C++ binary not buildable on macOS)",
    }

    # --- geometry of the ADAS-SmartRYDE simulated camera (config/sensors.yaml + vehicle_dimensions.yaml)
    W, Hh, hfov, z_cam, pitch = 640, 480, 1.20, 1.60, 0.14
    cam_x_axle, bumper_x_axle = 1.45, 2.40 - 0.35  # body_length - rear_overhang
    H_sim = analytic_ground_homography(W, Hh, hfov, z_cam, pitch, bumper_x_axle - cam_x_axle)
    C_sim = vp_C_from_H(H_sim)
    report["sim_camera_geometry"] = {
        "image": [W, Hh],
        "hfov_deg": round(math.degrees(hfov), 1),
        "height_m": z_cam,
        "pitch_down_deg": round(math.degrees(pitch), 1),
        "camera_behind_front_bumper_m": round(bumper_x_axle - cam_x_axle, 2),
        "H_raw_to_ground": np.round(H_sim, 8).tolist(),
        "rows_of_canonical_points_15m_150m": canonical_rows(H_sim),
        "note": "AutoDrive's warp C is defined by ground points 15-150 m ahead; for this camera they fall in the rows "
        "listed, so AutoDrive sees only that narrow band, upsampled to 1024x512. 0-15 m is outside the band.",
    }
    # check the analytic H against a hand-computed ground point: straight ahead, 5 m from the bumper
    g = np.linalg.inv(H_sim) @ np.array([5.0, 0.0, 1.0])
    report["sim_camera_geometry"]["pixel_of_ground_point_5m_ahead"] = [
        round(float(g[0] / g[2]), 1),
        round(float(g[1] / g[2]), 1),
    ]

    # --- inputs
    sim = cv2.imread(a.sim_image)
    inputs = {
        "sim_camera_gazebo": sim,
        "black": np.zeros_like(sim),
        "mid_gray": np.full_like(sim, 128),
        "uniform_noise": np.random.default_rng(0).integers(0, 256, sim.shape, dtype=np.uint8),
    }
    photo_files = sorted(glob.glob(os.path.join(a.photos, "*.png")))[:40] if a.photos else []

    models = {
        k: os.path.join(a.weights, f"{k}.onnx")
        for k in (
            "autospeed_fp32",
            "autospeed_int8",
            "autosteer_fp32",
            "autosteer_int8",
            "autodrive_fp32",
            "autodrive_int8",
        )
    }
    report["models"] = {}
    for name, path in models.items():
        entry = {"file": os.path.basename(path), "size_bytes": os.path.getsize(path), "providers": {}}
        for prov in providers:
            rss0 = rss_mb()
            try:
                t0 = time.perf_counter()
                s = session(path, prov)
                load_ms = round((time.perf_counter() - t0) * 1000, 1)
            except Exception as e:  # noqa: BLE001 - report every load failure as data
                entry["providers"][prov] = {"load": "FAILED", "error": str(e)[:300]}
                continue
            pe = {
                "load": "OK",
                "load_ms": load_ms,
                "inputs": [(i.name, i.shape, i.type) for i in s.get_inputs()],
                "outputs": [(o.name, o.shape, o.type) for o in s.get_outputs()],
                "cases": {},
            }
            in_names = [i.name for i in s.get_inputs()]
            for case, img in inputs.items():
                if name.startswith("autodrive"):
                    bev = chw_imagenet(warp_bev(img, C_sim))
                    feeds = {in_names[0]: bev, in_names[1]: bev}
                else:
                    feeds = {in_names[0]: chw_01(top_crop_2_1(img))}
                try:
                    out, timing = timed(s, feeds, a.runs if case == "sim_camera_gazebo" else 2)
                except Exception as e:  # noqa: BLE001 - a run failure is a result, not a crash
                    pe["cases"][case] = {"run": "FAILED", "error": str(e).splitlines()[0][:300]}
                    continue
                res = {"timing": timing}
                if name.startswith("autospeed"):
                    cls = out[0][0, 4:]
                    res["raw_class_score_min_max"] = [round(float(cls.min()), 4), round(float(cls.max()), 4)]
                    res["detections_as_shipped_double_sigmoid"] = decode_autospeed(out[0], True)
                    res["detections_single_sigmoid_corrected"] = decode_autospeed(out[0], False)
                elif name.startswith("autosteer"):
                    res.update(describe_autosteer(out[0], out[1]))
                    res["lateral_fusion_replica"] = lateral_fusion_replica(out[0], out[1], h_resized(H_sim, W, Hh))
                else:
                    res.update(describe_autodrive(*out))
                pe["cases"][case] = res
            # invalid input: wrong shape and NaN
            try:
                bad = {n: np.zeros((1, 3, 256, 512), np.float32) for n in in_names}
                s.run(None, bad)
                pe["wrong_shape_input"] = "ACCEPTED (no error)"
            except Exception as e:  # noqa: BLE001
                pe["wrong_shape_input"] = "REJECTED: " + str(e).splitlines()[0][:160]
            nan_feeds = {n: np.full((1, 3, NET_H, NET_W), np.nan, np.float32) for n in in_names}
            try:
                nan_out = s.run(None, nan_feeds)
                pe["nan_input_outputs_all_finite"] = bool(all(np.isfinite(o).all() for o in nan_out))
            except Exception as e:  # noqa: BLE001
                pe["nan_input_outputs_all_finite"] = "RUN FAILED: " + str(e).splitlines()[0][:160]
            pe["peak_rss_mb_after"] = rss_mb()
            pe["peak_rss_increase_mb"] = round(pe["peak_rss_mb_after"] - rss0, 1)
            entry["providers"][prov] = pe
        report["models"][name] = entry

    # --- real campus photos (aggregate only; images stay local)
    if photo_files:
        s_sp = session(models["autospeed_fp32"], "CPUExecutionProvider")
        s_st = session(models["autosteer_fp32"], "CPUExecutionProvider")
        agg = {
            "n_photos": len(photo_files),
            "autospeed_detections_as_shipped": 0,
            "autospeed_detections_corrected": 0,
            "photos_with_any_detection_corrected": 0,
            "class_histogram_corrected": {},
            "autosteer_waypoints_h_ge_0_5": [],
            "autosteer_h_max": [],
        }
        for f in photo_files:
            img = cv2.imread(f)
            x = chw_01(top_crop_2_1(img))
            o = s_sp.run(None, {s_sp.get_inputs()[0].name: x})[0]
            d1, d2 = decode_autospeed(o, True), decode_autospeed(o, False)
            agg["autospeed_detections_as_shipped"] += len(d1)
            agg["autospeed_detections_corrected"] += len(d2)
            agg["photos_with_any_detection_corrected"] += int(bool(d2))
            for d in d2:
                agg["class_histogram_corrected"][str(d["class_id"])] = (
                    agg["class_histogram_corrected"].get(str(d["class_id"]), 0) + 1
                )
            xp, hv = s_st.run(None, {s_st.get_inputs()[0].name: x})
            st = describe_autosteer(xp, hv)
            agg["autosteer_waypoints_h_ge_0_5"].append(st["waypoints_h_ge_0_5"])
            agg["autosteer_h_max"].append(st["h_max"])
        agg["autosteer_waypoints_h_ge_0_5_median"] = statistics.median(agg.pop("autosteer_waypoints_h_ge_0_5"))
        hm = agg.pop("autosteer_h_max")
        agg["autosteer_h_max_range"] = [min(hm), max(hm)]
        agg["note"] = (
            "Scanned, near-grayscale reproductions from the VJIT Green Campus PDF; no ground truth exists, so "
            "these are behaviour observations, not accuracy figures."
        )
        report["vjit_photos"] = agg

    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps(report, indent=1) + "\n")
    print(json.dumps({k: v for k, v in report.items() if k != "models"}, indent=1)[:4000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
