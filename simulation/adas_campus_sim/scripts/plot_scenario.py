#!/usr/bin/env python3
"""Render a top-down PNG of a scenario run from its JSON report (ground truth).

  python scripts/plot_scenario.py test_results/scenarios/<name>.json [--out screenshots/<name>_topdown.png]

Shows: keep-out (grey = not drivable), static obstacles (black), roads (light),
the ground-truth trajectory coloured by safety state, spawned obstacles, start/goal
and the PROVISIONAL label. This is a plot of recorded simulation data, not a GUI screenshot.
"""
import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "adas_campus_navigation"))
from adas_campus_navigation.campus_geometry import read_pgm  # noqa: E402

COL = {"AUTONOMOUS_SIM": (40, 180, 40), "PROTECTIVE_STOP": (0, 160, 255), "EMERGENCY_STOP": (0, 0, 230),
       "SENSOR_FAULT": (200, 0, 200), "DISARMED": (140, 140, 140), "MANUAL_SIM": (230, 140, 30)}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("report", type=Path)
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--margin", type=float, default=12.0)
    a = ap.parse_args()
    r = json.loads(a.report.read_text())
    traj = r.get("ground_truth_trajectory") or []
    if not traj:
        print("report has no ground_truth_trajectory (re-run with the current scenario_runner)")
        return 1
    md = ROOT / "maps" / "provisional_map"
    my = yaml.safe_load((md / "campus_map.yaml").read_text())
    occ = read_pgm(md / my["image"])[::-1] < 128
    keep = read_pgm(md / "keepout_mask.pgm")[::-1] < 200   # grey buffer + black keep-out = not drivable
    mres = yaml.safe_load((md / "keepout_mask.yaml").read_text())["resolution"]
    f = int(round(mres / my["resolution"]))
    if f > 1:  # mask is coarser than the map: upsample so both share the map grid
        keep = np.kron(keep, np.ones((f, f), dtype=bool))
    keep = np.pad(keep, ((0, max(0, occ.shape[0] - keep.shape[0])), (0, max(0, occ.shape[1] - keep.shape[1]))))[:occ.shape[0], :occ.shape[1]]
    res, ox, oy = my["resolution"], my["origin"][0], my["origin"][1]
    pts = [(p[1], p[2]) for p in traj] + [(r["start"]["x"], r["start"]["y"]), (r["goal"]["x"], r["goal"]["y"])]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    x0, x1 = min(xs) - a.margin, max(xs) + a.margin
    y0, y1 = min(ys) - a.margin, max(ys) + a.margin
    c0, c1 = int((x0 - ox) / res), int((x1 - ox) / res)
    r0, r1 = int((y0 - oy) / res), int((y1 - oy) / res)
    sub_occ, sub_keep = occ[r0:r1, c0:c1], keep[r0:r1, c0:c1]
    img = np.full(sub_occ.shape + (3,), 235, np.uint8)
    img[sub_keep] = (170, 190, 165)
    img[sub_occ] = (40, 40, 40)
    scale = max(1, int(round(900 / max(img.shape[:2]))))
    img = cv2.resize(img[::-1], (img.shape[1] * scale, img.shape[0] * scale), interpolation=cv2.INTER_NEAREST)
    H = img.shape[0]

    def px(x, y):
        return int((x - x0) / res * scale), int(H - (y - y0) / res * scale)

    for ob in r.get("obstacles", []):
        if ob.get("kind") == "poly":
            cv2.fillPoly(img, [np.array([px(*p) for p in ob["poly"]], np.int32)], (60, 60, 220))
    plan = r.get("last_plan") or []
    for p, q in zip(plan[:-1], plan[1:]):
        cv2.line(img, px(*p), px(*q), (255, 170, 0), 1, cv2.LINE_AA)
    trans = r.get("state_transitions", [])

    def state_at(t):
        s = "DISARMED"
        for tt, ss in trans:
            if tt <= t:
                s = ss
        return s

    for p, q in zip(traj[:-1], traj[1:]):
        cv2.line(img, px(p[1], p[2]), px(q[1], q[2]), COL.get(state_at(q[0]), (0, 0, 0)), max(2, scale), cv2.LINE_AA)
    cv2.circle(img, px(r["start"]["x"], r["start"]["y"]), 3 * scale, (255, 0, 0), -1)
    cv2.drawMarker(img, px(r["goal"]["x"], r["goal"]["y"]), (0, 0, 255), cv2.MARKER_STAR, 8 * scale, 2)
    verdict = "PASS" if r["passed"] else "FAIL"
    lines = [f"{r['scenario']}  [{verdict}]  (simulation, ground truth)", "PROVISIONAL - NOT AN ACCURATE VJIT MAP",
             "green=AUTONOMOUS  orange=PROTECTIVE_STOP  red=E-STOP  magenta=SENSOR_FAULT  blue line=last Nav2 plan"]
    for i, s in enumerate(lines):
        cv2.putText(img, s, (8, 20 + 18 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0) if i != 1 else (0, 0, 200), 1,
                    cv2.LINE_AA)
    out = a.out or ROOT / "screenshots" / f"{r['scenario']}_topdown.png"
    out.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out), img)
    print(out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
