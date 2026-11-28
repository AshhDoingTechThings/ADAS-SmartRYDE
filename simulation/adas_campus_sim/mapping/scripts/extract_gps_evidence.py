"""Audit the GPS control points transcribed from the VJIT Green Campus document.

The coordinates in ``source_data/gps_control_points.csv`` were transcribed by eye from the overlays
burned into the scanned photographs (400 dpi page renders). This tool does not invent or correct them.
It:

1. validates the CSV (schema, enums, value ranges, printed-text consistency, duplicate references,
   position-fix groups);
2. optionally re-reads the overlays with Tesseract OCR as an *independent cross-check* of the transcription
   (OCR is never used as the source; it misreads digits on these scans);
3. computes the spatial spread of the unique fixes in the local ENU frame;
4. writes ``reports/gps_audit.json`` and a figure of the points over the OSM campus outline.

    python -m mapping.scripts.extract_gps_evidence                       # validate + spread + figure
    python -m mapping.scripts.extract_gps_evidence --ocr ../real_world_data/vjit_green_campus_pdf/photos
"""

from __future__ import annotations

import argparse
import csv
import itertools
import json
import math
import re
import shutil
import subprocess
import sys
from pathlib import Path

from mapping.scripts.transform_coordinates import MAPPING_DIR, load_frame, to_enu

CSV_PATH = MAPPING_DIR / "source_data" / "gps_control_points.csv"
REQUIRED_COLUMNS = [
    "point_id",
    "source_file",
    "pdf_page",
    "photo_id",
    "latitude",
    "longitude",
    "capture_date",
    "capture_time",
    "gps_source",
    "visible_landmark",
    "location_description",
    "coordinate_confidence",
    "coordinate_type",
    "duplicate_status",
    "verification_status",
    "notes",
]
EXTRA_COLUMNS = [
    "horizontal_accuracy_m",
    "elevation_printed",
    "printed_latitude",
    "printed_longitude",
    "position_fix_group",
]
COORDINATE_TYPES = {"CAMERA_CAPTURE_POSITION", "VERIFIED_LANDMARK", "BUILDING_REFERENCE", "ROAD_REFERENCE", "UNKNOWN"}
CONFIDENCES = {"HIGH", "MEDIUM", "LOW", "UNKNOWN"}
# Plausibility window: the Hyderabad metropolitan area. A transcription slip in the integer degrees lands outside.
LAT_RANGE = (17.0, 17.8)
LON_RANGE = (78.0, 78.8)
DUP_RE = re.compile(r"^(PRIMARY|UNIQUE|DUPLICATE_OF_(GPS-\d+)|SAME_FIX_AS_(GPS-\d+))$")


def read_points(path: Path = CSV_PATH) -> list[dict]:
    with open(path, newline="", encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    return rows


def validate(rows: list[dict], header: list[str] | None = None) -> list[str]:
    """Return a list of human-readable problems; empty means the table is consistent."""
    issues: list[str] = []
    if header is not None:
        missing = [c for c in REQUIRED_COLUMNS + EXTRA_COLUMNS if c not in header]
        if missing:
            issues.append(f"missing columns: {missing}")
            return issues
        if header[: len(REQUIRED_COLUMNS)] != REQUIRED_COLUMNS:
            issues.append("required columns are not first / not in the specified order")
    ids = [r["point_id"] for r in rows]
    if len(set(ids)) != len(ids):
        issues.append("duplicate point_id values")
    by_id = {r["point_id"]: r for r in rows}
    groups: dict[str, set] = {}
    for r in rows:
        pid = r["point_id"]
        try:
            lat, lon = float(r["latitude"]), float(r["longitude"])
        except ValueError:
            if r["latitude"] != "UNKNOWN" or r["longitude"] != "UNKNOWN":
                issues.append(f"{pid}: latitude/longitude must be numbers or UNKNOWN")
            continue
        if not (LAT_RANGE[0] <= lat <= LAT_RANGE[1] and LON_RANGE[0] <= lon <= LON_RANGE[1]):
            issues.append(f"{pid}: ({lat}, {lon}) outside the Hyderabad plausibility window")
        # The decimal value must be exactly the printed text: no rounding, no padding.
        if r["printed_latitude"] != r["latitude"] or r["printed_longitude"] != r["longitude"]:
            issues.append(f"{pid}: latitude/longitude differ from the printed text")
        if r["coordinate_type"] not in COORDINATE_TYPES:
            issues.append(f"{pid}: coordinate_type {r['coordinate_type']!r} not in {sorted(COORDINATE_TYPES)}")
        if r["coordinate_confidence"] not in CONFIDENCES:
            issues.append(f"{pid}: coordinate_confidence {r['coordinate_confidence']!r} not in {sorted(CONFIDENCES)}")
        if r["coordinate_type"] != "CAMERA_CAPTURE_POSITION" and not r["verification_status"].endswith(
            "_POSITION_VERIFIED"
        ):
            issues.append(f"{pid}: {r['coordinate_type']} claimed without an independent position verification")
        m = DUP_RE.match(r["duplicate_status"])
        if not m:
            issues.append(f"{pid}: bad duplicate_status {r['duplicate_status']!r}")
        else:
            ref = m.group(2) or m.group(3)
            if ref:
                if ref not in by_id:
                    issues.append(f"{pid}: refers to missing {ref}")
                elif (by_id[ref]["latitude"], by_id[ref]["longitude"]) != (r["latitude"], r["longitude"]):
                    issues.append(f"{pid}: coordinates differ from {ref} it duplicates")
        acc = r["horizontal_accuracy_m"]
        if acc:
            a = float(acc)
            if a <= 0:
                issues.append(f"{pid}: non-positive accuracy")
            if a > 10 and r["coordinate_confidence"] not in ("LOW", "UNKNOWN"):
                issues.append(f"{pid}: stated accuracy {a} m but confidence {r['coordinate_confidence']}")
        elif r["coordinate_confidence"] not in ("LOW", "UNKNOWN"):
            issues.append(f"{pid}: no stated accuracy but confidence {r['coordinate_confidence']}")
        groups.setdefault(r["position_fix_group"], set()).add((r["latitude"], r["longitude"]))
    for g, coords in groups.items():
        if len(coords) != 1:
            issues.append(f"fix group {g} mixes different coordinates {sorted(coords)}")
    return issues


def unique_fixes(rows: list[dict]) -> list[dict]:
    """One row per position-fix group (the first listed), skipping UNKNOWN coordinates."""
    seen: dict[str, dict] = {}
    for r in rows:
        if r["latitude"] == "UNKNOWN":
            continue
        seen.setdefault(r["position_fix_group"], r)
    return list(seen.values())


def spread(rows: list[dict]) -> dict:
    frame = load_frame()
    fixes = unique_fixes(rows)
    pts = {r["point_id"]: to_enu(frame, float(r["longitude"]), float(r["latitude"])) for r in fixes}
    xs = [p[0] for p in pts.values()]
    ys = [p[1] for p in pts.values()]
    pair = [(math.dist(pts[a], pts[b]), a, b) for a, b in itertools.combinations(pts, 2)]
    pair.sort()
    return {
        "unique_position_fixes": len(fixes),
        "records": len(rows),
        "enu_bbox_m": {
            "x_min": round(min(xs), 2),
            "x_max": round(max(xs), 2),
            "y_min": round(min(ys), 2),
            "y_max": round(max(ys), 2),
        },
        "extent_m": {"east_west": round(max(xs) - min(xs), 1), "north_south": round(max(ys) - min(ys), 1)},
        "closest_pair_m": [round(pair[0][0], 2), pair[0][1], pair[0][2]],
        "farthest_pair_m": [round(pair[-1][0], 1), pair[-1][1], pair[-1][2]],
        "enu_m": {k: [round(v[0], 2), round(v[1], 2)] for k, v in pts.items()},
    }


NUM_RE = re.compile(r"1\s*7\s*[.,]\s*(\d{4,6})|7\s*8\s*[.,:]\s*(\d{4,6})")


def ocr_crosscheck(rows: list[dict], photos: Path) -> dict:
    """Re-read each overlay with Tesseract and compare against the transcription."""
    if shutil.which("tesseract") is None:
        return {"status": "NOT RUN", "reason": "tesseract not installed"}
    import cv2  # local import: only this optional step needs OpenCV

    results = {}
    for r in rows:
        stem = r["photo_id"].split("+")[-1]
        stem = stem if stem.startswith("page-") else f"page-{r['pdf_page']}_{stem}"
        img = photos / f"{stem}.png"
        if not img.exists():
            results[r["point_id"]] = {"result": "NO_IMAGE", "image": img.name}
            continue
        g = cv2.cvtColor(cv2.imread(str(img)), cv2.COLOR_BGR2GRAY)
        g = cv2.resize(g, None, fx=3, fy=3, interpolation=cv2.INTER_CUBIC)
        texts = []
        for variant in (g, 255 - g):
            tmp = photos.parent / f".ocr_{stem}.png"
            cv2.imwrite(str(tmp), variant)
            out = subprocess.run(["tesseract", str(tmp), "-", "--psm", "11"], capture_output=True, text=True).stdout
            tmp.unlink(missing_ok=True)
            texts.append(out)
        lats, lons = set(), set()
        for t in texts:
            for m in NUM_RE.finditer(t):
                if m.group(1):
                    lats.add("17." + m.group(1))
                if m.group(2):
                    lons.add("78." + m.group(2))
        lat_ok = r["printed_latitude"] in lats
        lon_ok = r["printed_longitude"] in lons
        if lat_ok and lon_ok:
            res = "AGREES"
        elif not lats and not lons:
            res = "NOT_READ"
        elif (lats and not lat_ok) or (lons and not lon_ok):
            res = "DISAGREES" if not (lat_ok or lon_ok) else "PARTIAL"
        else:
            res = "PARTIAL"
        results[r["point_id"]] = {"result": res, "ocr_latitudes": sorted(lats), "ocr_longitudes": sorted(lons)}
    counts: dict[str, int] = {}
    for v in results.values():
        counts[v["result"]] = counts.get(v["result"], 0) + 1
    return {
        "status": "RUN",
        "engine": "tesseract --psm 11, 3x upscale, normal + inverted",
        "counts": counts,
        "per_point": results,
    }


def plot(rows: list[dict], out: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    frame = load_frame()
    snap = json.loads((MAPPING_DIR / "source_data/osm/osm_snapshot_2026-11-29.json").read_text())
    nodes = {e["id"]: (e["lon"], e["lat"]) for e in snap["elements"] if e["type"] == "node"}
    ways = {e["id"]: e for e in snap["elements"] if e["type"] == "way"}
    fig, ax = plt.subplots(figsize=(7.5, 10))
    for wid, style, label in (
        (75444902, dict(fc="#f2e3c9", ec="#a0753c"), "OSM site outline (way 75444902)"),
        (1015402350, dict(fc="none", ec="#4f7f3a", ls="--"), "OSM 'VJIT Ground' (way 1015402350)"),
    ):
        xy = [to_enu(frame, *nodes[n]) for n in ways[wid]["nodes"]]
        ax.add_patch(plt.Polygon(xy, closed=True, lw=1.2, label=label, **style))
    for e in ways.values():
        t = e.get("tags", {})
        if "highway" in t:
            xy = [to_enu(frame, *nodes[n]) for n in e["nodes"] if n in nodes]
            ax.plot(*zip(*xy, strict=True), color="#8a8a8a", lw=0.8, zorder=1)
    ax.plot([], [], color="#8a8a8a", lw=0.8, label="OSM roads (context, outside campus)")
    styles = {
        "NoteCam": ("#c0392b", "o", "NoteCam fix (circle = stated accuracy)"),
        "GPS Map Camera": ("#6c3483", "s", "GPS Map Camera fix (no accuracy printed)"),
    }
    done = set()
    for r in unique_fixes(rows):
        key = "NoteCam" if r["gps_source"].startswith("NoteCam") else "GPS Map Camera"
        col, mk, lab = styles[key]
        x, y = to_enu(frame, float(r["longitude"]), float(r["latitude"]))
        ax.plot(x, y, mk, color=col, ms=5, label=None if key in done else lab, zorder=3)
        done.add(key)
        if r["horizontal_accuracy_m"] and float(r["horizontal_accuracy_m"]) <= 25:
            ax.add_patch(plt.Circle((x, y), float(r["horizontal_accuracy_m"]), fill=False, color=col, lw=0.7))
        ax.annotate(
            r["point_id"].replace("GPS-", ""), (x, y), xytext=(4, 3), textcoords="offset points", fontsize=7, color=col
        )
    ax.set_xlim(-200, 120)
    ax.set_ylim(-260, 230)
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x east [m]  (local ENU, origin 17.3455 N 78.3240 E, arbitrary)")
    ax.set_ylabel("y north [m]")
    ax.set_title("VJIT GPS camera positions (unique fixes) over OSM features", fontsize=10)
    ax.legend(loc="lower left", fontsize=7, framealpha=0.9)
    ax.text(
        0.99,
        0.005,
        "Map data (c) OpenStreetMap contributors, ODbL",
        transform=ax.transAxes,
        ha="right",
        va="bottom",
        fontsize=6,
    )
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=130, bbox_inches="tight", metadata={"Software": None})
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--csv", type=Path, default=CSV_PATH)
    ap.add_argument("--ocr", type=Path, help="directory of photo crops (local, git-ignored) for the OCR cross-check")
    ap.add_argument("--out", type=Path, default=MAPPING_DIR / "reports" / "gps_audit.json")
    ap.add_argument("--figure", type=Path, default=MAPPING_DIR / "reports" / "figures" / "gps_control_points.png")
    ap.add_argument("--no-figure", action="store_true")
    a = ap.parse_args(argv)
    with open(a.csv, newline="", encoding="utf-8") as fh:
        header = next(csv.reader(fh))
    rows = read_points(a.csv)
    issues = validate(rows, header)
    report: dict = {
        "csv": str(a.csv.relative_to(MAPPING_DIR.parent)) if a.csv.is_relative_to(MAPPING_DIR.parent) else a.csv.name,
        "validation_issues": issues,
        "spread": spread(rows),
    }
    report["by_source"] = {}
    for r in rows:
        k = r["gps_source"]
        report["by_source"][k] = report["by_source"].get(k, 0) + 1
    report["coordinate_types"] = sorted({r["coordinate_type"] for r in rows})
    if a.ocr:
        report["ocr_crosscheck"] = ocr_crosscheck(rows, a.ocr)
    elif a.out.exists():  # keep the last OCR result (needs the local raw crops to regenerate)
        old = json.loads(a.out.read_text())
        if "ocr_crosscheck" in old:
            report["ocr_crosscheck"] = old["ocr_crosscheck"]
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(report, indent=2) + "\n")
    if not a.no_figure:
        plot(rows, a.figure)
    print(
        json.dumps(
            {
                "issues": issues,
                "unique_fixes": report["spread"]["unique_position_fixes"],
                "ocr": report.get("ocr_crosscheck", {}).get("counts"),
            },
            indent=2,
        )
    )
    return 1 if issues else 0


if __name__ == "__main__":
    sys.exit(main())
