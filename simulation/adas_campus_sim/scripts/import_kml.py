#!/usr/bin/env python3
"""Import a KML/KMZ (e.g. drawn in Google Earth or exported from QGIS) into
GeoJSON, preserving provenance, and optionally convert it to the local ENU
frame used by the simulator.

  python scripts/import_kml.py maps/source/user_traced_polygon_2024-11-21.kml \
         [--datum LAT,LON]  [--out maps/source/<name>.geojson]

* The source file is only read, never modified.
* Every feature is tagged ``verified: false`` and ``kind: unclassified`` -
  a human must classify features (road / building / footpath ...) and add
  widths/heights before they can drive the world generator.
* If --datum is not given, the centroid of all vertices is used and the output
  is clearly marked as an ARBITRARY local datum (not a surveyed control point).
* Writes <out>.geojson (WGS84, RFC 7946) and <out>.enu.geojson (LOCAL_ENU_METRES).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "adas_campus_navigation"))
from adas_campus_navigation.campus_geometry import geodetic_to_enu  # noqa: E402

NS = {"kml": "http://www.opengis.net/kml/2.2"}


def _coords(text: str) -> list[list[float]]:
    out = []
    for tok in text.split():
        parts = [float(v) for v in tok.split(",")]
        out.append(parts[:3] if len(parts) >= 3 else parts[:2])
    return out


def read_kml(path: Path) -> tuple[bytes, ET.Element]:
    raw = path.read_bytes()
    if path.suffix.lower() == ".kmz":
        with zipfile.ZipFile(path) as z:
            name = next(n for n in z.namelist() if n.lower().endswith(".kml"))
            raw = z.read(name)
    return raw, ET.fromstring(raw)


def kml_to_features(root: ET.Element, source: str) -> list[dict]:
    feats = []
    for pm in root.iter(f"{{{NS['kml']}}}Placemark"):
        name = (pm.findtext("kml:name", default="", namespaces=NS) or "").strip()
        props = {"name": name, "kind": "unclassified", "verified": False, "source_file": source,
                 "note": "imported from KML; classify kind and add width/height before use"}
        for poly in pm.iter(f"{{{NS['kml']}}}Polygon"):
            ring = poly.find(".//kml:outerBoundaryIs//kml:coordinates", NS)
            if ring is not None:
                feats.append({"type": "Feature", "properties": dict(props),
                              "geometry": {"type": "Polygon", "coordinates": [_coords(ring.text)]}})
        for ls in pm.iter(f"{{{NS['kml']}}}LineString"):
            c = ls.find("kml:coordinates", NS)
            feats.append({"type": "Feature", "properties": dict(props),
                          "geometry": {"type": "LineString", "coordinates": _coords(c.text)}})
        for pt in pm.iter(f"{{{NS['kml']}}}Point"):
            c = pt.find("kml:coordinates", NS)
            feats.append({"type": "Feature", "properties": dict(props),
                          "geometry": {"type": "Point", "coordinates": _coords(c.text)[0]}})
    return feats


def _all_vertices(feats: list[dict]):
    for f in feats:
        g = f["geometry"]
        if g["type"] == "Point":
            yield g["coordinates"]
        elif g["type"] == "LineString":
            yield from g["coordinates"]
        else:
            yield from g["coordinates"][0]


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("kml", type=Path)
    ap.add_argument("--datum", default=None, help="LAT,LON of the surveyed local origin (recommended)")
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args(argv)

    raw, root = read_kml(args.kml)
    feats = kml_to_features(root, args.kml.name)
    if not feats:
        print("no Placemark geometry found")
        return 1
    verts = list(_all_vertices(feats))
    if args.datum:
        lat0, lon0 = (float(v) for v in args.datum.split(","))
        datum = {"lat": lat0, "lon": lon0, "height": 0.0, "kind": "user-supplied"}
    else:
        lat0 = sum(v[1] for v in verts) / len(verts)
        lon0 = sum(v[0] for v in verts) / len(verts)
        datum = {"lat": lat0, "lon": lon0, "height": 0.0,
                 "kind": "ARBITRARY - centroid of imported vertices, NOT a surveyed control point"}
    out = args.out or args.kml.with_suffix(".geojson")
    meta = {"title": f"Imported from {args.kml.name} (UNVERIFIED)", "coordinate_frame": "WGS84", "datum": datum,
            "source_file": args.kml.name, "source_sha256": hashlib.sha256(raw).hexdigest(), "verified": False}
    out.write_text(json.dumps({"type": "FeatureCollection", "properties": meta, "features": feats}, indent=1) + "\n")

    def enu(p):
        e, n, _ = geodetic_to_enu(p[1], p[0], 0.0, datum["lat"], datum["lon"])
        return [round(e, 3), round(n, 3)]

    enu_feats = []
    for f in feats:
        g = dict(f["geometry"])
        if g["type"] == "Point":
            g["coordinates"] = enu(g["coordinates"])
        elif g["type"] == "LineString":
            g["coordinates"] = [enu(p) for p in g["coordinates"]]
        else:
            g["coordinates"] = [[enu(p) for p in g["coordinates"][0]]]
        enu_feats.append({"type": "Feature", "properties": f["properties"], "geometry": g})
    enu_meta = dict(meta, coordinate_frame="LOCAL_ENU_METRES", units="metres east/north of datum")
    enu_out = out.with_suffix(".enu.geojson")
    enu_out.write_text(json.dumps({"type": "FeatureCollection", "properties": enu_meta, "features": enu_feats},
                                  indent=1) + "\n")
    xs = [c for f in enu_feats for c in (f["geometry"]["coordinates"][0] if f["geometry"]["type"] == "Polygon"
                                          else f["geometry"]["coordinates"])]
    ex = max(p[0] for p in xs) - min(p[0] for p in xs)
    ny = max(p[1] for p in xs) - min(p[1] for p in xs)
    print(json.dumps({"features": len(feats), "vertices": len(verts), "datum": datum,
                      "extent_east_m": round(ex, 1), "extent_north_m": round(ny, 1),
                      "wgs84_out": str(out), "enu_out": str(enu_out)}, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
