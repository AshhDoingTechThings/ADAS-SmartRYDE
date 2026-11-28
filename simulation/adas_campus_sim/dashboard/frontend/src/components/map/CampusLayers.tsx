/** Static campus geometry from maps/provisional_campus_layout.geojson (nothing hard-coded here). */
import { memo } from "react";
import { svgPoints, type XY } from "../../lib/geometry";
import type { CampusGeoJson, GeoFeature } from "../../types/api";

const FILL: Record<string, string> = {
  drivable_area: "#2b3240",
  landmark_area: "#1d2a24",
  building: "#3b4352",
};

function rectCorners(cx: number, cy: number, length: number, width: number, yaw: number): XY[] {
  const c = Math.cos(yaw);
  const s = Math.sin(yaw);
  return ([[length / 2, width / 2], [-length / 2, width / 2], [-length / 2, -width / 2], [length / 2, -width / 2]] as XY[]).map(
    ([lx, ly]) => [cx + c * lx - s * ly, cy + s * lx + c * ly] as XY,
  );
}

function FeatureShape({ f }: { f: GeoFeature }) {
  const k = f.properties.kind;
  const g = f.geometry;
  if (g.type === "Polygon") {
    const ring = g.coordinates[0] ?? [];
    return (
      <polygon
        points={svgPoints(ring as XY[])}
        fill={FILL[k] ?? "#262c38"}
        stroke={k === "building" ? "#56607a" : "none"}
        strokeWidth={0.25}
        data-kind={k}
      >
        <title>{f.properties.name ?? k}</title>
      </polygon>
    );
  }
  if (g.type === "LineString") {
    const pts = svgPoints(g.coordinates as XY[]);
    const width = f.properties.width ?? 0.4;
    const stroke = k === "road" ? "#2b3240" : k === "footpath" ? "#232a26" : k === "wall" ? "#5a6170" : "#333";
    return (
      <polyline points={pts} fill="none" stroke={stroke} strokeWidth={width} strokeLinejoin="round" strokeLinecap={k === "road" ? "round" : "butt"} data-kind={k}>
        <title>{f.properties.name ?? k}</title>
      </polyline>
    );
  }
  const [x, y] = g.coordinates;
  if (k === "parked_vehicle") {
    const pts = rectCorners(x, y, f.properties.length ?? 4.2, f.properties.width ?? 1.8, f.properties.yaw ?? 0);
    return (
      <polygon points={svgPoints(pts)} fill="#4a4f5c" stroke="#6b7385" strokeWidth={0.1} data-kind={k}>
        <title>{f.properties.name ?? k}</title>
      </polygon>
    );
  }
  if (k === "tree") {
    return (
      <g data-kind={k}>
        <circle cx={x} cy={-y} r={f.properties.canopy_radius ?? 1.5} fill="#1f3b2a" opacity={0.7} />
        <circle cx={x} cy={-y} r={f.properties.radius ?? 0.3} fill="#4b6b4f" />
        <title>{f.properties.name ?? k}</title>
      </g>
    );
  }
  return (
    <circle cx={x} cy={-y} r={Math.max(0.2, f.properties.radius ?? 0.15)} fill="#8a92a3" data-kind={k}>
      <title>{f.properties.name ?? k}</title>
    </circle>
  );
}

const ORDER = ["landmark_area", "drivable_area", "road", "footpath", "building", "wall", "parked_vehicle", "tree", "pole"];

export const CampusLayers = memo(function CampusLayers({ geojson, showLabels }: { geojson: CampusGeoJson; showLabels: boolean }) {
  const sorted = [...geojson.features].sort((a, b) => ORDER.indexOf(a.properties.kind) - ORDER.indexOf(b.properties.kind));
  // Road centre lines (dashed) help orientation without implying surveyed lane markings.
  const roads = geojson.features.filter((f) => f.properties.kind === "road" && f.geometry.type === "LineString");
  const labelled = geojson.features.filter((f) => f.properties.kind === "building" || f.properties.kind === "landmark_area");
  return (
    <g>
      {sorted.map((f, i) => (
        <FeatureShape key={`${f.properties.name ?? f.properties.kind}-${i}`} f={f} />
      ))}
      {roads.map((f, i) => (
        <polyline
          key={`cl-${i}`}
          points={svgPoints((f.geometry as { coordinates: XY[] }).coordinates)}
          fill="none"
          stroke="#46506a"
          strokeWidth={0.12}
          strokeDasharray="1.2 1.6"
        />
      ))}
      {showLabels &&
        labelled.map((f, i) => {
          const ring = (f.geometry as { coordinates: XY[][] }).coordinates[0] ?? [];
          const cx = ring.reduce((a, p) => a + p[0], 0) / Math.max(1, ring.length);
          const cy = ring.reduce((a, p) => a + p[1], 0) / Math.max(1, ring.length);
          return (
            <text key={`lbl-${i}`} x={cx} y={-cy} fontSize={2.2} textAnchor="middle" fill="#8f98aa" style={{ pointerEvents: "none" }}>
              {(f.properties.name ?? "").replace(" [PLACEHOLDER]", "")}
            </text>
          );
        })}
    </g>
  );
});
