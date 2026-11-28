import { inverseTransform, type XY } from "../../lib/geometry";
import type { ScanMessage, SensorGeometry } from "../../types/api";
import { EmptyState } from "../common/EmptyState";

/**
 * Sensor-centred view of the latest /scan (x forward = up). The backend sends returns in the
 * map frame together with the laser pose it used, so they are rotated back into the laser frame.
 */
export function LidarPolarView({ scan, sensors, fresh }: { scan: ScanMessage | null; sensors: SensorGeometry | null; fresh: boolean }) {
  if (!scan || !fresh) return <EmptyState title="No fresh LiDAR scan" detail="/scan missing or stale" tone="warn" testId="lidar-missing" />;
  const R = sensors?.lidar_range_max ?? scan.range_max ?? 12;
  const pts: XY[] = scan.frame === "map" && scan.laser_pose ? scan.points.map((p) => inverseTransform(p, scan.laser_pose!)) : scan.points;
  const aMin = sensors?.lidar_angle_min ?? -Math.PI;
  const aMax = sensors?.lidar_angle_max ?? Math.PI;
  const arc = (r: number) => {
    const x1 = r * Math.sin(-aMin);
    const y1 = -r * Math.cos(aMin);
    const x2 = r * Math.sin(-aMax);
    const y2 = -r * Math.cos(aMax);
    return `M 0 0 L ${x1} ${y1} A ${r} ${r} 0 1 0 ${x2} ${y2} Z`;
  };
  return (
    <svg viewBox={`${-R} ${-R} ${2 * R} ${2 * R}`} className="mx-auto aspect-square w-full max-w-80" role="img" aria-label="LiDAR scan, sensor frame" data-testid="lidar-view">
      <path d={arc(R)} fill="#141820" stroke="#2a313d" strokeWidth={R / 200} />
      {[0.25, 0.5, 0.75].map((f) => (
        <circle key={f} r={R * f} fill="none" stroke="#2a313d" strokeWidth={R / 300} />
      ))}
      {/* sensor frame: +x forward drawn up, +y left drawn left */}
      {pts.map(([x, y], i) => (
        <circle key={i} cx={-y} cy={-x} r={R / 160} fill="#f0a534" />
      ))}
      <path d={`M 0 ${-R / 20} L ${R / 40} ${R / 40} L ${-R / 40} ${R / 40} Z`} fill="#4c8dff" />
      <text x={-R + R / 30} y={R - R / 30} fontSize={R / 18} fill="#6b7383">
        {pts.length} returns · {R} m
      </text>
    </svg>
  );
}
