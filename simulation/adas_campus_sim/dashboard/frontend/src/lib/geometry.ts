/** Map-frame geometry helpers. The map frame is the GeoJSON LOCAL_ENU_METRES frame (x east, y north). */
import type { Bounds, Pose2D, VehicleGeometry } from "../types/api";

export type XY = [number, number];

/** SVG uses y down: a map point (x, y) is drawn at (x, -y). */
export const toSvg = (x: number, y: number): XY => [x, -y];

export function svgPoints(points: readonly XY[]): string {
  return points.map(([x, y]) => `${x.toFixed(2)},${(-y).toFixed(2)}`).join(" ");
}

/** Cart body outline (map frame) for a base_footprint pose: rear-axle origin, x forward. */
export function cartOutline(pose: Pick<Pose2D, "x" | "y" | "yaw">, v: VehicleGeometry): XY[] {
  const rear = -v.rear_overhang;
  const front = v.body_length - v.rear_overhang;
  const hw = v.body_width / 2;
  const nose = front - 0.25;
  const local: XY[] = [[rear, -hw], [nose, -hw], [front, -hw * 0.55], [front, hw * 0.55], [nose, hw], [rear, hw]];
  return local.map(([lx, ly]) => transform([lx, ly], pose));
}

export function transform([lx, ly]: XY, pose: Pick<Pose2D, "x" | "y" | "yaw">): XY {
  const c = Math.cos(pose.yaw);
  const s = Math.sin(pose.yaw);
  return [pose.x + c * lx - s * ly, pose.y + s * lx + c * ly];
}

/** Inverse of `transform`: map point -> frame of `pose`. */
export function inverseTransform([x, y]: XY, pose: Pick<Pose2D, "x" | "y" | "yaw">): XY {
  const dx = x - pose.x;
  const dy = y - pose.y;
  const c = Math.cos(pose.yaw);
  const s = Math.sin(pose.yaw);
  return [c * dx + s * dy, -s * dx + c * dy];
}

export interface ViewBox {
  x: number;
  y: number;
  w: number;
  h: number;
}

/** SVG viewBox (svg coordinates) covering map bounds with a margin. */
export function boundsToViewBox(b: Bounds, margin = 4): ViewBox {
  return { x: b.min_x - margin, y: -b.max_y - margin, w: b.max_x - b.min_x + 2 * margin, h: b.max_y - b.min_y + 2 * margin };
}

export function zoomViewBox(vb: ViewBox, factor: number, cx: number, cy: number, minW = 8, maxW = 400): ViewBox {
  const w = Math.min(maxW, Math.max(minW, vb.w * factor));
  const k = w / vb.w;
  const h = vb.h * k;
  return { x: cx - (cx - vb.x) * k, y: cy - (cy - vb.y) * k, w, h };
}

export function centerViewBox(vb: ViewBox, x: number, y: number): ViewBox {
  const [sx, sy] = toSvg(x, y);
  return { ...vb, x: sx - vb.w / 2, y: sy - vb.h / 2 };
}

export function pathLength(points: readonly XY[]): number {
  let total = 0;
  for (let i = 1; i < points.length; i++) {
    const a = points[i - 1]!;
    const b = points[i]!;
    total += Math.hypot(b[0] - a[0], b[1] - a[1]);
  }
  return total;
}

export function normalizeAngle(a: number): number {
  return Math.atan2(Math.sin(a), Math.cos(a));
}
