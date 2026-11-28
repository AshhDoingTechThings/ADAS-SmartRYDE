/**
 * Client-side checks on an operator-entered goal before it is sent to the backend.
 * These only catch malformed input; the backend validates the target against the
 * real keep-out mask and static map (the authoritative drivable-area check).
 */
import type { Bounds, NavGoalRequest } from "../types/api";

export interface GoalInput {
  x: string;
  y: string;
  yawDeg: string;
}

export type GoalCheck = { ok: true; request: NavGoalRequest } | { ok: false; error: string };

export function parseNumber(text: string): number | null {
  const t = text.trim();
  if (t === "" || !/^[-+]?(\d+\.?\d*|\.\d+)$/.test(t)) return null;
  const n = Number(t);
  return Number.isFinite(n) ? n : null;
}

export function checkGoalInput(input: GoalInput, bounds: Bounds | null): GoalCheck {
  const x = parseNumber(input.x);
  const y = parseNumber(input.y);
  const yawDeg = input.yawDeg.trim() === "" ? 0 : parseNumber(input.yawDeg);
  if (x === null || y === null) return { ok: false, error: "x and y must be numbers (metres, map frame)" };
  if (yawDeg === null || Math.abs(yawDeg) > 360) return { ok: false, error: "yaw must be a number between -360 and 360 degrees" };
  if (!bounds) return { ok: false, error: "map not loaded yet" };
  if (x < bounds.min_x || x > bounds.max_x || y < bounds.min_y || y > bounds.max_y) {
    return { ok: false, error: `target is outside the map (${bounds.min_x}…${bounds.max_x}, ${bounds.min_y}…${bounds.max_y} m)` };
  }
  return { ok: true, request: { x, y, yaw: (yawDeg * Math.PI) / 180 } };
}

export function checkWaypoint(name: string, allowed: readonly string[]): GoalCheck {
  if (!allowed.includes(name)) return { ok: false, error: `unknown waypoint ${name}` };
  return { ok: true, request: { waypoint: name } };
}
