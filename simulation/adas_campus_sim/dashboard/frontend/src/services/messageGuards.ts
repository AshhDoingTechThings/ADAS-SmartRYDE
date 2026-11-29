/**
 * Runtime validation of WebSocket messages. The socket is a trust boundary for the UI:
 * malformed or unexpected messages are dropped (and counted) instead of crashing panels.
 */
import type { ServerMessage } from "../types/api";

const MAX_MESSAGE_CHARS = 2_000_000;

const isObj = (v: unknown): v is Record<string, unknown> => typeof v === "object" && v !== null && !Array.isArray(v);
const isNum = (v: unknown): v is number => typeof v === "number" && Number.isFinite(v);
const isNumOrNull = (v: unknown) => v === null || isNum(v);
const isStr = (v: unknown): v is string => typeof v === "string";

function isPointList(v: unknown): boolean {
  return Array.isArray(v) && v.every((p) => Array.isArray(p) && p.length === 2 && isNum(p[0]) && isNum(p[1]));
}

const CHECKS: Record<string, (m: Record<string, unknown>) => boolean> = {
  telemetry: (m) =>
    isNum(m.seq) && m.simulation_only === true && m.mode === "live" &&
    ["ros", "gazebo", "vehicle", "safety", "navigation", "perception", "sensors", "behavior", "scenario"].every((k) => isObj(m[k])) &&
    Array.isArray(m.streams),
  scan: (m) => isNum(m.seq) && isStr(m.frame) && isPointList(m.points) && isNum(m.range_max) && isNumOrNull(m.stamp),
  camera: (m) =>
    (m.stream === "camera" || m.stream === "camera_annotated") && isStr(m.jpeg_base64) && isNum(m.width) &&
    isNum(m.height) && /^[A-Za-z0-9+/=]*$/.test((m.jpeg_base64 as string).slice(0, 64)),
  plan: (m) => isNum(m.seq) && isStr(m.frame) && isPointList(m.points) && isNum(m.length_m),
  behavior_geometry: (m) =>
    isNum(m.seq) && m.frame === "map" && isPointList(m.original_route) && Array.isArray(m.candidates) &&
    (m.candidates as unknown[]).every((c) => isObj(c) && isStr(c.name) && typeof c.valid === "boolean" && isPointList(c.points)) &&
    Array.isArray(m.tracks) &&
    (m.tracks as unknown[]).every((t) => isObj(t) && isNum(t.id) && isNum(t.x) && isNum(t.y) && isNum(t.radius)),
  event: (m) => isObj(m.event) && isNum(m.event.seq) && isStr(m.event.message) &&
    ["info", "warn", "error"].includes(m.event.level as string),
  hello: (m) => m.simulation_only === true && isStr(m.server_version),
  pong: (m) => isNum(m.server_time),
  error: (m) => isStr(m.message),
};

export function parseServerMessage(raw: unknown): ServerMessage | null {
  if (typeof raw !== "string" || raw.length > MAX_MESSAGE_CHARS) return null;
  let data: unknown;
  try {
    data = JSON.parse(raw);
  } catch {
    return null;
  }
  if (!isObj(data) || !isStr(data.type)) return null;
  const check = CHECKS[data.type];
  if (!check || !check(data)) return null;
  return data as unknown as ServerMessage;
}
