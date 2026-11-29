/** Live telemetry received over /ws/live. Nothing here is ever synthesised on the client. */
import { create } from "zustand";
import type { SocketStatus } from "../services/liveSocket";
import type { BehaviorGeometryMessage, CameraMessage, PlanMessage, ScanMessage, ServerMessage, TelemetrySnapshot, TimelineEvent } from "../types/api";

export interface CameraFrame {
  src: string;
  topic: string;
  width: number;
  height: number;
  stamp: number | null;
  receivedAt: number;
}

export interface HistoryPoint {
  t: number;
  speed: number | null;
  speedCommand: number | null;
  steeringDeg: number | null;
  obstacle: number | null;
}

export const MAX_EVENTS = 300;
export const MAX_HISTORY = 240;
const HISTORY_PERIOD_S = 0.5;
const MAX_TRAIL = 3000;

interface TelemetryState {
  connection: SocketStatus | "idle";
  reconnectAttempt: number;
  lastMessageAt: number | null;
  serverVersion: string | null;
  snapshot: TelemetrySnapshot | null;
  scan: ScanMessage | null;
  plan: PlanMessage | null;
  behaviorGeometry: BehaviorGeometryMessage | null;
  cameras: Partial<Record<CameraMessage["stream"], CameraFrame>>;
  events: TimelineEvent[];
  history: HistoryPoint[];
  trail: [number, number][];
  invalidMessages: number;
  setConnection: (status: SocketStatus, attempt: number) => void;
  apply: (msg: ServerMessage, now?: number) => void;
  noteInvalid: () => void;
  reset: () => void;
}

const initial = {
  connection: "idle" as const,
  reconnectAttempt: 0,
  lastMessageAt: null,
  serverVersion: null,
  snapshot: null,
  scan: null,
  plan: null,
  behaviorGeometry: null,
  cameras: {},
  events: [],
  history: [],
  trail: [],
  invalidMessages: 0,
};

function appendHistory(history: HistoryPoint[], s: TelemetrySnapshot): HistoryPoint[] {
  const last = history[history.length - 1];
  if (last && s.server_time - last.t < HISTORY_PERIOD_S) return history;
  const steer = s.vehicle.steering_angle_rad;
  const point: HistoryPoint = {
    t: s.server_time,
    speed: s.vehicle.speed_mps,
    speedCommand: s.vehicle.speed_command_mps,
    steeringDeg: steer === null ? null : (steer * 180) / Math.PI,
    obstacle: s.safety.obstacle_distance_m,
  };
  const next = [...history, point];
  return next.length > MAX_HISTORY ? next.slice(next.length - MAX_HISTORY) : next;
}

function appendTrail(trail: [number, number][], s: TelemetrySnapshot): [number, number][] {
  const p = s.vehicle.pose_map;
  if (!p) return trail;
  const last = trail[trail.length - 1];
  if (last && Math.hypot(p.x - last[0], p.y - last[1]) < 0.25) return trail;
  if (last && Math.hypot(p.x - last[0], p.y - last[1]) > 15) return [[p.x, p.y]]; // relocalised / new run
  const next: [number, number][] = [...trail, [p.x, p.y]];
  return next.length > MAX_TRAIL ? next.slice(next.length - MAX_TRAIL) : next;
}

export const useTelemetryStore = create<TelemetryState>()((set) => ({
  ...initial,
  setConnection: (status, attempt) =>
    set((st) => ({
      connection: status,
      reconnectAttempt: attempt,
      // Never keep showing old data as live once the link is down.
      ...(status === "open" || st.connection !== "open" ? {} : { snapshot: null, scan: null, behaviorGeometry: null, cameras: {} }),
    })),
  apply: (msg, now = Date.now()) =>
    set((st) => {
      const base = { lastMessageAt: now };
      switch (msg.type) {
        case "telemetry":
          return { ...base, snapshot: msg, history: appendHistory(st.history, msg), trail: appendTrail(st.trail, msg) };
        case "scan":
          return { ...base, scan: msg };
        case "plan":
          return { ...base, plan: msg };
        case "behavior_geometry":
          return { ...base, behaviorGeometry: msg };
        case "camera":
          return {
            ...base,
            cameras: {
              ...st.cameras,
              [msg.stream]: {
                src: `data:image/jpeg;base64,${msg.jpeg_base64}`,
                topic: msg.topic,
                width: msg.width,
                height: msg.height,
                stamp: msg.stamp,
                receivedAt: now,
              },
            },
          };
        case "event": {
          if (st.events.some((e) => e.seq === msg.event.seq)) return base;
          const events = [...st.events, msg.event];
          return { ...base, events: events.length > MAX_EVENTS ? events.slice(events.length - MAX_EVENTS) : events };
        }
        case "hello":
          return { ...base, serverVersion: msg.server_version };
        default:
          return base;
      }
    }),
  noteInvalid: () => set((st) => ({ invalidMessages: st.invalidMessages + 1 })),
  reset: () => set({ ...initial }),
}));
