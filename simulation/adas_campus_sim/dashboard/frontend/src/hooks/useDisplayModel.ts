/**
 * One view model for the map / digital twin, from either the live link or the recorded replay.
 * `source` tells every consumer which one it is; replay values are never presented as live.
 */
import { useMemo } from "react";
import type { XY } from "../lib/geometry";
import { frameAt, reportPlan, trailUntil } from "../lib/replay";
import { useReplayStore } from "../stores/replayStore";
import { useTelemetryStore } from "../stores/telemetryStore";
import { useUiStore } from "../stores/uiStore";
import { useLink } from "./useLink";

export interface PoseXY {
  x: number;
  y: number;
  yaw: number;
}

/** Behaviour-layer geometry (live only; from the backend's behavior_geometry message). */
export interface BehaviorOverlay {
  originalRoute: XY[];
  candidates: { name: string; valid: boolean; selected: boolean; points: XY[] }[];
  tracks: { id: number; cls: string; x: number; y: number; r: number; predicted: [number, number, number] | null; primary: boolean }[];
}

export interface DisplayModel {
  source: "live" | "replay" | "none";
  pose: PoseXY | null;
  plan: XY[];
  trail: XY[];
  scanPoints: XY[];
  goal: PoseXY | null;
  obstacles: XY[][];
  safetyState: string | null;
  speed: number | null;
  simTime: number | null;
  behavior: BehaviorOverlay | null;
}

const EMPTY: DisplayModel = {
  source: "none", pose: null, plan: [], trail: [], scanPoints: [], goal: null, obstacles: [], safetyState: null,
  speed: null, simTime: null, behavior: null,
};

export function useDisplayModel(): DisplayModel {
  const mode = useUiStore((s) => s.mode);
  const link = useLink();
  const scan = useTelemetryStore((s) => s.scan);
  const plan = useTelemetryStore((s) => s.plan);
  const trail = useTelemetryStore((s) => s.trail);
  const geo = useTelemetryStore((s) => s.behaviorGeometry);
  const report = useReplayStore((s) => s.report);
  const track = useReplayStore((s) => s.track);
  const t = useReplayStore((s) => s.t);

  const replay = useMemo<DisplayModel | null>(() => {
    if (mode !== "replay" || !report || !track) return null;
    const f = frameAt(report, track, t);
    return {
      source: "replay",
      pose: { x: f.x, y: f.y, yaw: f.yaw },
      plan: reportPlan(report),
      trail: trailUntil(track, t),
      scanPoints: [],
      goal: report.goal ? { x: report.goal.x, y: report.goal.y, yaw: report.goal.yaw } : null,
      obstacles: report.obstacles.filter((o) => Array.isArray(o.poly)).map((o) => o.poly as XY[]),
      safetyState: f.safetyState,
      speed: f.speed,
      simTime: f.t,
      behavior: null,
    };
  }, [mode, report, track, t]);

  const snap = link.snapshot;
  const live = useMemo<DisplayModel | null>(() => {
    if (mode !== "live" || !snap) return null;
    const p = snap.vehicle.pose_map;
    const g = snap.navigation.dashboard_goal;
    const goalActive = g && snap.navigation.active_goal_id === g.goal_id;
    const scanFresh = scan && scan.frame === "map" && snap.streams.find((s) => s.name === "scan")?.status === "ok";
    return {
      source: "live",
      pose: p ? { x: p.x, y: p.y, yaw: p.yaw } : null,
      plan: snap.navigation.action_server_ready && plan ? plan.points : [],
      trail,
      scanPoints: scanFresh ? scan.points : [],
      goal: goalActive ? { x: g.x, y: g.y, yaw: g.yaw } : null,
      obstacles: [],
      safetyState: snap.safety.state,
      speed: snap.vehicle.speed_mps,
      simTime: snap.gazebo.sim_time_s,
      // only while the behaviour layer is live: stale geometry is never drawn
      behavior: geo && snap.behavior.available
        ? {
            originalRoute: geo.original_route,
            candidates: geo.candidates.map((c) => ({ name: c.name, valid: c.valid, selected: c.selected, points: c.points })),
            tracks: geo.tracks.map((t) => ({ id: t.id, cls: t.semantic_class, x: t.x, y: t.y, r: t.radius, predicted: t.predicted, primary: t.primary })),
          }
        : null,
    };
  }, [mode, snap, scan, plan, trail, geo]);

  return replay ?? live ?? EMPTY;
}
