/** One view model for the map: the live vehicle pose, plan, LiDAR returns and goal. */
import { useMemo } from "react";
import type { XY } from "../lib/geometry";
import { useTelemetryStore } from "../stores/telemetryStore";
import { useUiStore } from "../stores/uiStore";
import { useLink } from "./useLink";

export interface PoseXY {
  x: number;
  y: number;
  yaw: number;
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
}

const EMPTY: DisplayModel = {
  source: "none", pose: null, plan: [], trail: [], scanPoints: [], goal: null, obstacles: [], safetyState: null,
  speed: null, simTime: null,
};

export function useDisplayModel(): DisplayModel {
  const mode = useUiStore((s) => s.mode);
  const link = useLink();
  const scan = useTelemetryStore((s) => s.scan);
  const plan = useTelemetryStore((s) => s.plan);
  const trail = useTelemetryStore((s) => s.trail);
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
    };
  }, [mode, snap, scan, plan, trail]);

  return live ?? EMPTY;
}
