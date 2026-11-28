/**
 * Offline replay of a recorded scenario report (test_results/*.json written by scenario_runner).
 * Only recorded quantities are reproduced: ground-truth pose every ~0.5 s, the last Nav2 plan,
 * supervisor state transitions, obstacles and the runner log. Sensor streams (camera, LiDAR,
 * ultrasonic, IMU) are NOT in the reports and are shown as "not recorded".
 */
import type { ScenarioReport } from "../types/api";
import type { XY } from "./geometry";

export interface ReplayFrame {
  t: number;
  x: number;
  y: number;
  yaw: number;
  speed: number | null;
  safetyState: string | null;
  logLines: string[];
}

export interface ReplayTrack {
  t: number[];
  x: number[];
  y: number[];
  yaw: number[];
  start: number;
  end: number;
}

/** Trajectory rows are [t, x, y, yaw] (simulation seconds, map metres, radians). */
export function buildTrack(report: ScenarioReport): ReplayTrack | null {
  const rows = report.ground_truth_trajectory.filter((r) => r.length >= 4 && r.every(Number.isFinite));
  if (rows.length === 0) return null;
  return {
    t: rows.map((r) => r[0]!),
    x: rows.map((r) => r[1]!),
    y: rows.map((r) => r[2]!),
    yaw: rows.map((r) => r[3]!),
    start: rows[0]![0]!,
    end: rows[rows.length - 1]![0]!,
  };
}

function lerpAngle(a: number, b: number, k: number): number {
  const d = Math.atan2(Math.sin(b - a), Math.cos(b - a));
  return a + d * k;
}

/** Index of the last sample with t_i <= t (binary search). */
export function sampleIndex(times: readonly number[], t: number): number {
  let lo = 0;
  let hi = times.length - 1;
  if (t <= times[0]!) return 0;
  if (t >= times[hi]!) return hi;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (times[mid]! <= t) lo = mid;
    else hi = mid;
  }
  return lo;
}

const LOG_TIME = /t=\s*([\d.]+)s/;

export function frameAt(report: ScenarioReport, track: ReplayTrack, t: number): ReplayFrame {
  const i = sampleIndex(track.t, t);
  const j = Math.min(i + 1, track.t.length - 1);
  const span = track.t[j]! - track.t[i]!;
  const k = span > 0 ? Math.min(1, Math.max(0, (t - track.t[i]!) / span)) : 0;
  const x = track.x[i]! + (track.x[j]! - track.x[i]!) * k;
  const y = track.y[i]! + (track.y[j]! - track.y[i]!) * k;
  const speed = span > 0 ? Math.hypot(track.x[j]! - track.x[i]!, track.y[j]! - track.y[i]!) / span : null;
  let safetyState: string | null = null;
  for (const [ts, state] of report.state_transitions) {
    if (ts <= t) safetyState = state;
  }
  const logLines = report.log.filter((line) => {
    const m = LOG_TIME.exec(line);
    return m ? Number(m[1]) <= t : false;
  });
  return { t, x, y, yaw: lerpAngle(track.yaw[i]!, track.yaw[j]!, k), speed, safetyState, logLines };
}

export function trailUntil(track: ReplayTrack, t: number): XY[] {
  const i = sampleIndex(track.t, t);
  const out: XY[] = [];
  for (let n = 0; n <= i; n++) out.push([track.x[n]!, track.y[n]!]);
  return out;
}

export function reportPlan(report: ScenarioReport): XY[] {
  return report.last_plan.filter((p) => p.length >= 2).map((p) => [p[0]!, p[1]!] as XY);
}
