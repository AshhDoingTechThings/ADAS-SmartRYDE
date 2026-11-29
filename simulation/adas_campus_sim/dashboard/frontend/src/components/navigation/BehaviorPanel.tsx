import { CheckCircle2, CircleSlash, Footprints, XCircle } from "lucide-react";
import { fmt } from "../../lib/format";
import type { BehaviorTelemetry } from "../../types/api";
import { EmptyState } from "../common/EmptyState";
import { KeyValue } from "../common/Stat";

/** Tone of each behaviour state (decision display only; the safety supervisor stays authoritative). */
const STATE_TONE: Record<string, string> = {
  FOLLOW_GLOBAL_ROUTE: "border-ok/50 bg-ok-soft text-ok",
  GOAL_REACHED: "border-ok/50 bg-ok-soft text-ok",
  OBSTACLE_DETECTED: "border-info/50 bg-info-soft text-info",
  APPROACH_AND_REDUCE_SPEED: "border-info/50 bg-info-soft text-info",
  ASSESS_BYPASS: "border-info/50 bg-info-soft text-info",
  BYPASS_LEFT: "border-info/50 bg-info-soft text-info",
  BYPASS_RIGHT: "border-info/50 bg-info-soft text-info",
  PASSING_OBSTACLE: "border-info/50 bg-info-soft text-info",
  REJOIN_GLOBAL_ROUTE: "border-info/50 bg-info-soft text-info",
  YIELD_AND_STOP: "border-warn/60 bg-warn-soft text-warn",
  WAIT_FOR_CLEAR_PATH: "border-warn/60 bg-warn-soft text-warn",
  PROTECTIVE_STOP: "border-warn/60 bg-warn-soft text-warn",
  EMERGENCY_STOP: "border-fault/70 bg-fault-soft text-fault",
};

function activity(state: string | null): string {
  if (!state) return "—";
  if (state.startsWith("BYPASS") || state === "PASSING_OBSTACLE") return "Bypassing";
  if (state === "REJOIN_GLOBAL_ROUTE") return "Rejoining route";
  if (state === "YIELD_AND_STOP") return "Yielding";
  if (state === "WAIT_FOR_CLEAR_PATH") return "Waiting";
  if (state === "PROTECTIVE_STOP" || state === "EMERGENCY_STOP") return "Stopped by safety layer";
  if (state === "GOAL_REACHED") return "Destination reached";
  return "Following route";
}

function SideStatus({ label, text }: { label: string; text: string }) {
  const valid = text.startsWith("VALID");
  const rejected = text.startsWith("REJECTED");
  const Icon = valid ? CheckCircle2 : rejected ? XCircle : CircleSlash;
  const tone = valid ? "text-ok" : rejected ? "text-fault" : "text-ink-faint";
  return (
    <div className="flex items-start gap-1.5 text-xs" data-testid={`bypass-${label.toLowerCase()}`}>
      <Icon size={14} className={`mt-0.5 shrink-0 ${tone}`} />
      <span>
        <span className="font-semibold">{label} bypass:</span> <span className="text-ink-muted">{text || "not evaluated"}</span>
      </span>
    </div>
  );
}

/**
 * Pedestrian-aware behaviour panel. Every value comes from /behavior/state, /behavior/local_plan,
 * /perception/tracked_obstacles and /route/state through the backend; nothing is computed or assumed here.
 */
export function BehaviorPanel({ behavior, measuredSpeed }: { behavior: BehaviorTelemetry | null; measuredSpeed: number | null }) {
  if (!behavior || !behavior.available) {
    return <EmptyState title="Behaviour layer unavailable" detail={behavior?.detail ?? "No live telemetry."} testId="behavior-unavailable" />;
  }
  const b = behavior;
  const tone = STATE_TONE[b.state ?? ""] ?? "border-line-strong bg-surface-2 text-ink-muted";
  const r = b.route;
  const h = b.perception_health;
  return (
    <div className="flex flex-col gap-2 text-sm" data-testid="behavior-panel">
      <div className={`flex items-center gap-3 rounded-md border px-3 py-2 ${tone}`}>
        <Footprints size={20} />
        <div className="min-w-0">
          <div className="text-[11px] uppercase tracking-wide text-ink-faint">Behaviour state · {activity(b.state)}</div>
          <div className="num text-base font-semibold" data-testid="behavior-state">{b.state}</div>
        </div>
        <div className="ml-auto text-right text-xs">
          <div>cap {fmt(b.speed_cap_mps, 2, "m/s")}</div>
          <div className="text-ink-muted">speed {fmt(measuredSpeed, 2, "m/s")}</div>
        </div>
      </div>
      {b.explanation && (
        <p className="rounded border border-line bg-surface-2 px-2 py-1.5 text-xs leading-relaxed" data-testid="behavior-explanation">
          {b.explanation.split(" -> ").join(" → ")}
        </p>
      )}
      <div className="grid grid-cols-2 gap-x-4">
        <KeyValue k="Decision" v={b.decision ?? "—"} />
        <KeyValue k="Bypass side" v={b.bypass_side ?? "—"} />
        <KeyValue k="Supervisor" v={b.supervisor_state ?? "—"} />
        <KeyValue k="Rejoin" v={b.rejoin_status ?? "—"} />
        <KeyValue k="Obstacle in route" v={b.obstacle_in_route === null ? "—" : b.obstacle_in_route ? `yes (#${b.primary_obstacle_id ?? "?"} ${b.primary_obstacle_class ?? ""})` : "no"} />
        <KeyValue k="Obstacle distance" v={fmt(b.primary_obstacle_distance_m, 1, "m")} />
        <KeyValue k="Nav2 plan validated" v={b.nav2_plan_validated === null ? "—" : b.nav2_plan_validated ? "yes" : "no"} />
        <KeyValue k="Selected candidate" v={b.selected_candidate ?? "—"} />
      </div>
      <SideStatus label="Left" text={b.left_bypass_status} />
      <SideStatus label="Right" text={b.right_bypass_status} />
      {b.reasons.length > 0 && (
        <ul className="list-disc pl-5 text-[11px] text-ink-muted" data-testid="behavior-reasons">
          {b.reasons.slice(0, 4).map((x) => <li key={x}>{x}</li>)}
        </ul>
      )}
      {b.checklist.length > 0 && (
        <details className="text-xs" data-testid="behavior-checklist">
          <summary className="cursor-pointer text-ink-muted">
            Bypass checklist ({b.checklist.filter((c) => c.passed).length}/{b.checklist.length} passed)
          </summary>
          <ul className="mt-1 flex flex-col gap-0.5">
            {b.checklist.map((c) => (
              <li key={c.number} className="flex gap-1.5">
                {c.passed ? <CheckCircle2 size={13} className="mt-0.5 shrink-0 text-ok" /> : <XCircle size={13} className="mt-0.5 shrink-0 text-fault" />}
                <span><span className="font-semibold">{c.number}. {c.name}</span> <span className="text-ink-muted">— {c.detail}</span></span>
              </li>
            ))}
          </ul>
        </details>
      )}
      <div className="grid grid-cols-2 gap-x-4 border-t border-line pt-2">
        <KeyValue k="Route version" v={r ? `${r.route_version} (dest #${r.destination_id})` : "—"} />
        <KeyValue k="Replans" v={r ? String(r.replan_count) : "—"} />
        <KeyValue k="Progress" v={r && r.progress !== null ? `${Math.round(r.progress * 100)} %` : "—"} />
        <KeyValue k="To destination" v={fmt(r?.distance_remaining_m ?? null, 1, "m")} />
        <KeyValue k="Off original route" v={fmt(r?.deviation_from_original_m ?? null, 2, "m")} />
        <KeyValue k="Destination kept" v={r ? (r.destination_preserved ? "yes" : "NO") : "—"} />
        <KeyValue k="Geometry" v={r?.geometry_status ?? "—"} />
        <KeyValue k="Sensors" v={h ? `LiDAR ${h.lidar_ok ? "ok" : "FAIL"} · camera ${h.camera_ok ? "ok" : "FAIL"} · calib ${h.calibration_valid ? "ok" : "not valid"}` : "—"} />
      </div>
      <table className="w-full text-[11px]" data-testid="tracked-obstacles">
        <thead className="text-ink-faint">
          <tr><th className="text-left">ID</th><th className="text-left">Class</th><th className="text-left">Motion</th><th className="text-right">Dist</th><th className="text-right">In route</th></tr>
        </thead>
        <tbody>
          {b.obstacles.length === 0 && <tr><td colSpan={5} className="text-ink-faint">No tracked obstacles</td></tr>}
          {b.obstacles.slice(0, 8).map((o) => (
            <tr key={o.id} className={o.primary ? "font-semibold" : ""}>
              <td>#{o.id}</td>
              <td>{o.semantic_class}{o.sensor_conflict ? " ⚠" : ""}{o.class_source === "LIDAR_ONLY" ? " (LiDAR only)" : ""}</td>
              <td>{o.motion}</td>
              <td className="num text-right">{fmt(o.distance_m, 1, "m")}</td>
              <td className="text-right">{o.primary ? "yes" : "—"}</td>
            </tr>
          ))}
        </tbody>
      </table>
      <div className="text-[11px] text-ink-faint">
        Bypasses: {b.counters.bypasses_started ?? 0} started · {b.counters.bypasses_completed ?? 0} completed · {b.counters.bypasses_aborted ?? 0} cancelled ·{" "}
        {b.counters.bypasses_rejected ?? 0} rejected. Decisions restrict motion only; the safety supervisor remains the final authority.
      </div>
    </div>
  );
}
