import { duration, fmt, shortId } from "../../lib/format";
import type { NavigationState, NavStatus } from "../../types/api";
import { EmptyState } from "../common/EmptyState";
import { KeyValue } from "../common/Stat";
import { StatusPill, type Tone } from "../common/StatusPill";

const STATUS_TONE: Record<NavStatus, Tone> = {
  unavailable: "fault",
  idle: "neutral",
  accepted: "info",
  executing: "info",
  canceling: "warn",
  succeeded: "ok",
  canceled: "warn",
  aborted: "fault",
  unknown: "neutral",
};

export function NavFeedbackPanel({ nav }: { nav: NavigationState | null }) {
  if (!nav) return <EmptyState title="No navigation telemetry" />;
  const fb = nav.feedback;
  return (
    <div className="flex flex-col gap-2" data-testid="nav-feedback">
      <div className="flex flex-wrap items-center gap-2">
        <StatusPill tone={STATUS_TONE[nav.status]} label="Goal" value={nav.status.toUpperCase()} testId="nav-status" />
        <StatusPill tone={nav.nav2_active ? "ok" : nav.nav2_active === false ? "warn" : "neutral"} label="Nav2 lifecycle" value={nav.nav2_active === null ? "unknown" : nav.nav2_active ? "active" : "inactive"} title={nav.nav2_detail} />
        <StatusPill tone={nav.action_server_ready ? "ok" : "fault"} label="navigate_to_pose" value={nav.action_server_ready ? "ready" : "down"} />
      </div>
      <div className="grid grid-cols-1 gap-x-6 sm:grid-cols-2">
        <KeyValue k="Distance remaining" v={fb ? fmt(fb.distance_remaining_m, 1, "m") : "—"} />
        <KeyValue k="ETA (Nav2 estimate)" v={fb ? duration(fb.eta_s) : "—"} />
        <KeyValue k="Navigation time" v={fb ? duration(fb.navigation_time_s) : "—"} />
        <KeyValue k="Recoveries" v={fb ? String(fb.recoveries) : "—"} />
        <KeyValue k="Active goal" v={shortId(nav.active_goal_id)} />
        <KeyValue k="Plan" v={nav.plan_points ? `${nav.plan_points} pts · ${fmt(nav.plan_length_m, 1, "m")}` : "—"} />
        <KeyValue
          k="Dashboard goal"
          v={nav.dashboard_goal ? `${nav.dashboard_goal.waypoint ?? "custom"} (${fmt(nav.dashboard_goal.x, 1)}, ${fmt(nav.dashboard_goal.y, 1)})` : "—"}
        />
        <KeyValue k="Last result" v={nav.last_result ? `${nav.last_result.status} (${shortId(nav.last_result.goal_id)})` : "—"} />
      </div>
      {!fb && nav.status === "idle" && <p className="text-[11px] text-ink-faint">No goal is executing. Feedback appears while Nav2 executes a goal (from the dashboard, RViz or a scenario).</p>}
    </div>
  );
}
