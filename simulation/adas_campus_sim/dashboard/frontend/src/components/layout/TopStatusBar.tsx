import { useLink } from "../../hooks/useLink";
import { fmt } from "../../lib/format";
import { useUiStore } from "../../stores/uiStore";
import { StatusPill, type Tone } from "../common/StatusPill";
import { safetyTone } from "../common/tones";
import { EStopButton } from "./EStopButton";

function rosPill(state: string | undefined, live: boolean): { tone: Tone; value: string } {
  if (!live) return { tone: "fault", value: "no backend" };
  switch (state) {
    case "connected":
      return { tone: "ok", value: "connected" };
    case "no_peers":
      return { tone: "warn", value: "no simulator" };
    case "starting":
      return { tone: "info", value: "starting" };
    default:
      return { tone: "fault", value: "unavailable" };
  }
}

export function TopStatusBar() {
  const link = useLink();
  const mode = useUiStore((s) => s.mode);
  const s = link.snapshot;
  const ros = rosPill(s?.ros.state, link.live);
  const nav = s?.navigation;
  const NAV_TONE: Record<string, Tone> = { idle: "ok", succeeded: "ok", accepted: "info", executing: "info", canceling: "warn", canceled: "warn", aborted: "fault" };
  const navTone: Tone = !nav || !nav.action_server_ready ? "fault" : NAV_TONE[nav.status] ?? "neutral";
  const navValue = !nav ? "—" : !nav.action_server_ready ? "unavailable" : nav.status;
  const perc = s?.perception;
  const percTone: Tone = perc?.available ? "ok" : perc?.available === false ? "warn" : "fault";
  const percValue = perc?.available ? `${perc.detections.length} det` : perc?.available === false ? "unavailable" : "no data";

  return (
    <header className="flex flex-wrap items-center gap-x-3 gap-y-2 border-b border-line bg-surface px-4 py-2" data-testid="top-status-bar">
      <div className="mr-2 flex items-baseline gap-2">
        <span className="text-sm font-semibold tracking-wide text-ink">ADAS-SmartRYDE</span>
        <span className="text-xs text-ink-faint">Mission Control</span>
      </div>
      <div className="flex flex-1 flex-wrap items-center gap-1.5">
        {mode === "replay" && <StatusPill tone="replay" label="Mode" value="REPLAY" testId="pill-mode" />}
        {mode === "live" && <StatusPill tone="info" label="Mode" value="LIVE" testId="pill-mode" />}
        <StatusPill
          tone={link.live ? "ok" : link.connection === "connecting" ? "info" : "fault"}
          label="Backend"
          value={link.live ? "linked" : link.connection === "connecting" ? "connecting" : `retry ${link.attempt}`}
          testId="pill-backend"
        />
        <StatusPill tone={ros.tone} label="ROS 2" value={ros.value} title={s?.ros.detail} testId="pill-ros" />
        <StatusPill
          tone={s?.gazebo.connected ? "ok" : "fault"}
          label="Gazebo"
          value={s?.gazebo.connected ? `t=${fmt(s.gazebo.sim_time_s, 1)}s` : "offline"}
          title={s?.gazebo.detail}
          testId="pill-gazebo"
        />
        <StatusPill tone={s ? navTone : "fault"} label="Nav2" value={navValue} title={nav?.nav2_detail} testId="pill-nav2" />
        <StatusPill tone={s ? percTone : "fault"} label="Perception" value={percValue} title={perc?.reason} testId="pill-perception" />
        <StatusPill
          tone={safetyTone(s?.safety.state)}
          label="Safety"
          value={s?.safety.state ?? "unknown"}
          title={s?.safety.reasons.join(", ")}
          testId="pill-safety"
        />
      </div>
      <span className="rounded border border-warn/60 bg-warn-soft px-2 py-0.5 text-[11px] font-semibold tracking-wide text-warn" data-testid="sim-only-badge">
        SIMULATION ONLY
      </span>
      <EStopButton compact />
    </header>
  );
}
