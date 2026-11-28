import { ShieldAlert, ShieldCheck, ShieldQuestion } from "lucide-react";
import { age, fmt } from "../../lib/format";
import type { SafetyState } from "../../types/api";
import { safetyTone } from "../common/tones";
import { KeyValue } from "../common/Stat";

const BG = {
  ok: "border-ok/50 bg-ok-soft text-ok",
  info: "border-info/50 bg-info-soft text-info",
  warn: "border-warn/60 bg-warn-soft text-warn",
  fault: "border-fault/70 bg-fault-soft text-fault",
  neutral: "border-line-strong bg-surface-2 text-ink-muted",
  replay: "border-replay/60 bg-replay-soft text-replay",
};

export function SafetyStatePanel({ safety, replayState, detailed = false }: { safety: SafetyState | null; replayState?: string | null; detailed?: boolean }) {
  const state = replayState !== undefined ? replayState : safety?.state ?? null;
  const tone = replayState !== undefined ? "replay" : safetyTone(state);
  const Icon = state === null ? ShieldQuestion : tone === "ok" ? ShieldCheck : ShieldAlert;
  return (
    <div className="flex flex-col gap-2" data-testid="safety-state">
      <div className={`flex items-center gap-3 rounded-md border px-3 py-2.5 ${BG[tone]}`}>
        <Icon size={22} />
        <div>
          <div className="text-[11px] uppercase tracking-wide text-ink-faint">
            {replayState !== undefined ? "Recorded supervisor state" : "Safety supervisor (/safety/state)"}
          </div>
          <div className="num text-lg font-semibold" data-testid="safety-state-value">
            {state ?? "UNKNOWN"}
          </div>
        </div>
      </div>
      {replayState === undefined && safety && (
        <>
          {safety.reasons.length > 0 && (
            <ul className="flex flex-wrap gap-1 text-[11px]" aria-label="active reasons">
              {safety.reasons.map((r) => (
                <li key={r} className="rounded border border-line bg-surface-2 px-1.5 py-0.5 text-ink-muted">
                  {r}
                </li>
              ))}
            </ul>
          )}
          {safety.hold_reason && <p className="text-[11px] text-warn">Holding: {safety.hold_reason}</p>}
          <div>
            <KeyValue k="Stop active" v={safety.stop_active === null ? "—" : safety.stop_active ? "YES (brake)" : "no"} />
            <KeyValue k="Stop-zone obstacle" v={fmt(safety.obstacle_distance_m, 2, "m")} />
            <KeyValue k="AMCL σ (supervisor)" v={fmt(safety.localization_std_m, 2, "m")} />
            {detailed && (
              <>
                <KeyValue k="Commanded / measured" v={`${fmt(safety.commanded_speed_mps, 2)} / ${fmt(safety.measured_speed_mps, 2)} m/s`} />
                {Object.entries(safety.sensor_age_s).map(([k, v]) => (
                  <KeyValue key={k} k={`${k} age (sim)`} v={age(v)} />
                ))}
                <KeyValue k="Supervisor events" v={safety.event_count === null ? "—" : String(safety.event_count)} />
                <KeyValue k="Status stamp (sim)" v={fmt(safety.status_stamp, 1, "s")} />
              </>
            )}
          </div>
        </>
      )}
      {replayState === undefined && !safety && <p className="text-xs text-warn">No live supervisor data.</p>}
    </div>
  );
}
