import { fmt } from "../../lib/format";
import { frameAt } from "../../lib/replay";
import { useReplayStore } from "../../stores/replayStore";
import { EmptyState } from "../common/EmptyState";
import { Stat } from "../common/Stat";

/** What a scenario report actually recorded at the current replay time (nothing more). */
export function ReplaySummary() {
  const { report, track, t } = useReplayStore();
  if (!report || !track) return <EmptyState tone="replay" title="No recorded run loaded" detail="Open a report in Scenario Lab and choose “Open in replay”." testId="replay-empty" />;
  const f = frameAt(report, track, t);
  return (
    <div className="flex flex-col gap-2" data-testid="replay-summary">
      <div className="grid grid-cols-2 gap-2 xl:grid-cols-4">
        <Stat label="Sim time (recorded)" value={fmt(f.t, 1)} unit="s" tone="replay" />
        <Stat label="Speed (from ground truth)" value={fmt(f.speed, 2)} unit="m/s" tone="replay" />
        <Stat label="Pose (ground truth)" value={`${fmt(f.x, 1)}, ${fmt(f.y, 1)}`} tone="replay" />
        <Stat label="Supervisor state" value={f.safetyState ?? "—"} tone="replay" />
      </div>
      <pre className="num max-h-40 overflow-auto whitespace-pre-wrap rounded border border-replay/30 bg-canvas p-2 text-[11px] text-ink-muted">
        {f.logLines.slice(-12).join("\n") || "(no runner log lines yet at this time)"}
      </pre>
      <p className="text-[11px] text-ink-faint">Recorded: ground-truth pose every ~0.5 s, last Nav2 plan, supervisor transitions, runner log. Sensor streams are not part of the reports.</p>
    </div>
  );
}
