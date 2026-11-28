import { Square, Terminal } from "lucide-react";
import { useEffect, useRef, useState } from "react";
import { useNow } from "../../hooks/useNow";
import { usePolling } from "../../hooks/usePolling";
import { duration } from "../../lib/format";
import { api } from "../../services/api";
import { useUiStore } from "../../stores/uiStore";
import type { RunLog, ScenarioRunStatus } from "../../types/api";
import { ConfirmDialog } from "../common/ConfirmDialog";
import { StatusPill, type Tone } from "../common/StatusPill";

const TONE: Record<ScenarioRunStatus["state"], Tone> = {
  idle: "neutral",
  starting: "info",
  running: "info",
  stopping: "warn",
  finished: "ok",
  failed: "fault",
  stopped: "warn",
};

export function RunConsole({ run, onChanged }: { run: ScenarioRunStatus; onChanged: () => void }) {
  const notify = useUiStore((s) => s.notify);
  const [log, setLog] = useState<RunLog | null>(null);
  const [confirm, setConfirm] = useState(false);
  const [busy, setBusy] = useState(false);
  const pre = useRef<HTMLPreElement>(null);
  const active = run.state === "running" || run.state === "starting" || run.state === "stopping";

  usePolling(async () => {
    const res = await api.runLog(300);
    if (res.ok && res.data) setLog(res.data);
  }, 2000, run.run_id !== null);

  useEffect(() => {
    pre.current?.scrollTo({ top: pre.current.scrollHeight });
  }, [log]);

  const stop = async () => {
    if (!run.scenario) return;
    setBusy(true);
    const res = await api.stopScenario(run.scenario);
    setBusy(false);
    setConfirm(false);
    notify(res.ok ? "ok" : "error", res.ok ? `Scenario ${run.scenario} stopped` : `Stop failed: ${res.error}`);
    onChanged();
  };

  const now = useNow(1000);
  const elapsed = run.started_wall_time ? (run.ended_wall_time ?? now / 1000) - run.started_wall_time : null;
  return (
    <div className="flex h-full flex-col gap-2" data-testid="run-console">
      <div className="flex flex-wrap items-center gap-2">
        <StatusPill tone={TONE[run.state]} label="Run" value={run.state.toUpperCase()} testId="run-state" />
        {run.scenario && <span className="num text-sm text-ink">{run.scenario}</span>}
        {run.passed !== null && <StatusPill tone={run.passed ? "ok" : "fault"} label="Verdict" value={run.passed ? "PASS" : "FAIL"} />}
        {elapsed !== null && <span className="num text-xs text-ink-faint">{duration(elapsed)}</span>}
        {run.pid && <span className="num text-xs text-ink-faint">pgid {run.pid}</span>}
        <button type="button" className="btn btn-danger ml-auto px-2 py-1 text-xs" disabled={!active || run.state === "stopping"} onClick={() => setConfirm(true)}>
          <Square size={12} /> Stop scenario
        </button>
      </div>
      {run.message && <p className="text-xs text-ink-muted">{run.message}</p>}
      <div className="flex min-h-40 flex-1 flex-col rounded border border-line bg-canvas">
        <div className="flex items-center gap-1.5 border-b border-line px-2 py-1 text-[11px] text-ink-faint">
          <Terminal size={12} /> run log {log?.run_id ? `(${log.run_id})` : ""} {log?.truncated ? "· last 300 lines" : ""}
        </div>
        <pre ref={pre} className="num max-h-72 flex-1 overflow-auto whitespace-pre-wrap p-2 text-[11px] leading-snug text-ink-muted" data-testid="run-log">
          {log && log.lines.length > 0 ? log.lines.join("\n") : "No run started from this dashboard session yet."}
        </pre>
      </div>
      <ConfirmDialog open={confirm} title={`Stop scenario ${run.scenario}?`} confirmLabel="Stop" tone="danger" busy={busy} onConfirm={() => void stop()} onCancel={() => setConfirm(false)}>
        <p>Sends SIGINT to the scenario's own process group (ros2 launch, Gazebo, Nav2), escalating to SIGTERM/SIGKILL only if it does not exit. No other processes are touched.</p>
      </ConfirmDialog>
    </div>
  );
}
