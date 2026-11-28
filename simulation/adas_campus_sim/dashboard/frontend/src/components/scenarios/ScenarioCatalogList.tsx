import { FlaskConical, Play } from "lucide-react";
import { useState } from "react";
import { useUiStore } from "../../stores/uiStore";
import { api } from "../../services/api";
import type { ScenarioCatalog, ScenarioInfo } from "../../types/api";
import { ConfirmDialog } from "../common/ConfirmDialog";

export function ScenarioCatalogList({ catalog, onChanged }: { catalog: ScenarioCatalog; onChanged: () => void }) {
  const mode = useUiStore((s) => s.mode);
  const notify = useUiStore((s) => s.notify);
  const [pending, setPending] = useState<ScenarioInfo | null>(null);
  const [gui, setGui] = useState(false);
  const [busy, setBusy] = useState(false);
  const run = catalog.run;
  const active = run.state === "starting" || run.state === "running" || run.state === "stopping";
  const disabledReason = mode === "replay" ? "Replay mode — live controls are disabled" : !run.enabled ? run.disabled_reason : active ? `${run.scenario} is ${run.state}` : "";

  const start = async () => {
    if (!pending) return;
    setBusy(true);
    const res = await api.startScenario(pending.name, gui);
    setBusy(false);
    setPending(null);
    if (res.ok) notify("ok", `Scenario ${pending.name} launched`);
    else notify("error", `Scenario not started: ${res.error}`);
    onChanged();
  };

  return (
    <div className="flex flex-col gap-2" data-testid="scenario-catalog">
      {disabledReason && <p className="rounded border border-line bg-surface-2 px-2 py-1.5 text-[11px] text-ink-muted">Starting disabled: {disabledReason}</p>}
      <ul className="flex flex-col gap-1.5">
        {catalog.scenarios.map((s) => (
          <li key={s.name} className="rounded-md border border-line bg-surface-2 px-3 py-2">
            <div className="flex items-start gap-2">
              <span className="num mt-0.5 w-7 shrink-0 text-xs text-ink-faint">#{s.number}</span>
              <div className="min-w-0 flex-1">
                <div className="flex items-center gap-2">
                  <span className="num text-sm text-ink">{s.name}</span>
                  {s.fault && <span className="rounded bg-warn-soft px-1.5 text-[10px] text-warn">fault: {s.fault}</span>}
                  {s.has_pedestrian && <span className="rounded bg-info-soft px-1.5 text-[10px] text-info">pedestrian</span>}
                  {s.obstacle_count > 0 && <span className="rounded bg-surface-3 px-1.5 text-[10px] text-ink-muted">{s.obstacle_count} obstacle</span>}
                </div>
                <p className="mt-0.5 text-xs text-ink-muted">{s.purpose}</p>
              </div>
              <button
                type="button"
                className="btn shrink-0 px-2 py-1 text-xs"
                disabled={Boolean(disabledReason)}
                onClick={() => setPending(s)}
                aria-label={`start ${s.name}`}
              >
                <Play size={12} /> Run
              </button>
            </div>
          </li>
        ))}
      </ul>
      <ConfirmDialog
        open={pending !== null}
        title={`Run scenario ${pending?.name ?? ""}?`}
        confirmLabel="Launch scenario"
        busy={busy}
        onConfirm={() => void start()}
        onCancel={() => setPending(null)}
      >
        <p className="flex items-center gap-2">
          <FlaskConical size={14} /> {pending?.purpose}
        </p>
        <p className="mt-2">
          Launches <code className="num">campus_sim.launch.py scenario:={pending?.name}</code> headless (Gazebo, Nav2, scenario_runner). The scenario
          runner arms the simulated cart itself. Expected: {pending?.expected}
        </p>
        <label className="mt-3 flex items-center gap-2 text-ink">
          <input type="checkbox" checked={gui} onChange={(e) => setGui(e.target.checked)} /> also open the Gazebo GUI
        </label>
      </ConfirmDialog>
    </div>
  );
}
