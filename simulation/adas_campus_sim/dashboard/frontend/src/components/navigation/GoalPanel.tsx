import { CircleSlash, MapPin, Navigation, Send } from "lucide-react";
import { useState } from "react";
import { useControlsEnabled } from "../../hooks/useLink";
import { fmt } from "../../lib/format";
import { api } from "../../services/api";
import { useGoalDraftStore } from "../../stores/goalDraftStore";
import { useUiStore } from "../../stores/uiStore";
import type { MapMetadata } from "../../types/api";
import { ConfirmDialog } from "../common/ConfirmDialog";

interface GoalPanelProps {
  map: MapMetadata;
  activeGoal: boolean;
}

export function GoalPanel({ map, activeGoal }: GoalPanelProps) {
  const controls = useControlsEnabled();
  const notify = useUiStore((s) => s.notify);
  const { input, waypoint, error, validation, request, setField, chooseWaypoint, submit } = useGoalDraftStore();
  const [confirmOpen, setConfirmOpen] = useState(false);
  const [busy, setBusy] = useState(false);

  const send = async () => {
    if (!request) return;
    setBusy(true);
    const res = await api.sendGoal(request);
    setBusy(false);
    setConfirmOpen(false);
    if (res.data && "accepted" in res.data && res.data.accepted) notify("ok", `Nav2 accepted goal ${res.data.goal_id?.slice(0, 8)}`);
    else notify("error", `Goal not sent: ${res.data && "message" in res.data ? res.data.message : res.error}`);
  };

  const cancel = async () => {
    const res = await api.cancelGoal();
    notify(res.data?.success ? "ok" : "warn", `Cancel: ${res.data?.message ?? res.error}`);
  };

  const canSend = controls.enabled && validation?.valid === true && request !== null;
  return (
    <div className="flex flex-col gap-3" data-testid="goal-panel">
      <div>
        <h3 className="panel-title mb-1.5">Configured waypoints</h3>
        <div className="flex flex-wrap gap-1.5">
          {map.waypoints.map((w) => (
            <button
              key={w.name}
              type="button"
              className={`btn px-2 py-1 text-xs ${waypoint === w.name ? "btn-primary" : ""}`}
              onClick={() => void chooseWaypoint(w, map.waypoints)}
              title={`(${w.x}, ${w.y}) yaw ${fmt(w.yaw, 2)} rad`}
            >
              <MapPin size={12} /> {w.name}
            </button>
          ))}
        </div>
      </div>

      <form
        className="grid grid-cols-[1fr_1fr_1fr_auto] items-end gap-2"
        onSubmit={(e) => {
          e.preventDefault();
          void submit(map.bounds);
        }}
      >
        <label className="flex min-w-0 flex-col gap-1 text-[11px] text-ink-faint">
          x [m]
          <input className="input num w-full min-w-0" aria-label="goal x" value={input.x} onChange={(e) => setField("x", e.target.value)} />
        </label>
        <label className="flex min-w-0 flex-col gap-1 text-[11px] text-ink-faint">
          y [m]
          <input className="input num w-full min-w-0" aria-label="goal y" value={input.y} onChange={(e) => setField("y", e.target.value)} />
        </label>
        <label className="flex min-w-0 flex-col gap-1 text-[11px] text-ink-faint">
          yaw [°]
          <input className="input num w-full min-w-0" aria-label="goal yaw" value={input.yawDeg} onChange={(e) => setField("yawDeg", e.target.value)} />
        </label>
        <button type="submit" className="btn">
          Check
        </button>
      </form>

      {error && (
        <p className="text-xs text-fault" role="alert" data-testid="goal-error">
          {error}
        </p>
      )}
      {validation && (
        <p className={`text-xs ${validation.valid ? "text-ok" : "text-fault"}`} role="status" data-testid="goal-validation">
          {validation.valid ? "Valid target: " : "Rejected: "}
          {validation.reason}
          {validation.x !== null && ` — (${fmt(validation.x, 1)}, ${fmt(validation.y, 1)}) in ${validation.frame}`}
        </p>
      )}

      <div className="flex flex-wrap items-center gap-2">
        <button type="button" className="btn btn-primary" disabled={!canSend} onClick={() => setConfirmOpen(true)} data-testid="send-goal">
          <Send size={14} /> Send to Nav2
        </button>
        <button type="button" className="btn" disabled={!controls.enabled || !activeGoal} onClick={() => void cancel()}>
          <CircleSlash size={14} /> Cancel goal
        </button>
        {!controls.enabled && <span className="text-[11px] text-ink-faint">{controls.reason}</span>}
      </div>

      <ConfirmDialog open={confirmOpen} title="Send navigation goal?" confirmLabel="Send goal" busy={busy} onConfirm={() => void send()} onCancel={() => setConfirmOpen(false)}>
        <p className="flex items-center gap-2">
          <Navigation size={14} /> NavigateToPose → {validation?.waypoint ?? "custom target"} ({fmt(validation?.x, 1)}, {fmt(validation?.y, 1)}) in {validation?.frame}
        </p>
        <p className="mt-2">The cart moves only while the safety supervisor is armed (AUTONOMOUS_SIM). The supervisor can stop it at any time.</p>
      </ConfirmDialog>
    </div>
  );
}
