import { Power, PowerOff, RotateCcw } from "lucide-react";
import { useState } from "react";
import { useControlsEnabled } from "../../hooks/useLink";
import { api } from "../../services/api";
import { useUiStore } from "../../stores/uiStore";
import type { SafetyCommand, SafetyCommandResult, SafetyState } from "../../types/api";
import { ConfirmDialog } from "../common/ConfirmDialog";
import { EStopButton } from "../layout/EStopButton";

const COPY: Record<Exclude<SafetyCommand, "estop">, { title: string; body: string; label: string; service: string }> = {
  arm: {
    title: "Arm autonomous simulation?",
    body: "Requests AUTONOMOUS_SIM from the supervisor. Nav2 commands then reach the simulated cart (speed-capped). The supervisor refuses if its interlocks are not satisfied (e.g. E-stop latched, sensor fault, localization degraded).",
    label: "Arm",
    service: "/safety/arm_autonomous",
  },
  disarm: { title: "Disarm?", body: "Requests DISARMED: the supervisor commands zero speed and brakes.", label: "Disarm", service: "/safety/disarm" },
  reset_estop: {
    title: "Reset emergency stop?",
    body: "Requests RESET of a latched EMERGENCY_STOP / SENSOR_FAULT. The supervisor returns to DISARMED (re-arming is a separate step) and refuses while the fault condition persists.",
    label: "Reset",
    service: "/safety/reset",
  },
};

export function SafetyControls({ safety }: { safety: SafetyState | null }) {
  const controls = useControlsEnabled();
  const notify = useUiStore((s) => s.notify);
  const [pending, setPending] = useState<Exclude<SafetyCommand, "estop"> | null>(null);
  const [busy, setBusy] = useState(false);
  const [last, setLast] = useState<SafetyCommandResult | null>(null);

  const run = async () => {
    if (!pending) return;
    setBusy(true);
    const res = await api.safety(pending, true);
    setBusy(false);
    setPending(null);
    if (res.data && "called" in res.data) {
      setLast(res.data);
      notify(res.data.success ? "ok" : "warn", `${res.data.service}: ${res.data.success ? "OK" : "refused"} — ${res.data.message}`);
    } else {
      notify("error", `Safety command failed: ${res.error}`);
    }
  };

  const ready = safety?.services_ready ?? {};
  const btn = (cmd: Exclude<SafetyCommand, "estop">, icon: React.ReactNode, extra = "") => (
    <button type="button" className={`btn ${extra}`} disabled={!controls.enabled} onClick={() => setPending(cmd)} title={COPY[cmd].service} data-testid={`safety-${cmd}`}>
      {icon} {COPY[cmd].label}
      {controls.enabled && ready[cmd] === false && <span className="text-[10px] text-warn">(service down)</span>}
    </button>
  );
  return (
    <div className="flex flex-col gap-2" data-testid="safety-controls">
      <div className="flex flex-wrap gap-2">
        {btn("arm", <Power size={14} />, "btn-primary")}
        {btn("disarm", <PowerOff size={14} />)}
        {btn("reset_estop", <RotateCcw size={14} />)}
        <EStopButton />
      </div>
      {!controls.enabled && <p className="text-[11px] text-ink-faint">{controls.reason}. E-STOP stays available.</p>}
      {last && (
        <p className={`text-[11px] ${last.success ? "text-ok" : "text-warn"}`} data-testid="safety-last-result">
          Last: {last.service} → {last.success ? "OK" : "refused"} — “{last.message}”
        </p>
      )}
      <ConfirmDialog
        open={pending !== null}
        title={pending ? COPY[pending].title : ""}
        confirmLabel={pending ? COPY[pending].label : ""}
        tone={pending === "reset_estop" ? "danger" : "primary"}
        busy={busy}
        onConfirm={() => void run()}
        onCancel={() => setPending(null)}
      >
        {pending && (
          <>
            <p>{COPY[pending].body}</p>
            <p className="num mt-2 text-ink">std_srvs/Trigger {COPY[pending].service}</p>
          </>
        )}
      </ConfirmDialog>
    </div>
  );
}
