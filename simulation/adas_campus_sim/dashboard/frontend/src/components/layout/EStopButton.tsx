import { OctagonX } from "lucide-react";
import { useState } from "react";
import { api } from "../../services/api";
import { useUiStore } from "../../stores/uiStore";
import { ConfirmDialog } from "../common/ConfirmDialog";

/**
 * Emergency stop. Deliberately never disabled: it does not depend on the telemetry stream
 * (it is a direct REST call to the supervisor's /safety/estop service) and stays reachable in
 * replay mode, because a simulator may still be running. Failures are reported, never hidden.
 */
export function EStopButton({ compact = false }: { compact?: boolean }) {
  const [open, setOpen] = useState(false);
  const [busy, setBusy] = useState(false);
  const notify = useUiStore((s) => s.notify);
  const mode = useUiStore((s) => s.mode);

  const fire = async () => {
    setBusy(true);
    const res = await api.safety("estop", true);
    setBusy(false);
    setOpen(false);
    if (res.data && "success" in res.data && res.data.success) notify("ok", `E-STOP: ${res.data.message}`);
    else notify("error", `E-STOP FAILED: ${res.data?.message ?? res.error ?? "unknown error"}`);
  };

  return (
    <>
      <button
        type="button"
        className={`btn btn-danger font-semibold tracking-wide ${compact ? "px-2.5" : "px-3"}`}
        onClick={() => setOpen(true)}
        aria-label="Emergency stop"
        data-testid="estop-button"
      >
        <OctagonX size={16} />
        E-STOP
      </button>
      <ConfirmDialog
        open={open}
        title="Trigger EMERGENCY STOP?"
        confirmLabel="E-STOP NOW"
        tone="danger"
        busy={busy}
        onConfirm={() => void fire()}
        onCancel={() => setOpen(false)}
      >
        <p>
          Calls <code className="num text-ink">/safety/estop</code> on the simulation safety supervisor. The supervisor latches
          EMERGENCY_STOP and brakes the simulated cart; it stays stopped until an explicit reset and re-arm.
        </p>
        {mode === "replay" && (
          <p className="mt-2 text-warn">You are viewing a replay. This acts on the LIVE simulator, if one is running.</p>
        )}
      </ConfirmDialog>
    </>
  );
}
