import { ShieldOff } from "lucide-react";

/** Persistent simulation notice (always visible). */
export function SimulationNotice() {
  return (
    <div className="flex items-center justify-center gap-2 bg-warn-soft px-3 py-1 text-[11px] font-semibold tracking-wider text-warn" role="note" data-testid="simulation-notice">
      <ShieldOff size={13} />
      SIMULATION ONLY — REAL HARDWARE OUTPUTS DISABLED
    </div>
  );
}
