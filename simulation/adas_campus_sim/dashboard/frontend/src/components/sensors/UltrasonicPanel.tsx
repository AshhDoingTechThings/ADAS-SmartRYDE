import { fmt } from "../../lib/format";
import type { UltrasonicReading } from "../../types/api";
import { EmptyState } from "../common/EmptyState";

export function UltrasonicPanel({ readings, stopDistance = 0.6 }: { readings: UltrasonicReading[] | null; stopDistance?: number }) {
  if (!readings) return <EmptyState title="No ultrasonic data" />;
  return (
    <div className="grid grid-cols-2 gap-2" data-testid="ultrasonic-panel">
      {readings.map((r) => {
        const max = r.max_range_m ?? 4.5;
        const received = r.stamp !== null;
        const frac = r.range_m === null ? 1 : Math.min(1, r.range_m / max);
        const close = r.range_m !== null && r.range_m < stopDistance;
        return (
          <div key={r.name} className="rounded-md border border-line bg-surface-2 px-3 py-2">
            <div className="flex items-baseline justify-between">
              <span className="text-[11px] text-ink-faint">{r.name.replace("ultrasonic_", "").replace("_", " ")}</span>
              <span className={`num text-sm ${close ? "text-warn" : "text-ink"}`}>
                {!received ? "no data" : r.no_echo ? "no echo" : fmt(r.range_m, 2, "m")}
              </span>
            </div>
            <div className="mt-1.5 h-1.5 overflow-hidden rounded bg-canvas">
              <div className={`h-full ${!received ? "bg-line" : close ? "bg-warn" : "bg-ok"}`} style={{ width: `${received ? frac * 100 : 0}%` }} />
            </div>
          </div>
        );
      })}
    </div>
  );
}
