import type { DiagnosticEntry } from "../../types/api";
import { EmptyState } from "../common/EmptyState";
import { StatusPill, type Tone } from "../common/StatusPill";

const TONE: Record<DiagnosticEntry["level"], Tone> = { OK: "ok", WARN: "warn", ERROR: "fault", STALE: "warn" };

export function DiagnosticsList({ entries }: { entries: DiagnosticEntry[] | null }) {
  if (!entries || entries.length === 0) return <EmptyState title="No /diagnostics received" />;
  return (
    <ul className="divide-y divide-line/60 text-xs" data-testid="diagnostics">
      {entries.map((d) => (
        <li key={d.name} className="flex items-center gap-2 py-1.5">
          <StatusPill tone={TONE[d.level]} label="" value={d.level} />
          <span className="text-ink">{d.name}</span>
          <span className="ml-auto text-right text-ink-muted">{d.message}</span>
        </li>
      ))}
    </ul>
  );
}
