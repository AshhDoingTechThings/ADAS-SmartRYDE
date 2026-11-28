import { useState } from "react";
import { EmptyState } from "../common/EmptyState";
import { usePolling } from "../../hooks/usePolling";
import { fmt } from "../../lib/format";
import { api } from "../../services/api";
import type { ReportSummary } from "../../types/api";

/** Compact table of the latest committed scenario verdicts (Mission Control bottom panel). */
export function ScenarioResultsSummary() {
  const [results, setResults] = useState<ReportSummary[] | null>(null);
  const [error, setError] = useState<string | null>(null);
  usePolling(async () => {
    const res = await api.results();
    if (res.ok && res.data) setResults(res.data);
    else setError(res.error);
  }, 15_000);
  if (!results) return <EmptyState title={error ? "Results unavailable" : "Loading results…"} detail={error ?? undefined} />;
  const latest = results.filter((r) => r.source === "latest" || r.source === "dashboard");
  const passed = latest.filter((r) => r.passed).length;
  return (
    <div data-testid="results-summary">
      <p className="mb-2 text-xs text-ink-muted">
        {passed}/{latest.length} passed (simulation, provisional campus). Details in Scenario Lab.
      </p>
      <div className="grid grid-cols-2 gap-1.5 md:grid-cols-3 xl:grid-cols-4">
        {latest.map((r) => (
          <div key={`${r.source}/${r.report_id}`} className="flex items-center justify-between rounded border border-line bg-surface-2 px-2 py-1 text-xs">
            <span className="num truncate text-ink">{r.report_id}</span>
            <span className={`ml-2 font-semibold ${r.passed ? "text-ok" : "text-fault"}`}>
              {r.passed ? "PASS" : "FAIL"} <span className="num font-normal text-ink-faint">{fmt(r.sim_duration_s, 0, "s")}</span>
            </span>
          </div>
        ))}
      </div>
    </div>
  );
}
