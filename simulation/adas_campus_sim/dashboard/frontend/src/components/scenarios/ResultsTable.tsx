import { fmt } from "../../lib/format";
import type { ReportSummary } from "../../types/api";
import { reportKey } from "../../lib/reports";
import { EmptyState } from "../common/EmptyState";

interface Props {
  results: ReportSummary[];
  selected: string | null;
  compare: string | null;
  onSelect: (key: string) => void;
  onCompare: (key: string | null) => void;
}


export function ResultsTable({ results, selected, compare, onSelect, onCompare }: Props) {
  if (results.length === 0) return <EmptyState title="No scenario reports found" />;
  return (
    <table className="w-full text-xs" data-testid="results-table">
      <thead className="text-left text-ink-faint">
        <tr>
          <th className="py-1 font-normal">#</th>
          <th className="py-1 font-normal">Scenario</th>
          <th className="py-1 font-normal">Source</th>
          <th className="py-1 font-normal">Verdict</th>
          <th className="py-1 text-right font-normal">Checks</th>
          <th className="py-1 text-right font-normal">Sim time</th>
          <th className="py-1 text-right font-normal">Compare</th>
        </tr>
      </thead>
      <tbody>
        {results.map((r) => {
          const key = reportKey(r);
          return (
            <tr
              key={key}
              className={`cursor-pointer border-t border-line/60 hover:bg-surface-2 ${selected === key ? "bg-info-soft" : ""}`}
              onClick={() => onSelect(key)}
              aria-selected={selected === key}
            >
              <td className="num py-1 text-ink-faint">{r.number ?? ""}</td>
              <td className="num py-1 text-ink">{r.report_id === r.scenario ? r.scenario : `${r.scenario} (${r.report_id})`}</td>
              <td className="py-1 text-ink-muted">{r.source}</td>
              <td className={`py-1 font-semibold ${r.passed ? "text-ok" : r.passed === false ? "text-fault" : "text-ink-muted"}`}>
                {r.passed === null ? "—" : r.passed ? "PASS" : "FAIL"}
              </td>
              <td className="num py-1 text-right">{r.checks_passed}/{r.checks_total}</td>
              <td className="num py-1 text-right text-ink-muted">{fmt(r.sim_duration_s, 1, "s")}</td>
              <td className="py-1 text-right" onClick={(e) => e.stopPropagation()}>
                <input type="checkbox" aria-label={`compare ${key}`} checked={compare === key} onChange={(e) => onCompare(e.target.checked ? key : null)} />
              </td>
            </tr>
          );
        })}
      </tbody>
    </table>
  );
}
