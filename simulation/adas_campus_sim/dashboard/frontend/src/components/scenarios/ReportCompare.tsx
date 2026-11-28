import type { ScenarioReport } from "../../types/api";

function num(v: unknown): string {
  if (typeof v === "number") return Number.isInteger(v) ? String(v) : v.toFixed(3);
  if (v === null || v === undefined) return "—";
  return typeof v === "string" ? v : JSON.stringify(v);
}

/** Side-by-side checks and numeric metrics of two reports (e.g. latest vs archived run). */
export function ReportCompare({ a, b }: { a: ScenarioReport; b: ScenarioReport }) {
  const checkNames = Array.from(new Set([...a.checks.map((c) => c.name), ...b.checks.map((c) => c.name)]));
  const metricNames = Array.from(new Set([...Object.keys(a.metrics), ...Object.keys(b.metrics)])).filter(
    (k) => typeof a.metrics[k] !== "object" || typeof b.metrics[k] !== "object",
  );
  const label = (r: ScenarioReport) => `${r.summary.source}/${r.summary.report_id}`;
  const cell = (r: ScenarioReport, name: string) => {
    const c = r.checks.find((x) => x.name === name);
    if (!c) return <span className="text-ink-faint">n/a</span>;
    return <span className={c.passed ? "text-ok" : "text-fault"}>{c.passed ? "PASS" : "FAIL"} <span className="num text-ink-faint">{num(c.value)}</span></span>;
  };
  return (
    <div className="flex flex-col gap-3 text-xs" data-testid="report-compare">
      <table className="w-full">
        <thead className="text-left text-ink-faint">
          <tr>
            <th className="py-1 font-normal">Check</th>
            <th className="py-1 font-normal">{label(a)}</th>
            <th className="py-1 font-normal">{label(b)}</th>
          </tr>
        </thead>
        <tbody>
          {checkNames.map((n) => {
            const ca = a.checks.find((c) => c.name === n)?.passed;
            const cb = b.checks.find((c) => c.name === n)?.passed;
            return (
              <tr key={n} className={`border-t border-line/60 ${ca !== cb ? "bg-warn-soft" : ""}`}>
                <td className="num py-1 text-ink">{n}</td>
                <td className="py-1">{cell(a, n)}</td>
                <td className="py-1">{cell(b, n)}</td>
              </tr>
            );
          })}
        </tbody>
      </table>
      <table className="w-full">
        <thead className="text-left text-ink-faint">
          <tr>
            <th className="py-1 font-normal">Metric</th>
            <th className="py-1 text-right font-normal">{label(a)}</th>
            <th className="py-1 text-right font-normal">{label(b)}</th>
          </tr>
        </thead>
        <tbody>
          {metricNames.map((k) => (
            <tr key={k} className="border-t border-line/60">
              <td className="py-1 text-ink-muted">{k}</td>
              <td className="num py-1 text-right">{num(a.metrics[k])}</td>
              <td className="num py-1 text-right">{num(b.metrics[k])}</td>
            </tr>
          ))}
        </tbody>
      </table>
    </div>
  );
}
