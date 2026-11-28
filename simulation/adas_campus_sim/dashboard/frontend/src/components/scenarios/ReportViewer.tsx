import { CheckCircle2, History, XCircle } from "lucide-react";
import { useMemo, useState } from "react";
import type { XY } from "../../lib/geometry";
import { reportPlan } from "../../lib/replay";
import type { MapMetadata, ScenarioReport } from "../../types/api";
import { CampusMap } from "../map/CampusMap";

function show(v: unknown): string {
  if (v === null || v === undefined) return "—";
  if (typeof v === "number") return Number.isInteger(v) ? String(v) : v.toFixed(3);
  if (typeof v === "string") return v;
  return JSON.stringify(v);
}

export function ReportViewer({ report, map, onReplay }: { report: ScenarioReport; map: MapMetadata | null; onReplay: () => void }) {
  const [tab, setTab] = useState<"checks" | "metrics" | "log" | "map">("checks");
  const trajectory = useMemo<XY[]>(() => report.ground_truth_trajectory.map((r) => [r[1] ?? 0, r[2] ?? 0] as XY), [report]);
  const last = report.ground_truth_trajectory[report.ground_truth_trajectory.length - 1];
  const obstacles = report.obstacles.filter((o) => Array.isArray(o.poly)).map((o) => o.poly as XY[]);
  return (
    <div className="flex flex-col gap-3" data-testid="report-viewer">
      <div className="flex flex-wrap items-start gap-3">
        <div className="min-w-0 flex-1">
          <div className="flex items-center gap-2">
            {report.passed ? <CheckCircle2 className="text-ok" size={18} /> : <XCircle className="text-fault" size={18} />}
            <h3 className="num text-base text-ink">{report.scenario}</h3>
            <span className={`text-sm font-semibold ${report.passed ? "text-ok" : "text-fault"}`}>{report.passed ? "PASS" : "FAIL"}</span>
            <span className="text-xs text-ink-faint">
              {report.summary.checks_passed}/{report.summary.checks_total} checks · {report.summary.source}/{report.summary.report_id} · file {report.summary.file_time}
            </span>
          </div>
          <p className="mt-1 text-xs text-ink-muted">{report.purpose}</p>
          <p className="mt-0.5 text-xs text-ink-faint">Expected: {report.expected}</p>
        </div>
        <button type="button" className="btn border-replay text-xs" onClick={onReplay}>
          <History size={14} /> Open in replay
        </button>
      </div>
      <div className="flex gap-1 border-b border-line" role="tablist">
        {(["checks", "metrics", "map", "log"] as const).map((t) => (
          <button key={t} type="button" role="tab" aria-selected={tab === t} className={`px-3 py-1.5 text-xs ${tab === t ? "border-b-2 border-info text-ink" : "text-ink-muted"}`} onClick={() => setTab(t)}>
            {t}
          </button>
        ))}
      </div>
      {tab === "checks" && (
        <table className="w-full text-xs" data-testid="report-checks">
          <thead className="text-left text-ink-faint">
            <tr>
              <th className="py-1 pr-3 font-normal">Check</th>
              <th className="py-1 pr-3 font-normal">Result</th>
              <th className="py-1 pr-3 font-normal">Value</th>
              <th className="py-1 pr-3 font-normal">Threshold</th>
            </tr>
          </thead>
          <tbody>
            {report.checks.map((c, i) => (
              <tr key={`${c.name}-${i}`} className="border-t border-line/60 align-top">
                <td className="num py-1 pr-3 text-ink">{c.name}</td>
                <td className={`py-1 pr-3 font-semibold ${c.passed ? "text-ok" : "text-fault"}`}>{c.passed ? "PASS" : "FAIL"}</td>
                <td className="num max-w-64 truncate py-1 pr-3 text-ink-muted" title={show(c.value)}>{show(c.value)}</td>
                <td className="num py-1 text-ink-faint">{show(c.threshold)}</td>
              </tr>
            ))}
          </tbody>
        </table>
      )}
      {tab === "metrics" && (
        <dl className="grid grid-cols-1 gap-x-6 gap-y-1 text-xs sm:grid-cols-2">
          {Object.entries(report.metrics).map(([k, v]) => (
            <div key={k} className="flex justify-between gap-3 border-b border-line/40 py-1">
              <dt className="text-ink-muted">{k}</dt>
              <dd className="num truncate text-right text-ink" title={show(v)}>{show(v)}</dd>
            </div>
          ))}
        </dl>
      )}
      {tab === "map" && map && (
        <div className="h-96">
          <CampusMap
            map={map}
            pose={last ? { x: last[1] ?? 0, y: last[2] ?? 0, yaw: last[3] ?? 0 } : null}
            plan={reportPlan(report)}
            trail={trajectory}
            goal={report.goal}
            obstacles={obstacles}
            source="replay"
          />
        </div>
      )}
      {tab === "log" && (
        <pre className="num max-h-80 overflow-auto whitespace-pre-wrap rounded border border-line bg-canvas p-2 text-[11px] text-ink-muted">{report.log.join("\n")}</pre>
      )}
    </div>
  );
}
