import { FileBarChart2, FlaskConical, GitCompare, Terminal } from "lucide-react";
import { useCallback, useMemo, useRef, useState } from "react";
import { EmptyState } from "../components/common/EmptyState";
import { Panel } from "../components/common/Panel";
import { ReportCompare } from "../components/scenarios/ReportCompare";
import { ReportViewer } from "../components/scenarios/ReportViewer";
import { ResultsTable } from "../components/scenarios/ResultsTable";
import { reportKey } from "../lib/reports";
import { RunConsole } from "../components/scenarios/RunConsole";
import { ScenarioCatalogList } from "../components/scenarios/ScenarioCatalogList";
import { useMapData } from "../hooks/useMapData";
import { usePolling } from "../hooks/usePolling";
import { api } from "../services/api";
import { useReplayStore } from "../stores/replayStore";
import { useUiStore } from "../stores/uiStore";
import type { ReportSummary, ScenarioCatalog, ScenarioReport } from "../types/api";

async function fetchReport(key: string): Promise<ScenarioReport | null> {
  const [source, id] = key.split("/") as [string, string];
  const res = await api.report(source, id);
  return res.ok ? res.data : null;
}

export function ScenarioLabPage({ onNavigate }: { onNavigate: (route: string) => void }) {
  const { map } = useMapData();
  const setMode = useUiStore((s) => s.setMode);
  const loadReplay = useReplayStore((s) => s.load);
  const [catalog, setCatalog] = useState<ScenarioCatalog | null>(null);
  const [catalogError, setCatalogError] = useState<string | null>(null);
  const [results, setResults] = useState<ReportSummary[]>([]);
  const [source, setSource] = useState<string>("latest");
  const [selected, setSelected] = useState<string | null>(null);
  const [compareKey, setCompareKey] = useState<string | null>(null);
  const [report, setReport] = useState<ScenarioReport | null>(null);
  const [other, setOther] = useState<ScenarioReport | null>(null);

  const refresh = useCallback(async () => {
    const [c, r] = await Promise.all([api.scenarios(), api.results()]);
    if (c.ok && c.data) {
      setCatalog(c.data);
      setCatalogError(null);
    } else setCatalogError(c.error);
    if (r.ok && r.data) setResults(r.data);
  }, []);
  const active = catalog ? ["starting", "running", "stopping"].includes(catalog.run.state) : false;
  usePolling(refresh, active ? 2000 : 10_000);

  const selectSeq = useRef(0);
  const compareSeq = useRef(0);
  const select = async (key: string) => {
    const ticket = ++selectSeq.current;
    setSelected(key);
    const r = await fetchReport(key);
    if (ticket === selectSeq.current) setReport(r);
  };
  const compare = async (key: string | null) => {
    const ticket = ++compareSeq.current;
    setCompareKey(key);
    const r = key ? await fetchReport(key) : null;
    if (ticket === compareSeq.current) setOther(r);
  };

  const sources = useMemo(() => Array.from(new Set(results.map((r) => r.source))), [results]);
  const shown = results.filter((r) => r.source === source);

  const openReplay = () => {
    if (!report) return;
    loadReplay(report);
    setMode("replay");
    onNavigate("mission");
  };

  return (
    <div className="grid grid-cols-1 gap-3 xl:grid-cols-12">
      <Panel title="Scenarios (config/scenarios.yaml)" icon={<FlaskConical size={14} />} className="xl:col-span-4" bodyClassName="p-3 max-h-[78vh] overflow-auto">
        {catalog ? <ScenarioCatalogList catalog={catalog} onChanged={() => void refresh()} /> : <EmptyState title="Scenario catalog unavailable" detail={catalogError ?? "Loading…"} />}
      </Panel>
      <div className="flex flex-col gap-3 xl:col-span-8">
        <Panel title="Current run" icon={<Terminal size={14} />}>
          {catalog ? <RunConsole run={catalog.run} onChanged={() => void refresh()} /> : <EmptyState title="Backend unreachable" />}
        </Panel>
        <Panel
          title="Results"
          icon={<FileBarChart2 size={14} />}
          actions={
            <div className="flex gap-1" role="tablist" aria-label="result source">
              {sources.map((s) => (
                <button key={s} type="button" role="tab" aria-selected={source === s} className={`rounded px-2 py-0.5 text-xs ${source === s ? "bg-info-soft text-ink" : "text-ink-muted"}`} onClick={() => setSource(s)}>
                  {s}
                </button>
              ))}
            </div>
          }
          bodyClassName="p-3 max-h-80 overflow-auto"
        >
          <ResultsTable results={shown} selected={selected} compare={compareKey} onSelect={(k) => void select(k)} onCompare={(k) => void compare(k)} />
        </Panel>
        {report && (
          <Panel title="Report" icon={<FileBarChart2 size={14} />}>
            <ReportViewer report={report} map={map} onReplay={openReplay} />
          </Panel>
        )}
        {report && other && reportKey(report.summary) !== reportKey(other.summary) && (
          <Panel title="Comparison" icon={<GitCompare size={14} />}>
            <ReportCompare a={report} b={other} />
          </Panel>
        )}
      </div>
    </div>
  );
}
