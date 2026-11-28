import { CartesianGrid, Legend, Line, LineChart, ResponsiveContainer, Tooltip, XAxis, YAxis } from "recharts";
import type { HistoryPoint } from "../../stores/telemetryStore";
import type { SeriesDef } from "./series";
import { EmptyState } from "../common/EmptyState";

/** Time series of received telemetry (gaps are drawn as gaps; missing samples are not interpolated). */
export function TelemetryChart({ history, series, height = 160 }: { history: HistoryPoint[]; series: SeriesDef[]; height?: number }) {
  if (history.length < 2) return <EmptyState title="Collecting telemetry…" detail="Charts start once live data arrives." />;
  const t0 = history[history.length - 1]!.t;
  const data = history.map((h) => ({ ...h, rel: Math.round((h.t - t0) * 10) / 10 }));
  return (
    <div style={{ height }} data-testid="telemetry-chart">
      <ResponsiveContainer width="100%" height="100%">
        <LineChart data={data} margin={{ top: 4, right: 8, bottom: 0, left: -18 }}>
          <CartesianGrid stroke="#2a313d" strokeDasharray="3 3" />
          <XAxis dataKey="rel" type="number" domain={["dataMin", 0]} tick={{ fill: "#6b7383", fontSize: 10 }} unit="s" stroke="#3a4250" />
          <YAxis tick={{ fill: "#6b7383", fontSize: 10 }} stroke="#3a4250" />
          <Tooltip
            contentStyle={{ background: "#1a1f28", border: "1px solid #3a4250", fontSize: 11 }}
            labelFormatter={(v) => `${v} s`}
            formatter={(v) => (typeof v === "number" ? v.toFixed(2) : "—")}
          />
          <Legend wrapperStyle={{ fontSize: 10, color: "#9aa3b2" }} />
          {series.map((s) => (
            <Line key={s.key} type="monotone" dataKey={s.key} name={s.label} stroke={s.color} dot={false} isAnimationActive={false} connectNulls={false} strokeWidth={1.6} />
          ))}
        </LineChart>
      </ResponsiveContainer>
    </div>
  );
}
