import { age, fmt } from "../../lib/format";
import type { StreamHealth } from "../../types/api";
import { EmptyState } from "../common/EmptyState";
import { StatusPill } from "../common/StatusPill";
import { streamTone } from "../common/tones";

interface Props {
  streams: StreamHealth[] | null;
  filter?: (s: StreamHealth) => boolean;
  compact?: boolean;
}

export function StreamHealthTable({ streams, filter, compact = false }: Props) {
  if (!streams) return <EmptyState title="No telemetry link" detail="Stream health is reported by the backend once connected." />;
  const rows = filter ? streams.filter(filter) : streams;
  // Event-driven topics (plan, goal feedback/status) legitimately stay silent until something happens.
  const awaiting = (s: StreamHealth) => s.status === "missing" && s.stale_after_s === 0;
  const problems = rows.filter((s) => s.status !== "ok" && !awaiting(s));
  return (
    <div data-testid="stream-health">
      {problems.length > 0 && (
        <p className="mb-2 text-xs text-warn" role="alert" data-testid="stale-warning">
          {problems.length} stream{problems.length > 1 ? "s" : ""} not healthy:{" "}
          {problems.slice(0, 6).map((p) => `${p.topic} (${p.status})`).join(", ")}
          {problems.length > 6 ? " …" : ""}
        </p>
      )}
      <table className="w-full text-xs">
        <thead className="text-left text-ink-faint">
          <tr>
            <th className="py-1 font-normal">Topic</th>
            <th className="py-1 font-normal">Status</th>
            <th className="py-1 text-right font-normal">Rate</th>
            <th className="py-1 text-right font-normal">Age</th>
            {!compact && <th className="py-1 text-right font-normal">Source stamp</th>}
            {!compact && <th className="py-1 text-right font-normal">Msgs</th>}
          </tr>
        </thead>
        <tbody>
          {rows.map((s) => (
            <tr key={s.name} className="border-t border-line/60" data-status={s.status}>
              <td className="num py-1 pr-2 text-ink" title={s.name}>{s.topic}</td>
              <td className="py-1">
                {awaiting(s) ? (
                  <StatusPill tone="neutral" label="" value="NO EVENT YET" title="event-driven topic: nothing published since the backend started" />
                ) : (
                  <StatusPill tone={streamTone(s.status)} label="" value={s.status.toUpperCase()} />
                )}
              </td>
              <td className="num py-1 text-right text-ink-muted">{s.rate_hz === null ? "—" : `${fmt(s.rate_hz, 1)} Hz`}</td>
              <td className="num py-1 text-right text-ink-muted">{age(s.age_s)}</td>
              {!compact && <td className="num py-1 text-right text-ink-faint">{fmt(s.source_stamp, 2)}</td>}
              {!compact && <td className="num py-1 text-right text-ink-faint">{s.message_count}</td>}
            </tr>
          ))}
        </tbody>
      </table>
    </div>
  );
}
