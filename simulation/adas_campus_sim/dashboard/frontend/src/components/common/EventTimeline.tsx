import { AlertOctagon, AlertTriangle, Info } from "lucide-react";
import { clockTime } from "../../lib/format";
import type { EventLevel, EventSource, TimelineEvent } from "../../types/api";
import { EmptyState } from "./EmptyState";

const ICON: Record<EventLevel, React.ReactNode> = {
  info: <Info size={13} className="text-info" />,
  warn: <AlertTriangle size={13} className="text-warn" />,
  error: <AlertOctagon size={13} className="text-fault" />,
};

interface EventTimelineProps {
  events: TimelineEvent[];
  sources?: EventSource[];
  levels?: EventLevel[];
  emptyText?: string;
  limit?: number;
}

export function EventTimeline({ events, sources, levels, emptyText = "No events yet", limit = 120 }: EventTimelineProps) {
  const shown = events
    .filter((e) => (!sources || sources.includes(e.source)) && (!levels || levels.includes(e.level)))
    .slice(-limit)
    .reverse();
  if (shown.length === 0) return <EmptyState title={emptyText} />;
  return (
    <ol className="divide-y divide-line/60 text-xs" aria-label="event timeline">
      {shown.map((e) => (
        <li key={e.seq} className="flex items-start gap-2 px-1 py-1.5">
          <span className="mt-0.5 shrink-0">{ICON[e.level]}</span>
          <span className="num shrink-0 text-ink-faint">{clockTime(e.wall_time)}</span>
          <span className="w-20 shrink-0 uppercase tracking-wide text-ink-faint">{e.source}</span>
          <span className={e.level === "error" ? "text-fault" : e.level === "warn" ? "text-warn" : "text-ink"}>{e.message}</span>
        </li>
      ))}
    </ol>
  );
}
