import { History, ScanSearch } from "lucide-react";
import { fmt } from "../../lib/format";
import type { PerceptionState } from "../../types/api";
import { EmptyState } from "../common/EmptyState";

interface Props {
  perception: PerceptionState | null;
  replay?: boolean;
  compact?: boolean;
}

/** YOLO results exactly as published on /perception/detections — an empty list is shown as empty. */
export function YoloDetectionsPanel({ perception, replay = false, compact = false }: Props) {
  if (replay) {
    return <EmptyState icon={<History size={20} />} tone="replay" title="Detections not recorded" detail="Scenario reports store only the perception summary (frames processed, last counts)." />;
  }
  if (!perception || perception.available === null) {
    return <EmptyState icon={<ScanSearch size={20} />} tone="warn" title="No perception status" detail={perception?.reason || "/perception/status not received"} testId="yolo-no-status" />;
  }
  if (!perception.available) {
    return <EmptyState icon={<ScanSearch size={20} />} tone="warn" title="YOLO unavailable" detail={perception.reason} testId="yolo-unavailable" />;
  }
  const dets = [...perception.detections].sort((a, b) => b.score - a.score);
  return (
    <div className="flex flex-col gap-2" data-testid="yolo-panel">
      <div className="flex flex-wrap gap-x-4 gap-y-1 text-[11px] text-ink-faint">
        <span>model <span className="num text-ink-muted">{perception.model_name ?? "—"}</span></span>
        <span>classes <span className="num text-ink-muted">{perception.num_classes ?? "—"}</span></span>
        <span>frames <span className="num text-ink-muted">{perception.frames_processed ?? "—"}</span></span>
        <span>inference <span className="num text-ink-muted">{fmt(perception.last_inference_ms, 0, "ms")}</span></span>
      </div>
      {dets.length === 0 ? (
        <div className="rounded border border-line bg-surface-2 px-3 py-3 text-center" data-testid="yolo-empty" role="status">
          <p className="text-sm text-ink">No detections in the latest processed frame</p>
          <p className="mt-1 text-[11px] text-ink-faint">
            This is the model's real output on the Gazebo render (frame stamp {fmt(perception.detections_stamp, 2)} s). {compact ? "" : perception.note}
          </p>
        </div>
      ) : (
        <table className="w-full text-xs" data-testid="yolo-table">
          <thead className="text-left text-ink-faint">
            <tr>
              <th className="py-1 font-normal">Class</th>
              <th className="py-1 text-right font-normal">Score</th>
              <th className="py-1 text-right font-normal">Box (px)</th>
            </tr>
          </thead>
          <tbody>
            {dets.slice(0, compact ? 5 : 50).map((d, i) => (
              <tr key={i} className="border-t border-line/60">
                <td className="py-1 text-ink">{d.class_name}</td>
                <td className="num py-1 text-right">{d.score.toFixed(2)}</td>
                <td className="num py-1 text-right text-ink-muted">
                  {Math.round(d.cx)},{Math.round(d.cy)} · {Math.round(d.width)}×{Math.round(d.height)}
                </td>
              </tr>
            ))}
          </tbody>
        </table>
      )}
    </div>
  );
}
