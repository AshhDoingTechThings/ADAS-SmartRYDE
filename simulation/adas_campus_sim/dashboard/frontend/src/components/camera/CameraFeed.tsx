import { CameraOff, History } from "lucide-react";
import { useState } from "react";
import { useLink } from "../../hooks/useLink";
import { useNow } from "../../hooks/useNow";
import { fmt } from "../../lib/format";
import { useTelemetryStore } from "../../stores/telemetryStore";
import { useUiStore } from "../../stores/uiStore";
import { EmptyState } from "../common/EmptyState";

const FRAME_MAX_AGE_MS = 2500;

interface CameraFeedProps {
  className?: string;
}

/** Live camera: the YOLO-annotated stream when the perception bridge publishes it, else the raw stream. */
export function CameraFeed({ className = "" }: CameraFeedProps) {
  const mode = useUiStore((s) => s.mode);
  const link = useLink();
  const now = useNow(500);
  const cameras = useTelemetryStore((s) => s.cameras);
  const [prefer, setPrefer] = useState<"camera_annotated" | "camera">("camera_annotated");

  if (mode === "replay") {
    return (
      <EmptyState
        icon={<History size={22} />}
        tone="replay"
        title="Camera not recorded"
        detail="Scenario reports contain no camera frames. Switch to Live to see /camera/image_raw."
        testId="camera-replay"
      />
    );
  }
  const sensors = link.snapshot?.sensors;
  const fresh = (stream: "camera" | "camera_annotated") => {
    const f = cameras[stream];
    const available = stream === "camera" ? sensors?.camera_available : sensors?.camera_annotated_available;
    return f && available && now - f.receivedAt < FRAME_MAX_AGE_MS ? f : null;
  };
  const annotated = fresh("camera_annotated");
  const raw = fresh("camera");
  const stream = prefer === "camera_annotated" ? (annotated ? "camera_annotated" : raw ? "camera" : null) : raw ? "camera" : annotated ? "camera_annotated" : null;
  const frame = stream ? (stream === "camera" ? raw : annotated) : null;

  if (!frame || !stream) {
    const health = link.snapshot?.streams.find((s) => s.name === "camera");
    const why = !link.live
      ? "Backend disconnected."
      : health?.status === "stale"
        ? `/camera/image_raw is stale (no frame for ${fmt(health.age_s, 1)} s).`
        : "No frames received on /camera/image_raw.";
    return <EmptyState icon={<CameraOff size={22} />} tone="warn" title="Camera stream unavailable" detail={why} testId="camera-missing" />;
  }

  return (
    <div className={`relative ${className}`} data-testid="camera-feed">
      <div className="relative w-full overflow-hidden rounded bg-black" style={{ aspectRatio: `${frame.width} / ${frame.height}` }}>
        <img src={frame.src} alt={`live frame from ${frame.topic}`} className="absolute inset-0 h-full w-full object-contain" />
      </div>
      <div className="mt-1.5 flex items-center justify-between gap-2 text-[11px] text-ink-faint">
        <span className="num truncate">
          {frame.topic} · {frame.width}×{frame.height} · stamp {fmt(frame.stamp, 2)} s
        </span>
        <div className="flex gap-1" role="radiogroup" aria-label="camera stream">
          {(["camera_annotated", "camera"] as const).map((s) => (
            <button
              key={s}
              type="button"
              role="radio"
              aria-checked={prefer === s}
              className={`rounded border px-1.5 py-0.5 ${prefer === s ? "border-info text-ink" : "border-line text-ink-faint"}`}
              onClick={() => setPrefer(s)}
            >
              {s === "camera" ? "raw" : "YOLO"}
            </button>
          ))}
        </div>
      </div>
    </div>
  );
}
