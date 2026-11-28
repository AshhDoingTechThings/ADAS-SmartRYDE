import { Brain, Camera, ScanSearch } from "lucide-react";
import { CameraFeed } from "../components/camera/CameraFeed";
import { YoloDetectionsPanel } from "../components/camera/YoloDetectionsPanel";
import { Panel } from "../components/common/Panel";
import { KeyValue } from "../components/common/Stat";
import { StreamHealthTable } from "../components/sensors/StreamHealthTable";
import { useLink } from "../hooks/useLink";
import { fmt } from "../lib/format";
import { useUiStore } from "../stores/uiStore";
import { DisconnectedBanner } from "./MissionControlPage";

const PERCEPTION_STREAMS = new Set(["camera", "camera_annotated", "detections", "perception_status"]);

export function PerceptionPage() {
  const link = useLink();
  const mode = useUiStore((s) => s.mode);
  const p = link.snapshot?.perception ?? null;
  return (
    <div className="flex flex-col gap-3">
      <DisconnectedBanner />
      <div className="grid grid-cols-1 gap-3 xl:grid-cols-12">
        <Panel title="Camera / YOLO annotated stream" icon={<Camera size={14} />} className="xl:col-span-7">
          <CameraFeed />
        </Panel>
        <div className="flex flex-col gap-3 xl:col-span-5">
          <Panel title="Detections (/perception/detections)" icon={<ScanSearch size={14} />}>
            <YoloDetectionsPanel perception={p} replay={mode === "replay"} />
          </Panel>
          <Panel title="Model status (/perception/status)" icon={<Brain size={14} />}>
            {p ? (
              <>
                <KeyValue k="Available" v={p.available === null ? "unknown" : p.available ? "yes" : `no — ${p.reason}`} />
                <KeyValue k="Checkpoint" v={p.model_name ?? "—"} />
                <KeyValue k="Task" v={p.task ?? "—"} />
                <KeyValue k="Frames processed" v={p.frames_processed === null ? "—" : String(p.frames_processed)} />
                <KeyValue k="Last inference" v={fmt(p.last_inference_ms, 1, "ms")} />
                <KeyValue k="Detection frame" v={p.detection_frame ?? "—"} />
                <details className="mt-2 text-xs">
                  <summary className="cursor-pointer text-ink-muted">{p.class_names.length} classes (read from the checkpoint)</summary>
                  <p className="num mt-1 text-ink-faint">{p.class_names.join(", ")}</p>
                </details>
                <p className="mt-2 text-[11px] text-warn">{p.note}</p>
              </>
            ) : (
              <p className="text-xs text-ink-muted">No live perception status.</p>
            )}
          </Panel>
        </div>
        <Panel title="Perception stream health" className="xl:col-span-12">
          <StreamHealthTable streams={link.snapshot?.streams ?? null} filter={(s) => PERCEPTION_STREAMS.has(s.name)} />
        </Panel>
      </div>
    </div>
  );
}
