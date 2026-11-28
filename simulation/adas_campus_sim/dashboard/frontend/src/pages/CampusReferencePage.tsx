import { BarChart3, Camera, Images, X } from "lucide-react";
import { useEffect, useState } from "react";
import { Panel } from "../components/common/Panel";
import { KeyValue } from "../components/common/Stat";
import { REFERENCE_BASE, REFERENCE_IMAGES, TRAIN4_METRICS, TRAIN4_PLOTS, type ReferenceImage } from "../lib/campusReference";

function Lightbox({ image, onClose }: { image: ReferenceImage; onClose: () => void }) {
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => e.key === "Escape" && onClose();
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [onClose]);
  return (
    <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/80 p-4" role="dialog" aria-modal="true" aria-label={image.subject} onClick={onClose}>
      <figure className="max-h-full max-w-3xl" onClick={(e) => e.stopPropagation()}>
        <img src={`${REFERENCE_BASE}${image.file}`} alt={image.subject} className="max-h-[80vh] rounded border border-line-strong" />
        <figcaption className="mt-2 text-sm text-ink">
          {image.subject}
          <span className="num mt-1 block text-xs text-ink-muted">Historic model labels: {image.labels}</span>
          <span className="block text-xs text-ink-faint">
            12 Nov 2024 {image.time} · {image.kind}
          </span>
        </figcaption>
      </figure>
      <button type="button" className="btn absolute right-4 top-4" aria-label="close" onClick={onClose}>
        <X size={14} />
      </button>
    </div>
  );
}

/**
 * Real VJIT campus photos from the 2024 project, with the train4 model's boxes drawn at the time.
 * Reference material only: not live data, not simulation output, and not usable as map geometry.
 */
export function CampusReferencePage() {
  const [open, setOpen] = useState<ReferenceImage | null>(null);
  const m = TRAIN4_METRICS;
  return (
    <div className="flex flex-col gap-3" data-testid="campus-reference">
      <div className="rounded-md border border-info/50 bg-info-soft px-3 py-2 text-sm text-ink" role="note" data-testid="reference-notice">
        <strong className="font-semibold">Historical real-world reference — not live data, not simulation.</strong>{" "}
        Photos and video frames of the VJIT campus taken on 12 Nov 2024 for the original project, exported by Roboflow at 640×640, with the boxes
        of the team&apos;s train4 YOLOv8n model drawn into them at that time. The labels are model predictions, not verified ground truth. The
        images carry no GPS or scale, so they do not change the provisional simulated map.
      </div>
      <div className="grid grid-cols-1 gap-3 xl:grid-cols-12">
        <Panel title={`Campus photos (${REFERENCE_IMAGES.length})`} icon={<Images size={14} />} className="xl:col-span-8">
          <ul className="grid grid-cols-2 gap-2 md:grid-cols-3 2xl:grid-cols-4" aria-label="reference images">
            {REFERENCE_IMAGES.map((img) => (
              <li key={img.file}>
                <button type="button" className="group block w-full overflow-hidden rounded border border-line bg-surface-2 text-left" onClick={() => setOpen(img)}>
                  <img src={`${REFERENCE_BASE}${img.file}`} alt={img.subject} loading="lazy" className="aspect-square w-full object-cover transition-opacity group-hover:opacity-90" />
                  <div className="px-2 py-1.5">
                    <p className="line-clamp-2 text-xs text-ink">{img.subject}</p>
                    <p className="num mt-0.5 truncate text-[10px] text-ink-faint" title={img.labels}>
                      {img.labels}
                    </p>
                  </div>
                </button>
              </li>
            ))}
          </ul>
        </Panel>
        <div className="flex flex-col gap-3 xl:col-span-4">
          <Panel title="train4 — the model used in simulation" icon={<BarChart3 size={14} />}>
            <KeyValue k="Architecture" v={m.model} mono={false} />
            <KeyValue k="Classes / image size" v={`${m.classes} / ${m.imgsz} px`} />
            <KeyValue k="Epochs (best)" v={`${m.epochs} (${m.bestEpoch})`} />
            <KeyValue k="Precision / recall" v={`${m.precision.toFixed(3)} / ${m.recall.toFixed(3)}`} />
            <KeyValue k="mAP50 / mAP50-95" v={`${m.mAP50.toFixed(3)} / ${m.mAP50_95.toFixed(3)}`} />
            <p className="mt-2 text-[11px] text-ink-muted">{m.dataset}</p>
            <p className="mt-1 text-[11px] text-ink-faint">
              Metrics from the 2024 training run on its own validation split; they are not a real-world guarantee. The checkpoint is byte-identical
              to assets/yolo/campus_yolov8n_train4_best.pt.
            </p>
          </Panel>
          <Panel title="Why the simulation detects nothing" icon={<Camera size={14} />}>
            <p className="text-xs text-ink-muted">
              The model learned these real scenes: white blocks with blue and ochre bands, asphalt, painted black-and-yellow kerbs, hedges and
              trees. Gazebo renders flat-shaded boxes, so on the simulated camera it returns no detections (see Perception). That is a
              simulation-to-real domain gap and says nothing about real-world accuracy.
            </p>
          </Panel>
        </div>
        {TRAIN4_PLOTS.map((p) => (
          <Panel key={p.file} title={p.title} className="xl:col-span-6">
            <img src={`${REFERENCE_BASE}${p.file}`} alt={`train4 ${p.title}`} loading="lazy" className="w-full rounded bg-white" />
          </Panel>
        ))}
      </div>
      {open && <Lightbox image={open} onClose={() => setOpen(null)} />}
    </div>
  );
}
