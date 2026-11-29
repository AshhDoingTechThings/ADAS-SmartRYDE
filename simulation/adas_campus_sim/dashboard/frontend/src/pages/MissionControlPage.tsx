import { Activity, Camera, Footprints, Gauge, Map as MapIcon, ScanSearch, Shield } from "lucide-react";
import { useState } from "react";
import { CameraFeed } from "../components/camera/CameraFeed";
import { YoloDetectionsPanel } from "../components/camera/YoloDetectionsPanel";
import { EmptyState } from "../components/common/EmptyState";
import { EventTimeline } from "../components/common/EventTimeline";
import { Panel } from "../components/common/Panel";
import { CampusMap } from "../components/map/CampusMap";
import { BehaviorPanel } from "../components/navigation/BehaviorPanel";
import { NavFeedbackPanel } from "../components/navigation/NavFeedbackPanel";
import { SafetyStatePanel } from "../components/safety/SafetyStatePanel";
import { StreamHealthTable } from "../components/sensors/StreamHealthTable";
import { ReplaySummary } from "../components/vehicle/ReplaySummary";
import { VehicleTelemetry } from "../components/vehicle/VehicleTelemetry";
import { useDisplayModel } from "../hooks/useDisplayModel";
import { useLink } from "../hooks/useLink";
import { useMapData } from "../hooks/useMapData";
import { useTelemetryStore } from "../stores/telemetryStore";
import { useUiStore } from "../stores/uiStore";
import { ScenarioResultsSummary } from "../components/scenarios/ScenarioResultsSummary";

const TABS = ["Timeline", "Navigation", "Sensor health", "Scenario results", "Errors"] as const;

export function DisconnectedBanner() {
  const link = useLink();
  const mode = useUiStore((s) => s.mode);
  if (mode === "replay" || link.live) return null;
  return (
    <div className="mb-3 rounded-md border border-fault/60 bg-fault-soft px-3 py-2 text-sm text-fault" role="alert" data-testid="disconnected-banner">
      Backend disconnected — no live telemetry is shown.{" "}
      {link.connection === "connecting" ? "Connecting…" : `Reconnecting (attempt ${link.attempt}).`} Start it with{" "}
      <code className="num text-ink">scripts/start_dashboard.sh</code>, or switch to Replay.
    </div>
  );
}

export function MissionControlPage() {
  const mode = useUiStore((s) => s.mode);
  const link = useLink();
  const { map, state, error } = useMapData();
  const model = useDisplayModel();
  const events = useTelemetryStore((s) => s.events);
  const [tab, setTab] = useState<(typeof TABS)[number]>("Timeline");
  const s = link.snapshot;

  return (
    <div className="flex flex-col gap-3">
      <DisconnectedBanner />
      <div className="grid grid-cols-1 gap-3 2xl:grid-cols-12 xl:grid-cols-12">
        <Panel title="Campus map" icon={<MapIcon size={14} />} className="xl:col-span-8" bodyClassName="p-2 h-[56vh]">
          {map ? (
            <CampusMap map={map} pose={model.pose} plan={model.plan} trail={model.trail} scanPoints={model.scanPoints} goal={model.goal} obstacles={model.obstacles} behavior={model.behavior} source={model.source} />
          ) : (
            <EmptyState title={state === "loading" ? "Loading campus map…" : "Campus map unavailable"} detail={error ?? "Waiting for the backend (/api/map)."} tone={state === "error" ? "warn" : "neutral"} />
          )}
        </Panel>
        <div className="flex flex-col gap-3 xl:col-span-4">
          <Panel title="Camera" icon={<Camera size={14} />}>
            <CameraFeed />
          </Panel>
          <Panel title="YOLOv8 detections" icon={<ScanSearch size={14} />}>
            <YoloDetectionsPanel perception={s?.perception ?? null} replay={mode === "replay"} compact />
          </Panel>
          <Panel title="Safety" icon={<Shield size={14} />}>
            <SafetyStatePanel safety={s?.safety ?? null} {...(mode === "replay" ? { replayState: model.safetyState } : {})} />
          </Panel>
        </div>
        {mode === "live" && (
          <Panel title="Pedestrian-aware behaviour" icon={<Footprints size={14} />} className="xl:col-span-12">
            <BehaviorPanel behavior={s?.behavior ?? null} measuredSpeed={s?.vehicle.speed_mps ?? null} />
          </Panel>
        )}
        <Panel title={mode === "replay" ? "Recorded run" : "Vehicle telemetry"} icon={<Gauge size={14} />} className="xl:col-span-8">
          {mode === "replay" ? <ReplaySummary /> : <VehicleTelemetry vehicle={s?.vehicle ?? null} maxSpeed={map?.vehicle.max_speed ?? null} />}
        </Panel>
        <Panel title="Active warnings" icon={<Activity size={14} />} className="xl:col-span-4">
          <EventTimeline events={events} levels={["warn", "error"]} emptyText="No warnings or errors" limit={6} />
        </Panel>
      </div>

      <Panel
        title="Operations"
        actions={
          <div className="flex gap-1" role="tablist">
            {TABS.map((t) => (
              <button key={t} type="button" role="tab" aria-selected={tab === t} className={`rounded px-2 py-0.5 text-xs ${tab === t ? "bg-info-soft text-ink" : "text-ink-muted hover:text-ink"}`} onClick={() => setTab(t)}>
                {t}
              </button>
            ))}
          </div>
        }
        bodyClassName="p-3 max-h-80 overflow-auto"
      >
        {tab === "Timeline" && <EventTimeline events={events} />}
        {tab === "Navigation" && <NavFeedbackPanel nav={s?.navigation ?? null} />}
        {tab === "Sensor health" && <StreamHealthTable streams={s?.streams ?? null} compact />}
        {tab === "Scenario results" && <ScenarioResultsSummary />}
        {tab === "Errors" && <EventTimeline events={events} sources={["ros", "backend", "stream"]} levels={["warn", "error"]} emptyText="No ROS/backend errors" />}
      </Panel>
    </div>
  );
}
