import { Box, Gauge } from "lucide-react";
import { EmptyState } from "../components/common/EmptyState";
import { Panel } from "../components/common/Panel";
import { KeyValue } from "../components/common/Stat";
import { DigitalTwinView } from "../components/map/DigitalTwinView";
import { BehaviorPanel } from "../components/navigation/BehaviorPanel";
import { useDisplayModel } from "../hooks/useDisplayModel";
import { useLink } from "../hooks/useLink";
import { useMapData } from "../hooks/useMapData";
import { deg, fmt } from "../lib/format";
import { DisconnectedBanner } from "./MissionControlPage";

export default function DigitalTwinPage() {
  const { map, error } = useMapData();
  const model = useDisplayModel();
  const link = useLink();
  const s = link.snapshot;
  return (
    <div className="flex h-full flex-col gap-3">
      <DisconnectedBanner />
      <div className="grid min-h-0 flex-1 grid-cols-1 gap-3 xl:grid-cols-12">
        <Panel title="Digital twin (Three.js)" icon={<Box size={14} />} className="xl:col-span-9" bodyClassName="p-2 h-[72vh]">
          {map ? <DigitalTwinView map={map} model={model} /> : <EmptyState title="Campus map unavailable" detail={error ?? "Waiting for /api/map"} />}
        </Panel>
        <Panel title={model.source === "replay" ? "Recorded state" : "Live state"} icon={<Gauge size={14} />} className="xl:col-span-3">
          <KeyValue k="Pose source" v={model.source} />
          <KeyValue k="x, y (map)" v={model.pose ? `${fmt(model.pose.x, 2)}, ${fmt(model.pose.y, 2)}` : "—"} />
          <KeyValue k="Heading" v={deg(model.pose?.yaw)} />
          <KeyValue k="Speed" v={fmt(model.speed, 2, "m/s")} />
          <KeyValue k="Safety" v={model.safetyState ?? "—"} />
          <KeyValue k="Sim time" v={fmt(model.simTime, 1, "s")} />
          <KeyValue k="Plan points" v={String(model.plan.length)} />
          <KeyValue k="LiDAR returns" v={model.source === "live" ? String(model.scanPoints.length) : "not recorded"} />
          {model.source === "live" && <KeyValue k="Steering" v={deg(s?.vehicle.steering_angle_rad)} />}
          {model.source === "live" && (
            <div className="mt-3 border-t border-line pt-2">
              <BehaviorPanel behavior={s?.behavior ?? null} measuredSpeed={s?.vehicle.speed_mps ?? null} />
            </div>
          )}
          <p className="mt-3 text-[11px] text-ink-faint">
            The twin mirrors the simulation; Gazebo remains the physics engine. Campus and cart geometry come from the provisional GeoJSON and
            vehicle_dimensions.yaml. Drag to orbit, scroll to zoom.
          </p>
        </Panel>
      </div>
    </div>
  );
}
