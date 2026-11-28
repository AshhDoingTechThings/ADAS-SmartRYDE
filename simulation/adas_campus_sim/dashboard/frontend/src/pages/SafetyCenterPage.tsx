import { ListTree, Radar, Shield, SlidersHorizontal } from "lucide-react";
import { EventTimeline } from "../components/common/EventTimeline";
import { Panel } from "../components/common/Panel";
import { SafetyControls } from "../components/safety/SafetyControls";
import { SafetyStateMachine } from "../components/safety/SafetyStateMachine";
import { SafetyStatePanel } from "../components/safety/SafetyStatePanel";
import { UltrasonicPanel } from "../components/sensors/UltrasonicPanel";
import { useLink } from "../hooks/useLink";
import { useTelemetryStore } from "../stores/telemetryStore";
import { useUiStore } from "../stores/uiStore";
import { DisconnectedBanner } from "./MissionControlPage";

export function SafetyCenterPage() {
  const link = useLink();
  const mode = useUiStore((s) => s.mode);
  const events = useTelemetryStore((s) => s.events);
  const safety = link.snapshot?.safety ?? null;
  return (
    <div className="flex flex-col gap-3">
      <DisconnectedBanner />
      <div className="grid grid-cols-1 gap-3 xl:grid-cols-12">
        <Panel title="Supervisor state" icon={<Shield size={14} />} className="xl:col-span-4">
          <SafetyStatePanel safety={mode === "live" ? safety : null} detailed />
        </Panel>
        <div className="flex flex-col gap-3 xl:col-span-5">
          <Panel title="Operator commands" icon={<SlidersHorizontal size={14} />}>
            <SafetyControls safety={safety} />
          </Panel>
          <Panel title="Front / rear ultrasonic (supervisor input)" icon={<Radar size={14} />}>
            <UltrasonicPanel readings={mode === "live" ? link.snapshot?.sensors.ultrasonic ?? null : null} />
          </Panel>
          <Panel title="Safety events" bodyClassName="p-3 max-h-72 overflow-auto">
            <EventTimeline events={events} sources={["safety"]} emptyText="No safety events yet" />
          </Panel>
        </div>
        <Panel title="States" icon={<ListTree size={14} />} className="xl:col-span-3">
          <SafetyStateMachine current={mode === "live" ? safety?.state ?? null : null} />
        </Panel>
      </div>
    </div>
  );
}
