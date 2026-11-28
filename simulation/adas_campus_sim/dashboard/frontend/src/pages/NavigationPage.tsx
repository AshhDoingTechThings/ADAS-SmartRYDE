import { Map as MapIcon, Navigation, Route } from "lucide-react";
import { EmptyState } from "../components/common/EmptyState";
import { EventTimeline } from "../components/common/EventTimeline";
import { Panel } from "../components/common/Panel";
import { CampusMap } from "../components/map/CampusMap";
import { GoalPanel } from "../components/navigation/GoalPanel";
import { NavFeedbackPanel } from "../components/navigation/NavFeedbackPanel";
import { useDisplayModel } from "../hooks/useDisplayModel";
import { useLink } from "../hooks/useLink";
import { useMapData } from "../hooks/useMapData";
import { useGoalDraftStore } from "../stores/goalDraftStore";
import { useTelemetryStore } from "../stores/telemetryStore";
import { useUiStore } from "../stores/uiStore";
import { DisconnectedBanner } from "./MissionControlPage";

export function NavigationPage() {
  const { map, error } = useMapData();
  const model = useDisplayModel();
  const link = useLink();
  const mode = useUiStore((s) => s.mode);
  const events = useTelemetryStore((s) => s.events);
  const pick = useGoalDraftStore((s) => s.pick);
  const validation = useGoalDraftStore((s) => s.validation);
  const candidate = validation && validation.x !== null && validation.y !== null ? { x: validation.x, y: validation.y, valid: validation.valid } : null;
  const nav = link.snapshot?.navigation ?? null;
  const live = mode === "live";

  return (
    <div className="flex flex-col gap-3">
      <DisconnectedBanner />
      <div className="grid grid-cols-1 gap-3 xl:grid-cols-12">
        <Panel title="Route and goal selection" icon={<MapIcon size={14} />} className="xl:col-span-8" bodyClassName="p-2 h-[62vh]">
          {map ? (
            <CampusMap
              map={map}
              pose={model.pose}
              plan={model.plan}
              trail={model.trail}
              scanPoints={model.scanPoints}
              goal={model.goal}
              obstacles={model.obstacles}
              candidate={live ? candidate : null}
              source={model.source}
              selectable={live}
              onSelect={(x, y) => void pick(x, y, map.bounds)}
            />
          ) : (
            <EmptyState title="Campus map unavailable" detail={error ?? "Waiting for /api/map"} />
          )}
        </Panel>
        <div className="flex flex-col gap-3 xl:col-span-4">
          <Panel title="Navigation goal (NavigateToPose)" icon={<Navigation size={14} />}>
            {map ? (
              <GoalPanel map={map} activeGoal={Boolean(nav?.active_goal_id)} />
            ) : (
              <EmptyState title="Map required to select goals" />
            )}
          </Panel>
          <Panel title="Nav2 feedback" icon={<Route size={14} />}>
            {live ? <NavFeedbackPanel nav={nav} /> : <EmptyState tone="replay" title="Replay: Nav2 feedback was not recorded" detail="The recorded plan is drawn on the map." />}
          </Panel>
        </div>
        <Panel title="Navigation events" className="xl:col-span-12" bodyClassName="p-3 max-h-60 overflow-auto">
          <EventTimeline events={events} sources={["navigation"]} emptyText="No navigation events yet" />
        </Panel>
      </div>
    </div>
  );
}
