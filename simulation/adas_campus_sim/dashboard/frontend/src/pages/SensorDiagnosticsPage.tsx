import { Activity, Compass, LineChart as ChartIcon, Radar, Stethoscope, Waves } from "lucide-react";
import { CHART_SETS } from "../components/charts/series";
import { TelemetryChart } from "../components/charts/TelemetryChart";
import { EmptyState } from "../components/common/EmptyState";
import { Panel } from "../components/common/Panel";
import { DiagnosticsList } from "../components/sensors/DiagnosticsList";
import { ImuGnssPanel } from "../components/sensors/ImuGnssPanel";
import { LidarPolarView } from "../components/sensors/LidarPolarView";
import { StreamHealthTable } from "../components/sensors/StreamHealthTable";
import { UltrasonicPanel } from "../components/sensors/UltrasonicPanel";
import { useLink } from "../hooks/useLink";
import { useStaticStore } from "../stores/staticStore";
import { useTelemetryStore } from "../stores/telemetryStore";
import { useUiStore } from "../stores/uiStore";
import { DisconnectedBanner } from "./MissionControlPage";

export function SensorDiagnosticsPage() {
  const link = useLink();
  const mode = useUiStore((s) => s.mode);
  const scan = useTelemetryStore((s) => s.scan);
  const history = useTelemetryStore((s) => s.history);
  const map = useStaticStore((s) => s.map);
  const s = link.snapshot;
  if (mode === "replay") {
    return <EmptyState tone="replay" title="Sensor diagnostics are live-only" detail="Scenario reports do not contain raw sensor streams. Switch the data source to Live." />;
  }
  const scanFresh = s?.streams.find((x) => x.name === "scan")?.status === "ok";
  return (
    <div className="flex flex-col gap-3">
      <DisconnectedBanner />
      <div className="grid grid-cols-1 gap-3 xl:grid-cols-12">
        <Panel title="Stream health (all subscribed topics)" icon={<Activity size={14} />} className="xl:col-span-7" bodyClassName="p-3 max-h-[60vh] overflow-auto">
          <StreamHealthTable streams={s?.streams ?? null} />
        </Panel>
        <div className="flex flex-col gap-3 xl:col-span-5">
          <Panel title="LiDAR /scan (sensor frame)" icon={<Radar size={14} />}>
            <LidarPolarView scan={scan} sensors={map?.sensors ?? null} fresh={Boolean(scanFresh)} />
            {s?.sensors.scan && (
              <p className="num mt-1 text-center text-[11px] text-ink-faint">
                {s.sensors.scan.n_valid}/{s.sensors.scan.n_beams} valid beams · min {s.sensors.scan.min_range_m?.toFixed(2) ?? "—"} m · {s.sensors.scan.frame}
              </p>
            )}
          </Panel>
          <Panel title="Ultrasonic /ultrasonic/*" icon={<Waves size={14} />}>
            <UltrasonicPanel readings={s?.sensors.ultrasonic ?? null} />
          </Panel>
        </div>
        <Panel title="IMU and GNSS" icon={<Compass size={14} />} className="xl:col-span-7">
          <ImuGnssPanel imu={s?.sensors.imu ?? null} gnss={s?.sensors.gnss ?? null} />
        </Panel>
        <Panel title="/diagnostics" icon={<Stethoscope size={14} />} className="xl:col-span-5">
          <DiagnosticsList entries={s?.sensors.diagnostics ?? null} />
        </Panel>
        <Panel title="Speed (last 2 min)" icon={<ChartIcon size={14} />} className="xl:col-span-4">
          <TelemetryChart history={history} series={CHART_SETS.speed} />
        </Panel>
        <Panel title="Steering" icon={<ChartIcon size={14} />} className="xl:col-span-4">
          <TelemetryChart history={history} series={CHART_SETS.steering} />
        </Panel>
        <Panel title="Stop-zone obstacle distance" icon={<ChartIcon size={14} />} className="xl:col-span-4">
          <TelemetryChart history={history} series={CHART_SETS.obstacle} />
        </Panel>
      </div>
    </div>
  );
}
