import { Info, Network, TriangleAlert } from "lucide-react";
import { useEffect } from "react";
import { EmptyState } from "../components/common/EmptyState";
import { Panel } from "../components/common/Panel";
import { useStaticStore } from "../stores/staticStore";

const BOXES: { x: number; y: number; w: number; label: string; sub: string; tone: string }[] = [
  { x: 10, y: 10, w: 200, label: "Gazebo Harmonic", sub: "physics + sensors", tone: "#3a4250" },
  { x: 250, y: 10, w: 200, label: "ros_gz_bridge", sub: "/clock /scan /camera /imu …", tone: "#3a4250" },
  { x: 490, y: 10, w: 220, label: "ROS 2 Jazzy stack", sub: "EKF · AMCL · Nav2 · YOLO · supervisor", tone: "#3a4250" },
  { x: 490, y: 110, w: 220, label: "Safety supervisor", sub: "gates every drive command", tone: "#7a5a1e" },
  { x: 250, y: 110, w: 200, label: "Dashboard gateway", sub: "FastAPI + rclpy (EventsExecutor)", tone: "#24375a" },
  { x: 10, y: 110, w: 200, label: "Browser", sub: "React · Vite · Three.js", tone: "#24375a" },
];

function ArchitectureDiagram() {
  return (
    <svg viewBox="0 0 720 200" className="w-full" role="img" aria-label="architecture diagram">
      <defs>
        <marker id="arr" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">
          <path d="M0 0 L10 5 L0 10 z" fill="#6b7383" />
        </marker>
      </defs>
      {BOXES.map((b) => (
        <g key={b.label}>
          <rect x={b.x} y={b.y} width={b.w} height={60} rx={6} fill="#1a1f28" stroke={b.tone} strokeWidth={1.5} />
          <text x={b.x + b.w / 2} y={b.y + 26} textAnchor="middle" fill="#e5e8ee" fontSize={13}>
            {b.label}
          </text>
          <text x={b.x + b.w / 2} y={b.y + 45} textAnchor="middle" fill="#9aa3b2" fontSize={10.5}>
            {b.sub}
          </text>
        </g>
      ))}
      <line x1={210} y1={40} x2={248} y2={40} stroke="#6b7383" markerEnd="url(#arr)" />
      <line x1={450} y1={40} x2={488} y2={40} stroke="#6b7383" markerEnd="url(#arr)" />
      <line x1={600} y1={70} x2={600} y2={108} stroke="#6b7383" markerEnd="url(#arr)" />
      <line x1={488} y1={130} x2={452} y2={130} stroke="#6b7383" markerEnd="url(#arr)" />
      <text x={470} y={124} textAnchor="middle" fill="#6b7383" fontSize={9}>topics</text>
      <line x1={452} y1={155} x2={488} y2={155} stroke="#4c8dff" strokeDasharray="4 3" markerEnd="url(#arr)" />
      <text x={470} y={178} textAnchor="middle" fill="#4c8dff" fontSize={9}>Trigger · NavigateToPose</text>
      <line x1={248} y1={140} x2={212} y2={140} stroke="#6b7383" markerEnd="url(#arr)" markerStart="url(#arr)" />
      <text x={230} y={160} textAnchor="middle" fill="#6b7383" fontSize={9}>REST · WS</text>
    </svg>
  );
}

const LIMITS = [
  "Simulation only. No GPIO, throttle, brake or steering-motor output exists; the gateway has no ROS publishers at all.",
  "The campus map is a provisional placeholder blockout, not a surveyed VJIT campus map.",
  "Cart dimensions and sensor mounts are unmeasured placeholders.",
  "The YOLO checkpoint was trained on real photos; detections on Gazebo renders do not indicate real-world accuracy.",
  "The safety supervisor is a software state machine for simulation, not a certified safety system.",
  "Replay mode reproduces only what scenario reports record (ground-truth pose, last plan, supervisor transitions, log).",
];

export function AboutPage() {
  const caps = useStaticStore((s) => s.capabilities);
  const load = useStaticStore((s) => s.loadCapabilities);
  useEffect(() => {
    void load();
  }, [load]);
  return (
    <div className="grid grid-cols-1 gap-3 xl:grid-cols-12">
      <Panel title="System architecture" icon={<Network size={14} />} className="xl:col-span-7">
        <ArchitectureDiagram />
        <p className="mt-2 text-xs text-ink-muted">
          Gazebo remains the physics engine and ROS 2 the communication layer. The dashboard gateway subscribes to the simulator's topics and
          forwards bounded, throttled telemetry to the browser. Its only write paths are the safety supervisor's Trigger services and Nav2's
          NavigateToPose action, so every motion request still passes the supervisor.
        </p>
      </Panel>
      <Panel title="Limitations" icon={<TriangleAlert size={14} />} className="xl:col-span-5">
        <ul className="list-disc space-y-1.5 pl-4 text-xs text-ink-muted">
          {LIMITS.map((l) => (
            <li key={l}>{l}</li>
          ))}
        </ul>
      </Panel>
      <Panel title="ROS 2 interface map (config/dashboard_topics.yaml)" icon={<Info size={14} />} className="xl:col-span-12" bodyClassName="p-3 max-h-[50vh] overflow-auto">
        {caps ? (
          <>
            <p className="mb-2 text-xs text-ink-muted">
              Backend {caps.version} · ROS: {caps.ros_available ? "available" : "unavailable"} ({caps.ros_detail}) · scenario runner: {caps.scenario_runner_detail} ·{" "}
              {caps.replay_reports} recorded reports · rates: snapshot {caps.telemetry_rates_hz.snapshot} Hz, scan {caps.telemetry_rates_hz.scan} Hz, camera{" "}
              {caps.telemetry_rates_hz.camera} Hz
            </p>
            <table className="w-full text-xs" data-testid="interface-table">
              <thead className="text-left text-ink-faint">
                <tr>
                  <th className="py-1 font-normal">Direction</th>
                  <th className="py-1 font-normal">Name</th>
                  <th className="py-1 font-normal">Type</th>
                  <th className="py-1 font-normal">Dashboard key</th>
                  <th className="py-1 text-right font-normal">Stale after</th>
                </tr>
              </thead>
              <tbody>
                {caps.interfaces.map((i) => (
                  <tr key={i.key} className="border-t border-line/60">
                    <td className={`py-1 ${i.direction === "subscribe" ? "text-ink-muted" : "text-info"}`}>{i.direction}</td>
                    <td className="num py-1 text-ink">{i.name}</td>
                    <td className="num py-1 text-ink-muted">{i.type_name}</td>
                    <td className="num py-1 text-ink-faint">{i.key}</td>
                    <td className="num py-1 text-right text-ink-faint">{i.stale_after_s ? `${i.stale_after_s} s` : i.direction === "subscribe" ? "event" : ""}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          </>
        ) : (
          <EmptyState title="Capabilities unavailable" detail="Backend unreachable." />
        )}
      </Panel>
    </div>
  );
}
