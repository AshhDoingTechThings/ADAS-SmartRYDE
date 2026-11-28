/** Reference card for the supervisor states (from adas_safety_supervisor/state_machine.py and docs). */
const STATES: { name: string; tone: string; text: string }[] = [
  { name: "DISARMED", tone: "text-ink-muted", text: "Default. Zero speed, brake applied. Arm to drive." },
  { name: "AUTONOMOUS_SIM", tone: "text-ok", text: "Nav2 requests pass through the supervisor, speed-capped and checked against the stop zone." },
  { name: "MANUAL_SIM", tone: "text-info", text: "Keyboard teleop in simulation (not exposed by this dashboard)." },
  { name: "PROTECTIVE_STOP", tone: "text-warn", text: "Obstacle in the stop zone, ultrasonic too close or localization degraded. Resumes automatically once clear." },
  { name: "EMERGENCY_STOP", tone: "text-fault", text: "Operator E-stop. Latched: needs RESET, then a new ARM." },
  { name: "SENSOR_FAULT", tone: "text-fault", text: "A critical stream (LiDAR, camera, odometry) went stale. Latched like the E-stop." },
];

export function SafetyStateMachine({ current }: { current: string | null }) {
  return (
    <ul className="flex flex-col gap-1.5 text-xs" data-testid="safety-states">
      {STATES.map((s) => (
        <li key={s.name} className={`rounded border px-2.5 py-1.5 ${current === s.name ? "border-info bg-info-soft" : "border-line bg-surface-2"}`}>
          <span className={`num font-semibold ${s.tone}`}>{s.name}</span>
          {current === s.name && <span className="ml-2 text-[10px] uppercase text-info">current</span>}
          <p className="mt-0.5 text-ink-muted">{s.text}</p>
        </li>
      ))}
      <li className="text-[11px] text-ink-faint">The supervisor is a software state machine for simulation. It is not a certified safety system.</li>
    </ul>
  );
}
