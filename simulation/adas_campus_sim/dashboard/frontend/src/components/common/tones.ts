export type Tone = "ok" | "warn" | "fault" | "info" | "neutral" | "replay";

export function streamTone(status: "ok" | "stale" | "missing"): Tone {
  return status === "ok" ? "ok" : status === "stale" ? "warn" : "fault";
}

export function safetyTone(state: string | null | undefined): Tone {
  switch (state) {
    case "AUTONOMOUS_SIM":
      return "ok";
    case "MANUAL_SIM":
      return "info";
    case "PROTECTIVE_STOP":
      return "warn";
    case "EMERGENCY_STOP":
    case "SENSOR_FAULT":
      return "fault";
    case "DISARMED":
      return "neutral";
    default:
      return "neutral";
  }
}
