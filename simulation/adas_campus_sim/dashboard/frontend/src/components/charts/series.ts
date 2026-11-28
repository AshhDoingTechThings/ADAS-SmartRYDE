import type { HistoryPoint } from "../../stores/telemetryStore";

export interface SeriesDef {
  key: keyof HistoryPoint;
  label: string;
  color: string;
}

const SPEED: SeriesDef[] = [
  { key: "speed", label: "speed (EKF) m/s", color: "#4c8dff" },
  { key: "speedCommand", label: "speed cmd m/s", color: "#9aa3b2" },
];
const STEER: SeriesDef[] = [{ key: "steeringDeg", label: "steering °", color: "#f0a534" }];
const OBSTACLE: SeriesDef[] = [{ key: "obstacle", label: "stop-zone obstacle m", color: "#ef4b4b" }];

export const CHART_SETS = { speed: SPEED, steering: STEER, obstacle: OBSTACLE };
