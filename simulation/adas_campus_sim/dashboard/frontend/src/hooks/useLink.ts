import { useTelemetryStore } from "../stores/telemetryStore";
import { useUiStore } from "../stores/uiStore";
import type { TelemetrySnapshot } from "../types/api";
import { useNow } from "./useNow";

/** Backend telemetry older than this is not treated as live (the backend sends 10 Hz). */
export const LINK_STALE_MS = 3000;

export interface LinkState {
  /** WebSocket open and a message arrived recently. */
  live: boolean;
  connection: ReturnType<typeof useTelemetryStore.getState>["connection"];
  attempt: number;
  /** Latest snapshot, only while `live` (stale backend data is never shown as current). */
  snapshot: TelemetrySnapshot | null;
  /** True when ROS reports the simulator's nodes in the graph. */
  rosConnected: boolean;
}

export function useLink(): LinkState {
  const now = useNow(1000);
  const connection = useTelemetryStore((s) => s.connection);
  const attempt = useTelemetryStore((s) => s.reconnectAttempt);
  const last = useTelemetryStore((s) => s.lastMessageAt);
  const snapshot = useTelemetryStore((s) => s.snapshot);
  const live = connection === "open" && last !== null && now - last < LINK_STALE_MS;
  return {
    live,
    connection,
    attempt,
    snapshot: live ? snapshot : null,
    rosConnected: live && snapshot?.ros.state === "connected",
  };
}

/** Live operator controls are enabled only in live mode with a live backend link. */
export function useControlsEnabled(): { enabled: boolean; reason: string } {
  const mode = useUiStore((s) => s.mode);
  const link = useLink();
  if (mode === "replay") return { enabled: false, reason: "Replay mode — live controls are disabled" };
  if (!link.live) return { enabled: false, reason: "Backend disconnected" };
  if (!link.rosConnected) return { enabled: false, reason: link.snapshot?.ros.detail ?? "ROS 2 not connected" };
  return { enabled: true, reason: "" };
}
