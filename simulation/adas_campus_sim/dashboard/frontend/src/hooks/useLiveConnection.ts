import { useEffect } from "react";
import { LiveSocket, type LiveSocketHandlers } from "../services/liveSocket";
import { liveSocketUrl } from "../services/api";
import { useTelemetryStore } from "../stores/telemetryStore";

/** Opens /ws/live for the lifetime of the app and feeds the telemetry store (auto-reconnecting). */
export function useLiveConnection(factory?: (url: string) => WebSocket): void {
  useEffect(() => {
    const store = useTelemetryStore.getState();
    const handlers: LiveSocketHandlers = {
      onMessage: (msg) => store.apply(msg),
      onStatus: (status, attempt) => store.setConnection(status, attempt),
      onInvalid: () => store.noteInvalid(),
    };
    const socket = new LiveSocket(liveSocketUrl(), handlers, factory);
    socket.start();
    return () => socket.stop();
  }, [factory]);
}
