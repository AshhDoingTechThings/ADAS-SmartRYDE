/** WebSocket client for /ws/live with exponential-backoff reconnection and keep-alive pings. */
import type { ServerMessage } from "../types/api";
import { parseServerMessage } from "./messageGuards";

export type SocketStatus = "connecting" | "open" | "closed";

export interface LiveSocketHandlers {
  onMessage: (msg: ServerMessage) => void;
  onStatus: (status: SocketStatus, attempt: number) => void;
  onInvalid?: () => void;
}

export const BACKOFF_MIN_MS = 1000;
export const BACKOFF_MAX_MS = 15_000;

/** Delay before reconnect attempt `attempt` (1-based): 1 s, 2 s, 4 s ... capped at 15 s, plus ≤20 % jitter. */
export function backoffDelay(attempt: number, random: () => number = Math.random): number {
  const base = Math.min(BACKOFF_MAX_MS, BACKOFF_MIN_MS * 2 ** Math.max(0, attempt - 1));
  return Math.round(base * (1 + 0.2 * random()));
}

type SocketFactory = (url: string) => WebSocket;

export class LiveSocket {
  private ws: WebSocket | null = null;
  private attempt = 0;
  private reconnectTimer: ReturnType<typeof setTimeout> | null = null;
  private pingTimer: ReturnType<typeof setInterval> | null = null;
  private stopped = false;

  constructor(
    private readonly url: string,
    private readonly handlers: LiveSocketHandlers,
    private readonly factory: SocketFactory = (u) => new WebSocket(u),
  ) {}

  start(): void {
    this.stopped = false;
    this.open();
  }

  stop(): void {
    this.stopped = true;
    if (this.reconnectTimer) clearTimeout(this.reconnectTimer);
    if (this.pingTimer) clearInterval(this.pingTimer);
    this.reconnectTimer = null;
    this.pingTimer = null;
    const ws = this.ws;
    this.ws = null;
    if (ws && ws.readyState <= 1) ws.close(1000, "client closed");
  }

  private open(): void {
    this.handlers.onStatus("connecting", this.attempt);
    let ws: WebSocket;
    try {
      ws = this.factory(this.url);
    } catch {
      this.scheduleReconnect();
      return;
    }
    this.ws = ws;
    ws.onopen = () => {
      this.attempt = 0;
      this.handlers.onStatus("open", 0);
      this.pingTimer = setInterval(() => {
        if (ws.readyState === 1) ws.send(JSON.stringify({ type: "ping" }));
      }, 15_000);
    };
    ws.onmessage = (ev: MessageEvent) => {
      const msg = parseServerMessage(ev.data);
      if (msg) this.handlers.onMessage(msg);
      else this.handlers.onInvalid?.();
    };
    ws.onclose = () => {
      if (this.pingTimer) clearInterval(this.pingTimer);
      this.pingTimer = null;
      if (this.ws === ws) this.ws = null;
      if (!this.stopped) this.scheduleReconnect();
    };
    ws.onerror = () => {
      // onclose follows; nothing else to do here.
    };
  }

  private scheduleReconnect(): void {
    this.attempt += 1;
    this.handlers.onStatus("closed", this.attempt);
    this.reconnectTimer = setTimeout(() => this.open(), backoffDelay(this.attempt));
  }
}
