/** Typed REST client for the Mission Control backend. */
import type {
  Capabilities, EventsResponse, GoalValidation, HealthResponse, MapMetadata, NavCancelResult, NavGoalRequest,
  NavGoalResult, ReportSummary, RunLog, SafetyCommand, SafetyCommandResult, ScenarioCatalog, ScenarioReport,
  ScenarioRunStatus,
} from "../types/api";

/** Same-origin by default (Vite proxy in dev, FastAPI static serving in production). */
export const API_BASE: string = (import.meta.env.VITE_API_BASE as string | undefined) ?? "";

export interface ApiResult<T> {
  ok: boolean;
  status: number;
  data: T | null;
  /** Human-readable error (backend `detail`/`message`, or the network failure). */
  error: string | null;
}

function errorText(body: unknown, status: number): string {
  if (body && typeof body === "object") {
    const b = body as Record<string, unknown>;
    if (typeof b.detail === "string") return b.detail;
    if (Array.isArray(b.detail)) return b.detail.map((d) => (d as { msg?: string }).msg ?? "invalid").join("; ");
    if (typeof b.message === "string") return b.message;
  }
  return `HTTP ${status}`;
}

async function request<T>(method: "GET" | "POST", path: string, body?: unknown, timeoutMs = 10_000): Promise<ApiResult<T>> {
  const ctrl = new AbortController();
  const timer = setTimeout(() => ctrl.abort(), timeoutMs);
  try {
    const res = await fetch(`${API_BASE}${path}`, {
      method,
      headers: body === undefined ? undefined : { "Content-Type": "application/json" },
      body: body === undefined ? undefined : JSON.stringify(body),
      signal: ctrl.signal,
    });
    const text = await res.text();
    let parsed: unknown = null;
    try {
      parsed = text ? JSON.parse(text) : null;
    } catch {
      parsed = null;
    }
    // Some endpoints return a typed body together with an error status (e.g. 503 with called=false).
    return { ok: res.ok, status: res.status, data: parsed as T | null, error: res.ok ? null : errorText(parsed, res.status) };
  } catch (err) {
    const msg = err instanceof DOMException && err.name === "AbortError" ? "request timed out" : "backend unreachable";
    return { ok: false, status: 0, data: null, error: msg };
  } finally {
    clearTimeout(timer);
  }
}

const SAFETY_PATH: Record<SafetyCommand, string> = {
  arm: "/api/safety/arm",
  disarm: "/api/safety/disarm",
  estop: "/api/safety/estop",
  reset_estop: "/api/safety/reset-estop",
};

export const api = {
  health: () => request<HealthResponse>("GET", "/api/health", undefined, 4000),
  capabilities: () => request<Capabilities>("GET", "/api/capabilities"),
  map: () => request<MapMetadata>("GET", "/api/map"),
  events: (limit = 200) => request<EventsResponse>("GET", `/api/events?limit=${limit}`),
  safety: (command: SafetyCommand, confirm: boolean) =>
    request<SafetyCommandResult>("POST", SAFETY_PATH[command], { confirm }, 8000),
  validateGoal: (req: NavGoalRequest) => request<GoalValidation>("POST", "/api/navigation/goal/validate", req),
  sendGoal: (req: NavGoalRequest) => request<NavGoalResult>("POST", "/api/navigation/goal", { ...req, confirm: true }, 15_000),
  cancelGoal: () => request<NavCancelResult>("POST", "/api/navigation/cancel", {}),
  scenarios: () => request<ScenarioCatalog>("GET", "/api/scenarios"),
  startScenario: (name: string, gui: boolean) =>
    request<ScenarioRunStatus>("POST", `/api/scenarios/${encodeURIComponent(name)}/start`, { confirm: true, gui }),
  stopScenario: (name: string) =>
    request<ScenarioRunStatus>("POST", `/api/scenarios/${encodeURIComponent(name)}/stop`, { confirm: true }, 40_000),
  runLog: (lines = 200) => request<RunLog>("GET", `/api/scenarios/runs/current/log?lines=${lines}`),
  results: () => request<ReportSummary[]>("GET", "/api/scenarios/results"),
  report: (source: string, id: string) =>
    request<ScenarioReport>("GET", `/api/scenarios/results/${encodeURIComponent(source)}/${encodeURIComponent(id)}`),
};

export function mapLayerUrl(url: string): string {
  return `${API_BASE}${url}`;
}

export function liveSocketUrl(): string {
  if (API_BASE) return API_BASE.replace(/^http/, "ws") + "/ws/live";
  const proto = window.location.protocol === "https:" ? "wss" : "ws";
  return `${proto}://${window.location.host}/ws/live`;
}
