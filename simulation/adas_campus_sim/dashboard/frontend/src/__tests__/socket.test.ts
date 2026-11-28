import { afterEach, describe, expect, it, vi } from "vitest";
import { BACKOFF_MAX_MS, LiveSocket, backoffDelay } from "../services/liveSocket";
import { parseServerMessage } from "../services/messageGuards";
import { useTelemetryStore } from "../stores/telemetryStore";
import { FakeSocket, makeSnapshot, socketFactory } from "../test/fixtures";

afterEach(() => vi.useRealTimers());

describe("backoff", () => {
  it("doubles from 1 s and caps at 15 s (plus bounded jitter)", () => {
    const noJitter = () => 0;
    expect([1, 2, 3, 4, 5, 6, 10].map((a) => backoffDelay(a, noJitter))).toEqual([1000, 2000, 4000, 8000, 15000, 15000, 15000]);
    expect(backoffDelay(10, () => 1)).toBeLessThanOrEqual(BACKOFF_MAX_MS * 1.2);
  });
});

describe("message validation", () => {
  it("accepts well-formed messages", () => {
    expect(parseServerMessage(JSON.stringify(makeSnapshot()))?.type).toBe("telemetry");
    expect(parseServerMessage(JSON.stringify({ type: "scan", seq: 1, stamp: null, frame: "map", points: [[1, 2]], laser_pose: null, range_max: 12 }))?.type).toBe("scan");
  });

  it("rejects malformed, unknown or non-simulation messages", () => {
    expect(parseServerMessage("{")).toBeNull();
    expect(parseServerMessage(JSON.stringify({ type: "cmd_vel", linear: 1 }))).toBeNull();
    expect(parseServerMessage(JSON.stringify({ ...makeSnapshot(), simulation_only: false }))).toBeNull();
    expect(parseServerMessage(JSON.stringify({ type: "scan", seq: 1, frame: "map", points: [[1, "x"]], range_max: 12 }))).toBeNull();
    expect(parseServerMessage(JSON.stringify({ type: "camera", stream: "camera", width: 1, height: 1, jpeg_base64: "<script>" }))).toBeNull();
    expect(parseServerMessage(42)).toBeNull();
  });
});

describe("LiveSocket", () => {
  it("reconnects with backoff and resets the attempt counter on open", () => {
    vi.useFakeTimers();
    FakeSocket.instances = [];
    const statuses: [string, number][] = [];
    const s = new LiveSocket("ws://x/ws/live", { onMessage: () => {}, onStatus: (st, a) => statuses.push([st, a]) }, socketFactory);
    s.start();
    FakeSocket.latest().close();
    expect(statuses.at(-1)).toEqual(["closed", 1]);
    vi.advanceTimersByTime(1250);
    expect(FakeSocket.instances).toHaveLength(2);
    FakeSocket.latest().open();
    expect(statuses.at(-1)).toEqual(["open", 0]);
    s.stop();
    vi.advanceTimersByTime(60_000);
    expect(FakeSocket.instances).toHaveLength(2);
  });
});

describe("telemetry store", () => {
  it("clears live data when the link drops and de-duplicates events", () => {
    const st = useTelemetryStore.getState();
    st.reset();
    st.setConnection("open", 0);
    st.apply(makeSnapshot());
    const ev = { type: "event" as const, event: { seq: 7, wall_time: 1, level: "info" as const, source: "safety" as const, message: "x" } };
    st.apply(ev);
    st.apply(ev);
    expect(useTelemetryStore.getState().events).toHaveLength(1);
    expect(useTelemetryStore.getState().snapshot).not.toBeNull();
    st.setConnection("closed", 1);
    expect(useTelemetryStore.getState().snapshot).toBeNull();
    expect(useTelemetryStore.getState().events).toHaveLength(1);
  });
});
