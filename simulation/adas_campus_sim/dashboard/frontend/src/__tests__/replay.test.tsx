import { act, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { App } from "../app/App";
import { buildTrack, frameAt, sampleIndex, trailUntil } from "../lib/replay";
import { useReplayStore } from "../stores/replayStore";
import { useStaticStore } from "../stores/staticStore";
import { useTelemetryStore } from "../stores/telemetryStore";
import { useUiStore } from "../stores/uiStore";
import { FakeSocket, makeSnapshot, sampleMap, sampleReport, socketFactory, stubFetch } from "../test/fixtures";

describe("replay interpolation", () => {
  const track = buildTrack(sampleReport)!;

  it("interpolates recorded ground truth and derives speed", () => {
    const f = frameAt(sampleReport, track, 15);
    expect(f.x).toBeCloseTo(4.5);
    expect(f.speed).toBeCloseTo(0.5);
    expect(f.safetyState).toBe("AUTONOMOUS_SIM");
    expect(f.logLines).toHaveLength(1);
  });

  it("clamps outside the recording and builds the trail", () => {
    expect(sampleIndex(track.t, -5)).toBe(0);
    expect(sampleIndex(track.t, 999)).toBe(2);
    expect(frameAt(sampleReport, track, 30).safetyState).toBe("EMERGENCY_STOP");
    expect(trailUntil(track, 25)).toEqual([[2, 0], [7, 0]]);
  });
});

describe("replay mode", () => {
  beforeEach(() => {
    FakeSocket.instances = [];
    useTelemetryStore.getState().reset();
    useStaticStore.setState({ map: sampleMap, mapState: "ready", mapError: null, capabilities: null });
    useReplayStore.getState().load(sampleReport);
    useUiStore.setState({ mode: "replay", notices: [] });
    stubFetch(() => ({ body: [] }));
  });
  afterEach(() => vi.unstubAllGlobals());

  it("is labelled as recorded data and disables live controls", () => {
    window.location.hash = "#/safety";
    render(<App socketFactory={socketFactory} />);
    act(() => {
      FakeSocket.latest().open();
      FakeSocket.latest().emit(makeSnapshot());
    });
    expect(screen.getByTestId("replay-banner")).toHaveTextContent("REPLAY MODE — RECORDED DATA");
    expect(screen.getByTestId("pill-mode")).toHaveTextContent("REPLAY");
    expect(screen.getByTestId("safety-arm")).toBeDisabled();
    expect(screen.getByTestId("safety-disarm")).toBeDisabled();
    expect(screen.getByTestId("safety-reset_estop")).toBeDisabled();
    expect(screen.getByText(/Replay mode — live controls are disabled/)).toBeInTheDocument();
  });

  it("shows recorded values, never live ones, on Mission Control", () => {
    window.location.hash = "#/mission";
    render(<App socketFactory={socketFactory} />);
    act(() => {
      FakeSocket.latest().open();
      FakeSocket.latest().emit(makeSnapshot());
    });
    expect(screen.getByTestId("replay-summary")).toHaveTextContent("Sim time (recorded)");
    expect(screen.queryByTestId("vehicle-telemetry")).not.toBeInTheDocument();
    expect(screen.getByTestId("camera-replay")).toBeInTheDocument();
    expect(screen.getByTestId("safety-state")).toHaveTextContent("Recorded supervisor state");
    expect(screen.getByText("RECORDED GROUND TRUTH")).toBeInTheDocument();
  });

  it("shows an empty replay state when no report is loaded", () => {
    useReplayStore.getState().clear();
    window.location.hash = "#/mission";
    render(<App socketFactory={socketFactory} />);
    expect(screen.getByTestId("replay-empty")).toBeInTheDocument();
  });
});
