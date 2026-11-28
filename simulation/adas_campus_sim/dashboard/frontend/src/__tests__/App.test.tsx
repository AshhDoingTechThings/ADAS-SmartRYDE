import { act, render, screen, within } from "@testing-library/react";
import userEvent from "@testing-library/user-event";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { App } from "../app/App";
import { useStaticStore } from "../stores/staticStore";
import { useTelemetryStore } from "../stores/telemetryStore";
import { useUiStore } from "../stores/uiStore";
import { FakeSocket, makeSnapshot, sampleMap, socketFactory, stubFetch } from "../test/fixtures";

beforeEach(() => {
  FakeSocket.instances = [];
  useTelemetryStore.getState().reset();
  useUiStore.setState({ mode: "live", notices: [] });
  useStaticStore.setState({ map: null, mapState: "idle", mapError: null, capabilities: null });
  stubFetch((url) => (url.startsWith("/api/map") ? { body: sampleMap } : url.startsWith("/api/scenarios/results") ? { body: [] } : undefined));
});
afterEach(() => vi.unstubAllGlobals());

describe("Mission Control app", () => {
  it("renders the shell with the persistent simulation notice and all views", () => {
    render(<App socketFactory={socketFactory} />);
    expect(screen.getByTestId("simulation-notice")).toHaveTextContent("SIMULATION ONLY — REAL HARDWARE OUTPUTS DISABLED");
    const nav = screen.getByRole("navigation", { name: "main navigation" });
    for (const label of ["Mission Control", "Digital Twin", "Perception", "Navigation", "Safety Center", "Scenario Lab", "Sensor Diagnostics", "Campus Reference", "System / About"]) {
      expect(within(nav).getByRole("button", { name: label })).toBeInTheDocument();
    }
    expect(screen.getByTestId("estop-button")).toBeEnabled();
  });

  it("shows an explicit disconnected state before the backend link is up", () => {
    render(<App socketFactory={socketFactory} />);
    expect(screen.getByTestId("disconnected-banner")).toHaveTextContent("Backend disconnected");
    expect(screen.getByTestId("pill-ros")).toHaveTextContent("no backend");
    expect(screen.getByTestId("pill-safety")).toHaveTextContent("unknown");
  });

  it("shows live connection status from real telemetry messages", async () => {
    render(<App socketFactory={socketFactory} />);
    const sock = FakeSocket.latest();
    act(() => {
      sock.open();
      sock.emit(makeSnapshot());
    });
    expect(screen.getByTestId("pill-backend")).toHaveTextContent("linked");
    expect(screen.getByTestId("pill-ros")).toHaveTextContent("connected");
    expect(screen.getByTestId("pill-gazebo")).toHaveTextContent("t=120.5s");
    expect(screen.getByTestId("pill-safety")).toHaveTextContent("AUTONOMOUS_SIM");
    expect(screen.queryByTestId("disconnected-banner")).not.toBeInTheDocument();
    expect(await screen.findByTestId("stat-speed")).toHaveTextContent("0.42");
  });

  it("drops live values and reconnects after the socket closes", () => {
    vi.useFakeTimers();
    try {
      render(<App socketFactory={socketFactory} />);
      const sock = FakeSocket.latest();
      act(() => {
        sock.open();
        sock.emit(makeSnapshot());
      });
      expect(screen.getByTestId("pill-safety")).toHaveTextContent("AUTONOMOUS_SIM");
      act(() => sock.close());
      expect(screen.getByTestId("pill-safety")).toHaveTextContent("unknown");
      expect(screen.getByTestId("disconnected-banner")).toHaveTextContent("Reconnecting (attempt 1)");
      act(() => vi.advanceTimersByTime(1300));
      expect(FakeSocket.instances).toHaveLength(2);
    } finally {
      vi.useRealTimers();
    }
  });

  it("navigates between views", async () => {
    const user = userEvent.setup();
    render(<App socketFactory={socketFactory} />);
    await user.click(screen.getByRole("button", { name: "Safety Center" }));
    expect(screen.getByTestId("page-safety")).toBeInTheDocument();
    expect(window.location.hash).toBe("#/safety");
  });

  it("ignores malformed socket messages", () => {
    render(<App socketFactory={socketFactory} />);
    const sock = FakeSocket.latest();
    act(() => {
      sock.open();
      sock.emit({ type: "telemetry", seq: "x" });
      sock.onmessage?.({ data: "not json" });
    });
    expect(useTelemetryStore.getState().invalidMessages).toBe(2);
    expect(screen.getByTestId("pill-safety")).toHaveTextContent("unknown");
  });
});
