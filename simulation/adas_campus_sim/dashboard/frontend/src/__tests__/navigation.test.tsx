import { act, render, screen, waitFor } from "@testing-library/react";
import userEvent from "@testing-library/user-event";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { GoalPanel } from "../components/navigation/GoalPanel";
import { checkGoalInput, checkWaypoint, parseNumber } from "../lib/goalValidation";
import { useGoalDraftStore } from "../stores/goalDraftStore";
import { useTelemetryStore } from "../stores/telemetryStore";
import { useUiStore } from "../stores/uiStore";
import { makeSnapshot, sampleMap, stubFetch } from "../test/fixtures";

const bounds = sampleMap.bounds;

describe("goal input validation", () => {
  it("parses only plain decimal numbers", () => {
    expect(parseNumber("12.5")).toBe(12.5);
    expect(parseNumber("-3")).toBe(-3);
    for (const bad of ["", "1e3", "0x10", "12m", "NaN", "Infinity", "1,5"]) expect(parseNumber(bad)).toBeNull();
  });

  it("accepts an in-bounds pose and converts yaw to radians", () => {
    const r = checkGoalInput({ x: "60", y: "0", yawDeg: "90" }, bounds);
    expect(r.ok).toBe(true);
    if (r.ok) expect(r.request).toEqual({ x: 60, y: 0, yaw: Math.PI / 2 });
  });

  it("rejects malformed or out-of-map targets", () => {
    expect(checkGoalInput({ x: "abc", y: "0", yawDeg: "0" }, bounds)).toMatchObject({ ok: false });
    expect(checkGoalInput({ x: "500", y: "0", yawDeg: "0" }, bounds)).toMatchObject({ ok: false, error: expect.stringContaining("outside the map") });
    expect(checkGoalInput({ x: "1", y: "1", yawDeg: "720" }, bounds)).toMatchObject({ ok: false });
    expect(checkGoalInput({ x: "1", y: "1", yawDeg: "0" }, null)).toMatchObject({ ok: false, error: "map not loaded yet" });
  });

  it("only allows configured waypoints", () => {
    expect(checkWaypoint("A_BLOCK_GATE", ["A_BLOCK_GATE"])).toMatchObject({ ok: true, request: { waypoint: "A_BLOCK_GATE" } });
    expect(checkWaypoint("X", ["A_BLOCK_GATE"])).toMatchObject({ ok: false });
  });
});

describe("GoalPanel", () => {
  beforeEach(() => {
    useGoalDraftStore.getState().reset();
    useTelemetryStore.getState().reset();
    useUiStore.setState({ mode: "live", notices: [] });
    act(() => {
      useTelemetryStore.getState().setConnection("open", 0);
      useTelemetryStore.getState().apply(makeSnapshot());
    });
  });
  afterEach(() => vi.unstubAllGlobals());

  it("never sends a locally invalid goal to the backend", async () => {
    const user = userEvent.setup();
    const fetch = stubFetch(() => ({ body: {} }));
    render(<GoalPanel map={sampleMap} activeGoal={false} />);
    await user.type(screen.getByLabelText("goal x"), "abc");
    await user.type(screen.getByLabelText("goal y"), "1");
    await user.click(screen.getByRole("button", { name: "Check" }));
    expect(screen.getByTestId("goal-error")).toHaveTextContent("x and y must be numbers");
    expect(fetch).not.toHaveBeenCalled();
    expect(screen.getByTestId("send-goal")).toBeDisabled();
  });

  it("keeps Send disabled when the backend rejects the target", async () => {
    const user = userEvent.setup();
    stubFetch(() => ({ body: { valid: false, reason: "not inside the validated drivable area", x: 30, y: -20, yaw: 0, waypoint: null, frame: "map" } }));
    render(<GoalPanel map={sampleMap} activeGoal={false} />);
    await user.type(screen.getByLabelText("goal x"), "30");
    await user.type(screen.getByLabelText("goal y"), "-20");
    await user.click(screen.getByRole("button", { name: "Check" }));
    expect(await screen.findByTestId("goal-validation")).toHaveTextContent("Rejected: not inside the validated drivable area");
    expect(screen.getByTestId("send-goal")).toBeDisabled();
  });

  it("sends a validated waypoint goal only after confirmation", async () => {
    const user = userEvent.setup();
    const fetch = stubFetch((url) =>
      url.endsWith("/validate")
        ? { body: { valid: true, reason: "inside the validated drivable area", x: 70, y: 69, yaw: 1.5708, waypoint: "C_BLOCK_DROPOFF", frame: "map" } }
        : { body: { accepted: true, goal_id: "abcdef123456", message: "goal accepted by Nav2", validation: {} } },
    );
    render(<GoalPanel map={sampleMap} activeGoal={false} />);
    await user.click(screen.getByRole("button", { name: /C_BLOCK_DROPOFF/ }));
    await waitFor(() => expect(screen.getByTestId("send-goal")).toBeEnabled());
    await user.click(screen.getByTestId("send-goal"));
    expect(screen.getByRole("alertdialog")).toHaveTextContent("Send navigation goal?");
    expect(fetch.mock.calls.map((c) => c[0])).toEqual(["/api/navigation/goal/validate"]);
    await user.click(screen.getByRole("button", { name: "Send goal" }));
    await waitFor(() => expect(fetch).toHaveBeenCalledTimes(2));
    const [url, init] = fetch.mock.calls[1]!;
    expect(url).toBe("/api/navigation/goal");
    expect(JSON.parse(String(init?.body))).toEqual({ waypoint: "C_BLOCK_DROPOFF", confirm: true });
  });
});
