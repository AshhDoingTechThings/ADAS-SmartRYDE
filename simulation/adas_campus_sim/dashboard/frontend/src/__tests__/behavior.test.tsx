import { render, screen } from "@testing-library/react";
import { describe, expect, it } from "vitest";
import { BehaviorPanel } from "../components/navigation/BehaviorPanel";
import { parseServerMessage } from "../services/messageGuards";
import { behaviorUnavailable, behaviorWaiting, makeSnapshot } from "../test/fixtures";

describe("BehaviorPanel", () => {
  it("shows an explicit unavailable state and no invented decision", () => {
    render(<BehaviorPanel behavior={behaviorUnavailable()} measuredSpeed={0.4} />);
    expect(screen.getByTestId("behavior-unavailable")).toHaveTextContent("Behaviour layer unavailable");
    expect(screen.queryByTestId("behavior-state")).toBeNull();
  });

  it("renders the backend decision, explanation, bypass sides, checklist and tracks verbatim", () => {
    render(<BehaviorPanel behavior={behaviorWaiting()} measuredSpeed={0} />);
    expect(screen.getByTestId("behavior-state")).toHaveTextContent("WAIT_FOR_CLEAR_PATH");
    expect(screen.getByTestId("behavior-explanation")).toHaveTextContent(
      "Pedestrian detected in route → Cart stopped at the stand-off point → Right bypass rejected: insufficient clearance → Waiting for the path to clear",
    );
    expect(screen.getByTestId("bypass-right")).toHaveTextContent("PERSON_CLEARANCE");
    expect(screen.getByTestId("bypass-left")).toHaveTextContent("ENTERS_FOOTPATH_OR_KERB_BUFFER");
    expect(screen.getByTestId("behavior-checklist")).toHaveTextContent("1/2 passed");
    expect(screen.getByTestId("tracked-obstacles")).toHaveTextContent("#7");
    expect(screen.getByTestId("behavior-panel")).toHaveTextContent("Behaviour state · Waiting");
  });
});

describe("behaviour message guards", () => {
  it("accepts a well-formed behavior_geometry message", () => {
    const msg = { type: "behavior_geometry", seq: 3, frame: "map", original_route: [[50, 0], [88, 0]],
      candidates: [{ name: "BYPASS_LEFT", valid: true, selected: true, points: [[60, 0], [66, 1.0]], reasons: [], cost: 1.2, min_person_clearance_m: 1.4 }],
      tracks: [{ id: 7, semantic_class: "PERSON", x: 66, y: -1.6, radius: 0.25, predicted: [66, -1.6, 0.9], person_possible: true, primary: true }] };
    expect(parseServerMessage(JSON.stringify(msg))?.type).toBe("behavior_geometry");
  });

  it("drops malformed geometry and telemetry without the behaviour section", () => {
    expect(parseServerMessage(JSON.stringify({ type: "behavior_geometry", seq: 1, frame: "map", original_route: [["x", 1]], candidates: [], tracks: [] }))).toBeNull();
    const snap = makeSnapshot() as unknown as Record<string, unknown>;
    expect(parseServerMessage(JSON.stringify(snap))?.type).toBe("telemetry");
    delete snap.behavior;
    expect(parseServerMessage(JSON.stringify(snap))).toBeNull();
  });
});
