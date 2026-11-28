import { act, render, screen } from "@testing-library/react";
import { beforeEach, describe, expect, it } from "vitest";
import { CameraFeed } from "../components/camera/CameraFeed";
import { YoloDetectionsPanel } from "../components/camera/YoloDetectionsPanel";
import { useTelemetryStore } from "../stores/telemetryStore";
import { useUiStore } from "../stores/uiStore";
import { makeSnapshot, stream } from "../test/fixtures";

const perception = makeSnapshot().perception;

beforeEach(() => {
  useTelemetryStore.getState().reset();
  useUiStore.setState({ mode: "live" });
});

function goLive(snapshot = makeSnapshot()) {
  act(() => {
    useTelemetryStore.getState().setConnection("open", 0);
    useTelemetryStore.getState().apply(snapshot);
  });
}

describe("Camera panel", () => {
  it("shows a missing state when no frames were received", () => {
    render(<CameraFeed />);
    goLive(makeSnapshot({ streams: [stream("camera", "/camera/image_raw", "missing")], sensors: { ...makeSnapshot().sensors, camera_available: false } }));
    expect(screen.getByTestId("camera-missing")).toHaveTextContent("Camera stream unavailable");
    expect(screen.getByTestId("camera-missing")).toHaveTextContent("No frames received on /camera/image_raw");
  });

  it("names the stale topic when the stream stops", () => {
    render(<CameraFeed />);
    goLive(makeSnapshot({ streams: [stream("camera", "/camera/image_raw", "stale")], sensors: { ...makeSnapshot().sensors, camera_available: false } }));
    expect(screen.getByTestId("camera-missing")).toHaveTextContent("stale");
  });

  it("shows a received frame with its topic", () => {
    render(<CameraFeed />);
    goLive();
    act(() => useTelemetryStore.getState().apply({ type: "camera", stream: "camera", topic: "/camera/image_raw", seq: 1, stamp: 120.1, width: 640, height: 480, jpeg_base64: "AAAA" }));
    expect(screen.getByRole("img", { name: "live frame from /camera/image_raw" })).toHaveAttribute("src", "data:image/jpeg;base64,AAAA");
  });

  it("says the camera is not recorded in replay mode", () => {
    useUiStore.setState({ mode: "replay" });
    render(<CameraFeed />);
    expect(screen.getByTestId("camera-replay")).toHaveTextContent("Camera not recorded");
  });
});

describe("YOLO detections panel", () => {
  it("shows a genuinely empty result when there are no detections", () => {
    render(<YoloDetectionsPanel perception={{ ...perception, detections: [] }} />);
    expect(screen.getByTestId("yolo-empty")).toHaveTextContent("No detections in the latest processed frame");
    expect(screen.queryByTestId("yolo-table")).not.toBeInTheDocument();
  });

  it("lists real detections sorted by score", () => {
    render(
      <YoloDetectionsPanel
        perception={{ ...perception, detections: [
          { class_name: "PERSON", score: 0.41, cx: 10, cy: 10, width: 5, height: 9 },
          { class_name: "CAR", score: 0.88, cx: 300, cy: 200, width: 80, height: 40 },
        ] }}
      />,
    );
    const rows = screen.getByTestId("yolo-table").querySelectorAll("tbody tr");
    expect(rows).toHaveLength(2);
    expect(rows[0]).toHaveTextContent("CAR");
  });

  it("reports why YOLO is unavailable", () => {
    render(<YoloDetectionsPanel perception={{ ...perception, available: false, reason: "weights not found" }} />);
    expect(screen.getByTestId("yolo-unavailable")).toHaveTextContent("weights not found");
  });

  it("handles a missing perception status", () => {
    render(<YoloDetectionsPanel perception={null} />);
    expect(screen.getByTestId("yolo-no-status")).toBeInTheDocument();
  });
});
