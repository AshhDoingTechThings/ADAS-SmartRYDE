import { render, screen } from "@testing-library/react";
import { describe, expect, it } from "vitest";
import { StreamHealthTable } from "../components/sensors/StreamHealthTable";
import { stream } from "../test/fixtures";

describe("Stream health / stale sensor warnings", () => {
  it("warns about stale and missing streams by topic", () => {
    render(<StreamHealthTable streams={[stream("scan", "/scan", "stale"), stream("imu", "/imu/data", "missing"), stream("odometry", "/odometry/filtered")]} />);
    const warning = screen.getByTestId("stale-warning");
    expect(warning).toHaveTextContent("2 streams not healthy");
    expect(warning).toHaveTextContent("/scan (stale)");
    expect(warning).toHaveTextContent("/imu/data (missing)");
    expect(screen.getByText("STALE")).toBeInTheDocument();
  });

  it("does not flag event-driven topics that have simply not published yet", () => {
    render(<StreamHealthTable streams={[stream("plan", "/plan", "missing", 0), stream("scan", "/scan")]} />);
    expect(screen.queryByTestId("stale-warning")).not.toBeInTheDocument();
    expect(screen.getByText("NO EVENT YET")).toBeInTheDocument();
  });

  it("renders a disconnected placeholder without a link", () => {
    render(<StreamHealthTable streams={null} />);
    expect(screen.getByText("No telemetry link")).toBeInTheDocument();
  });
});
