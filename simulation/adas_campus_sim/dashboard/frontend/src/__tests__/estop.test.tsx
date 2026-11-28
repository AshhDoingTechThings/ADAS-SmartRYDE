import { render, screen, waitFor } from "@testing-library/react";
import userEvent from "@testing-library/user-event";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { EStopButton } from "../components/layout/EStopButton";
import { Notices } from "../components/common/Notices";
import { useUiStore } from "../stores/uiStore";
import { stubFetch } from "../test/fixtures";

beforeEach(() => useUiStore.setState({ mode: "live", notices: [] }));
afterEach(() => vi.unstubAllGlobals());

describe("Emergency stop", () => {
  it("asks for confirmation before calling /safety/estop", async () => {
    const user = userEvent.setup();
    const fetch = stubFetch(() => ({ body: { command: "estop", service: "/safety/estop", called: true, success: true, message: "EMERGENCY_STOP latched", wall_time: 1 } }));
    render(
      <>
        <EStopButton />
        <Notices />
      </>,
    );
    await user.click(screen.getByTestId("estop-button"));
    expect(screen.getByRole("alertdialog")).toHaveTextContent("Trigger EMERGENCY STOP?");
    expect(fetch).not.toHaveBeenCalled();
    await user.click(screen.getByRole("button", { name: "E-STOP NOW" }));
    await waitFor(() => expect(fetch).toHaveBeenCalledTimes(1));
    const [url, init] = fetch.mock.calls[0]!;
    expect(url).toBe("/api/safety/estop");
    expect(init?.method).toBe("POST");
    expect(JSON.parse(String(init?.body))).toEqual({ confirm: true });
    expect(await screen.findByText(/E-STOP: EMERGENCY_STOP latched/)).toBeInTheDocument();
  });

  it("cancelling the dialog sends nothing", async () => {
    const user = userEvent.setup();
    const fetch = stubFetch(() => ({ body: {} }));
    render(<EStopButton />);
    await user.click(screen.getByTestId("estop-button"));
    await user.click(screen.getByRole("button", { name: "Cancel" }));
    expect(screen.queryByRole("alertdialog")).not.toBeInTheDocument();
    expect(fetch).not.toHaveBeenCalled();
  });

  it("is never disabled and reports a failed call instead of hiding it", async () => {
    const user = userEvent.setup();
    stubFetch(() => undefined); // backend unreachable
    render(
      <>
        <EStopButton />
        <Notices />
      </>,
    );
    expect(screen.getByTestId("estop-button")).toBeEnabled();
    await user.click(screen.getByTestId("estop-button"));
    await user.click(screen.getByRole("button", { name: "E-STOP NOW" }));
    expect(await screen.findByText(/E-STOP FAILED: backend unreachable/)).toBeInTheDocument();
  });

  it("warns that it acts on the live simulator while in replay mode", async () => {
    const user = userEvent.setup();
    useUiStore.setState({ mode: "replay" });
    render(<EStopButton />);
    await user.click(screen.getByTestId("estop-button"));
    expect(screen.getByRole("alertdialog")).toHaveTextContent("acts on the LIVE simulator");
  });
});
