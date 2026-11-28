import { render, screen, within } from "@testing-library/react";
import userEvent from "@testing-library/user-event";
import { readdirSync } from "node:fs";
import path from "node:path";
import { describe, expect, it } from "vitest";
import { REFERENCE_IMAGES, TRAIN4_PLOTS } from "../lib/campusReference";
import { CampusReferencePage } from "../pages/CampusReferencePage";

const PUBLIC_DIR = path.resolve(__dirname, "../../public/campus-reference");

describe("Campus Reference", () => {
  it("is labelled as historical real-world data, not live or simulation", () => {
    render(<CampusReferencePage />);
    const notice = screen.getByTestId("reference-notice");
    expect(notice).toHaveTextContent("Historical real-world reference — not live data, not simulation");
    expect(notice).toHaveTextContent("model predictions, not verified ground truth");
    expect(notice).toHaveTextContent("no GPS or scale");
  });

  it("shows every manifest image and opens a captioned lightbox", async () => {
    const user = userEvent.setup();
    render(<CampusReferencePage />);
    const list = screen.getByRole("list", { name: "reference images" });
    expect(within(list).getAllByRole("img")).toHaveLength(REFERENCE_IMAGES.length);
    await user.click(within(list).getByRole("img", { name: /ENGINEERING WORKSHOP/ }));
    const dialog = screen.getByRole("dialog");
    expect(dialog).toHaveTextContent("Historic model labels: ROADS 0.94 · B-BLOCK 0.89 · DIVIDER 0.33");
    await user.keyboard("{Escape}");
    expect(screen.queryByRole("dialog")).not.toBeInTheDocument();
  });

  it("references only files that exist in public/campus-reference", () => {
    const files = new Set(readdirSync(PUBLIC_DIR));
    for (const f of [...REFERENCE_IMAGES.map((i) => i.file), ...TRAIN4_PLOTS.map((p) => p.file)]) expect(files.has(f), f).toBe(true);
    expect(files.size).toBe(REFERENCE_IMAGES.length + TRAIN4_PLOTS.length);
  });
});
