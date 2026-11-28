import { expect, test } from "@playwright/test";

const VIEWS: [string, string][] = [
  ["Mission Control", "mission"],
  ["Digital Twin", "twin"],
  ["Perception", "perception"],
  ["Navigation", "navigation"],
  ["Safety Center", "safety"],
  ["Scenario Lab", "scenarios"],
  ["Sensor Diagnostics", "sensors"],
  ["Campus Reference", "campus"],
  ["System / About", "about"],
];

test("loads Mission Control and every view without page errors", async ({ page }) => {
  const errors: string[] = [];
  page.on("pageerror", (e) => errors.push(e.message));
  await page.goto("/");
  await expect(page.getByTestId("simulation-notice")).toHaveText(/SIMULATION ONLY — REAL HARDWARE OUTPUTS DISABLED/);
  await expect(page.getByTestId("pill-backend")).toContainText("linked", { timeout: 10_000 });
  await expect(page.getByTestId("provisional-map-warning")).toHaveText("PROVISIONAL MAP — NOT A SURVEYED VJIT CAMPUS MAP");
  for (const [label, id] of VIEWS) {
    await page.getByRole("button", { name: label, exact: true }).click();
    await expect(page.getByTestId(`page-${id}`)).toBeVisible();
  }
  expect(errors).toEqual([]);
});

test("E-stop asks for confirmation and can be cancelled", async ({ page }) => {
  await page.goto("/");
  await page.getByTestId("top-status-bar").getByTestId("estop-button").click();
  await expect(page.getByRole("alertdialog")).toContainText("Trigger EMERGENCY STOP?");
  await page.getByRole("button", { name: "Cancel" }).click();
  await expect(page.getByRole("alertdialog")).toHaveCount(0);
});

test("replay mode is visibly distinct and disables live controls", async ({ page }) => {
  await page.goto("/#/scenarios");
  await page.getByTestId("results-table").locator("tbody tr").first().click();
  await page.getByRole("button", { name: "Open in replay" }).click();
  await expect(page.getByTestId("replay-banner")).toContainText("REPLAY MODE — RECORDED DATA");
  await expect(page.getByTestId("replay-summary")).toBeVisible();
  await page.getByRole("button", { name: "Safety Center", exact: true }).click();
  await expect(page.getByTestId("safety-arm")).toBeDisabled();
  await expect(page.getByTestId("top-status-bar").getByTestId("estop-button")).toBeEnabled();
  await expect(page.getByTestId("safety-controls").getByTestId("estop-button")).toBeEnabled();
  await page.getByRole("button", { name: "Exit replay" }).click();
  await expect(page.getByTestId("replay-banner")).toHaveCount(0);
});
