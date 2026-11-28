/**
 * Captures README screenshots from the RUNNING dashboard (real backend, real simulator).
 *   CAPTURE_SCREENSHOTS=1 npx playwright test e2e/capture-screenshots.spec.ts
 * Images go to simulation/adas_campus_sim/screenshots/dashboard/.
 */
import { test } from "@playwright/test";
import path from "node:path";
import { fileURLToPath } from "node:url";

const OUT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "../../../screenshots/dashboard");

test.skip(!process.env.CAPTURE_SCREENSHOTS, "set CAPTURE_SCREENSHOTS=1 to capture");

const LIVE: [string, string, number][] = [
  ["mission", "01_mission_control", 3000],
  ["twin", "02_digital_twin", 5000],
  ["perception", "03_perception", 3000],
  ["navigation", "04_navigation", 3000],
  ["safety", "05_safety_center", 2500],
  ["sensors", "07_sensor_diagnostics", 4000],
  ["about", "08_system_about", 2500],
  ["campus", "10_campus_reference", 2500],
];

test("capture live views", async ({ page }) => {
  for (const [route, name, wait] of LIVE) {
    await page.goto(`/#/${route}`);
    await page.waitForTimeout(wait);
    await page.screenshot({ path: `${OUT}/${name}.png` });
  }
});

test("capture Scenario Lab and replay", async ({ page }) => {
  await page.goto("/#/scenarios");
  await page.waitForTimeout(1500);
  await page.getByTestId("results-table").getByText("destination_reached", { exact: true }).click();
  await page.waitForTimeout(1500);
  await page.screenshot({ path: `${OUT}/06_scenario_lab.png` });
  await page.getByRole("button", { name: "Open in replay" }).click();
  await page.getByRole("slider", { name: "replay time" }).fill("140");
  await page.waitForTimeout(1500);
  await page.screenshot({ path: `${OUT}/09_replay_mode.png` });
});
