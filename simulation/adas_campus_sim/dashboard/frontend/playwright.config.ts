import { defineConfig } from "@playwright/test";

// Browser smoke tests against a RUNNING dashboard backend (production build served by FastAPI):
//   ./scripts/start_dashboard.sh --no-browser && (cd dashboard/frontend && npm run test:e2e)
// Uses the locally installed Google Chrome by default (PW_CHANNEL=chromium for Playwright's own build).
export default defineConfig({
  testDir: "e2e",
  timeout: 60_000,
  retries: 0,
  reporter: [["list"]],
  use: {
    baseURL: process.env.DASHBOARD_URL ?? "http://127.0.0.1:8765",
    channel: process.env.PW_CHANNEL ?? "chrome",
    viewport: { width: 1680, height: 1050 },
    launchOptions: { args: ["--use-angle=swiftshader", "--enable-unsafe-swiftshader"] },
  },
});
