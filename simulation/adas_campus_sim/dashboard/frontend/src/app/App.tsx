import { lazy, Suspense } from "react";
import { EmptyState } from "../components/common/EmptyState";
import { AppShell } from "../components/layout/AppShell";
import { useHashRoute } from "../hooks/useHashRoute";
import { useLiveConnection } from "../hooks/useLiveConnection";
import { AboutPage } from "../pages/AboutPage";
import { MissionControlPage } from "../pages/MissionControlPage";
import { PerceptionPage } from "../pages/PerceptionPage";
import { SensorDiagnosticsPage } from "../pages/SensorDiagnosticsPage";
import { ROUTE_IDS, ROUTES } from "./routes";

// Three.js is only loaded when the Digital Twin view is opened.
const DigitalTwinPage = lazy(() => import("../pages/DigitalTwinPage"));

export function App({ socketFactory }: { socketFactory?: (url: string) => WebSocket }) {
  useLiveConnection(socketFactory);
  const [route, navigate] = useHashRoute("mission", ROUTE_IDS);
  return (
    <AppShell routes={ROUTES} active={route} onNavigate={navigate}>
      {route === "mission" && <MissionControlPage />}
      {route === "twin" && (
        <Suspense fallback={<EmptyState title="Loading 3D view…" />}>
          <DigitalTwinPage />
        </Suspense>
      )}
      {route === "perception" && <PerceptionPage />}
      {route === "sensors" && <SensorDiagnosticsPage />}
      {route === "about" && <AboutPage />}
    </AppShell>
  );
}
