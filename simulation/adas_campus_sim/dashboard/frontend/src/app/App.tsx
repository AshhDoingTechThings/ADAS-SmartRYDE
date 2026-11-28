import { lazy, Suspense } from "react";
import { EmptyState } from "../components/common/EmptyState";
import { AppShell } from "../components/layout/AppShell";
import { useHashRoute } from "../hooks/useHashRoute";
import { useLiveConnection } from "../hooks/useLiveConnection";
import { AboutPage } from "../pages/AboutPage";
import { CampusReferencePage } from "../pages/CampusReferencePage";
import { MissionControlPage } from "../pages/MissionControlPage";
import { NavigationPage } from "../pages/NavigationPage";
import { PerceptionPage } from "../pages/PerceptionPage";
import { SafetyCenterPage } from "../pages/SafetyCenterPage";
import { ScenarioLabPage } from "../pages/ScenarioLabPage";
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
      {route === "navigation" && <NavigationPage />}
      {route === "safety" && <SafetyCenterPage />}
      {route === "scenarios" && <ScenarioLabPage onNavigate={navigate} />}
      {route === "sensors" && <SensorDiagnosticsPage />}
      {route === "campus" && <CampusReferencePage />}
      {route === "about" && <AboutPage />}
    </AppShell>
  );
}
