import { AppShell } from "../components/layout/AppShell";
import { useHashRoute } from "../hooks/useHashRoute";
import { useLiveConnection } from "../hooks/useLiveConnection";
import { AboutPage } from "../pages/AboutPage";
import { MissionControlPage } from "../pages/MissionControlPage";
import { PerceptionPage } from "../pages/PerceptionPage";
import { SensorDiagnosticsPage } from "../pages/SensorDiagnosticsPage";
import { ROUTE_IDS, ROUTES } from "./routes";

export function App({ socketFactory }: { socketFactory?: (url: string) => WebSocket }) {
  useLiveConnection(socketFactory);
  const [route, navigate] = useHashRoute("mission", ROUTE_IDS);
  return (
    <AppShell routes={ROUTES} active={route} onNavigate={navigate}>
      {route === "mission" && <MissionControlPage />}
      {route === "perception" && <PerceptionPage />}
      {route === "sensors" && <SensorDiagnosticsPage />}
      {route === "about" && <AboutPage />}
    </AppShell>
  );
}
