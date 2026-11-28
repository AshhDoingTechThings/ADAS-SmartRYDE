import { Box, FlaskConical, Gauge, Images, Info, type LucideIcon, Navigation, ScanSearch, Shield, Stethoscope } from "lucide-react";

export interface RouteDef {
  id: string;
  label: string;
  icon: LucideIcon;
}

export const ROUTES: readonly RouteDef[] = [
  { id: "mission", label: "Mission Control", icon: Gauge },
  { id: "twin", label: "Digital Twin", icon: Box },
  { id: "perception", label: "Perception", icon: ScanSearch },
  { id: "navigation", label: "Navigation", icon: Navigation },
  { id: "safety", label: "Safety Center", icon: Shield },
  { id: "scenarios", label: "Scenario Lab", icon: FlaskConical },
  { id: "sensors", label: "Sensor Diagnostics", icon: Stethoscope },
  { id: "campus", label: "Campus Reference", icon: Images },
  { id: "about", label: "System / About", icon: Info },
];

export const ROUTE_IDS = ROUTES.map((r) => r.id);
