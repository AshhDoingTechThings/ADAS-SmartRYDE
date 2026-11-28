import { Box, Gauge, Info, type LucideIcon, ScanSearch, Stethoscope } from "lucide-react";

export interface RouteDef {
  id: string;
  label: string;
  icon: LucideIcon;
}

export const ROUTES: readonly RouteDef[] = [
  { id: "mission", label: "Mission Control", icon: Gauge },
  { id: "twin", label: "Digital Twin", icon: Box },
  { id: "perception", label: "Perception", icon: ScanSearch },
  { id: "sensors", label: "Sensor Diagnostics", icon: Stethoscope },
  { id: "about", label: "System / About", icon: Info },
];

export const ROUTE_IDS = ROUTES.map((r) => r.id);
