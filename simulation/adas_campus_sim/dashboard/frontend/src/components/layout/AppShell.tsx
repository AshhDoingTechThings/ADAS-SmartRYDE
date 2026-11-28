import type { ReactNode } from "react";
import type { RouteDef } from "../../app/routes";
import { Notices } from "../common/Notices";
import { ReplayBanner, SimulationNotice } from "./ModeBanner";
import { Sidebar } from "./Sidebar";
import { TopStatusBar } from "./TopStatusBar";

interface AppShellProps {
  routes: readonly RouteDef[];
  active: string;
  onNavigate: (id: string) => void;
  children: ReactNode;
}

export function AppShell({ routes, active, onNavigate, children }: AppShellProps) {
  return (
    <div className="flex h-full flex-col">
      <SimulationNotice />
      <TopStatusBar />
      <ReplayBanner />
      <div className="flex min-h-0 flex-1">
        <Sidebar routes={routes} active={active} onNavigate={onNavigate} />
        <main className="min-w-0 flex-1 overflow-auto p-3" data-testid={`page-${active}`}>
          {children}
        </main>
      </div>
      <Notices />
    </div>
  );
}
