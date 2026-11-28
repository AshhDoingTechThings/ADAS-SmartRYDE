import { History, Radio } from "lucide-react";
import type { RouteDef } from "../../app/routes";
import { useUiStore } from "../../stores/uiStore";

interface SidebarProps {
  routes: readonly RouteDef[];
  active: string;
  onNavigate: (id: string) => void;
}

export function Sidebar({ routes, active, onNavigate }: SidebarProps) {
  const mode = useUiStore((s) => s.mode);
  const setMode = useUiStore((s) => s.setMode);
  return (
    <nav className="flex w-52 shrink-0 flex-col border-r border-line bg-surface" aria-label="main navigation">
      <ul className="flex flex-col gap-0.5 p-2">
        {routes.map((r) => {
          const Icon = r.icon;
          const isActive = r.id === active;
          return (
            <li key={r.id}>
              <button
                type="button"
                onClick={() => onNavigate(r.id)}
                aria-current={isActive ? "page" : undefined}
                className={`flex w-full items-center gap-2.5 rounded-md px-2.5 py-2 text-left text-sm transition-colors ${
                  isActive ? "bg-info-soft text-ink" : "text-ink-muted hover:bg-surface-2 hover:text-ink"
                }`}
              >
                <Icon size={16} className={isActive ? "text-info" : ""} />
                {r.label}
              </button>
            </li>
          );
        })}
      </ul>
      <div className="mt-auto border-t border-line p-3">
        <div className="panel-title mb-2">Data source</div>
        <div className="grid grid-cols-2 gap-1" role="radiogroup" aria-label="data source">
          <button
            type="button"
            role="radio"
            aria-checked={mode === "live"}
            className={`btn justify-center px-2 ${mode === "live" ? "btn-primary" : ""}`}
            onClick={() => setMode("live")}
          >
            <Radio size={14} /> Live
          </button>
          <button
            type="button"
            role="radio"
            aria-checked={mode === "replay"}
            className={`btn justify-center px-2 ${mode === "replay" ? "border-replay bg-replay-soft" : ""}`}
            onClick={() => setMode("replay")}
          >
            <History size={14} /> Replay
          </button>
        </div>
      </div>
    </nav>
  );
}
