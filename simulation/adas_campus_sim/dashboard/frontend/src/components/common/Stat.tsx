import type { ReactNode } from "react";
import type { Tone } from "./StatusPill";

const TONE: Record<Tone, string> = {
  ok: "text-ok",
  warn: "text-warn",
  fault: "text-fault",
  info: "text-info",
  neutral: "text-ink",
  replay: "text-replay",
};

interface StatProps {
  label: string;
  value: string;
  unit?: string;
  hint?: ReactNode;
  tone?: Tone;
  testId?: string;
}

/** A compact telemetry readout. Pass the already-formatted value ("—" for missing). */
export function Stat({ label, value, unit, hint, tone = "neutral", testId }: StatProps) {
  return (
    <div className="rounded-md border border-line bg-surface-2 px-3 py-2" data-testid={testId}>
      <div className="text-[11px] uppercase tracking-wide text-ink-faint">{label}</div>
      <div className={`num mt-0.5 text-lg leading-tight ${TONE[tone]}`}>
        {value}
        {unit && value !== "—" && <span className="ml-1 text-xs text-ink-muted">{unit}</span>}
      </div>
      {hint && <div className="mt-0.5 truncate text-[11px] text-ink-faint">{hint}</div>}
    </div>
  );
}

export function KeyValue({ k, v, mono = true }: { k: string; v: ReactNode; mono?: boolean }) {
  return (
    <div className="flex items-baseline justify-between gap-3 py-0.5 text-sm">
      <span className="text-ink-muted">{k}</span>
      <span className={`${mono ? "num" : ""} text-right text-ink`}>{v}</span>
    </div>
  );
}
