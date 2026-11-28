import type { Tone } from "./tones";

export type { Tone };

const TONE: Record<Tone, string> = {
  ok: "border-ok/50 bg-ok-soft text-ok",
  warn: "border-warn/50 bg-warn-soft text-warn",
  fault: "border-fault/60 bg-fault-soft text-fault",
  info: "border-info/50 bg-info-soft text-info",
  neutral: "border-line-strong bg-surface-2 text-ink-muted",
  replay: "border-replay/50 bg-replay-soft text-replay",
};

const DOT: Record<Tone, string> = {
  ok: "bg-ok",
  warn: "bg-warn",
  fault: "bg-fault",
  info: "bg-info",
  neutral: "bg-ink-faint",
  replay: "bg-replay",
};

interface StatusPillProps {
  tone: Tone;
  label: string;
  value?: string;
  title?: string;
  testId?: string;
}

export function StatusPill({ tone, label, value, title, testId }: StatusPillProps) {
  return (
    <span
      className={`inline-flex items-center gap-1.5 whitespace-nowrap rounded-md border px-2 py-0.5 text-xs ${TONE[tone]}`}
      title={title}
      data-testid={testId}
      data-tone={tone}
    >
      <span className={`h-1.5 w-1.5 rounded-full ${DOT[tone]}`} aria-hidden />
      <span className="text-ink-muted">{label}</span>
      {value && <span className="font-semibold">{value}</span>}
    </span>
  );
}
