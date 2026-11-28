import type { ReactNode } from "react";

interface EmptyStateProps {
  icon?: ReactNode;
  title: string;
  detail?: ReactNode;
  tone?: "neutral" | "warn" | "fault" | "replay";
  testId?: string;
}

const TONE = {
  neutral: "text-ink-muted",
  warn: "text-warn",
  fault: "text-fault",
  replay: "text-replay",
};

export function EmptyState({ icon, title, detail, tone = "neutral", testId }: EmptyStateProps) {
  return (
    <div className="flex h-full min-h-24 flex-col items-center justify-center gap-1.5 p-4 text-center" data-testid={testId} role="status">
      {icon && <div className={TONE[tone]}>{icon}</div>}
      <p className={`text-sm font-medium ${TONE[tone]}`}>{title}</p>
      {detail && <div className="max-w-sm text-xs text-ink-faint">{detail}</div>}
    </div>
  );
}
