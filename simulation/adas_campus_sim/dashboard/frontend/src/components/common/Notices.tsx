import { X } from "lucide-react";
import { useEffect } from "react";
import { useUiStore, type Notice } from "../../stores/uiStore";

const TONE: Record<Notice["level"], string> = {
  info: "border-info/60",
  ok: "border-ok/60",
  warn: "border-warn/60",
  error: "border-fault/70",
};

function NoticeItem({ notice }: { notice: Notice }) {
  const dismiss = useUiStore((s) => s.dismiss);
  useEffect(() => {
    const id = setTimeout(() => dismiss(notice.id), notice.level === "error" ? 12_000 : 6000);
    return () => clearTimeout(id);
  }, [notice, dismiss]);
  return (
    <div className={`flex items-start gap-2 rounded-md border bg-surface-2 px-3 py-2 text-sm shadow-lg ${TONE[notice.level]}`} role="status">
      <span className="flex-1">{notice.text}</span>
      <button type="button" aria-label="dismiss" className="text-ink-faint hover:text-ink" onClick={() => dismiss(notice.id)}>
        <X size={14} />
      </button>
    </div>
  );
}

export function Notices() {
  const notices = useUiStore((s) => s.notices);
  return (
    <div className="pointer-events-none fixed bottom-4 right-4 z-40 flex w-96 max-w-[calc(100vw-2rem)] flex-col gap-2">
      {notices.map((n) => (
        <div key={n.id} className="pointer-events-auto">
          <NoticeItem notice={n} />
        </div>
      ))}
    </div>
  );
}
