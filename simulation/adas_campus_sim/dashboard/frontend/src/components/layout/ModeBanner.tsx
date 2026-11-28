import { History, Pause, Play, ShieldOff, SkipBack, X } from "lucide-react";
import { useReplayClock } from "../../hooks/useReplayClock";
import { fmt } from "../../lib/format";
import { useReplayStore } from "../../stores/replayStore";
import { useUiStore } from "../../stores/uiStore";

/** Persistent simulation notice (always visible). */
export function SimulationNotice() {
  return (
    <div className="flex items-center justify-center gap-2 bg-warn-soft px-3 py-1 text-[11px] font-semibold tracking-wider text-warn" role="note" data-testid="simulation-notice">
      <ShieldOff size={13} />
      SIMULATION ONLY — REAL HARDWARE OUTPUTS DISABLED
    </div>
  );
}

/** Replay banner + transport controls; rendered only in replay mode. */
export function ReplayBanner() {
  useReplayClock();
  const mode = useUiStore((s) => s.mode);
  const setMode = useUiStore((s) => s.setMode);
  const { report, track, t, playing, speed, seek, setPlaying, setSpeed } = useReplayStore();
  if (mode !== "replay") return null;
  return (
    <div className="flex flex-wrap items-center gap-3 border-b border-replay/40 bg-replay-soft px-4 py-1.5 text-xs" data-testid="replay-banner" role="note">
      <span className="flex items-center gap-1.5 font-semibold tracking-wider text-replay">
        <History size={14} /> REPLAY MODE — RECORDED DATA
      </span>
      {report && track ? (
        <>
          <span className="text-ink-muted">
            {report.summary.source}/{report.summary.report_id} · {report.scenario} · {report.passed ? "PASS" : "FAIL"}
          </span>
          <div className="flex items-center gap-1">
            <button type="button" className="btn px-2 py-0.5" aria-label="restart" onClick={() => seek(track.start)}>
              <SkipBack size={13} />
            </button>
            <button type="button" className="btn px-2 py-0.5" aria-label={playing ? "pause" : "play"} onClick={() => setPlaying(!playing)}>
              {playing ? <Pause size={13} /> : <Play size={13} />}
            </button>
          </div>
          <input
            type="range"
            aria-label="replay time"
            className="w-48 accent-replay"
            min={track.start}
            max={track.end}
            step={0.1}
            value={t}
            onChange={(e) => seek(Number(e.target.value))}
          />
          <span className="num text-ink-muted">
            t = {fmt(t, 1)} / {fmt(track.end, 1)} s (sim)
          </span>
          <select className="input py-0.5" aria-label="replay speed" value={speed} onChange={(e) => setSpeed(Number(e.target.value))}>
            {[1, 2, 4, 8, 16].map((v) => (
              <option key={v} value={v}>
                {v}×
              </option>
            ))}
          </select>
        </>
      ) : (
        <span className="text-ink-muted">No report loaded — pick one in Scenario Lab.</span>
      )}
      <button type="button" className="btn ml-auto px-2 py-0.5" onClick={() => setMode("live")}>
        <X size={13} /> Exit replay
      </button>
    </div>
  );
}
