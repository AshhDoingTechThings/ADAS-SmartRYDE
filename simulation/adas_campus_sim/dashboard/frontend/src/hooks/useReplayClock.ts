import { useEffect } from "react";
import { useReplayStore } from "../stores/replayStore";

/** Advances replay time with requestAnimationFrame while playing. */
export function useReplayClock(): void {
  const playing = useReplayStore((s) => s.playing);
  useEffect(() => {
    if (!playing) return;
    let last = performance.now();
    let raf = 0;
    const step = (now: number) => {
      useReplayStore.getState().advance((now - last) / 1000);
      last = now;
      raf = requestAnimationFrame(step);
    };
    raf = requestAnimationFrame(step);
    return () => cancelAnimationFrame(raf);
  }, [playing]);
}
