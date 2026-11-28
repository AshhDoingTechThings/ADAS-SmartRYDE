/** Recorded-scenario playback state (REPLAY MODE — RECORDED DATA). */
import { create } from "zustand";
import { buildTrack, type ReplayTrack } from "../lib/replay";
import type { ScenarioReport } from "../types/api";

interface ReplayState {
  report: ScenarioReport | null;
  track: ReplayTrack | null;
  t: number;
  playing: boolean;
  speed: number;
  load: (report: ScenarioReport) => void;
  clear: () => void;
  seek: (t: number) => void;
  setPlaying: (playing: boolean) => void;
  setSpeed: (speed: number) => void;
  advance: (dtWallSeconds: number) => void;
}

export const useReplayStore = create<ReplayState>()((set, get) => ({
  report: null,
  track: null,
  t: 0,
  playing: false,
  speed: 4,
  load: (report) => {
    const track = buildTrack(report);
    set({ report, track, t: track ? track.start : 0, playing: false });
  },
  clear: () => set({ report: null, track: null, t: 0, playing: false }),
  seek: (t) => {
    const tr = get().track;
    if (tr) set({ t: Math.min(tr.end, Math.max(tr.start, t)) });
  },
  setPlaying: (playing) => set({ playing }),
  setSpeed: (speed) => set({ speed }),
  advance: (dt) => {
    const { track, t, speed, playing } = get();
    if (!track || !playing) return;
    const next = t + dt * speed;
    if (next >= track.end) set({ t: track.end, playing: false });
    else set({ t: next });
  },
}));
