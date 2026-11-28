/** UI-only state: live vs replay mode and transient operator notices. */
import { create } from "zustand";

export type Mode = "live" | "replay";

export interface Notice {
  id: number;
  level: "info" | "ok" | "warn" | "error";
  text: string;
}

interface UiState {
  mode: Mode;
  notices: Notice[];
  setMode: (mode: Mode) => void;
  notify: (level: Notice["level"], text: string) => void;
  dismiss: (id: number) => void;
}

let nextId = 1;

export const useUiStore = create<UiState>()((set) => ({
  mode: "live",
  notices: [],
  setMode: (mode) => set({ mode }),
  notify: (level, text) =>
    set((st) => ({ notices: [...st.notices.slice(-3), { id: nextId++, level, text }] })),
  dismiss: (id) => set((st) => ({ notices: st.notices.filter((n) => n.id !== id) })),
}));
