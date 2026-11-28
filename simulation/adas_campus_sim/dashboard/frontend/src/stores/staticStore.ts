/** Data that changes rarely: campus map metadata and backend capabilities. */
import { create } from "zustand";
import { api } from "../services/api";
import type { Capabilities, MapMetadata } from "../types/api";

type LoadState = "idle" | "loading" | "ready" | "error";

interface StaticState {
  map: MapMetadata | null;
  mapState: LoadState;
  mapError: string | null;
  capabilities: Capabilities | null;
  loadMap: () => Promise<void>;
  loadCapabilities: () => Promise<void>;
}

export const useStaticStore = create<StaticState>()((set, get) => ({
  map: null,
  mapState: "idle",
  mapError: null,
  capabilities: null,
  loadMap: async () => {
    if (get().mapState === "loading" || get().mapState === "ready") return;
    set({ mapState: "loading", mapError: null });
    const res = await api.map();
    if (res.ok && res.data) set({ map: res.data, mapState: "ready" });
    else set({ mapState: "error", mapError: res.error ?? "map unavailable" });
  },
  loadCapabilities: async () => {
    const res = await api.capabilities();
    if (res.ok && res.data) set({ capabilities: res.data });
  },
}));
