/**
 * The navigation goal being prepared by the operator (map click, waypoint or typed pose).
 * Every change is checked locally for malformed input, then validated by the backend against
 * the real keep-out mask before "Send to Nav2" is enabled.
 */
import { create } from "zustand";
import { checkGoalInput, checkWaypoint, type GoalInput } from "../lib/goalValidation";
import { api } from "../services/api";
import type { Bounds, GoalValidation, NavGoalRequest, Waypoint } from "../types/api";

interface GoalDraftState {
  input: GoalInput;
  waypoint: string | null;
  error: string | null;
  validation: GoalValidation | null;
  request: NavGoalRequest | null;
  setField: (field: keyof GoalInput, value: string) => void;
  pick: (x: number, y: number, bounds: Bounds) => Promise<void>;
  chooseWaypoint: (wp: Waypoint, all: readonly Waypoint[]) => Promise<void>;
  submit: (bounds: Bounds) => Promise<void>;
  reset: () => void;
}

let latest = 0;

export const useGoalDraftStore = create<GoalDraftState>()((set, get) => {
  const validate = async (req: NavGoalRequest) => {
    const ticket = ++latest;
    set({ request: req, validation: null, error: null });
    const res = await api.validateGoal(req);
    if (ticket !== latest) return; // a newer selection superseded this one
    if (res.data && "valid" in res.data) set({ validation: res.data });
    else set({ error: res.error ?? "validation failed" });
  };
  return {
    input: { x: "", y: "", yawDeg: "0" },
    waypoint: null,
    error: null,
    validation: null,
    request: null,
    setField: (field, value) => set((st) => ({ input: { ...st.input, [field]: value } })),
    pick: async (x, y, bounds) => {
      const input = { ...get().input, x: String(x), y: String(y) };
      set({ input, waypoint: null });
      const check = checkGoalInput(input, bounds);
      if (check.ok) await validate(check.request);
      else set({ error: check.error, validation: null, request: null });
    },
    chooseWaypoint: async (wp, all) => {
      const check = checkWaypoint(wp.name, all.map((w) => w.name));
      set({ waypoint: wp.name, input: { x: String(wp.x), y: String(wp.y), yawDeg: String(Math.round((wp.yaw * 180) / Math.PI)) } });
      if (check.ok) await validate(check.request);
      else set({ error: check.error, validation: null, request: null });
    },
    submit: async (bounds) => {
      set({ waypoint: null });
      const check = checkGoalInput(get().input, bounds);
      if (check.ok) await validate(check.request);
      else set({ error: check.error, validation: null, request: null });
    },
    reset: () => set({ input: { x: "", y: "", yawDeg: "0" }, waypoint: null, error: null, validation: null, request: null }),
  };
});
