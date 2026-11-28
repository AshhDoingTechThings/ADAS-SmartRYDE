import { useEffect } from "react";
import { useStaticStore } from "../stores/staticStore";
import { useLink } from "./useLink";

/** Map metadata from /api/map; (re)loads once the backend link is up. */
export function useMapData() {
  const link = useLink();
  const map = useStaticStore((s) => s.map);
  const state = useStaticStore((s) => s.mapState);
  const error = useStaticStore((s) => s.mapError);
  const load = useStaticStore((s) => s.loadMap);
  useEffect(() => {
    if (state === "idle" || (state === "error" && link.live)) void load();
  }, [state, link.live, load]);
  return { map, state, error };
}
