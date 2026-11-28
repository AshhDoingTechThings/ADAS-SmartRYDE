import { useCallback, useEffect, useState } from "react";

/** Minimal hash router: "#/navigation" -> "navigation". Keeps the static build servable from any path. */
export function useHashRoute(defaultRoute: string, valid: readonly string[]): [string, (r: string) => void] {
  const read = useCallback(() => {
    const r = window.location.hash.replace(/^#\/?/, "");
    return valid.includes(r) ? r : defaultRoute;
  }, [defaultRoute, valid]);
  const [route, setRoute] = useState(read);
  useEffect(() => {
    const onHash = () => setRoute(read());
    window.addEventListener("hashchange", onHash);
    return () => window.removeEventListener("hashchange", onHash);
  }, [read]);
  const navigate = useCallback((r: string) => {
    window.location.hash = `/${r}`;
    setRoute(r);
  }, []);
  return [route, navigate];
}
