import { useEffect, useRef } from "react";

/** Calls `fn` now and every `intervalMs` while `enabled`. */
export function usePolling(fn: () => void | Promise<void>, intervalMs: number, enabled = true): void {
  const ref = useRef(fn);
  useEffect(() => {
    ref.current = fn;
  });
  useEffect(() => {
    if (!enabled) return;
    void ref.current();
    const id = setInterval(() => void ref.current(), intervalMs);
    return () => clearInterval(id);
  }, [intervalMs, enabled]);
}
