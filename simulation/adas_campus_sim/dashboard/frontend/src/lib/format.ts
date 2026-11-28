/** Formatting helpers. Missing values always render as an em dash, never as 0. */

export const MISSING = "—";

export function fmt(v: number | null | undefined, digits = 2, unit = ""): string {
  if (v === null || v === undefined || !Number.isFinite(v)) return MISSING;
  return `${v.toFixed(digits)}${unit ? ` ${unit}` : ""}`;
}

export function deg(rad: number | null | undefined, digits = 1): string {
  if (rad === null || rad === undefined || !Number.isFinite(rad)) return MISSING;
  return `${((rad * 180) / Math.PI).toFixed(digits)}°`;
}

export function pct(v: number | null | undefined): string {
  if (v === null || v === undefined || !Number.isFinite(v)) return MISSING;
  return `${Math.round(v * 100)} %`;
}

export function age(seconds: number | null | undefined): string {
  if (seconds === null || seconds === undefined) return MISSING;
  if (seconds < 1) return `${Math.round(seconds * 1000)} ms`;
  if (seconds < 120) return `${seconds.toFixed(1)} s`;
  return `${Math.round(seconds / 60)} min`;
}

export function clockTime(epochSeconds: number): string {
  return new Date(epochSeconds * 1000).toLocaleTimeString([], { hour12: false });
}

export function duration(seconds: number | null | undefined): string {
  if (seconds === null || seconds === undefined || !Number.isFinite(seconds)) return MISSING;
  const s = Math.max(0, Math.round(seconds));
  const m = Math.floor(s / 60);
  return m > 0 ? `${m}m ${String(s % 60).padStart(2, "0")}s` : `${s}s`;
}

export function shortId(id: string | null | undefined): string {
  return id ? id.slice(0, 8) : MISSING;
}
