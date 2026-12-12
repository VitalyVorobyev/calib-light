import type { JsonF64, Severity } from "../../../types/api";

/** Server sentinel for an unbounded ratio (the largest finite `f64`). */
const HUGE = 1e100;

export function isUnbounded(v: number | null | undefined): boolean {
  return v !== null && v !== undefined && Math.abs(v) >= HUGE;
}

export function finite(v: JsonF64 | undefined): number | null {
  return v === null || v === undefined || !Number.isFinite(v) || isUnbounded(v) ? null : v;
}

export function fmt(v: JsonF64 | undefined, digits = 2, unit = ""): string {
  if (isUnbounded(v)) return "∞";
  const x = finite(v);
  if (x === null) return "—";
  return `${x.toFixed(digits)}${unit ? ` ${unit}` : ""}`;
}

export function pct(v: JsonF64 | undefined, digits = 0): string {
  const x = finite(v);
  return x === null ? "—" : `${(x * 100).toFixed(digits)}%`;
}

export function mm(m: number, digits = 0): string {
  return `${(m * 1000).toFixed(digits)} mm`;
}

/** Compact magnitude for electrons and other large counts. */
export function compact(v: number): string {
  const a = Math.abs(v);
  if (a >= 1e6) return `${(v / 1e6).toFixed(2)}M`;
  if (a >= 1e4) return `${(v / 1e3).toFixed(1)}k`;
  if (a >= 100) return v.toFixed(0);
  if (a >= 1) return v.toFixed(2);
  return v.toPrecision(2);
}

export interface ProxyMeta {
  short: string;
  words: string;
  /** Whether a larger value is better. */
  higherIsBetter: boolean;
}

export const PROXIES: Record<string, ProxyMeta> = {
  cnr: { short: "CNR", words: "contrast-to-noise ratio", higherIsBetter: true },
  glare_gradient: { short: "Glare grad.", words: "glare gradient", higherIsBetter: false },
  gdr: { short: "GDR", words: "glare-to-diffuse ratio", higherIsBetter: false },
  michelson: { short: "Michelson", words: "Michelson contrast", higherIsBetter: true },
  camera_uniformity: { short: "U", words: "per-camera uniformity", higherIsBetter: true },
};

export function proxyWords(name: string | undefined): string {
  if (!name) return "no camera sees the target";
  return PROXIES[name]?.words ?? name.replaceAll("_", " ");
}

/** Split a pose-level `"<camera>:<proxy>"` limiting string. */
export function splitLimiting(limiting: string): { cameraId: string | null; proxy: string } {
  const i = limiting.lastIndexOf(":");
  return i < 0
    ? { cameraId: null, proxy: limiting }
    : { cameraId: limiting.slice(0, i), proxy: limiting.slice(i + 1) };
}

export const SEVERITY_ORDER: Record<Severity, number> = { ok: 0, degraded: 1, severe: 2 };

export const SEVERITY_LABEL: Record<Severity, string> = {
  ok: "OK",
  degraded: "Degraded",
  severe: "Severe",
};

/** Short camera label: `generic_r1_c2` → `r1·c2`; other ids unchanged. */
export function cameraShort(id: string): string {
  const m = /_r(\d+)_c(\d+)$/.exec(id);
  return m ? `r${m[1]}·c${m[2]}` : id;
}
