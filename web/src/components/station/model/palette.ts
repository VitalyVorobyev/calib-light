/**
 * Camera identity on the top view, the 3D view and every camera list.
 *
 * Four hues (`--cam-1…4`, defined per theme in `station.css`) validated as an all-pairs
 * categorical palette with the dataviz validator: light passes every check; dark sits in the
 * CVD floor band (worst all-pairs ΔE 7.5, deutan), which is legal only with secondary encoding.
 * Cameras beyond four therefore cycle hue *and* change dash pattern, and every camera is always
 * named in text (legend, hover, table), so identity never rests on colour alone. The hues avoid
 * the verdict colours (`normal`, `warn`, `defect`), which stay reserved for severity.
 */
const HUES = ["var(--cam-1)", "var(--cam-2)", "var(--cam-3)", "var(--cam-4)"] as const;
const DASHES = [undefined, "5 3", "1.5 2.5"] as const;

export interface CameraStyle {
  colour: string;
  /** SVG `stroke-dasharray` in CSS pixels (non-scaling strokes), or undefined for solid. */
  dash: string | undefined;
}

export function cameraStyle(index: number): CameraStyle {
  const i = Math.max(0, index);
  return {
    colour: HUES[i % HUES.length]!,
    dash: DASHES[Math.floor(i / HUES.length) % DASHES.length],
  };
}

/** Resolve a `var(--token)` to a concrete colour for three.js (which cannot read CSS variables). */
export function resolveCssColour(value: string, el: Element = document.documentElement): string {
  const m = /^var\((--[\w-]+)\)$/.exec(value);
  if (!m) return value;
  return getComputedStyle(el).getPropertyValue(m[1]!).trim() || "#888888";
}
