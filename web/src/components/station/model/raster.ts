/**
 * Raster forms of a target map's sample grid (row-major, x fastest, `NaN` = unseen).
 *
 * The samples sit at the centres of an `nx × ny` grid of equal cells over the target. A smooth
 * raster interpolates bilinearly between sample centres, but only inside a quad whose four
 * samples are all seen: next to an unseen sample it takes the nearest sample instead, so a value
 * is never invented across a gap and the seen/unseen boundary stays at the half-cell.
 */

/**
 * Pixels per sample of a smooth raster: about `targetPx` across, between 1 and 32. The browser's
 * own filtering smooths the rest of the way up to the stage size.
 */
export function smoothFactor(nx: number, targetPx = 160): number {
  return Math.max(1, Math.min(32, Math.floor(targetPx / Math.max(nx, 1))));
}

/** The smooth raster of `values` at `factor` pixels per sample (see the module notes). */
export function smoothRaster(
  values: Float32Array,
  nx: number,
  ny: number,
  factor: number,
): { values: Float32Array; width: number; height: number } {
  const width = nx * factor;
  const height = ny * factor;
  const out = new Float32Array(width * height);
  const at = (ix: number, iy: number) => values[iy * nx + ix]!;
  for (let v = 0; v < height; v++) {
    const sy = Math.min(ny - 1, Math.max(0, (v + 0.5) / factor - 0.5));
    const y0 = Math.floor(sy);
    const y1 = Math.min(y0 + 1, ny - 1);
    const ty = sy - y0;
    for (let u = 0; u < width; u++) {
      const sx = Math.min(nx - 1, Math.max(0, (u + 0.5) / factor - 0.5));
      const x0 = Math.floor(sx);
      const x1 = Math.min(x0 + 1, nx - 1);
      const tx = sx - x0;
      const a = at(x0, y0);
      const b = at(x1, y0);
      const c = at(x0, y1);
      const d = at(x1, y1);
      let value: number;
      if (Number.isFinite(a) && Number.isFinite(b) && Number.isFinite(c) && Number.isFinite(d)) {
        const top = a + (b - a) * tx;
        const bottom = c + (d - c) * tx;
        value = top + (bottom - top) * ty;
      } else {
        value = at(tx < 0.5 ? x0 : x1, ty < 0.5 ? y0 : y1);
      }
      out[v * width + u] = value;
    }
  }
  return { values: out, width, height };
}
