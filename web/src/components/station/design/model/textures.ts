import * as THREE from "three";
import type { EmitterDrawing, PatternView } from "../../../../types/stationDoc";

/** Relative radiance at radius `r` of the flat emitters near the table plane (0 between samples' ends). */
export function relativeRadianceAt(emitters: EmitterDrawing[], r: number): number {
  let sum = 0;
  for (const e of emitters) {
    if (e.kind !== "revolved" || Math.abs(e.start_rz_m[1]) > 0.005 || Math.abs(e.end_rz_m[1]) > 0.005) continue;
    const s = e.samples;
    const first = s[0];
    const last = s[s.length - 1];
    if (!first || !last) continue;
    const [lo, hi] = first[0] <= last[0] ? [first[0], last[0]] : [last[0], first[0]];
    if (r < lo || r > hi) continue;
    // Samples are evenly spaced along the meridian: interpolate by position.
    const t = ((r - first[0]) / (last[0] - first[0])) * (s.length - 1);
    const i = Math.min(s.length - 2, Math.max(0, Math.floor(t)));
    const a = s[i]![2];
    const b = s[i + 1]![2];
    sum += a + (b - a) * (t - i);
  }
  return Math.min(1, sum);
}

/**
 * The table's radiance as a square texture over `[-outer, outer]²` (what `RingGeometry`'s UVs
 * span): grey levels proportional to the relative radiance, for an emissive map.
 */
export function radianceTexture(emitters: EmitterDrawing[], outer: number, size = 1024): THREE.CanvasTexture {
  const canvas = document.createElement("canvas");
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext("2d")!;
  const img = ctx.createImageData(size, size);
  // Radial lookup table: the profile at 2048 radii.
  const n = 2048;
  const lut = new Float32Array(n);
  for (let k = 0; k < n; k++) lut[k] = relativeRadianceAt(emitters, (k / (n - 1)) * outer);
  for (let j = 0; j < size; j++) {
    for (let i = 0; i < size; i++) {
      const x = ((i + 0.5) / size) * 2 - 1;
      const y = ((j + 0.5) / size) * 2 - 1;
      const k = Math.min(n - 1, Math.round(Math.hypot(x, y) * (n - 1)));
      const v = Math.round(255 * (lut[k] ?? 0));
      const o = (j * size + i) * 4;
      img.data[o] = v;
      img.data[o + 1] = v;
      img.data[o + 2] = v;
      img.data[o + 3] = 255;
    }
  }
  ctx.putImageData(img, 0, 0);
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 8;
  return tex;
}

/** The pattern a rig is shown, as a texture of the print (row 0 at print-top). */
export function patternTexture(pattern: PatternView): THREE.Texture {
  const tex = new THREE.TextureLoader().load(`data:image/png;base64,${pattern.png_base64}`);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 8;
  tex.generateMipmaps = true;
  tex.minFilter = THREE.LinearMipmapLinearFilter;
  return tex;
}

/** An optical breadboard's top: M6 holes on a 25 mm grid over `size_m`, as a colour map. */
export function breadboardTexture(sizeM: number, pitchM = 0.025, px = 1024): THREE.CanvasTexture {
  const canvas = document.createElement("canvas");
  canvas.width = px;
  canvas.height = px;
  const ctx = canvas.getContext("2d")!;
  ctx.fillStyle = "#56595e";
  ctx.fillRect(0, 0, px, px);
  const n = Math.floor(sizeM / pitchM);
  const step = (pitchM / sizeM) * px;
  const offset = (px - (n - 1) * step) / 2;
  ctx.fillStyle = "#1d1f22";
  for (let i = 0; i < n; i++) {
    for (let j = 0; j < n; j++) {
      ctx.beginPath();
      ctx.arc(offset + i * step, offset + j * step, step * 0.13, 0, Math.PI * 2);
      ctx.fill();
    }
  }
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 8;
  return tex;
}
