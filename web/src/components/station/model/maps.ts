import type { ColormapName } from "@vitavision/charts";
import type { CameraSignalMap, PoseEvalResponse } from "../../../types/api";
import { isUnbounded, splitLimiting } from "./format";
import type { MapKind } from "./types";

export interface MapMeta {
  kind: MapKind;
  label: string;
  /** Legend label (what the colour encodes). */
  quantity: string;
  unit: string;
  perCamera: boolean;
  /** Sequential map: inferno for light, magma for glare, viridis for signal and contrast. */
  colormap: ColormapName;
}

/** The diverging map of an A − B difference (neutral midpoint at zero). */
export const DIFF_COLORMAP: ColormapName = "blueOrange";

export const MAPS: readonly MapMeta[] = [
  { kind: "irradiance", label: "Irradiance", quantity: "E", unit: "W/m²", perCamera: false, colormap: "inferno" },
  { kind: "diffuse", label: "Diffuse", quantity: "White diffuse", unit: "e⁻", perCamera: true, colormap: "viridis" },
  { kind: "specular", label: "Specular", quantity: "Specular", unit: "e⁻", perCamera: true, colormap: "magma" },
  { kind: "gdr", label: "Glare/Diffuse", quantity: "GDR", unit: "", perCamera: true, colormap: "magma" },
  { kind: "contrast", label: "Contrast", quantity: "C_eff", unit: "", perCamera: true, colormap: "viridis" },
];

export function mapMeta(kind: MapKind): MapMeta {
  return MAPS.find((m) => m.kind === kind) ?? MAPS[0]!;
}

/** The camera a camera-dependent map shows: the selected one, else the pose's limiting camera. */
export function mapCameraId(resp: PoseEvalResponse, selected: string | null): string | null {
  const ids = resp.maps.cameras.map((c) => c.camera_id);
  if (selected && ids.includes(selected)) return selected;
  const limiting = splitLimiting(resp.kpi.severity.limiting).cameraId;
  return limiting && ids.includes(limiting) ? limiting : (ids[0] ?? null);
}

export interface MapField {
  nx: number;
  ny: number;
  /** Row-major values; `NaN` where the camera does not see the sample (never zero). */
  values: Float32Array;
  /** Samples whose ratio is unbounded (zero diffuse signal); drawn at the top of the scale. */
  unbounded: Uint8Array;
  cameraId: string | null;
  nUnseen: number;
}

function cameraSeries(cam: CameraSignalMap, kind: MapKind): (number | null)[] {
  switch (kind) {
    case "diffuse":
      return cam.white_diffuse_e;
    case "specular":
      return cam.specular_e;
    case "gdr":
      return cam.gdr;
    default:
      return cam.c_eff;
  }
}

/** The values of one map at the evaluated pose. */
export function mapField(resp: PoseEvalResponse, kind: MapKind, selected: string | null): MapField {
  const { nx, ny } = resp.maps;
  const n = nx * ny;
  const values = new Float32Array(n).fill(Number.NaN);
  const unbounded = new Uint8Array(n);
  if (kind === "irradiance") {
    resp.maps.irradiance_w_m2.forEach((v, i) => (values[i] = v));
    return { nx, ny, values, unbounded, cameraId: null, nUnseen: 0 };
  }
  const cameraId = mapCameraId(resp, selected);
  const cam = resp.maps.cameras.find((c) => c.camera_id === cameraId);
  let nUnseen = 0;
  cameraSeries(cam ?? resp.maps.cameras[0]!, kind).forEach((v, i) => {
    if (v === null) nUnseen += 1;
    else if (isUnbounded(v)) unbounded[i] = 1;
    else values[i] = v;
  });
  return { nx, ny, values, unbounded, cameraId, nUnseen };
}

/** Finite extent of one or more fields; unbounded samples are excluded (they clip high). */
export function fieldDomain(fields: readonly MapField[]): [number, number] | null {
  let lo = Infinity;
  let hi = -Infinity;
  for (const f of fields) {
    for (const v of f.values) {
      if (Number.isFinite(v)) {
        lo = Math.min(lo, v);
        hi = Math.max(hi, v);
      }
    }
  }
  if (!Number.isFinite(lo)) return null;
  return hi - lo < 1e-12 ? [lo - 0.5 * Math.abs(lo || 1), hi + 0.5 * Math.abs(hi || 1)] : [lo, hi];
}

/** Draw unbounded samples at the top of the scale (their value is "beyond any finite max"). */
export function withUnboundedAt(f: MapField, high: number): Float32Array {
  const out = Float32Array.from(f.values);
  f.unbounded.forEach((u, i) => {
    if (u) out[i] = high;
  });
  return out;
}

/** A − B on a common grid; `NaN` where either side is unseen or unbounded. */
export function differenceField(a: MapField, b: MapField): MapField | null {
  if (a.nx !== b.nx || a.ny !== b.ny) return null;
  const values = new Float32Array(a.values.length);
  for (let i = 0; i < values.length; i++) {
    const x = a.unbounded[i] || b.unbounded[i] ? Number.NaN : a.values[i]! - b.values[i]!;
    values[i] = x;
  }
  return { nx: a.nx, ny: a.ny, values, unbounded: new Uint8Array(values.length), cameraId: a.cameraId, nUnseen: 0 };
}
