import * as THREE from "three";
import { colormapRgb } from "@vitavision/charts";
import type { Quaternion, RotationView, Vec3 } from "@vitavision/ui";
import type { ValuePlane } from "@vitavision/stage2d";
import type { IrradianceGrid } from "../types/api";

/**
 * RotationView converting between wire quaternions `[qx, qy, qz, qw]` and intrinsic XYZ Euler radians,
 * matching nalgebra's `UnitQuaternion::from_euler_angles(rx, ry, rz)` used in `calib-light-core`.
 */
export const XYZ_EULER_ROTATION_VIEW: RotationView = {
  labels: ["Rx", "Ry", "Rz"],
  toEuler: (q: Quaternion): Vec3 => {
    const euler = new THREE.Euler().setFromQuaternion(new THREE.Quaternion(q[0], q[1], q[2], q[3]), "XYZ");
    return [euler.x, euler.y, euler.z];
  },
  fromEuler: (angles: Vec3): Quaternion => {
    const q = new THREE.Quaternion().setFromEuler(new THREE.Euler(angles[0], angles[1], angles[2], "XYZ"));
    return [q.x, q.y, q.z, q.w];
  },
};

/** Compute a Three.js quaternion aligning local `+Z` to `aimWorld`. */
export function quaternionFromAimZ(aimWorld: readonly [number, number, number]): [number, number, number, number] {
  const dir = new THREE.Vector3(aimWorld[0], aimWorld[1], aimWorld[2]);
  if (dir.lengthSq() < 1e-12) return [0, 0, 0, 1];
  dir.normalize();
  const q = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 0, 1), dir);
  return [q.x, q.y, q.z, q.w];
}

/** Approximate sRGB hex color for a given LED wavelength in nanometers. */
export function wavelengthToHex(nm: number): string {
  if (nm < 425) return "#8b5cf6"; // 405 nm UV/violet
  if (nm < 485) return "#3b82f6"; // 450 nm blue
  if (nm < 565) return "#22c55e"; // 525 nm green
  if (nm < 610) return "#f59e0b"; // amber
  if (nm < 700) return "#ef4444"; // 630 nm red
  return "#991b1b"; // 850 nm NIR indicator
}

/** Build a single-channel `@vitavision/stage2d` `ValuePlane` from a row-major float array. */
export function makeValuePlane(width: number, height: number, data: readonly number[]): ValuePlane {
  return {
    width,
    height,
    stride: 1,
    channels: 1,
    values: Float32Array.from(data),
  };
}

/** Rasterize an `IrradianceGrid` onto an offscreen canvas using a shared `[minV, maxV]` inferno scale. */
export function rasterizeIrradianceToDataUrl(
  grid: IrradianceGrid,
  minV: number,
  maxV: number,
): string {
  const canvas = document.createElement("canvas");
  canvas.width = grid.nx;
  canvas.height = grid.ny;
  const ctx = canvas.getContext("2d");
  if (!ctx) return "";
  const img = ctx.createImageData(grid.nx, grid.ny);
  const span = Math.max(maxV - minV, 1e-6);
  for (let i = 0; i < grid.nx * grid.ny; i++) {
    const val = grid.values_w_m2[i] ?? 0;
    const t = Math.min(1, Math.max(0, (val - minV) / span));
    const [r, g, b] = colormapRgb("inferno", t);
    const p = i * 4;
    img.data[p] = r;
    img.data[p + 1] = g;
    img.data[p + 2] = b;
    img.data[p + 3] = 255;
  }
  ctx.putImageData(img, 0, 0);
  return canvas.toDataURL("image/png");
}
