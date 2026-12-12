import { useEffect, useMemo } from "react";
import * as THREE from "three";
import { colormapRgb } from "@vitavision/charts";
import type { VolumeIlluminationField } from "../../types/api";

/** RGBA texture of a row-major scalar grid on the inferno map; masked or NaN cells are clear. */
function fieldTexture(
  nx: number,
  ny: number,
  values: readonly number[],
  maxV: number,
  alpha: number,
  mask?: readonly boolean[],
): THREE.DataTexture {
  const data = new Uint8Array(nx * ny * 4);
  for (let i = 0; i < nx * ny; i++) {
    const v = values[i];
    const inside = mask ? mask[i] !== false : true;
    if (v === undefined || !Number.isFinite(v) || !inside) continue;
    const [r, g, b] = colormapRgb("inferno", Math.min(1, Math.max(0, v / maxV)));
    data.set([r, g, b, alpha], i * 4);
  }
  const tex = new THREE.DataTexture(data, nx, ny, THREE.RGBAFormat);
  tex.flipY = false;
  tex.magFilter = THREE.LinearFilter;
  tex.minFilter = THREE.LinearFilter;
  tex.needsUpdate = true;
  return tex;
}

interface StationVolumeSlices3DProps {
  field: VolumeIlluminationField;
  /** Draw the horizontal (XY) irradiance slices. */
  showXy?: boolean;
  /** Draw the axial (XZ) slice through the station axis. */
  showAxial?: boolean;
  /** Clear the cells outside `VolumeFieldSpec.shape` (when the field carries the mask). */
  clipToShape?: boolean;
}

/**
 * Irradiance slices of a volumetric field (station frame): the horizontal XY slices at their
 * heights and, optionally, the axial XZ slice. One inferno scale over the whole field.
 */
export function StationVolumeSlices3D({
  field,
  showXy = true,
  showAxial = false,
  clipToShape = false,
}: StationVolumeSlices3DProps) {
  const maxV = Math.max(field.volume_max_w_m2, 1e-4);
  const xy = useMemo(() => {
    if (!showXy) return [];
    const [bx, by] = field.voxel_bounds_m;
    const w = bx[1] - bx[0];
    const h = by[1] - by[0];
    const cx = 0.5 * (bx[0] + bx[1]);
    const cy = 0.5 * (by[0] + by[1]);
    return field.xy_slices.map((sl) => ({
      z: sl.z_m,
      w,
      h,
      cx,
      cy,
      tex: fieldTexture(sl.nx, sl.ny, sl.irradiance_w_m2, maxV, 135, clipToShape ? sl.inside_shape : undefined),
    }));
  }, [field, maxV, showXy, clipToShape]);

  const axial = useMemo(() => {
    if (!showAxial) return null;
    const a = field.axial_xz;
    const mask = a.obstacle_mask.map((blocked) => !blocked);
    return {
      w: a.lateral_bounds_m[1] - a.lateral_bounds_m[0],
      h: a.z_bounds_m[1] - a.z_bounds_m[0],
      cx: 0.5 * (a.lateral_bounds_m[0] + a.lateral_bounds_m[1]),
      cz: 0.5 * (a.z_bounds_m[0] + a.z_bounds_m[1]),
      tex: fieldTexture(a.nx, a.nz, a.irradiance_w_m2, maxV, 165, mask),
    };
  }, [field, maxV, showAxial]);

  useEffect(
    () => () => {
      xy.forEach((s) => s.tex.dispose());
      axial?.tex.dispose();
    },
    [xy, axial],
  );

  return (
    <>
      {xy.map((sl, idx) => (
        <mesh key={idx} position={[sl.cx, sl.cy, sl.z]}>
          <planeGeometry args={[sl.w, sl.h]} />
          <meshBasicMaterial map={sl.tex} transparent side={THREE.DoubleSide} depthWrite={false} />
        </mesh>
      ))}
      {axial && (
        // The XZ plane: a plane in local XY rotated +90° about X so local Y runs along +Z.
        <mesh position={[axial.cx, 0, axial.cz]} rotation={[Math.PI / 2, 0, 0]}>
          <planeGeometry args={[axial.w, axial.h]} />
          <meshBasicMaterial map={axial.tex} transparent side={THREE.DoubleSide} depthWrite={false} />
        </mesh>
      )}
    </>
  );
}
