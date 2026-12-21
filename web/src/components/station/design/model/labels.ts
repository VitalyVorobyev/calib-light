import type { PoseLevels, RigView, StationRigKind } from "../../../../types/stationDoc";

const KIND: Record<StationRigKind, string> = {
  six_camera: "Six-camera ring",
  three_camera: "Three-camera rig",
  long_six_camera: "Long-range ring (nominal)",
};

export function rigKindLabel(kind: StationRigKind): string {
  return KIND[kind] ?? kind;
}

/** "Six-camera ring, 75–175 mm" */
export function rigLabel(rig: RigView): string {
  const r = rig.levels?.working_range;
  const mm = (m: number) => Math.round(m * 1000);
  return r ? `${rigKindLabel(rig.kind)}, ${mm(r.z_min_m)}–${mm(r.z_max_m)} mm` : rigKindLabel(rig.kind);
}

/** "125 mm, level" or "150 mm, 24°" */
export function poseLabel(p: PoseLevels): string {
  const z = Math.round(p.z_m * 1000);
  return p.tilt_deg === 0 ? `${z} mm, level` : `${z} mm, ${p.tilt_deg.toFixed(0)}°`;
}

export const pct = (v: number, digits = 0) => `${(v * 100).toFixed(digits)} %`;
