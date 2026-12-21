/**
 * Drawing geometry of a station document's scene (station frame, metres, +Z up). Display only:
 * every physical figure (radiance, levels) comes from the server; this places hardware and
 * traces straight lines for the overlays.
 */

import * as THREE from "three";
import type { Pose3 } from "../../../../types/api";
import type { CameraDrawing, EmitterDrawing, RigView } from "../../../../types/stationDoc";

export type V3 = [number, number, number];

export function quat(p: Pose3): THREE.Quaternion {
  const [x, y, z, w] = p.rotation;
  return new THREE.Quaternion(x, y, z, w);
}

export function matrixOf(p: Pose3): THREE.Matrix4 {
  const [tx, ty, tz] = p.translation;
  return new THREE.Matrix4().compose(new THREE.Vector3(tx, ty, tz), quat(p), new THREE.Vector3(1, 1, 1));
}

/** A camera's pupil and unit optical axis (station frame). */
export function cameraAxis(c: CameraDrawing): { pupil: THREE.Vector3; axis: THREE.Vector3 } {
  const [x, y, z] = c.station_se3_cam.translation;
  return {
    pupil: new THREE.Vector3(x, y, z),
    axis: new THREE.Vector3(0, 0, 1).applyQuaternion(quat(c.station_se3_cam)).normalize(),
  };
}

/** The luminous span of the station's flat emitters: inner and outer radius (m). */
export function luminousSpan(emitters: EmitterDrawing[]): { inner: number; outer: number } | null {
  const rev = emitters.filter((e) => e.kind === "revolved");
  if (!rev.length) return null;
  return {
    inner: Math.min(...rev.map((e) => Math.min(e.start_rz_m[0], e.end_rz_m[0]))),
    outer: Math.max(...rev.map((e) => Math.max(e.start_rz_m[0], e.end_rz_m[0]))),
  };
}

/**
 * Radius (m) of the sensor head that holds `rig`'s cameras: the farthest reach of any camera's
 * housing envelope (front rim at the pupil, `housing_length_m` back along its axis, radius
 * `housing_radius_m`), plus a 2 mm wall.
 */
export function headRadius(rig: RigView | null): number {
  if (!rig || !rig.cameras.length) return 0.085;
  const reach = Math.max(
    ...rig.cameras.map((c) => {
      const { pupil, axis } = cameraAxis(c);
      const back = pupil.clone().sub(axis.clone().multiplyScalar(c.housing_length_m));
      return Math.max(Math.hypot(pupil.x, pupil.y), Math.hypot(back.x, back.y)) + c.housing_radius_m;
    }),
  );
  return Math.max(0.06, reach + 0.002);
}

/** Corners of a camera's image at depth `d` along its axis (pinhole, station frame). */
export function frustumCorners(c: CameraDrawing, d: number): THREE.Vector3[] {
  const m = matrixOf(c.station_se3_cam);
  return [
    [0, 0],
    [c.width_px, 0],
    [c.width_px, c.height_px],
    [0, c.height_px],
  ].map(([u, v]) => new THREE.Vector3(((u! - c.cx) / c.fx) * d, ((v! - c.cy) / c.fy) * d, d).applyMatrix4(m));
}

/** Probe points of the active area (target frame): the centre and the quadrant centres. */
export function probePoints(active: [number, number]): [number, number][] {
  const [qx, qy] = [active[0] / 4, active[1] / 4];
  return [
    [0, 0],
    [-qx, -qy],
    [qx, -qy],
    [qx, qy],
    [-qx, qy],
  ];
}

/**
 * The cover's mirror ray of a camera through a target point: pupil → point → where the
 * reflected ray meets the table plane `z = 0` (`null` when it goes up). Straight lines; the
 * cover's thickness is ignored at this scale.
 */
export function mirrorRay(
  pupil: THREE.Vector3,
  targetPose: Pose3,
  xy: [number, number],
): { point: THREE.Vector3; hit: THREE.Vector3 | null } {
  const m = matrixOf(targetPose);
  const point = new THREE.Vector3(xy[0], xy[1], 0).applyMatrix4(m);
  const normal = new THREE.Vector3(0, 0, -1).applyQuaternion(quat(targetPose)).normalize();
  const d = point.clone().sub(pupil).normalize();
  const r = d.clone().sub(normal.clone().multiplyScalar(2 * d.dot(normal)));
  if (r.z >= -1e-6) return { point, hit: null };
  const t = -point.z / r.z;
  return { point, hit: point.clone().add(r.multiplyScalar(t)) };
}

/** Fallback pose when a rig has no levels: level, at its cameras' focus height. */
export function focusPose(rig: RigView | null): Pose3 {
  const z = rig?.levels?.working_range.focus_m ?? rig?.cameras[0]?.focus_distance_m ?? 0.15;
  return { rotation: [0, 0, 0, 1], translation: [0, 0, z] };
}
