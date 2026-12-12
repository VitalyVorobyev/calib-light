import type { CameraGeometry, Pose3 } from "../../../types/api";

export type V3 = [number, number, number];
export type V2 = [number, number];

/** Rotate `v` by the unit quaternion `[qx, qy, qz, qw]`. */
export function rotate(q: Pose3["rotation"], v: V3): V3 {
  const [x, y, z, w] = q;
  const tx = 2 * (y * v[2] - z * v[1]);
  const ty = 2 * (z * v[0] - x * v[2]);
  const tz = 2 * (x * v[1] - y * v[0]);
  return [
    v[0] + w * tx + (y * tz - z * ty),
    v[1] + w * ty + (z * tx - x * tz),
    v[2] + w * tz + (x * ty - y * tx),
  ];
}

/** A target-frame point in the station frame. */
export function toStation(pose: Pose3, p: V3): V3 {
  const r = rotate(pose.rotation, p);
  return [r[0] + pose.translation[0], r[1] + pose.translation[1], r[2] + pose.translation[2]];
}

/** Corners of a `w × h` target (target frame, centred) in the station frame. */
export function targetCorners(pose: Pose3, w: number, h: number): V3[] {
  return [
    [-w / 2, -h / 2, 0],
    [w / 2, -h / 2, 0],
    [w / 2, h / 2, 0],
    [-w / 2, h / 2, 0],
  ].map((p) => toStation(pose, p as V3));
}

/**
 * Corners of a camera's frustum (station frame) at `depth` metres along its optical axis, from
 * the image's tangent bounds or, failing those, a square of its half field of view.
 */
export function frustumCorners(cam: CameraGeometry, depth: number): V3[] | null {
  const tx = cam.tan_x_bounds ?? (cam.half_fov_deg !== undefined ? symmetricTan(cam.half_fov_deg) : null);
  const ty = cam.tan_y_bounds ?? (cam.half_fov_deg !== undefined ? symmetricTan(cam.half_fov_deg) : null);
  if (!tx || !ty) return null;
  const pose = cam.station_se3_camera;
  return [
    [tx[0], ty[0]],
    [tx[1], ty[0]],
    [tx[1], ty[1]],
    [tx[0], ty[1]],
  ].map(([x, y]) => toStation(pose, [x! * depth, y! * depth, depth]));
}

function symmetricTan(halfDeg: number): [number, number] {
  const t = Math.tan((halfDeg * Math.PI) / 180);
  return [-t, t];
}

/** SVG path of an annular sector in the top view (y flipped: +Y points up on screen). */
export function annularSectorPath(
  r0: number,
  r1: number,
  phi0: number,
  phi1: number,
): string {
  const span = phi1 - phi0;
  if (span >= 2 * Math.PI - 1e-6) {
    // A full annulus: two concentric circles, drawn with the even-odd rule.
    const circle = (r: number) =>
      `M ${r} 0 A ${r} ${r} 0 1 0 ${-r} 0 A ${r} ${r} 0 1 0 ${r} 0 Z`;
    return r0 > 0 ? `${circle(r1)} ${circle(r0)}` : circle(r1);
  }
  const large = span > Math.PI ? 1 : 0;
  const p = (r: number, a: number) => `${(r * Math.cos(a)).toFixed(5)} ${(-r * Math.sin(a)).toFixed(5)}`;
  return [
    `M ${p(r0, phi0)}`,
    `L ${p(r1, phi0)}`,
    `A ${r1} ${r1} 0 ${large} 0 ${p(r1, phi1)}`,
    `L ${p(r0, phi1)}`,
    r0 > 0 ? `A ${r0} ${r0} 0 ${large} 1 ${p(r0, phi0)}` : "",
    "Z",
  ].join(" ");
}

/** SVG polyline points of station-plane coordinates (y flipped). */
export function svgPoints(points: readonly V2[]): string {
  return points.map(([x, y]) => `${x.toFixed(5)},${(-y).toFixed(5)}`).join(" ");
}
