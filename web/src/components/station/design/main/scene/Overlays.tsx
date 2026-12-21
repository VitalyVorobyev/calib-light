import { Line } from "@react-three/drei";
import { useFrame } from "@react-three/fiber";
import type { ReactNode, RefObject } from "react";
import * as THREE from "three";
import type { Pose3 } from "../../../../../types/api";
import type { RigView, WorkingRangeView } from "../../../../../types/stationDoc";
import { cameraAxis, frustumCorners, mirrorRay, probePoints, type V3 } from "../../model/sceneGeometry";

/** Camera hues of the overlays (validated set of the station explorer, light surface). */
export const CAMERA_HUES = ["#0f92c5", "#b57c38", "#7e5be6", "#e04b9b", "#2f9e6e", "#c2410c"];

const circle = (r: number, z: number, n = 96): V3[] =>
  Array.from({ length: n + 1 }, (_, i) => {
    const a = (i / n) * Math.PI * 2;
    return [r * Math.cos(a), r * Math.sin(a), z];
  });

/** The rig's working range: a cylinder of the lateral limit from its lowest to its highest height. */
export function WorkingVolume({ range, radius = 0.15 }: { range: WorkingRangeView; radius?: number }) {
  const colour = "#7d8794";
  const verticals = 8;
  return (
    <group>
      <Line points={circle(radius, range.z_min_m)} color={colour} lineWidth={1} transparent opacity={0.7} />
      <Line points={circle(radius, range.z_max_m)} color={colour} lineWidth={1} transparent opacity={0.7} />
      <Line
        points={circle(radius, range.focus_m)}
        color={colour}
        lineWidth={1}
        dashed
        dashSize={0.008}
        gapSize={0.006}
        transparent
        opacity={0.55}
      />
      {Array.from({ length: verticals }, (_, i) => {
        const a = (i / verticals) * Math.PI * 2;
        const [x, y] = [radius * Math.cos(a), radius * Math.sin(a)];
        return (
          <Line
            key={i}
            points={[
              [x, y, range.z_min_m],
              [x, y, range.z_max_m],
            ]}
            color={colour}
            lineWidth={1}
            transparent
            opacity={0.45}
          />
        );
      })}
    </group>
  );
}

/** Each camera's field of view up to the target's height (pinhole, no distortion). */
export function Frustums({ rig, depth }: { rig: RigView; depth: number }) {
  return (
    <group>
      {rig.cameras.map((c, i) => {
        const { pupil, axis } = cameraAxis(c);
        const d = depth / Math.max(axis.z, 0.3);
        const corners = frustumCorners(c, d).map((v) => v.toArray() as V3);
        const p = pupil.toArray() as V3;
        const colour = CAMERA_HUES[i % CAMERA_HUES.length]!;
        return (
          <group key={c.id}>
            {corners.map((q, k) => (
              <Line key={k} points={[p, q]} color={colour} lineWidth={1} transparent opacity={0.6} />
            ))}
            <Line points={[...corners, corners[0]!]} color={colour} lineWidth={1.5} transparent opacity={0.8} />
          </group>
        );
      })}
    </group>
  );
}

/**
 * The cover's mirror rays: from each camera through the probe points of the active area,
 * reflected down to the table plane. Where they land is the part of the table the camera sees
 * mirrored in the cover there.
 */
export function MirrorRays({
  rig,
  pose,
  active,
  tableRadius,
}: {
  rig: RigView;
  pose: Pose3;
  active: [number, number];
  /** Rays that land beyond the table stop at its edge, undotted: they see the dark room. */
  tableRadius: number;
}) {
  const points = probePoints(active);
  return (
    <group>
      {rig.cameras.map((c, i) => {
        const { pupil } = cameraAxis(c);
        const colour = CAMERA_HUES[i % CAMERA_HUES.length]!;
        return points.map((xy, k) => {
          const { point, hit: far } = mirrorRay(pupil, pose, xy);
          if (!far) return null;
          const r = Math.hypot(far.x, far.y);
          const onTable = r <= tableRadius;
          // Beyond the table: stop where the ray crosses 1.12 × its radius.
          const hit = onTable ? far : point.clone().lerp(far, clipAt(point, far, tableRadius * 1.12));
          return (
            <group key={`${c.id}-${k}`}>
              <Line
                points={[pupil.toArray() as V3, point.toArray() as V3, hit.toArray() as V3]}
                color={colour}
                lineWidth={1}
                transparent
                opacity={0.75}
              />
              {onTable && (
                <mesh position={[hit.x, hit.y, 0.0008]}>
                  <circleGeometry args={[0.004, 20]} />
                  <meshBasicMaterial color={colour} />
                </mesh>
              )}
            </group>
          );
        });
      })}
    </group>
  );
}

/** The fraction along `a → b` (horizontal radius growing) where the radius reaches `r` (1 if never). */
function clipAt(a: THREE.Vector3, b: THREE.Vector3, r: number): number {
  const ra = Math.hypot(a.x, a.y);
  const rb = Math.hypot(b.x, b.y);
  if (rb <= r || rb <= ra) return 1;
  // Radius along a straight segment is convex; bisect for the crossing.
  let lo = 0;
  let hi = 1;
  for (let k = 0; k < 30; k++) {
    const t = (lo + hi) / 2;
    const x = a.x + (b.x - a.x) * t;
    const y = a.y + (b.y - a.y) * t;
    if (Math.hypot(x, y) < r) lo = t;
    else hi = t;
  }
  return lo;
}

/** A label pinned to a point of the scene, drawn as HTML over the canvas. */
export interface SceneLabel {
  key: string;
  at: V3;
  content: ReactNode;
}

/**
 * Keeps the overlay's label elements over their scene points: projects each point every frame
 * and moves its element (no React state; labels behind the camera are hidden). Mounted inside
 * the canvas; the elements live in {@link LabelLayer} beside it.
 */
export function LabelProjector({ points, refs }: { points: V3[]; refs: RefObject<(HTMLDivElement | null)[]> }) {
  const v = new THREE.Vector3();
  useFrame(({ camera, size }) => {
    points.forEach((p, i) => {
      const el = refs.current[i];
      if (!el) return;
      v.set(p[0], p[1], p[2]).project(camera);
      if (v.z > 1 || v.z < -1) {
        el.style.visibility = "hidden";
        return;
      }
      const x = ((v.x + 1) / 2) * size.width;
      const y = ((1 - v.y) / 2) * size.height;
      el.style.visibility = "visible";
      el.style.transform = `translate(${x.toFixed(1)}px, ${y.toFixed(1)}px) translate(-50%, -50%)`;
    });
  });
  return null;
}

/** The label elements, over the canvas; {@link LabelProjector} places them. */
export function LabelLayer({ labels, refs }: { labels: SceneLabel[]; refs: RefObject<(HTMLDivElement | null)[]> }) {
  return (
    <div className="pointer-events-none absolute inset-0 overflow-hidden" aria-hidden>
      {labels.map((l, i) => (
        <div
          key={l.key}
          ref={(el) => {
            refs.current[i] = el;
          }}
          style={{ visibility: "hidden" }}
          className="absolute top-0 left-0 w-max max-w-60 rounded-control border border-black/10 bg-white/90 px-2 py-1 text-[11px] leading-snug text-neutral-800 shadow-sm"
        >
          {l.content}
        </div>
      ))}
    </div>
  );
}
