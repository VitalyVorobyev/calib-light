import { useEffect, useMemo } from "react";
import * as THREE from "three";
import { Line } from "@react-three/drei";
import { colormapRgb, type ColormapName } from "@vitavision/charts";
import { TargetBoard } from "@vitavision/three-react";
import type { CameraGeometry, Pose3, SpecularFootprint } from "../../../../types/api";
import { frustumCorners, type V3 } from "../../model/geometry";
import { fieldDomain, withUnboundedAt, type MapField } from "../../model/maps";
import { smoothFactor, smoothRaster } from "../../model/raster";
import { volumeRadiusAt } from "../../model/request";
import type { MapRender, VolumeSpec } from "../../model/types";

/** The target at its pose, its reflective (−Z) face coloured by the selected map. */
export function Target3D({
  pose,
  width,
  height,
  field,
  colormap,
  render,
}: {
  pose: Pose3;
  width: number;
  height: number;
  field: MapField | null;
  colormap: ColormapName;
  render: MapRender;
}) {
  const texture = useMemo(() => {
    if (!field) return null;
    const domain = fieldDomain([field]);
    if (!domain) return null;
    const raw = withUnboundedAt(field, domain[1]);
    const r =
      render === "smooth"
        ? smoothRaster(raw, field.nx, field.ny, smoothFactor(field.nx, 256))
        : { values: raw, width: field.nx, height: field.ny };
    const span = Math.max(domain[1] - domain[0], 1e-12);
    const data = new Uint8Array(r.width * r.height * 4);
    r.values.forEach((v, i) => {
      if (!Number.isFinite(v)) return; // unseen: transparent, the board shows through
      const [cr, cg, cb] = colormapRgb(colormap, (v - domain[0]) / span);
      data.set([cr, cg, cb, 255], i * 4);
    });
    const tex = new THREE.DataTexture(data, r.width, r.height, THREE.RGBAFormat);
    tex.magFilter = THREE.NearestFilter;
    tex.minFilter = THREE.NearestFilter;
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.needsUpdate = true;
    return tex;
  }, [field, colormap, render]);
  useEffect(() => () => texture?.dispose(), [texture]);

  const q = pose.rotation;
  return (
    <group position={pose.translation} quaternion={new THREE.Quaternion(q[0], q[1], q[2], q[3])}>
      <TargetBoard width={width} height={height} />
      {texture && (
        // Sample rows run along +Y and columns along +X in the target frame; seen from below.
        <mesh position={[0, 0, -0.0008]}>
          <planeGeometry args={[width, height]} />
          <meshBasicMaterial map={texture} side={THREE.BackSide} transparent />
        </mesh>
      )}
    </group>
  );
}

/** Pupil → target sample → table hit (or 0.15 m along the mirror ray) for each footprint. */
export function MirrorRays3D({
  pupil,
  footprints,
  colour,
}: {
  pupil: CameraGeometry;
  footprints: readonly SpecularFootprint[];
  colour: string;
}) {
  return (
    <group>
      {footprints.map((f) => {
        const p = f.target_point_station_m;
        const d = f.mirror_dir_station;
        const hit = f.table_hit_m;
        const end: V3 = hit ? [hit[0], hit[1], 0] : [p[0] + 0.15 * d[0], p[1] + 0.15 * d[1], p[2] + 0.15 * d[2]];
        return (
          <Line
            key={f.sample_index}
            points={[pupil.position_m, p, end]}
            color={colour}
            lineWidth={1.25}
            transparent
            opacity={0.85}
            dashed={!hit}
            dashSize={0.006}
            gapSize={0.004}
          />
        );
      })}
    </group>
  );
}

function circle(r: number, z: number, n = 96): V3[] {
  return Array.from({ length: n + 1 }, (_, i) => {
    const a = (2 * Math.PI * i) / n;
    return [r * Math.cos(a), r * Math.sin(a), z];
  });
}

/** The working volume as a wireframe, with the cross-section at the target height. */
export function VolumeWireframe3D({ volume, poseZ, colour }: { volume: VolumeSpec; poseZ: number; colour: string }) {
  const r0 = volumeRadiusAt(volume, volume.zMinM);
  const r1 = volumeRadiusAt(volume, volume.zMaxM);
  const rp = volumeRadiusAt(volume, poseZ);
  const verticals = Array.from({ length: 8 }, (_, k) => {
    const a = (k * Math.PI) / 4;
    const [c, s] = [Math.cos(a), Math.sin(a)];
    return [
      [r0 * c, r0 * s, volume.zMinM],
      [r1 * c, r1 * s, volume.zMaxM],
    ] as V3[];
  });
  return (
    <group>
      <Line points={circle(r0, volume.zMinM)} color={colour} lineWidth={1} transparent opacity={0.6} />
      <Line points={circle(r1, volume.zMaxM)} color={colour} lineWidth={1} transparent opacity={0.6} />
      {verticals.map((pts, i) => (
        <Line key={i} points={pts} color={colour} lineWidth={1} transparent opacity={0.35} />
      ))}
      <Line points={circle(rp, poseZ)} color={colour} lineWidth={1.5} dashed dashSize={0.01} gapSize={0.006} />
    </group>
  );
}

/** Frustum edges (apex to far corners, then the far outline) as line-segment pairs. */
function frustumSegments(cam: CameraGeometry, depth: number): V3[] | null {
  const c = frustumCorners(cam, depth);
  if (!c) return null;
  const apex = cam.position_m;
  const out: V3[] = [];
  c.forEach((p, k) => out.push(apex, p, p, c[(k + 1) % c.length]!));
  return out;
}

/**
 * The evaluated cameras: a pupil dot each and its field of view as a frustum reaching the target
 * plane (the server's image bounds). Clicking a pupil isolates the camera.
 */
export function Pupils3D({
  cameras,
  colours,
  selected,
  targetCentre,
  onSelect,
}: {
  cameras: readonly CameraGeometry[];
  colours: readonly string[];
  selected: string | null;
  targetCentre: V3;
  onSelect: (id: string | null) => void;
}) {
  return (
    <group>
      {cameras.map((cam, i) => {
        const id = cam.camera_id;
        const isSel = id === selected;
        const dim = selected !== null && !isSel;
        const colour = colours[i] ?? "#888888";
        const [x, y, z] = cam.position_m;
        const [ax, ay, az] = cam.optical_axis;
        const along = (targetCentre[0] - x) * ax + (targetCentre[1] - y) * ay + (targetCentre[2] - z) * az;
        const segments = frustumSegments(cam, Math.min(0.6, Math.max(0.03, along)));
        return (
          <group key={id}>
            <mesh
              position={cam.position_m}
              onClick={(e) => {
                e.stopPropagation();
                onSelect(isSel ? null : id);
              }}
            >
              <sphereGeometry args={[isSel ? 0.0065 : 0.0045, 16, 12]} />
              <meshBasicMaterial color={colour} transparent opacity={dim ? 0.35 : 1} />
            </mesh>
            {segments && (
              <Line
                points={segments}
                segments
                color={colour}
                lineWidth={isSel ? 1.75 : 1}
                transparent
                opacity={isSel ? 0.95 : dim ? 0.12 : 0.4}
              />
            )}
          </group>
        );
      })}
    </group>
  );
}
