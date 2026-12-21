import { useEffect, useMemo } from "react";
import * as THREE from "three";
import type { CameraDrawing, RigView } from "../../../../../types/stationDoc";
import { cameraAxis, quat } from "../../model/sceneGeometry";
import { BENCH_Z, CUT, METAL, PAINT } from "./materials";

/** Height (m) of the head's top cover; the lens fronts (the pupils) stand above it at z = 0. */
const COVER_Z = -0.012;
const COVER_T = 0.003;
const HEAD_BOTTOM = -0.085;
/**
 * One camera at its projection frame, inside the document's housing envelope (radius
 * `housing_radius_m`, `housing_length_m` behind the front rim): an S-mount lens barrel with its
 * glass at the pupil, the board camera's body behind it and a connector.
 */
function Camera({ cam, clip }: { cam: CameraDrawing; clip: THREE.Plane[] }) {
  const r = cam.housing_radius_m;
  const len = cam.housing_length_m;
  const lens = len * 0.45;
  const body = len - lens;
  const [x, y, z] = cam.station_se3_cam.translation;
  return (
    <group position={[x, y, z]} quaternion={quat(cam.station_se3_cam)}>
      {/* Along the camera's −Z (behind the pupil); cylinders are built along +Y. */}
      <mesh position={[0, 0, -lens / 2 + 0.001]} rotation={[Math.PI / 2, 0, 0]} castShadow>
        <cylinderGeometry args={[r * 0.66, r * 0.7, lens, 48]} />
        <meshStandardMaterial {...METAL.dark} />
      </mesh>
      <mesh position={[0, 0, -lens * 0.55]} rotation={[Math.PI / 2, 0, 0]} castShadow>
        <cylinderGeometry args={[r * 0.74, r * 0.74, lens * 0.3, 48]} />
        <meshStandardMaterial color="#3b3f45" metalness={0.4} roughness={0.6} />
      </mesh>
      <mesh position={[0, 0, 0.0012]}>
        <torusGeometry args={[r * 0.56, r * 0.1, 12, 48]} />
        <meshStandardMaterial {...METAL.dark} />
      </mesh>
      <mesh position={[0, 0, 0.001]}>
        <circleGeometry args={[r * 0.52, 48]} />
        <meshPhysicalMaterial color="#0d1320" roughness={0.04} metalness={0} clearcoat={1} clearcoatRoughness={0.02} />
      </mesh>
      <mesh position={[0, 0, -lens - body / 2 + 0.001]} rotation={[Math.PI / 2, 0, 0]} castShadow>
        <cylinderGeometry args={[r, r, body, 48]} />
        <meshStandardMaterial {...METAL.satin} clippingPlanes={clip} />
      </mesh>
      <mesh position={[0, 0, -len - 0.004]} rotation={[Math.PI / 2, 0, 0]}>
        <cylinderGeometry args={[0.005, 0.005, 0.009, 24]} />
        <meshStandardMaterial {...METAL.dark} />
      </mesh>
    </group>
  );
}

/** The head's top cover: a disc with a hole where each lens barrel passes through it. */
function coverGeometry(radius: number, cams: CameraDrawing[]): THREE.ExtrudeGeometry {
  const shape = new THREE.Shape();
  shape.absarc(0, 0, radius, 0, Math.PI * 2, false);
  for (const c of cams) {
    const { pupil, axis } = cameraAxis(c);
    // Where the barrel's axis crosses the cover's top.
    const t = (pupil.z - COVER_Z) / Math.max(axis.z, 0.2);
    const hole = new THREE.Path();
    hole.absarc(pupil.x - axis.x * t, pupil.y - axis.y * t, c.housing_radius_m * 1.12, 0, Math.PI * 2, true);
    shape.holes.push(hole);
  }
  const g = new THREE.ExtrudeGeometry(shape, { depth: COVER_T, bevelEnabled: false, curveSegments: 64 });
  g.translate(0, 0, COVER_Z - COVER_T);
  return g;
}

/**
 * The sensor head in the table's opening: a black-anodised housing whose top cover sits just
 * below the pupils, the rig's cameras (lens barrels through the cover, bodies inside) and the
 * column that carries it from the bench.
 */
export function SensorHead({ rig, radius, cutaway }: { rig: RigView; radius: number; cutaway: boolean }) {
  const clip = cutaway ? CUT : [];
  const cover = useMemo(() => coverGeometry(radius, rig.cameras), [radius, rig.cameras]);
  useEffect(() => () => cover.dispose(), [cover]);
  const wall = COVER_Z - COVER_T - HEAD_BOTTOM;
  const column = HEAD_BOTTOM - BENCH_Z - 0.0127;
  return (
    <group>
      <mesh geometry={cover} castShadow receiveShadow>
        <meshStandardMaterial {...METAL.dark} clippingPlanes={clip} side={THREE.DoubleSide} />
      </mesh>
      <mesh position={[0, 0, HEAD_BOTTOM + wall / 2]} rotation={[Math.PI / 2, 0, 0]} castShadow receiveShadow>
        <cylinderGeometry args={[radius, radius, wall, 96, 1, true]} />
        <meshStandardMaterial {...METAL.dark} clippingPlanes={clip} side={THREE.DoubleSide} />
      </mesh>
      {/* Mount plate the cameras are bolted to. */}
      <mesh position={[0, 0, HEAD_BOTTOM + 0.004]} rotation={[Math.PI / 2, 0, 0]} receiveShadow>
        <cylinderGeometry args={[radius, radius, 0.008, 96]} />
        <meshStandardMaterial {...METAL.satin} clippingPlanes={clip} />
      </mesh>
      <mesh position={[0, 0, BENCH_Z + 0.0127 + column / 2]} rotation={[Math.PI / 2, 0, 0]} castShadow>
        <cylinderGeometry args={[0.032, 0.032, column, 48]} />
        <meshStandardMaterial {...PAINT.charcoal} />
      </mesh>
      {rig.cameras.map((c) => (
        <Camera key={c.id} cam={c} clip={clip} />
      ))}
      {/* A standoff from each camera's back down to the mount plate. */}
      {rig.cameras.map((c) => {
        const { pupil, axis } = cameraAxis(c);
        const back = pupil.clone().sub(axis.clone().multiplyScalar(c.housing_length_m * 0.8));
        const top = back.z - c.housing_radius_m * 0.5;
        const bottom = HEAD_BOTTOM + 0.008;
        if (top <= bottom) return null;
        return (
          <mesh
            key={`${c.id}-standoff`}
            position={[back.x, back.y, (top + bottom) / 2]}
            rotation={[Math.PI / 2, 0, 0]}
          >
            <cylinderGeometry args={[0.004, 0.004, top - bottom, 16]} />
            <meshStandardMaterial {...METAL.extrusion} />
          </mesh>
        );
      })}
    </group>
  );
}
