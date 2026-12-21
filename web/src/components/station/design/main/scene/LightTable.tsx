import { useEffect, useMemo } from "react";
import * as THREE from "three";
import type { EmitterDrawing } from "../../../../../types/stationDoc";
import { breadboardTexture, radianceTexture } from "../../model/textures";
import { BENCH_Z, CUT, METAL, PAINT } from "./materials";

/** A solid ring of revolution about +Z from a closed `[r, z]` outline. */
function lathe(outline: [number, number][], segments = 160): THREE.LatheGeometry {
  const g = new THREE.LatheGeometry(
    outline.map(([r, z]) => new THREE.Vector2(r, z)),
    segments,
  );
  // Lathe revolves about +Y: turn +Y onto +Z.
  g.rotateX(Math.PI / 2);
  g.computeVertexNormals();
  return g;
}

function ringOutline(r0: number, r1: number, z0: number, z1: number): [number, number][] {
  return [
    [r0, z0],
    [r1, z0],
    [r1, z1],
    [r0, z1],
    [r0, z0],
  ];
}

/** Depth of the table's housing below the diffuser (m). */
const HOUSING_DEPTH = 0.045;
const DIFFUSER_THICKNESS = 0.003;

/**
 * The light table as hardware: a diffuser annulus flush with the cameras' pupils (`z = 0`), lit
 * by the station's radiance profile (tapers included), in an anodised housing with a raised
 * rim and an inner collar around the sensor head, on four extrusion posts on an optical breadboard.
 */
export function LightTable({
  emitters,
  holeRadius,
  luminousOuter,
  colour,
  cutaway,
}: {
  emitters: EmitterDrawing[];
  holeRadius: number;
  luminousOuter: number;
  /** Emissive colour of the full radiance. */
  colour: string;
  cutaway: boolean;
}) {
  const outer = luminousOuter + 0.012;
  const rimOuter = outer + 0.016;
  const clip = cutaway ? CUT : [];

  const geoms = useMemo(
    () => ({
      top: new THREE.RingGeometry(holeRadius, outer, 256, 1),
      diffuser: lathe(ringOutline(holeRadius, outer, -DIFFUSER_THICKNESS, -0.0002)),
      collar: lathe(ringOutline(holeRadius - 0.004, holeRadius, -HOUSING_DEPTH, 0.0015)),
      rim: lathe([
        [outer, -HOUSING_DEPTH],
        [rimOuter, -HOUSING_DEPTH],
        [rimOuter, 0.002],
        [rimOuter - 0.003, 0.005],
        [outer, 0.005],
        [outer, -HOUSING_DEPTH],
      ]),
      pan: lathe(ringOutline(holeRadius - 0.004, rimOuter, -HOUSING_DEPTH - 0.006, -HOUSING_DEPTH)),
    }),
    [holeRadius, outer, rimOuter],
  );
  useEffect(() => () => Object.values(geoms).forEach((g) => g.dispose()), [geoms]);

  // The texture spans the top ring's UV square, [-outer, outer]².
  const texture = useMemo(() => radianceTexture(emitters, outer), [emitters, outer]);
  useEffect(() => () => texture.dispose(), [texture]);

  const board = 0.9;
  const boardT = 0.0127;
  const boardTexture = useMemo(() => breadboardTexture(board), []);
  useEffect(() => () => boardTexture.dispose(), [boardTexture]);

  const post = 0.03;
  const postTop = -HOUSING_DEPTH - 0.006;
  const postLen = postTop - BENCH_Z - boardT;
  const postAt = rimOuter * 0.62;

  return (
    <group>
      {/* The optical breadboard the station is bolted to. */}
      <mesh position={[0, 0, BENCH_Z + boardT / 2]} castShadow receiveShadow>
        <boxGeometry args={[board, board, boardT]} />
        <meshStandardMaterial attach="material-0" color="#45484d" metalness={0.5} roughness={0.5} />
        <meshStandardMaterial attach="material-1" color="#45484d" metalness={0.5} roughness={0.5} />
        <meshStandardMaterial attach="material-2" color="#45484d" metalness={0.5} roughness={0.5} />
        <meshStandardMaterial attach="material-3" color="#45484d" metalness={0.5} roughness={0.5} />
        <meshStandardMaterial attach="material-4" map={boardTexture} metalness={0.45} roughness={0.55} />
        <meshStandardMaterial attach="material-5" color="#45484d" metalness={0.5} roughness={0.5} />
      </mesh>
      {/* Diffuser top: milky acrylic, its emission the station's radiance profile. */}
      <mesh geometry={geoms.top} receiveShadow>
        <meshStandardMaterial
          color="#eeeef3"
          roughness={0.55}
          emissive={colour}
          emissiveMap={texture}
          emissiveIntensity={1.35}
          clippingPlanes={clip}
          side={THREE.DoubleSide}
        />
      </mesh>
      <mesh geometry={geoms.diffuser}>
        <meshStandardMaterial color="#d8d8de" roughness={0.6} clippingPlanes={clip} side={THREE.DoubleSide} />
      </mesh>
      <mesh geometry={geoms.collar} castShadow receiveShadow>
        <meshStandardMaterial {...METAL.dark} clippingPlanes={clip} side={THREE.DoubleSide} />
      </mesh>
      <mesh geometry={geoms.rim} castShadow receiveShadow>
        <meshStandardMaterial {...METAL.housing} clippingPlanes={clip} side={THREE.DoubleSide} />
      </mesh>
      <mesh geometry={geoms.pan} castShadow receiveShadow>
        <meshStandardMaterial {...PAINT.charcoal} clippingPlanes={clip} side={THREE.DoubleSide} />
      </mesh>
      {[
        [1, 1],
        [-1, 1],
        [-1, -1],
        [1, -1],
      ].map(([sx, sy]) => (
        <mesh
          key={`${sx}${sy}`}
          position={[sx! * postAt * Math.SQRT1_2, sy! * postAt * Math.SQRT1_2, BENCH_Z + boardT + postLen / 2]}
          castShadow
          receiveShadow
        >
          <boxGeometry args={[post, post, postLen]} />
          <meshStandardMaterial {...METAL.extrusion} />
        </mesh>
      ))}
    </group>
  );
}
