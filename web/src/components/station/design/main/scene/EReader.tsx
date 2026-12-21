import { useEffect, useMemo } from "react";
import { RoundedBox } from "@react-three/drei";
import * as THREE from "three";
import type { Pose3 } from "../../../../../types/api";
import type { PatternView } from "../../../../../types/stationDoc";
import { quat } from "../../model/sceneGeometry";
import { patternTexture } from "../../model/textures";
import { METAL, PAINT } from "./materials";

/** Body thickness of the PocketBook InkPad Lite 9.7" (m). */
export const READER_THICKNESS = 0.0079;
/** How far the front face stands in front of the print (the target frame's z = 0): the cover. */
const FRONT_Z = -0.0016;

/**
 * The target: an e-reader at its pose in the target frame (centred on the active area, front
 * face toward −Z, +X print-right, +Y print-down). A soft-touch body of the housing's size with
 * the active area showing the rig's pattern under a glossy cover, and on its back the adapter
 * plate and the robot's tool flange it hangs from.
 */
export function EReader({
  pose,
  active,
  housing,
  pattern,
}: {
  pose: Pose3;
  active: [number, number];
  housing: [number, number];
  pattern: PatternView | undefined;
}) {
  const texture = useMemo(() => (pattern ? patternTexture(pattern) : null), [pattern]);
  useEffect(() => () => texture?.dispose(), [texture]);
  const screen = useMemo(() => {
    const g = new THREE.PlaneGeometry(active[0], active[1]);
    // Face −Z; the UV's v = 1 edge goes to print-top (y = −h/2), where the image's row 0 lands.
    g.rotateX(Math.PI);
    return g;
  }, [active]);
  useEffect(() => () => screen.dispose(), [screen]);

  const back = FRONT_Z + READER_THICKNESS;
  const [tx, ty, tz] = pose.translation;
  return (
    <group position={[tx, ty, tz]} quaternion={quat(pose)}>
      <RoundedBox
        args={[housing[0], housing[1], READER_THICKNESS]}
        radius={0.0035}
        smoothness={4}
        position={[0, 0, FRONT_Z + READER_THICKNESS / 2]}
        castShadow
        receiveShadow
      >
        <meshStandardMaterial {...PAINT.graphite} />
      </RoundedBox>
      <mesh geometry={screen} position={[0, 0, FRONT_Z - 0.0002]} receiveShadow>
        <meshPhysicalMaterial
          color="#ecebe5"
          map={texture}
          roughness={0.82}
          clearcoat={0.6}
          clearcoatRoughness={0.06}
        />
      </mesh>
      {/* Adapter plate, ISO 9409-1-50 flange and the robot's wrist, along the back normal. */}
      <mesh position={[0, 0, back + 0.003]} castShadow>
        <boxGeometry args={[0.09, 0.09, 0.006]} />
        <meshStandardMaterial {...METAL.extrusion} />
      </mesh>
      <mesh position={[0, 0, back + 0.006 + 0.006]} rotation={[Math.PI / 2, 0, 0]} castShadow>
        <cylinderGeometry args={[0.0315, 0.0315, 0.012, 48]} />
        <meshStandardMaterial {...METAL.steel} />
      </mesh>
      <mesh position={[0, 0, back + 0.018 + 0.017]} rotation={[Math.PI / 2, 0, 0]} castShadow>
        <cylinderGeometry args={[0.032, 0.032, 0.034, 48]} />
        <meshStandardMaterial {...PAINT.robot} />
      </mesh>
      <mesh position={[0, 0, back + 0.052]} rotation={[Math.PI / 2, 0, 0]} castShadow>
        <sphereGeometry args={[0.032, 48, 24, 0, Math.PI * 2, 0, Math.PI / 2]} />
        <meshStandardMaterial {...PAINT.robot} />
      </mesh>
    </group>
  );
}
