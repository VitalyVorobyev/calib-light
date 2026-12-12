import { useEffect, useMemo } from "react";
import * as THREE from "three";
import type { ChannelGeometry, PatchQuad } from "../../../../types/api";
import type { CellInfo } from "../topview/useTopViewModel";

const ARC_STEP = Math.PI / 48;

/** A flat annular sector in the table plane (z up), or a full annulus when it spans 2π. */
function sectorGeometry(r0: number, r1: number, phi0: number, phi1: number, z: number): THREE.BufferGeometry {
  const shape = new THREE.Shape();
  if (phi1 - phi0 >= 2 * Math.PI - 1e-6) {
    shape.absarc(0, 0, r1, 0, 2 * Math.PI, false);
    const hole = new THREE.Path();
    hole.absarc(0, 0, r0, 0, 2 * Math.PI, true);
    shape.holes.push(hole);
  } else {
    shape.moveTo(r0 * Math.cos(phi0), r0 * Math.sin(phi0));
    shape.absarc(0, 0, r1, phi0, phi1, false);
    shape.absarc(0, 0, r0, phi1, phi0, true);
  }
  const g = new THREE.ShapeGeometry(shape, Math.max(4, Math.ceil((phi1 - phi0) / ARC_STEP)));
  g.translate(0, 0, z);
  return g;
}

/** A conical strip between two radii and heights over an azimuth span (a rim cell). */
function rimGeometry(g: Extract<ChannelGeometry, { kind: "rim_cell" }>): THREE.BufferGeometry {
  const n = Math.max(4, Math.ceil((g.phi_end_rad - g.phi_start_rad) / ARC_STEP));
  const pos: number[] = [];
  for (let i = 0; i <= n; i++) {
    const a = g.phi_start_rad + ((g.phi_end_rad - g.phi_start_rad) * i) / n;
    const [c, s] = [Math.cos(a), Math.sin(a)];
    pos.push(g.base_radius_m * c, g.base_radius_m * s, g.z_bottom_m, g.top_radius_m * c, g.top_radius_m * s, g.z_top_m);
  }
  const idx: number[] = [];
  for (let i = 0; i < n; i++) {
    const k = 2 * i;
    idx.push(k, k + 2, k + 1, k + 1, k + 2, k + 3);
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
  geo.setIndex(idx);
  geo.computeVertexNormals();
  return geo;
}

function quadGeometry(p: PatchQuad): THREE.BufferGeometry {
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.Float32BufferAttribute(p.vertices_m.flat(), 3));
  geo.setIndex([0, 1, 2, 0, 2, 3]);
  geo.computeVertexNormals();
  return geo;
}

interface Table3DProps {
  /** The drawing's channels; `cells` carries the same channels in the same order with state. */
  channels: readonly ChannelGeometry[];
  cells: CellInfo[];
  /** The drawing's reflector patches, and whether the channel lighting each is ON. */
  patchQuads: readonly PatchQuad[];
  patchOn: readonly boolean[];
  /** Resolved colours: ON fill, OFF fill, edge. */
  colours: { on: string; off: string; edge: string };
}

/** The emitting surfaces in the station frame: table and rim cells, reflector patches, LEDs. */
export function Table3D({ channels, cells, patchQuads, patchOn, colours }: Table3DProps) {
  // Built from the cached drawing (stable across evaluations), so a mask change only recolours.
  const geoms = useMemo(
    () =>
      channels.map((g) => {
        if (g.kind === "table_cell") {
          const e = g.extent;
          return sectorGeometry(e.r_inner_m, e.r_outer_m, e.phi_start_rad, e.phi_end_rad, e.z_m);
        }
        if (g.kind === "rim_cell") return rimGeometry(g);
        return null;
      }),
    [channels],
  );
  // Cell outlines, so neighbouring cells in the same state stay distinguishable.
  const edges = useMemo(() => geoms.map((g) => (g ? new THREE.EdgesGeometry(g, 20) : null)), [geoms]);
  const patchGeoms = useMemo(() => patchQuads.map(quadGeometry), [patchQuads]);
  useEffect(() => () => geoms.forEach((g) => g?.dispose()), [geoms]);
  useEffect(() => () => edges.forEach((g) => g?.dispose()), [edges]);
  useEffect(() => () => patchGeoms.forEach((g) => g.dispose()), [patchGeoms]);

  return (
    <group>
      {cells.map((c, i) => {
        const on = c.state !== "off";
        const geo = geoms[i];
        const edge = edges[i];
        if (geo) {
          return (
            <group key={c.geom.channel_id}>
              <mesh geometry={geo}>
                <meshBasicMaterial
                  color={on ? colours.on : colours.off}
                  side={THREE.DoubleSide}
                  polygonOffset
                  polygonOffsetFactor={1}
                  polygonOffsetUnits={1}
                />
              </mesh>
              {edge && (
                <lineSegments geometry={edge}>
                  <lineBasicMaterial color={colours.edge} transparent opacity={0.7} />
                </lineSegments>
              )}
            </group>
          );
        }
        if (c.geom.kind === "led") {
          return (
            <mesh key={c.geom.channel_id} position={c.geom.position_m}>
              <sphereGeometry args={[0.004, 12, 8]} />
              <meshBasicMaterial color={on ? colours.on : colours.off} />
            </mesh>
          );
        }
        return null;
      })}
      {patchQuads.map((p, i) => {
        const geo = patchGeoms[i];
        return geo ? (
          <mesh key={p.patch_id} geometry={geo}>
            <meshBasicMaterial
              color={patchOn[i] ? colours.on : colours.off}
              side={THREE.DoubleSide}
              transparent
              opacity={0.8}
            />
          </mesh>
        ) : null;
      })}
    </group>
  );
}
