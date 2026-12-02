import { useMemo } from "react";
import * as THREE from "three";
import { Html, Line } from "@react-three/drei";
import { FrameAxes, LightGizmo, SceneCanvas, SceneColorsProvider } from "@vitavision/three-react";
import { useCalibLightStore } from "../store/useCalibLightStore";
import type { BrdfPolarGrid } from "../types/api";
import { quaternionFromAimZ, wavelengthToHex } from "../utils/math";

const ARC_RADIUS = 0.22;

function buildBrdfLobeGeometry(grid: BrdfPolarGrid, values: readonly number[], gain: number): THREE.BufferGeometry {
  const { n_theta, n_phi, theta_deg, phi_deg } = grid;
  const positions = new Float32Array(n_theta * n_phi * 3);
  const indices: number[] = [];

  for (let it = 0; it < n_theta; it++) {
    const th = ((theta_deg[it] ?? 0) * Math.PI) / 180;
    const sinTh = Math.sin(th);
    const cosTh = Math.cos(th);
    for (let ip = 0; ip < n_phi; ip++) {
      const ph = ((phi_deg[ip] ?? 0) * Math.PI) / 180;
      const idx = it * n_phi + ip;
      const v = Math.max(0, values[idx] ?? 0);
      const r = Math.min(0.205, 0.008 + 0.042 * Math.log1p(gain * v));
      const p3 = idx * 3;
      positions[p3] = r * sinTh * Math.cos(ph);
      positions[p3 + 1] = r * sinTh * Math.sin(ph);
      positions[p3 + 2] = r * cosTh + 0.002;
    }
  }

  for (let it = 0; it < n_theta - 1; it++) {
    for (let ip = 0; ip < n_phi; ip++) {
      const nextIp = (ip + 1) % n_phi;
      const a = it * n_phi + ip;
      const b = it * n_phi + nextIp;
      const c = (it + 1) * n_phi + ip;
      const d = (it + 1) * n_phi + nextIp;
      indices.push(a, c, b);
      indices.push(b, c, d);
    }
  }

  const geom = new THREE.BufferGeometry();
  geom.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geom.setIndex(indices);
  geom.computeVertexNormals();
  return geom;
}

export function SurfaceGoniometer3D() {
  const surfaceMaterial = useCalibLightStore((s) => s.surfaceMaterial);
  const surfaceParams = useCalibLightStore((s) => s.surfaceParams);
  const surfaceEval = useCalibLightStore((s) => s.surfaceEval);

  const diffuseGeom = useMemo(() => {
    if (!surfaceEval) return null;
    return buildBrdfLobeGeometry(surfaceEval.polar_grid, surfaceEval.polar_grid.diffuse_values, 14);
  }, [surfaceEval]);

  const specularGeom = useMemo(() => {
    if (!surfaceEval) return null;
    return buildBrdfLobeGeometry(surfaceEval.polar_grid, surfaceEval.polar_grid.specular_values, 10);
  }, [surfaceEval]);

  const arcPoints = useMemo(() => {
    const pts: [number, number, number][] = [];
    for (let a = -85; a <= 85; a += 5) {
      const rad = (a * Math.PI) / 180;
      pts.push([ARC_RADIUS * Math.sin(rad), 0, ARC_RADIUS * Math.cos(rad)]);
    }
    return pts;
  }, []);

  if (!surfaceMaterial) {
    return (
      <div className="grid h-full w-full place-items-center bg-ground text-xs text-fg-muted">
        Loading Surface Lab…
      </div>
    );
  }

  const thI = (surfaceParams.incidentDeg * Math.PI) / 180;
  const thO = (surfaceParams.viewDeg * Math.PI) / 180;
  const lightPos: [number, number, number] = [
    ARC_RADIUS * Math.sin(thI),
    0,
    ARC_RADIUS * Math.cos(thI),
  ];
  const viewPos: [number, number, number] = [
    ARC_RADIUS * Math.sin(thO),
    0,
    ARC_RADIUS * Math.cos(thO),
  ];
  const specDirPos: [number, number, number] = [
    -ARC_RADIUS * Math.sin(thI),
    0,
    ARC_RADIUS * Math.cos(thI),
  ];

  const lightAimQ = quaternionFromAimZ([-lightPos[0], -lightPos[1], -lightPos[2]]);
  const viewAimQ = quaternionFromAimZ([-viewPos[0], -viewPos[1], -viewPos[2]]);
  const wlHex = wavelengthToHex(surfaceParams.wavelengthNm);

  const sm = surfaceMaterial.surface_model;
  const isLayered = sm.kind === "layered_dielectric";
  const coverVisualThickness =
    sm.kind === "layered_dielectric"
      ? Math.max(0.0015, Math.min(0.012, sm.cover_thickness_mm.value * 0.005))
      : 0;

  return (
    <SceneColorsProvider colors={{}}>
      <div className="relative h-full w-full bg-ground">
        <SceneCanvas
          className="h-full w-full"
          up={[0, 0, 1]}
          eye={[0.18, -0.44, 0.24]}
          target={[0, 0, 0.08]}
          grid={0.5}
          label="Virtual BRDF optical goniometer"
        >
          <FrameAxes size={0.04} />

          {/* Half-white / Half-black sample coupon on z=0 */}
          <group position={[0, 0, 0]}>
            <mesh position={[-0.03, 0, -0.001]}>
              <boxGeometry args={[0.06, 0.12, 0.002]} />
              <meshStandardMaterial color="#e5e7eb" roughness={0.65} />
            </mesh>
            <mesh position={[0.03, 0, -0.001]}>
              <boxGeometry args={[0.06, 0.12, 0.002]} />
              <meshStandardMaterial color="#1f2937" roughness={0.65} />
            </mesh>
            {/* Cover glass / dielectric layer slab when LayeredDielectric */}
            {isLayered && coverVisualThickness > 0 && (
              <mesh position={[0, 0, coverVisualThickness * 0.5 + 0.0005]}>
                <boxGeometry args={[0.122, 0.122, coverVisualThickness]} />
                <meshPhysicalMaterial
                  color="#38bdf8"
                  transparent
                  opacity={0.22}
                  roughness={surfaceMaterial.ggx_roughness.value}
                  metalness={0.05}
                />
              </mesh>
            )}
          </group>

          {/* Goniometer plane-of-incidence arc */}
          <Line points={arcPoints} color="#475569" lineWidth={1} />

          {/* Incident test light ray + mirror reflection reference ray */}
          <Line points={[lightPos, [0, 0, 0]]} color={wlHex} lineWidth={2} />
          <Line
            points={[[0, 0, 0], specDirPos]}
            color="#f59e0b"
            lineWidth={1}
            dashed
            dashSize={0.01}
            gapSize={0.008}
          />
          <Line
            points={[[0, 0, 0], viewPos]}
            color="#38bdf8"
            lineWidth={1.5}
            dashed
            dashSize={0.01}
            gapSize={0.006}
          />

          {/* Test Light Source on goniometer arc */}
          <group position={lightPos} quaternion={lightAimQ}>
            <LightGizmo shape={{ type: "spot", cone_angle: 0.35 }} size={0.032} />
            <mesh>
              <sphereGeometry args={[0.007, 12, 12]} />
              <meshBasicMaterial color={wlHex} />
            </mesh>
            <Html position={[0, 0, -0.025]} center style={{ pointerEvents: "none" }}>
              <span className="rounded-badge border border-line bg-surface/90 px-1.5 py-0.5 font-mono text-[10px] text-fg whitespace-nowrap">
                LED θi={surfaceParams.incidentDeg}°
              </span>
            </Html>
          </group>

          {/* Observer / Camera sensor on goniometer arc */}
          <group position={viewPos} quaternion={viewAimQ}>
            <mesh rotation={[Math.PI / 2, 0, 0]}>
              <coneGeometry args={[0.012, 0.024, 4]} />
              <meshBasicMaterial color="#38bdf8" wireframe />
            </mesh>
            <Html position={[0, 0, -0.025]} center style={{ pointerEvents: "none" }}>
              <span className="rounded-badge border border-sky-500/40 bg-surface/90 px-1.5 py-0.5 font-mono text-[10px] text-sky-400 whitespace-nowrap">
                Cam θo={surfaceParams.viewDeg}°
              </span>
            </Html>
          </group>

          {/* 3D Diffuse BRDF hemisphere lobe */}
          {diffuseGeom && (
            <mesh geometry={diffuseGeom}>
              <meshStandardMaterial
                color="#60a5fa"
                transparent
                opacity={0.28}
                side={THREE.DoubleSide}
                depthWrite={false}
              />
            </mesh>
          )}

          {/* 3D Specular BRDF glare lobe */}
          {specularGeom && (
            <mesh geometry={specularGeom}>
              <meshStandardMaterial
                color="#f59e0b"
                emissive="#f59e0b"
                emissiveIntensity={0.25}
                transparent
                opacity={0.55}
                side={THREE.DoubleSide}
                depthWrite={false}
              />
            </mesh>
          )}
        </SceneCanvas>

        {/* Quiet top-left HUD */}
        <div className="pointer-events-none absolute top-2 left-2 flex items-center gap-2 rounded-control border border-line bg-surface/85 px-2 py-1 font-mono text-[11px] text-fg-muted backdrop-blur-xs">
          <span>{surfaceMaterial.name}</span>
          <span>·</span>
          <span>θi {surfaceParams.incidentDeg}°</span>
          <span>·</span>
          <span>θo {surfaceParams.viewDeg}°</span>
          <span>·</span>
          <span>{surfaceParams.wavelengthNm} nm</span>
        </div>
      </div>
    </SceneColorsProvider>
  );
}
