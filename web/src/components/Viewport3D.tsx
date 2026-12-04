import { useMemo } from "react";
import * as THREE from "three";
import { Html } from "@react-three/drei";
import { colormapRgb } from "@vitavision/charts";
import {
  CameraFrustum,
  FrameAxes,
  LightGizmo,
  SceneCanvas,
  SceneColorsProvider,
  TargetBoard,
} from "@vitavision/three-react";
import { useCalibLightStore } from "../store/useCalibLightStore";
import { quaternionFromAimZ, wavelengthToHex } from "../utils/math";

function IrradianceTargetOverlay() {
  const scene = useCalibLightStore((s) => s.scene);
  const irr = useCalibLightStore((s) => s.irradianceData?.irradiance);

  const texture = useMemo(() => {
    if (!irr || irr.nx < 2 || irr.ny < 2) return null;
    const data = new Uint8Array(irr.nx * irr.ny * 4);
    const minV = irr.summary.min_w_m2;
    const maxV = irr.summary.max_w_m2;
    const span = Math.max(maxV - minV, 1e-6);

    for (let y = 0; y < irr.ny; y++) {
      for (let x = 0; x < irr.nx; x++) {
        const val = irr.values_w_m2[y * irr.nx + x] ?? 0;
        const t = Math.min(1, Math.max(0, (val - minV) / span));
        const [r, g, b] = colormapRgb("inferno", t);
        const dst = (y * irr.nx + x) * 4;
        data[dst] = r;
        data[dst + 1] = g;
        data[dst + 2] = b;
        data[dst + 3] = 215;
      }
    }
    const tex = new THREE.DataTexture(data, irr.nx, irr.ny, THREE.RGBAFormat);
    tex.flipY = false;
    tex.magFilter = THREE.LinearFilter;
    tex.minFilter = THREE.LinearFilter;
    tex.needsUpdate = true;
    return tex;
  }, [irr]);

  if (!scene || !texture) return null;

  return (
    <mesh position={[0, 0, -0.0004]}>
      <planeGeometry args={[scene.target.width_m, scene.target.height_m]} />
      <meshBasicMaterial map={texture} transparent side={THREE.DoubleSide} />
    </mesh>
  );
}

export function Viewport3D() {
  const scene = useCalibLightStore((s) => s.scene);
  const irrData = useCalibLightStore((s) => s.irradianceData);
  const activeCameraId = useCalibLightStore((s) => s.activeCameraId);
  const setActiveCameraId = useCalibLightStore((s) => s.setActiveCameraId);
  const showSweepEnvelope = useCalibLightStore((s) => s.showSweepEnvelope);
  const showFocusPlane = useCalibLightStore((s) => s.showFocusPlane);

  if (!scene) {
    return (
      <div className="grid h-full w-full place-items-center bg-ground text-xs text-fg-muted">
        Waiting for CalibLight backend…
      </div>
    );
  }

  const targetPose = scene.active_pose;
  const targetDepthEst = Math.max(0.12, Math.hypot(...targetPose.translation) * 0.85);
  const cameras = irrData?.cameras_3d ?? [];
  const sources = (irrData?.resolved_sources ?? []).filter((s) => !s.is_secondary);
  const modifiers3d = irrData?.modifiers_3d ?? [];
  const sweepPoses = irrData?.sweep_poses ?? [];

  return (
    <SceneColorsProvider colors={{}}>
      <div className="relative h-full w-full bg-ground">
        <SceneCanvas
          className="h-full w-full"
          up={[0, 0, 1]}
          eye={[0.42, -0.42, 0.34]}
          target={[0, 0, Math.max(0.1, targetPose.translation[2] * 0.65)]}
          grid={0.6}
          label="CalibLight 3D optical bench"
        >
          <FrameAxes size={0.06} />

          {/* Cameras + FOV Frusta (including Scheimpflug tilted sensors) */}
          {cameras.map((cam) => {
            const isSelected = cam.id === activeCameraId;
            let posfW = 0.14;
            let posfH = 0.11;
            if (isSelected && showFocusPlane && cam.border_rays_z1.length >= 12) {
              let maxX = 0.15;
              let maxY = 0.12;
              for (let k = 0; k + 2 < cam.border_rays_z1.length; k += 3) {
                const rz = Math.max(1e-3, cam.border_rays_z1[k + 2] ?? 1);
                maxX = Math.max(maxX, Math.abs((cam.border_rays_z1[k] ?? 0) / rz));
                maxY = Math.max(maxY, Math.abs((cam.border_rays_z1[k + 1] ?? 0) / rz));
              }
              posfW = Math.max(0.05, 2 * cam.focus_distance_m * maxX);
              posfH = Math.max(0.05, 2 * cam.focus_distance_m * maxY);
            }
            const qPosf = new THREE.Quaternion().setFromUnitVectors(
              new THREE.Vector3(0, 0, 1),
              new THREE.Vector3(...(cam.posf_normal_cam ?? [0, 0, 1])).normalize(),
            );
            return (
              <group
                key={cam.id}
                position={cam.world_se3_cam.translation}
                quaternion={cam.world_se3_cam.rotation}
              >
                <FrameAxes size={0.025} />
                {cam.border_rays_z1.length >= 12 && (
                  <CameraFrustum
                    borderRays={cam.border_rays_z1}
                    depth={targetDepthEst}
                    active={isSelected}
                    onSelect={() => setActiveCameraId(cam.id)}
                  />
                )}
                {isSelected && showFocusPlane && (
                  <>
                    <group position={[0, 0, cam.focus_distance_m]} quaternion={qPosf}>
                      <mesh>
                        <planeGeometry args={[posfW, posfH]} />
                        <meshBasicMaterial
                          color="#22d3ee"
                          transparent
                          opacity={0.18}
                          side={THREE.DoubleSide}
                        />
                      </mesh>
                      <mesh>
                        <planeGeometry args={[posfW, posfH, 4, 4]} />
                        <meshBasicMaterial
                          color="#06b6d4"
                          wireframe
                          transparent
                          opacity={0.6}
                        />
                      </mesh>
                    </group>
                    {cam.dof_near_center_cam && cam.dof_near_normal_cam && (
                      <group
                        position={cam.dof_near_center_cam}
                        quaternion={new THREE.Quaternion().setFromUnitVectors(
                          new THREE.Vector3(0, 0, 1),
                          new THREE.Vector3(...cam.dof_near_normal_cam).normalize(),
                        )}
                      >
                        <mesh>
                          <planeGeometry args={[posfW * 0.92, posfH * 0.92]} />
                          <meshBasicMaterial
                            color="#22c55e"
                            transparent
                            opacity={0.10}
                            side={THREE.DoubleSide}
                          />
                        </mesh>
                      </group>
                    )}
                    {cam.dof_far_center_cam &&
                      cam.dof_far_normal_cam &&
                      cam.dof_far_center_cam[2] <= 2.5 && (
                        <group
                          position={cam.dof_far_center_cam}
                          quaternion={new THREE.Quaternion().setFromUnitVectors(
                            new THREE.Vector3(0, 0, 1),
                            new THREE.Vector3(...cam.dof_far_normal_cam).normalize(),
                          )}
                        >
                          <mesh>
                            <planeGeometry args={[posfW * 1.08, posfH * 1.08]} />
                            <meshBasicMaterial
                              color="#f59e0b"
                              transparent
                              opacity={0.10}
                              side={THREE.DoubleSide}
                            />
                          </mesh>
                        </group>
                      )}
                  </>
                )}
                <Html position={[0, 0, -0.015]} center style={{ pointerEvents: "none" }}>
                  <span
                    className={`rounded-badge px-1 py-0.5 font-mono text-[10px] whitespace-nowrap ${
                      isSelected
                        ? "bg-signal text-white"
                        : "bg-surface/85 text-fg-muted border border-line"
                    }`}
                  >
                    {cam.id}
                    {cam.has_scheimpflug ? ` τy=${cam.tilt_y_deg.toFixed(1)}°` : ""}
                  </span>
                </Html>
              </group>
            );
          })}

          {/* Resolved LED Sources with wavelength-colored spot cones */}
          {sources.map((src) => {
            const qAim = quaternionFromAimZ(src.aim_world);
            const hex = wavelengthToHex(src.wavelength_nm);
            return (
              <group key={src.id} position={src.position_world_m} quaternion={qAim}>
                <LightGizmo
                  shape={{ type: "spot", cone_angle: src.cone_angle_rad }}
                  size={0.03}
                />
                <mesh>
                  <sphereGeometry args={[0.0045, 10, 10]} />
                  <meshBasicMaterial color={hex} />
                </mesh>
              </group>
            );
          })}

          {/* Optical Modifiers (Diffusers, Indirect Reflectors, Glare Baffles) */}
          {modifiers3d.map((mod) => {
            if (mod.kind === "diffuser") {
              return (
                <group
                  key={mod.id}
                  position={mod.world_pose.translation}
                  quaternion={mod.world_pose.rotation}
                >
                  <mesh position={[0, 0, mod.z_m]} rotation={[Math.PI / 2, 0, 0]}>
                    <cylinderGeometry args={[mod.radius_m, mod.radius_m, 0.003, 32, 1, true]} />
                    <meshBasicMaterial color="#e2e8f0" transparent opacity={0.28} side={THREE.DoubleSide} />
                  </mesh>
                  <mesh position={[0, 0, mod.z_m]}>
                    <ringGeometry args={[mod.radius_m * 0.35, mod.radius_m, 32]} />
                    <meshBasicMaterial color="#f8fafc" transparent opacity={0.24} side={THREE.DoubleSide} />
                  </mesh>
                </group>
              );
            }
            if (mod.kind === "reflector") {
              return (
                <group
                  key={mod.id}
                  position={mod.world_pose.translation}
                  quaternion={mod.world_pose.rotation}
                >
                  <mesh
                    position={[
                      0,
                      0,
                      mod.shape === "side_tunnel"
                        ? mod.z_m + mod.height_m * 0.5
                        : mod.z_m - mod.height_m * 0.35,
                    ]}
                    rotation={[Math.PI / 2, 0, 0]}
                  >
                    <cylinderGeometry
                      args={[
                        mod.radius_m,
                        mod.shape === "dome_canopy" ? mod.radius_m * 0.35 : mod.radius_m,
                        mod.height_m,
                        32,
                        1,
                        true,
                      ]}
                    />
                    <meshBasicMaterial
                      color="#cbd5e1"
                      transparent
                      opacity={0.32}
                      side={THREE.DoubleSide}
                    />
                  </mesh>
                </group>
              );
            }
            const hBaf = Math.max(0.004, mod.z_max_m - mod.z_min_m);
            return (
              <group
                key={mod.id}
                position={mod.world_pose.translation}
                quaternion={mod.world_pose.rotation}
              >
                <mesh
                  position={[0, 0, mod.z_min_m + hBaf * 0.5]}
                  rotation={[Math.PI / 2, 0, 0]}
                >
                  <cylinderGeometry
                    args={[mod.inner_radius_m, mod.inner_radius_m, hBaf, 32, 1, true]}
                  />
                  <meshBasicMaterial color="#334155" transparent opacity={0.62} side={THREE.DoubleSide} />
                </mesh>
              </group>
            );
          })}

          {/* Active Planar Calibration Target + Live Irradiance Heatmap */}
          <group position={targetPose.translation} quaternion={targetPose.rotation}>
            <TargetBoard
              width={scene.target.width_m}
              height={scene.target.height_m}
              active
            />
            <IrradianceTargetOverlay />
            <FrameAxes size={0.035} />
          </group>

          {/* Optional Pose Sweep Ghost Envelope */}
          {showSweepEnvelope &&
            sweepPoses.map((np, idx) => (
              <group
                key={`${np.name}_${idx}`}
                position={np.pose.translation}
                quaternion={np.pose.rotation}
              >
                <mesh>
                  <boxGeometry args={[scene.target.width_m, scene.target.height_m, 0.001]} />
                  <meshBasicMaterial color="#64748b" wireframe transparent opacity={0.28} />
                </mesh>
              </group>
            ))}
        </SceneCanvas>

        {/* Quiet overlay badge in viewport corner */}
        <div className="pointer-events-none absolute top-2 left-2 flex items-center gap-2 rounded-control border border-line bg-surface/85 px-2 py-1 font-mono text-[11px] text-fg-muted backdrop-blur-xs">
          <span>{scene.rig.name}</span>
          <span>·</span>
          <span>{cameras.length} cam</span>
          <span>·</span>
          <span>{sources.length} LEDs</span>
        </div>
      </div>
    </SceneColorsProvider>
  );
}
