import type {
  StudyPowerModel,
  PoseEvalRequest,
  PoseSamplerSpec,
  RigStationInput,
  SceneConfig,
  StudyDefaultsResponse,
  StudyPoseSpec,
  StudySensorSelection,
  StudyTargetVariant,
  WorkVolumeShape,
} from "../../../types/api";
import { findCandidate, resolveDesign } from "./design";
import { buildPolicy, oracleSeeds } from "./policy";
import type { DesignSpec, PolicySpec, PoseSpec, SensorKind, StudyPoseOverride, VolumeSpec } from "./types";

export function volumeShape(v: VolumeSpec): WorkVolumeShape {
  return v.shape === "cylinder"
    ? { kind: "cylinder", radius_m: v.radiusM, z_min_m: v.zMinM, z_max_m: v.zMaxM }
    : {
        kind: "frustum",
        radius_bottom_m: v.radiusM,
        radius_top_m: v.radiusTopM,
        z_min_m: v.zMinM,
        z_max_m: v.zMaxM,
      };
}

/** Volume radius (m) at height `z` (the frustum interpolates its two radii). */
export function volumeRadiusAt(v: VolumeSpec, z: number): number {
  if (v.shape === "cylinder") return v.radiusM;
  const t = v.zMaxM > v.zMinM ? (z - v.zMinM) / (v.zMaxM - v.zMinM) : 0;
  return v.radiusM + Math.min(1, Math.max(0, t)) * (v.radiusTopM - v.radiusM);
}

export function defaultVolumeSpec(defaults: StudyDefaultsResponse): VolumeSpec {
  const v = defaults.spec.volume;
  const maxTiltDeg = Math.max(...defaults.spec.sampler.tilt_levels_deg, 0);
  const base = { maxTiltDeg, density: "standard" as const };
  switch (v.kind) {
    case "cylinder":
      return { ...base, shape: "cylinder", radiusM: v.radius_m, radiusTopM: v.radius_m, zMinM: v.z_min_m, zMaxM: v.z_max_m };
    case "frustum":
      return { ...base, shape: "frustum", radiusM: v.radius_bottom_m, radiusTopM: v.radius_top_m, zMinM: v.z_min_m, zMaxM: v.z_max_m };
    case "box": {
      const r = Math.min(v.max_m[0] - v.min_m[0], v.max_m[1] - v.min_m[1]) / 2;
      return { ...base, shape: "cylinder", radiusM: r, radiusTopM: r, zMinM: v.min_m[2], zMaxM: v.max_m[2] };
    }
  }
}

const linspace = (a: number, b: number, n: number) =>
  n <= 1 ? [a] : Array.from({ length: n }, (_, k) => a + ((b - a) * k) / (n - 1));
const round = (x: number, d = 4) => Number(x.toFixed(d));

/**
 * The pose sampler of a study over the chosen volume. `standard` keeps the server's sampler
 * (azimuths, offsets, yaw) and only re-spans its z and tilt levels over the chosen volume.
 */
export function samplerFor(defaults: StudyDefaultsResponse, v: VolumeSpec): PoseSamplerSpec {
  const base = defaults.spec.sampler;
  const nZ = base.z_levels_m.length;
  const nT = base.tilt_levels_deg.length;
  switch (v.density) {
    case "quick":
      return {
        ...base,
        z_levels_m: linspace(v.zMinM, v.zMaxM, 3).map((z) => round(z)),
        tilt_levels_deg: linspace(0, v.maxTiltDeg, 3).map((t) => round(t, 2)),
        tilt_azimuths_deg: [0],
        lateral_offset_fractions: [0, 1],
        lateral_offset_directions_deg: [0],
        target_yaw_levels_deg: [0],
      };
    case "standard":
      return {
        ...base,
        z_levels_m: linspace(v.zMinM, v.zMaxM, nZ).map((z) => round(z)),
        tilt_levels_deg: linspace(0, v.maxTiltDeg, nT).map((t) => round(t, 2)),
      };
    case "dense":
      return {
        ...base,
        z_levels_m: linspace(v.zMinM, v.zMaxM, nZ + 2).map((z) => round(z)),
        tilt_levels_deg: linspace(0, v.maxTiltDeg, nT + 2).map((t) => round(t, 2)),
        lateral_offset_fractions: [0, 0.5, 1],
        lateral_offset_directions_deg: [0, 90, 180, 270],
      };
  }
}

/** Number of (z, tilt) strata and an upper bound of sampled poses per target. */
export function samplerSize(s: PoseSamplerSpec): number {
  const lateral = s.lateral_offset_fractions.reduce(
    (n, f) => n + (f === 0 ? 1 : s.lateral_offset_directions_deg.length),
    0,
  );
  const tilts = s.tilt_levels_deg.reduce(
    (n, t) => n + (t === 0 ? 1 : s.tilt_azimuths_deg.length),
    0,
  );
  return s.z_levels_m.length * tilts * lateral * s.target_yaw_levels_deg.length;
}

/** The Studio scene's rig as a station rig input (moved to the station frame by the server). */
export function studioRigInput(scene: SceneConfig): RigStationInput {
  const poses =
    scene.pose_sweep.kind === "explicit"
      ? scene.pose_sweep.poses
      : [{ name: "active", pose: scene.active_pose }];
  return {
    id: "studio",
    name: scene.rig.name,
    priority: "primary_hard",
    weight: 1,
    rig: scene.rig,
    target: scene.target,
    poses,
    target_origin_offset_m: [0, 0, 0],
    canonicalize_rig: true,
    tool: { target_thickness_m: 0.012, wrist_radius_m: 0.036, wrist_height_m: 0.09 },
  };
}

export function sensorSelection(
  kind: SensorKind,
  scene: SceneConfig | null,
): StudySensorSelection | null {
  if (kind === "generic") return { kind: "generic" };
  return scene ? { kind: "rig_input", ...studioRigInput(scene) } : null;
}

export function poseStratum(p: PoseSpec): StudyPoseSpec {
  return {
    kind: "stratum",
    z_level_m: p.zM,
    tilt_deg: p.tiltDeg,
    tilt_azimuth_deg: p.tiltAzimuthDeg,
    lateral_offset_fraction: p.lateralFraction,
    lateral_offset_direction_deg: p.lateralDirDeg,
    yaw_deg: p.yawDeg,
  };
}

export interface PoseRequestInputs {
  defaults: StudyDefaultsResponse;
  design: DesignSpec;
  policy: PolicySpec;
  target: StudyTargetVariant;
  sensor: StudySensorSelection;
  volume: VolumeSpec;
  pose: PoseSpec;
  sampleGrid: number | null;
  /** The power model (the server's, with the explorer's rated cell load). */
  power: StudyPowerModel;
  /** A study pose to evaluate exactly, with the study's quadrature, radiosity and sensor. */
  override: StudyPoseOverride | null;
  /** Use the override's policy and oracle seeds (the slot that holds the studied design). */
  overridePolicy: boolean;
  /** One camera is isolated: request its full footprint set, else the centre footprints only. */
  isolatedCamera: boolean;
}

/** The full pose-evaluation request of a (design, policy) at the shared target, sensor and pose. */
export function buildPoseRequest(i: PoseRequestInputs): PoseEvalRequest | null {
  const design = resolveDesign(i.defaults, i.design);
  if (!design) return null;
  const o = i.override;
  const studied = o && i.overridePolicy ? o : null;
  const policy = studied ? studied.policy : buildPolicy(i.defaults, i.policy);
  const seeds = studied
    ? studied.oracleSeeds
    : policy.kind === "oracle_mask"
      ? oracleSeeds(findCandidate(i.defaults, i.design.candidateId))
      : [];
  const pe = i.defaults.pose_eval;
  const quadrature = i.design.quadrature ? { ...pe.quadrature, ...i.design.quadrature } : pe.quadrature;
  return {
    design,
    policy,
    ...(seeds.length ? { oracle_seeds: seeds } : {}),
    target: i.target,
    // A study pose keeps the study's own sample grid (the target's), so its KPIs reproduce.
    ...(i.sampleGrid && !o ? { sample_grid: [i.sampleGrid, i.sampleGrid] as [number, number] } : {}),
    sensor: o ? o.sensor : i.sensor,
    volume: volumeShape(i.volume),
    pose: o ? o.pose : poseStratum(i.pose),
    thresholds: i.defaults.spec.thresholds,
    power: o ? o.power : i.power,
    quadrature: o ? o.quadrature : quadrature,
    radiosity: o ? i.defaults.spec.radiosity : pe.radiosity,
    clearance_m: pe.clearance_m,
    mask_display: {
      ...pe.mask_display,
      footprints: i.isolatedCamera ? "outline_grid" : "center",
      ...(policy.kind === "geometric_mask" ? { margin_deg: policy.margin_deg } : {}),
    },
  };
}

/** Key of everything a pose evaluation's server-side setup depends on (not the pose). */
export function setupKeyOf(req: PoseEvalRequest): string {
  return JSON.stringify([req.design, req.target, req.sensor, req.sample_grid, req.quadrature, req.radiosity]);
}

/** Key of a station drawing: the design and the sensor whose cameras it carries. */
export function drawingKeyOf(req: Pick<PoseEvalRequest, "design" | "sensor">): string {
  return JSON.stringify([req.design, req.sensor]);
}
