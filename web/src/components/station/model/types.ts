/**
 * View-defining state of the Station explorer. Everything here is a small, serializable *spec*;
 * the wire objects (`AnnularStationDesign`, `StudyPolicy`, `PoseEvalRequest`) are derived from
 * these specs and the server defaults, so a persisted session stays a few hundred bytes.
 */

import type {
  QuadratureSpec,
  SectorMaskParams,
  StudyPolicy,
  StudyPoseSpec,
  StudyPowerModel,
  StudySensorSelection,
} from "../../../types/api";

/** Editable geometry of a `flat_sector_table` candidate (metres, degrees). */
export interface TableOverrides {
  outerRadiusM: number;
  innerRadiusM: number;
  nSectors: number;
  nRings: number;
  rotateDeg: number;
  /** Interior ring boundaries (m, ascending); equal-area rings when absent. */
  ringSplitsM?: number[];
  /** Per-ring drive trim in (0, 1]; all 1 when absent. */
  ringTrim?: number[];
  rimHeightM: number;
  rimTiltDeg: number;
}

export interface QuadratureOverride {
  n_radial: number;
  n_azimuth: number;
}

/** A design: a study candidate plus the edits made to it. */
export interface DesignSpec {
  candidateId: string;
  /** Present for flat tables only. */
  table: TableOverrides | null;
  crossPolarizer: boolean;
  quadrature: QuadratureOverride | null;
}

export type PolicyKind =
  | "all_on"
  | "geometric_mask"
  | "balanced_mask"
  | "oracle_mask"
  | "per_camera_mask";

export interface PolicySpec {
  kind: PolicyKind;
  /** Footprint margin of the geometric mask (deg). */
  marginDeg: number;
  /** Balanced mask refined against the oracle. */
  refine: boolean;
  minOnFraction: number;
}

export type SensorKind = "generic" | "studio";

export type VolumeShapeKind = "cylinder" | "frustum";
export type SamplerDensity = "quick" | "standard" | "dense";

export interface VolumeSpec {
  shape: VolumeShapeKind;
  /** Cylinder radius, or the frustum's bottom radius (m). */
  radiusM: number;
  /** Frustum top radius (m). */
  radiusTopM: number;
  zMinM: number;
  zMaxM: number;
  maxTiltDeg: number;
  density: SamplerDensity;
}

export interface PoseSpec {
  zM: number;
  tiltDeg: number;
  tiltAzimuthDeg: number;
  lateralFraction: number;
  lateralDirDeg: number;
  yawDeg: number;
}

export type MapKind = "irradiance" | "diffuse" | "specular" | "gdr" | "contrast";
/** Target maps: interpolated between samples (never across unseen ones) or one block per sample. */
export type MapRender = "smooth" | "blocks";
export type MainView = "top" | "3d";
/** 3D camera: a three-quarter view from above, or from under the target to see its face. */
export type View3D = "above" | "below";
export type RailTab = "design" | "pose" | "volume" | "study";
export type PanelTab = "pose" | "volume" | "search";
export type CompareMode = "current" | "A" | "B" | "AB";
export type PinSlot = "A" | "B";
export type EvalSlot = "current" | PinSlot;

/** The explorer's power-model edits; `null` keeps the server's model. */
export interface PowerOverride {
  /** Rated electrical load per emitting area of a table cell (W/m²); `null`: uncapped. */
  cellLoadWm2: number | null;
}

export interface Pin {
  design: DesignSpec;
  policy: PolicySpec;
}

/**
 * A pose exactly as a volume study sampled it, evaluated in place of the slider stratum until a
 * slider (or the design, policy, target, sensor or volume) changes.
 */
export interface StudyPoseOverride {
  /** `StudyPoseRow.pose_spec`. */
  pose: StudyPoseSpec;
  /** `StudyPoseRowsResponse.policy_spec` and `oracle_seeds`. */
  policy: StudyPolicy;
  oracleSeeds: SectorMaskParams[];
  /** The study's quadrature (the pose evaluator's own default is coarser), sensor and power model. */
  quadrature: QuadratureSpec;
  sensor: StudySensorSelection;
  power: StudyPowerModel;
  poseId: string;
  /** Study entry it came from, for the chip. */
  entryLabel: string;
}

export interface LayerToggles {
  footprints: boolean;
  hits: boolean;
  targetGrid: boolean;
  volume: boolean;
  fieldSlices: boolean;
}

/** Discrete ranges of the flat-table search, as chosen in the Study tab. */
export interface SearchRanges {
  nSectors: number[];
  nRings: number[];
  outerRadiiM: number[];
  marginsDeg: number[];
  maxEvals: number;
  nFinalists: number;
}
