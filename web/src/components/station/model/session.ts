import type { PoseStratum, StudyDefaultsResponse } from "../../../types/api";
import { designSpecOf } from "./design";
import type { PersistedSession } from "./persistence";
import { defaultPolicySpec } from "./policy";
import { defaultVolumeSpec } from "./request";
import type { PoseSpec } from "./types";

/** The slider values of a sampler stratum. */
export function stratumPose(s: PoseStratum): PoseSpec {
  return {
    zM: s.z_level_m,
    tiltDeg: s.tilt_deg,
    tiltAzimuthDeg: s.tilt_azimuth_deg,
    lateralFraction: s.lateral_offset_fraction,
    lateralDirDeg: s.lateral_offset_direction_deg,
    yawDeg: s.yaw_deg,
  };
}

/** The server's first default candidate (the recommended design when it offers one). */
function startCandidateId(d: StudyDefaultsResponse): string {
  return d.default_candidate_ids[0] ?? d.candidates[0]?.id ?? "";
}

/** The session the explorer starts from when nothing is stored: all values from the defaults. */
export function initialSession(d: StudyDefaultsResponse): PersistedSession {
  const volume = defaultVolumeSpec(d);
  const zs = d.spec.sampler.z_levels_m;
  const tilts = d.spec.sampler.tilt_levels_deg;
  const cand = d.candidates.find((c) => c.id === startCandidateId(d));
  return {
    design: cand ? designSpecOf(cand) : { candidateId: "", table: null, crossPolarizer: false, quadrature: null },
    policy: defaultPolicySpec(d),
    targetId: d.nominal_target_ids[0] ?? d.targets[0]?.id ?? "",
    sensor: "generic",
    volume,
    pose: {
      zM: zs[Math.floor(zs.length / 2)] ?? (volume.zMinM + volume.zMaxM) / 2,
      tiltDeg: tilts[Math.floor(tilts.length / 2)] ?? 0,
      tiltAzimuthDeg: 0,
      lateralFraction: 0,
      lateralDirDeg: 0,
      yawDeg: 0,
    },
    sampleGrid: null,
    selectedCameraId: null,
    mapKind: "irradiance",
    mapRender: "smooth",
    mapDots: false,
    mainView: "top",
    view3d: "above",
    railTab: "design",
    panelTab: "pose",
    compare: "current",
    layers: { footprints: true, hits: true, targetGrid: true, volume: true, fieldSlices: false },
    pins: { A: null, B: null },
    powerOverride: null,
    searchRanges: {
      nSectors: [...d.flat_table_search.n_sectors],
      nRings: [...d.flat_table_search.n_rings],
      outerRadiiM: [...d.flat_table_search.outer_radii_m],
      marginsDeg: [...d.flat_table_search.margins_deg],
      maxEvals: d.flat_table_search.max_evals,
      nFinalists: d.flat_table_search.n_finalists,
    },
  };
}

/** Inert specs shown before the defaults arrive (no panel reads them until `status` is ready). */
export const PLACEHOLDER_SESSION: PersistedSession = {
  design: { candidateId: "", table: null, crossPolarizer: false, quadrature: null },
  policy: { kind: "all_on", marginDeg: 15, refine: false, minOnFraction: 0.25 },
  targetId: "",
  sensor: "generic",
  volume: { shape: "cylinder", radiusM: 0.15, radiusTopM: 0.15, zMinM: 0.05, zMaxM: 0.3, maxTiltDeg: 24, density: "standard" },
  pose: { zM: 0.175, tiltDeg: 0, tiltAzimuthDeg: 0, lateralFraction: 0, lateralDirDeg: 0, yawDeg: 0 },
  sampleGrid: null,
  selectedCameraId: null,
  mapKind: "irradiance",
  mapRender: "smooth",
  mapDots: false,
  mainView: "top",
  view3d: "above",
  railTab: "design",
  panelTab: "pose",
  compare: "current",
  layers: { footprints: true, hits: true, targetGrid: true, volume: true, fieldSlices: false },
  pins: { A: null, B: null },
  powerOverride: null,
  searchRanges: { nSectors: [], nRings: [], outerRadiiM: [], marginsDeg: [], maxEvals: 0, nFinalists: 0 },
};
