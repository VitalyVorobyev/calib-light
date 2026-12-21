/**
 * A station document read for display (`GET /api/station-design/soft-table`,
 * `POST /api/station-design/open`): `calib-light-server`'s `station_doc_api::StationDocView`.
 * Field names are the Rust serde names.
 */

import type { Pose3 } from "./api";

export type StationRigKind = "six_camera" | "three_camera" | "long_six_camera";

export type EmitterDrawing =
  | {
      kind: "revolved";
      id: string;
      start_rz_m: [number, number];
      end_rz_m: [number, number];
      edge_taper_m: [number, number];
      radiance_w_m2_sr: number;
      /** `[r, z, relative radiance]` along the meridian, start to end. */
      samples: [number, number, number][];
    }
  | {
      kind: "led_ring";
      id: string;
      emitter_radius_m: number;
      /** Each LED's position and unit aim. */
      leds: [[number, number, number], [number, number, number]][];
    };

export interface CameraDrawing {
  id: string;
  station_se3_cam: Pose3;
  width_px: number;
  height_px: number;
  fx: number;
  fy: number;
  cx: number;
  cy: number;
  focus_distance_m: number;
  housing_radius_m: number;
  housing_length_m: number;
}

export interface PatternView {
  id: string;
  pitch_m?: number;
  png_base64: string;
  width_px: number;
  height_px: number;
}

export interface WorkingRangeView {
  z_min_m: number;
  z_max_m: number;
  focus_m: number;
  z_levels: number;
  max_tilt_deg: number;
  border_fraction: number;
}

export interface CameraLevels {
  camera: string;
  seen_share: number;
  white_well: number;
  black_well: number;
  peak_well: number;
  veil_ratio_median: number;
  veil_ratio_p95: number;
  mirror_edge_share: number;
}

export interface PoseLevels {
  pose_id: string;
  station_se3_target: Pose3;
  z_m: number;
  tilt_deg: number;
  tilt_azimuth_deg: number;
  cameras_seeing: number;
  white_well: number;
  black_well: number;
  michelson: number;
  veil_ratio_median: number;
  veil_ratio_p95: number;
  peak_well: number;
  mirror_edge_share: number;
  cameras: CameraLevels[];
}

export interface RigLevels {
  rig: string;
  working_range: WorkingRangeView;
  exposure_ms: number;
  poses: PoseLevels[];
}

export interface RigView {
  id: string;
  kind: StationRigKind;
  name: string;
  cameras: CameraDrawing[];
  pattern?: PatternView;
  levels?: RigLevels;
}

export interface StationPowerView {
  emitted_flux_w: number;
  led_optical_power_w: number;
  electrical_power_w: number;
  emitting_area_m2: number;
}

export interface TaggedValue<T> {
  value: T;
  provenance?: string;
  note?: string;
}

export interface DisplayPanelView {
  id: string;
  name: string;
  active_m: [number, number];
  housing_m: [number, number];
  resolution_px: [number, number];
  pixel_pitch_m: number;
  cover: { thickness_m: TaggedValue<number>; refractive_index: TaggedValue<number> };
}

export interface StationDocView {
  source: "embedded" | "file";
  version: number;
  station_id: string;
  station_name: string;
  wavelength_nm: number;
  power: StationPowerView;
  emitters: EmitterDrawing[];
  panel: DisplayPanelView;
  rigs: RigView[];
  assumptions: string[];
  levels_ms: number;
}
