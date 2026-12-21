export type Provenance = "measured" | "datasheet" | "assumed";

export interface Tagged<T> {
  value: T;
  provenance: Provenance;
  note?: string;
}

export interface SpectralCurve {
  points: [number, number][];
}

export interface Pose3 {
  rotation: [number, number, number, number];
  translation: [number, number, number];
}

export interface NamedPose {
  name: string;
  pose: Pose3;
}

export interface SweepAxis {
  min: number;
  max: number;
  steps: number;
}

export type PoseSweepConfig =
  | {
      kind: "grid";
      x_m: SweepAxis;
      y_m: SweepAxis;
      z_m: SweepAxis;
      rx_deg: SweepAxis;
      ry_deg: SweepAxis;
      rz_deg: SweepAxis;
    }
  | {
      kind: "explicit";
      poses: NamedPose[];
    };

export type PolarizationState = "unpolarized" | "linear_vertical" | "linear_horizontal";
export type AimMode = "target_point" | "axial";
export type DiffuserKind = "ring_plate" | "flat_sheet" | "hemisphere_dome";
export type ReflectorShape = "dome_canopy" | "flat_canopy" | "side_tunnel";

export type OpticalModifier =
  | {
      kind: "diffuser";
      id: string;
      enabled: boolean;
      mount: MountFrame;
      shape: DiffuserKind;
      transmission: number;
      haze_fraction: number;
      scatter_fwhm_deg: number;
      effective_radius_mm: number;
      standoff_m: number;
      radius_m: number;
      z_m: number;
    }
  | {
      kind: "reflector";
      id: string;
      enabled: boolean;
      mount: MountFrame;
      shape: ReflectorShape;
      radius_m: number;
      z_m: number;
      height_m: number;
      reflectance: number;
      fwhm_deg: number;
      block_direct_light: boolean;
      patch_count: number;
    }
  | {
      kind: "baffle";
      id: string;
      enabled: boolean;
      mount: MountFrame;
      z_min_m: number;
      z_max_m: number;
      inner_radius_m: number;
      outer_radius_m: number;
    };

export type ResolvedModifier3d =
  | {
      kind: "diffuser";
      id: string;
      shape: DiffuserKind;
      world_pose: Pose3;
      radius_m: number;
      z_m: number;
      transmission: number;
      haze_fraction: number;
    }
  | {
      kind: "reflector";
      id: string;
      shape: ReflectorShape;
      world_pose: Pose3;
      radius_m: number;
      z_m: number;
      height_m: number;
      reflectance: number;
      block_direct_light: boolean;
      total_bounced_power_w: number;
    }
  | {
      kind: "baffle";
      id: string;
      world_pose: Pose3;
      z_min_m: number;
      z_max_m: number;
      inner_radius_m: number;
      outer_radius_m: number;
    };

/** Tagged on `kind` (documents written before scene version 2 used `frame`; see `api/legacy.ts`). */
export type MountFrame =
  | { kind: "world" }
  | { kind: "rig" }
  | { kind: "camera"; camera_id: string }
  | { kind: "target" };

export type BeamProfile =
  | { kind: "cosine_power"; fwhm_deg: number }
  | { kind: "tabulated_polar"; angles_deg: number[]; relative_intensity: number[] };

export interface LightSource {
  id: string;
  name: string;
  group_id: string;
  enabled: boolean;
  mount: MountFrame;
  position_m: [number, number, number];
  aim_direction: [number, number, number];
  optical_power_w: Tagged<number>;
  wavelength_nm: number;
  beam: BeamProfile;
  polarization: PolarizationState;
  emitter_radius_mm?: number;
}

export interface AmbientConfig {
  irradiance_w_m2: Tagged<number>;
  wavelength_nm: number;
}

export interface LightingLayout {
  sources: LightSource[];
  group_scales: Record<string, number>;
  ambient: AmbientConfig;
  layout_params?: LayoutGeneratorParams;
  modifiers?: OpticalModifier[];
}

export type SurfaceModel =
  | { kind: "empirical_dielectric" }
  | {
      kind: "layered_dielectric";
      cover_ior: Tagged<number>;
      cover_thickness_mm: Tagged<number>;
      cover_absorption_per_mm: Tagged<number>;
      ar_reflectance_scale: Tagged<number>;
      substrate_depolarization: Tagged<number>;
    }
  | {
      kind: "conductor";
      refractive_index_n: Tagged<SpectralCurve>;
      extinction_k: Tagged<SpectralCurve>;
    };

export interface TargetMaterial {
  name: string;
  surface_model: SurfaceModel;
  white_diffuse: Tagged<SpectralCurve>;
  black_diffuse: Tagged<SpectralCurve>;
  specular_f0: Tagged<SpectralCurve>;
  ggx_roughness: Tagged<number>;
  specular_scale: Tagged<number>;
  cross_pol_diffuse_factor: Tagged<number>;
  cross_pol_specular_factor: Tagged<number>;
  parallel_pol_specular_factor: Tagged<number>;
  /** Omitted (= "independent") unless the diffuse lobe is Fresnel-coupled. */
  diffuse_coupling?: DiffuseCoupling;
}

export type DiffuseCoupling = "independent" | "fresnel_complement";

export interface MaterialPreset {
  id: string;
  label: string;
  short_label: string;
  description: string;
  material: TargetMaterial;
}

export interface BrdfEvalRequest {
  material: TargetMaterial;
  incident_deg: number;
  view_deg: number;
  wavelength_nm: number;
  source_pol: PolarizationState;
  camera_pol: PolarizationState;
}

export interface BrdfAngleSample {
  theta_o_deg: number;
  diffuse_white: number;
  diffuse_black: number;
  specular: number;
  total_white: number;
  total_black: number;
  michelson_contrast: number;
  glare_fraction_white: number;
  glare_fraction_black: number;
  parallax_shift_um: number;
}

export interface BrdfPolarGrid {
  n_theta: number;
  n_phi: number;
  theta_deg: number[];
  phi_deg: number[];
  diffuse_values: number[];
  specular_values: number[];
}

export interface BrdfSpectralSample {
  wavelength_nm: number;
  white_diffuse: number;
  black_diffuse: number;
  diffuse_contrast: number;
  cover_transmittance: number;
}

export interface PolarizationComparisonRow {
  mode: string;
  diffuse_white: number;
  specular: number;
  total_white: number;
  total_black: number;
  glare_fraction_white: number;
  michelson_contrast: number;
}

export interface BrdfEvalReport {
  model_kind: "layered_dielectric" | "empirical_dielectric" | "conductor";
  incident_deg: number;
  view_deg: number;
  wavelength_nm: number;
  angular_slice: BrdfAngleSample[];
  polar_grid: BrdfPolarGrid;
  spectral_curve: BrdfSpectralSample[];
  polarization_comparison: PolarizationComparisonRow[];
  current_point: BrdfAngleSample;
}

export interface GroupOptimizationResult {
  group_scales: Record<string, number>;
  before: IrradianceSummary;
  after: IrradianceSummary;
  total_power_w: number;
  iterations: number;
}

export interface AutoExposeResult {
  exposure_ms: number;
  predicted_white_dn: number;
  target_white_dn: number;
  saturated_fraction: number;
  filter_pass_warning?: string;
}

export type RingGridLattice = "hex" | "rect";
export type RingGridCoding = "coded" | "plain_origin_dots";

export type TargetPattern =
  | {
      kind: "ring_grid";
      lattice: RingGridLattice;
      coding: RingGridCoding;
      rows: number;
      long_row_cols: number;
      pitch_m: number;
      outer_radius_m: number;
      inner_radius_m: number;
      ring_width_m?: number;
    }
  | {
      kind: "puzzle_board";
      rows: number;
      cols: number;
      cell_size_m: number;
      origin_row: number;
      origin_col: number;
      dot_diameter_rel: number;
    };

export interface TargetSpec {
  width_m: number;
  height_m: number;
  material: TargetMaterial;
  pattern: TargetPattern;
}

/** calibration-rs `DistortionParams` form: tagged on `type` (was `kind` before scene version 2). */
export type DistortionModel =
  | { type: "none" }
  | {
      type: "brown_conrady5";
      k1: number;
      k2: number;
      k3: number;
      p1: number;
      p2: number;
      iters: number;
    };

/** calibration-rs `SensorParams` form: tagged on `type`, tilts in radians (before scene version 2: `kind`, `tilt_x_rad`, `tilt_y_rad`). */
export type SensorTilt =
  | { type: "identity" }
  | { type: "scheimpflug"; tilt_x: number; tilt_y: number };

export type OpticalFilter =
  | { kind: "none" }
  | {
      kind: "bandpass";
      center_nm: number;
      fwhm_nm: number;
      peak_transmission: number;
      out_of_band_od: number;
    }
  | { kind: "curve"; points: [number, number][] };

/** Shape of the image convolution kernel; its σ is the blur model's either way. */
export type PsfKernelKind = "pillbox_disk" | "gaussian";

export interface DofModelConfig {
  psf_kernel: PsfKernelKind;
  /** Detector constant k_d on the defocus term (was `coc_blur_scale` before scene version 3). */
  detector_ratio: number;
  field_aberration_px: number;
  oblique_tilt_blur_gain: number;
  coc_criterion_px: number;
}

export interface CameraSpec {
  id: string;
  name: string;
  width_px: number;
  height_px: number;
  pixel_pitch_um: Tagged<number>;
  fx: number;
  fy: number;
  cx: number;
  cy: number;
  distortion: DistortionModel;
  sensor_tilt: SensorTilt;
  f_number: Tagged<number>;
  focal_length_mm: Tagged<number>;
  /** Pupil magnification m_p (exit / entrance pupil diameter); 1 when absent. */
  pupil_magnification?: Tagged<number>;
  lens_transmission: Tagged<SpectralCurve>;
  filter: OpticalFilter;
  polarizer: PolarizationState;
  qe: Tagged<SpectralCurve>;
  exposure_ms: number;
  full_well_e: Tagged<number>;
  read_noise_e: Tagged<number>;
  dark_current_e_s: Tagged<number>;
  bit_depth: number;
  gain_dn_per_e: Tagged<number>;
  black_level_dn: number;
  /** Blur floor σ (px), added in quadrature (etendue-optics' floor). */
  psf_sigma_px: Tagged<number>;
  enable_vignetting: boolean;
  /** From the entrance pupil (the centre of projection) to the in-focus point on the axis. */
  focus_distance_m: number;
  enable_dof: boolean;
  dof_model?: DofModelConfig;
  cam_se3_rig: Pose3;
}

export interface CameraRig {
  name: string;
  /** Rig pose in World: maps rig coordinates to world (older files name it `rig_se3_world`, still read). */
  world_se3_rig: Pose3;
  cameras: CameraSpec[];
}

export interface SceneConfig {
  schema_version: number;
  name: string;
  description: string;
  rig: CameraRig;
  target: TargetSpec;
  lighting: LightingLayout;
  active_pose: Pose3;
  pose_sweep: PoseSweepConfig;
}

export interface PresetSummary {
  id: string;
  name: string;
  description: string;
  camera_count: number;
  sensor_summary: string;
  lens_summary: string;
  working_distance_mm: [number, number];
  target_summary: string;
  wavelength_nm: number;
  has_scheimpflug: boolean;
  has_bandpass: boolean;
  tags: string[];
}

export type RigTopology = "mono" | "stereo" | "circular_ring";

export interface RigGeneratorParams {
  name: string;
  topology: RigTopology;
  camera_count: number;
  radius_or_baseline_m: number;
  aim_z_m: number;
  sensor: "imx287" | "imx265";
  focal_length_mm: number;
  f_number: number;
  scheimpflug_tilt_deg: number;
  bandpass_nm: number | null;
  exposure_ms: number;
}

export type LayoutKind = "ring" | "dual_bars" | "four_quadrant" | "target_mounted_ring";

export interface LayoutGeneratorParams {
  kind: LayoutKind;
  count: number;
  radius_or_spacing_m: number;
  bar_length_m: number;
  z_m: number;
  aim_point_m: [number, number, number];
  total_optical_power_w: number;
  wavelength_nm: number;
  fwhm_deg: number;
  mount: MountFrame;
  polarization: PolarizationState;
  aim_mode?: AimMode;
  tilt_rx_deg?: number;
  tilt_ry_deg?: number;
  rotate_rz_deg?: number;
  emitter_radius_mm?: number;
  secondary_wavelength_nm?: number | null;
  secondary_power_fraction?: number;
}

export interface IrradianceSummary {
  min_w_m2: number;
  max_w_m2: number;
  mean_w_m2: number;
  std_dev_w_m2: number;
  cv: number;
  uniformity_min_over_max: number;
  uniformity_min_over_mean: number;
}

export interface IrradianceGrid {
  nx: number;
  ny: number;
  target_width_m: number;
  target_height_m: number;
  values_w_m2: number[];
  per_group_w_m2: Record<string, number[]>;
  ambient_w_m2: number;
  is_calibrated_absolute: boolean;
  total_optical_power_w: number;
  summary: IrradianceSummary;
}

export interface ResolvedSource3d {
  id: string;
  group_id: string;
  mount: MountFrame;
  position_world_m: [number, number, number];
  aim_world: [number, number, number];
  effective_power_w: number;
  wavelength_nm: number;
  beam: BeamProfile;
  polarization: PolarizationState;
  emitter_radius_mm?: number;
  is_secondary?: boolean;
  cone_angle_rad: number;
}

export interface Camera3dInfo {
  id: string;
  name: string;
  world_se3_cam: Pose3;
  border_rays_z1: number[];
  has_scheimpflug: boolean;
  tilt_x_deg: number;
  tilt_y_deg: number;
  focus_distance_m: number;
  posf_normal_cam: [number, number, number];
  posf_tilt_deg: number;
  dof_near_m: number;
  dof_far_m: number | null;
  diffraction_sigma_px: number;
  dof_near_center_cam?: [number, number, number];
  dof_near_normal_cam?: [number, number, number];
  dof_far_center_cam?: [number, number, number];
  dof_far_normal_cam?: [number, number, number];
  coc_criterion_px?: number;
}

export interface IrradianceResponse {
  irradiance: IrradianceGrid;
  resolved_sources: ResolvedSource3d[];
  modifiers_3d?: ResolvedModifier3d[];
  cameras_3d: Camera3dInfo[];
  sweep_poses: NamedPose[];
}

export interface RenderOptions {
  supersample: number;
  add_noise: boolean;
  seed: number;
  apply_psf: boolean;
  apply_cover_parallax: boolean;
}

export interface ProjectedFeatureGt {
  id: string;
  numeric_id?: number;
  grid_coord?: [number, number];
  position_target_m: [number, number, number];
  pixel_uv: [number, number];
}

export interface CameraImageMetrics {
  camera_id: string;
  white_mean_dn: number;
  black_mean_dn: number;
  michelson_contrast: number;
  weber_contrast: number;
  usable_signal_dn: number;
  snr_white: number;
  mean_glare_fraction: number;
  p95_glare_fraction: number;
  saturated_fraction: number;
  active_to_ambient_ratio: number;
  target_coverage_fraction: number;
  visible_gt_features: number;
  crlb_proxy_px: number;
  mean_psf_sigma_px?: number;
  max_psf_sigma_px?: number;
  diffraction_sigma_px?: number;
  mean_cover_parallax_px?: number;
  mean_coc_px?: number;
  max_coc_px?: number;
  in_focus_fraction?: number;
}

export interface FeatureMatchError {
  id: string;
  gt_px: [number, number];
  detected_px: [number, number];
  error_px: [number, number];
  radial_error_px: number;
}

export interface DetectedEllipse {
  rx: number;
  ry: number;
  angle: number;
}

export interface DetectedRingOverlay {
  id: string;
  x: number;
  y: number;
  outer: DetectedEllipse;
  inner?: DetectedEllipse;
  label?: string;
}

export interface DetectedCornerOverlay {
  id: string;
  x: number;
  y: number;
  i?: number;
  j?: number;
  score?: number;
}

export interface DetectorEvalReport {
  detector_name: string;
  expected_visible_count: number;
  detected_count: number;
  matched_count: number;
  detection_rate: number;
  mean_bias_px: [number, number];
  rms_error_px: number | null;
  p95_error_px: number | null;
  max_error_px: number | null;
  matches: FeatureMatchError[];
  unmatched_detections: [number, number][];
  rings: DetectedRingOverlay[];
  corners: DetectedCornerOverlay[];
  refinement_method?: string;
  photometric_refined_count?: number;
}

export interface RenderResponse {
  camera_id: string;
  width: number;
  height: number;
  bit_depth: number;
  png_base64: string;
  glare_fraction_map: number[];
  coc_px_map?: number[];
  saturated_mask: number[];
  metrics: CameraImageMetrics;
  ground_truth_features: ProjectedFeatureGt[];
  detector_eval: DetectorEvalReport | null;
}

export interface PoseEvalResult {
  pose_index: number;
  pose_name: string;
  pose: Pose3;
  irradiance: IrradianceSummary;
  cameras: CameraImageMetrics[];
  worst_camera_contrast: number;
  worst_camera_usable_signal_dn: number;
  worst_camera_glare_p95: number;
  worst_camera_saturation: number;
  worst_camera_snr: number;
  worst_camera_crlb_px: number;
  min_visible_gt_features: number;
}

export interface SweepAggregateSummary {
  pose_count: number;
  camera_count: number;
  total_optical_power_w: number;
  is_radiometrically_calibrated: boolean;
  mean_irradiance_w_m2: number;
  worst_uniformity_min_over_max: number;
  mean_contrast: number;
  worst_contrast: number;
  mean_usable_signal_dn: number;
  worst_usable_signal_dn: number;
  mean_glare_p95: number;
  worst_glare_p95: number;
  worst_saturation: number;
  worst_snr: number;
  worst_active_to_ambient: number;
  worst_crlb_px: number;
  min_visible_gt_features: number;
  worst_pose_index: number;
}

export interface PoseSweepResult {
  poses: PoseEvalResult[];
  summary: SweepAggregateSummary;
}

export interface SweepDetectorSummary {
  per_pose_per_camera: DetectorEvalReport[][];
  worst_detection_rate: number;
  mean_detection_rate: number;
  worst_rms_error_px: number | null;
  mean_rms_error_px: number | null;
}

export interface SweepResponse {
  sweep: PoseSweepResult;
  detector_summary: SweepDetectorSummary | null;
}

export interface ComparisonDeltas {
  total_power_a_w: number;
  total_power_b_w: number;
  power_matched: boolean;
  delta_worst_uniformity: number;
  delta_worst_contrast: number;
  delta_worst_usable_signal_dn: number;
  delta_worst_glare_p95: number;
  delta_worst_saturation: number;
  delta_worst_snr: number;
  delta_worst_crlb_px: number;
  delta_mean_contrast: number;
}

export interface LayoutComparison {
  baseline: PoseSweepResult;
  candidate: PoseSweepResult;
  shared_irradiance_max_w_m2: number;
  deltas: ComparisonDeltas;
}

export interface CompareResponse {
  comparison: LayoutComparison;
  baseline_irradiance: IrradianceGrid;
  candidate_irradiance: IrradianceGrid;
  baseline_detector: SweepDetectorSummary | null;
  candidate_detector: SweepDetectorSummary | null;
  camera_id: string;
  camera_width: number;
  camera_height: number;
  baseline_camera_png_base64: string | null;
  candidate_camera_png_base64: string | null;
}

export interface ImportedCalibration {
  rig: CameraRig;
  poses: NamedPose[];
  warnings: string[];
}

export interface CalibrationSetupItem {
  id: string;
  name: string;
  weight: number;
  enabled: boolean;
  scene: SceneConfig;
}

export interface SuiteThresholds {
  min_contrast: number;
  max_glare_p95: number;
  max_saturation: number;
  min_uniformity: number;
  max_crlb_px: number;
  min_snr: number;
  max_exposure_ms: number;
}

export interface SuiteEvalRequest {
  setups: CalibrationSetupItem[];
  shared_lighting: LightingLayout;
  auto_expose_per_device: boolean;
  target_white_fraction?: number;
  use_exact_render: boolean;
  thresholds?: SuiteThresholds;
}

export interface SetupEvalSummary {
  id: string;
  name: string;
  weight: number;
  camera_count: number;
  pose_count: number;
  used_exposure_ms: number;
  filter_warning?: string;
  worst_uniformity: number;
  mean_uniformity: number;
  worst_contrast: number;
  mean_contrast: number;
  worst_glare_p95: number;
  mean_glare_p95: number;
  worst_saturation: number;
  worst_usable_signal_dn: number;
  worst_snr: number;
  worst_crlb_px: number;
  max_coc_px: number;
  in_focus_fraction: number;
  score_0_100: number;
  passed: boolean;
  failure_reasons: string[];
}

export interface SuiteIntegralMetrics {
  fleet_score_0_100: number;
  passing_setups: number;
  total_setups: number;
  total_optical_power_w: number;
  worst_setup_id: string;
  worst_setup_name: string;
  worst_contrast: number;
  worst_uniformity: number;
  worst_glare_p95: number;
  worst_saturation: number;
  worst_crlb_px: number;
  worst_snr: number;
  max_coc_px: number;
  worst_exposure_ms: number;
  weighted_contrast: number;
  weighted_uniformity: number;
  weighted_glare_p95: number;
  weighted_crlb_px: number;
  weighted_snr: number;
  setups: SetupEvalSummary[];
  evaluated_exact: boolean;
  elapsed_ms: number;
}

export type ObjectivePreset =
  | "balanced"
  | "minimize_glare"
  | "maximize_uniformity"
  | "low_power"
  | "custom";

export interface OptimizationObjective {
  preset: ObjectivePreset;
  w_contrast: number;
  w_glare: number;
  w_saturation: number;
  w_uniformity: number;
  w_crlb: number;
  w_power: number;
  w_worst_case_blend: number;
  power_budget_w: number;
}

export interface OptimizationVariables {
  radius_m?: [number, number] | null;
  z_m?: [number, number] | null;
  fwhm_deg?: [number, number] | null;
  tilt_ry_deg?: [number, number] | null;
  tilt_rx_deg?: [number, number] | null;
  rotate_rz_deg?: [number, number] | null;
  total_power_w?: [number, number] | null;
  optimize_group_scales: boolean;
  diffuser_haze?: [number, number] | null;
  candidate_layout_kinds: LayoutKind[];
}

export type OptimizerAlgorithm =
  | "hybrid_global_local"
  | "differential_evolution"
  | "coordinate_search";

export type OptimizationTarget =
  | { kind: "single_scene"; scene: SceneConfig; auto_expose: boolean }
  | {
      kind: "device_fleet";
      setups: CalibrationSetupItem[];
      shared_lighting: LightingLayout;
      auto_expose_per_device: boolean;
    };

export interface SystemOptimizationRequest {
  target: OptimizationTarget;
  objective: OptimizationObjective;
  variables: OptimizationVariables;
  algorithm: OptimizerAlgorithm;
  max_evaluations: number;
  seed?: number;
}

export interface OptHistoryPoint {
  eval_index: number;
  best_loss: number;
  candidate_loss: number;
  best_score_0_100: number;
}

export interface OptimizedParamDelta {
  name: string;
  unit: string;
  before: number;
  after: number;
}

export interface FastMetricSnapshot {
  score_0_100: number;
  total_power_w: number;
  worst_contrast: number;
  mean_contrast: number;
  worst_uniformity: number;
  worst_glare_p95: number;
  mean_glare_p95: number;
  worst_saturation: number;
  worst_crlb_px: number;
  worst_snr: number;
}

export interface ParetoPoint {
  eval_index: number;
  score_0_100: number;
  worst_contrast: number;
  worst_glare_p95: number;
  total_power_w: number;
  lighting: LightingLayout;
}

export interface SystemOptimizationResult {
  algorithm: OptimizerAlgorithm;
  chosen_layout_kind: LayoutKind;
  optimized_lighting: LightingLayout;
  before_loss: number;
  after_loss: number;
  before_metrics: FastMetricSnapshot;
  after_metrics: FastMetricSnapshot;
  evaluations_run: number;
  elapsed_ms: number;
  history: OptHistoryPoint[];
  parameter_summary: OptimizedParamDelta[];
  pareto_front?: ParetoPoint[];
}

export interface OptimizeVerifyDetectorResponse {
  camera_id: string;
  before_metrics: CameraImageMetrics;
  after_metrics: CameraImageMetrics;
  before_detector: DetectorEvalReport;
  after_detector: DetectorEvalReport;
}

// ============================================================================
// Annular Station, Work Volume, Volumetric Field & Constrained Control Types
// ============================================================================

export type RigPriority = "primary_hard" | "secondary_soft";

export interface ToolEnvelopeSpec {
  target_thickness_m: number;
  wrist_radius_m: number;
  wrist_height_m: number;
}

export interface RigStationInput {
  id: string;
  name: string;
  priority: RigPriority;
  weight: number;
  rig: CameraRig;
  target: TargetSpec;
  poses: NamedPose[];
  target_origin_offset_m: [number, number, number];
  station_se3_rig_override?: Pose3;
  canonicalize_rig: boolean;
  tool: ToolEnvelopeSpec;
}

export interface PoseDistributionStats {
  pose_count: number;
  z_min_m: number;
  z_max_m: number;
  z_p50_m: number;
  corner_z_min_m: number;
  corner_z_max_m: number;
  r_center_max_m: number;
  r_corner_max_m: number;
  tilt_min_deg: number;
  tilt_p50_deg: number;
  tilt_p95_deg: number;
  tilt_max_deg: number;
  x_bounds_m: [number, number];
  y_bounds_m: [number, number];
  min_visible_cameras: number;
  mean_visible_cameras: number;
  mean_in_focus_fraction: number;
}

export interface StratifiedPoseSplit {
  train_indices: number[];
  validation_indices: number[];
  coarse_opt_indices: number[];
}

export interface DerivedRigWorkVolume {
  rig_id: string;
  rig_name: string;
  priority: RigPriority;
  weight: number;
  station_se3_rig: Pose3;
  canonical_rig: CameraRig;
  canonical_poses: NamedPose[];
  ring_radius_mean_m: number;
  convergence_deg_mean: number;
  optical_z_bounds_m: [number, number];
  optical_r_max_m: number;
  pose_stats: PoseDistributionStats;
  ceiling_by_radius: [number, number][];
  split: StratifiedPoseSplit;
  voxel_bounds_m: [[number, number], [number, number], [number, number]];
  voxel_dims: [number, number, number];
}

export interface StationEnvelopeConstraints {
  inner_keepout_profile: [number, number][];
  upper_ceiling_profile: [number, number][];
  primary_work_box_m: [[number, number], [number, number], [number, number]];
  full_work_box_m: [[number, number], [number, number], [number, number]];
  max_station_outer_radius_m: number;
  max_station_height_m: number;
  mechanical_clearance_m: number;
  fov_margin_deg: number;
  rigs: DerivedRigWorkVolume[];
}

export interface ReflectorMaterial {
  id: string;
  name: string;
  reflectance_curve: Tagged<SpectralCurve>;
  scatter_fwhm_deg: number;
  depolarizing: boolean;
  output_polarizer: PolarizationState;
}

export type StationCandidateFamily =
  | {
      kind: "annular_bowl";
      inner_radius_m: number;
      outer_radius_m: number;
      base_z_m: number;
      rise_m: number;
      exponent_p: number;
    }
  | {
      kind: "annular_cone";
      inner_radius_m: number;
      outer_radius_m: number;
      base_z_m: number;
      rise_m: number;
    }
  | {
      kind: "faceted_annulus";
      inner_radius_m: number;
      outer_radius_m: number;
      base_z_m: number;
      rise_m: number;
      exponent_p: number;
      n_facets: number;
      n_radial_rings: number;
    }
  | {
      kind: "bowl_with_side_wall";
      inner_radius_m: number;
      outer_radius_m: number;
      base_z_m: number;
      rise_m: number;
      exponent_p: number;
      wall_height_m: number;
      wall_flare_deg: number;
    }
  | {
      kind: "direct_diffuse_panels";
      inner_radius_m: number;
      outer_radius_m: number;
      z_m: number;
      tilt_inward_deg: number;
      panel_height_m: number;
      n_sectors: number;
      transmission: number;
    }
  | {
      kind: "direct_ring_reference";
      radius_m: number;
      z_m: number;
      aim_z_m: number;
    }
  | {
      kind: "flat_sector_table";
      inner_radius_m: number;
      outer_radius_m: number;
      z_m: number;
      n_sectors: number;
      n_rings: number;
      /** Interior ring boundaries (m, ascending); equal-area rings when absent. */
      ring_split_radii_m?: number[];
      rotate_rz_deg?: number;
      /** Per-ring drive trim in (0, 1]; all 1 when absent. */
      ring_trim?: number[];
      off_reflectance?: number;
      transmission?: number;
      rim_tilt_deg?: number;
      rim_height_m?: number;
      fill_ring?: FillRingSpec;
    };

/** Direct LED ring filling the table's inner hole (`flat_sector_table.fill_ring`). */
export interface FillRingSpec {
  radius_m: number;
  z_m: number;
  n_leds: number;
  aim_elevation_deg: number;
  fwhm_deg: number;
  optical_power_w_per_led: Tagged<number>;
  electrical_efficiency: Tagged<number>;
  emitter_radius_mm: number;
}

/** Near-field patch subdivision (`QuadratureSpec.near_field`, tagged by `mode`). */
export type NearFieldRefinement =
  | { mode: "family_default" }
  | { mode: "disabled" }
  | { mode: "enabled"; max_size_over_distance: number };

/** Specular-lobe patch subdivision (`QuadratureSpec.specular`, tagged by `mode`). */
export type SpecularRefinement =
  | { mode: "family_default" }
  | { mode: "disabled" }
  | { mode: "enabled"; lobe_fraction: number };

/** Emitting-surface quadrature; refinements are omitted when `family_default`. */
export interface QuadratureSpec {
  n_radial: number;
  n_azimuth: number;
  near_field?: NearFieldRefinement;
  specular?: SpecularRefinement;
}

export interface PolarizerFilm {
  pass_transmittance: Tagged<SpectralCurve>;
  extinction_ratio: Tagged<SpectralCurve>;
}

export interface CrossPolarizerSpec {
  source_film: PolarizerFilm;
  analyzer_film: PolarizerFilm;
}

export interface RadiosityConfig {
  enabled: boolean;
  max_iters: number;
  tolerance: number;
}

export interface LedBankSpec {
  bank_id: string;
  radius_m: number;
  z_m: number;
  aim_elevation_deg: number;
  aim_azimuth_offset_deg: number;
  fwhm_deg: number;
  wavelength_nm: number;
  max_optical_power_w_per_led: Tagged<number>;
  electrical_efficiency_opt_per_elec: Tagged<number>;
  emitter_radius_mm: number;
  polarization: PolarizationState;
}

export interface AnnularLedArray {
  n_sectors: number;
  rotate_rz_deg: number;
  banks: LedBankSpec[];
}

export interface BaffleLipSpec {
  enabled: boolean;
  inner_radius_m: number;
  outer_radius_m: number;
  z_bottom_m: number;
  z_top_m: number;
  overhang_inner_m: number;
  reflectance: number;
}

export interface AnnularStationDesign {
  id: string;
  name: string;
  mount: MountFrame;
  family: StationCandidateFamily;
  material: ReflectorMaterial;
  baffle: BaffleLipSpec;
  led_array: AnnularLedArray;
  quadrature: QuadratureSpec;
  holder_radius_m: number;
  holder_z_min_m: number;
  holder_z_max_m: number;
  transport_mode: "legacy_block_direct" | "physical_visibility";
  cross_polarizer?: CrossPolarizerSpec;
}

export interface PatchExclusionSummary {
  patch_id: string;
  sector_idx: number;
  position_local: [number, number, number];
  normal_local: [number, number, number];
  min_angular_margin_deg: number;
  max_glare_sensitivity: number;
  max_drive_weighted_glare_e_ms: number;
  active_power_w: number;
}

export interface WorstGlareAttribution {
  pose_id: string;
  camera_id: string;
  sample_target_xy_m: [number, number];
  source_id: string;
  is_direct_led: boolean;
  angular_margin_deg: number;
  glare_sensitivity: number;
  predicted_glare_e_ms: number;
  score_unit: string;
}

export interface ExclusionReport {
  rig_id: string;
  patch_summaries: PatchExclusionSummary[];
  worst_reflector_glare?: WorstGlareAttribution | null;
  worst_direct_led_glare?: WorstGlareAttribution | null;
  global_min_angular_margin_deg: number;
}

export interface VolumeZSliceSummary {
  z_m: number;
  nx: number;
  ny: number;
  irradiance_w_m2: number[];
  worst_glare_ratio: number[];
  min_w_m2: number;
  mean_w_m2: number;
  max_w_m2: number;
  uniformity_min_over_max: number;
  cv: number;
  p95_glare_ratio: number;
  /** Per-cell membership of `VolumeFieldSpec.shape` (absent without a shape). */
  inside_shape?: boolean[];
}

export interface AxialSliceField {
  axis_label: string;
  nx: number;
  nz: number;
  lateral_bounds_m: [number, number];
  z_bounds_m: [number, number];
  irradiance_w_m2: number[];
  glare_ratio: number[];
  obstacle_mask: boolean[];
}

export interface VolumeIlluminationField {
  design_id: string;
  design_name: string;
  voxel_bounds_m: [[number, number], [number, number], [number, number]];
  voxel_dims: [number, number, number];
  voxel_irradiance_w_m2: number[];
  voxel_min_tilt_irradiance_w_m2: number[];
  voxel_worst_glare_ratio: number[];
  /** Per-voxel membership of `VolumeFieldSpec.shape` (absent without a shape). */
  voxel_inside_shape?: boolean[];
  volume_min_w_m2: number;
  volume_mean_w_m2: number;
  volume_max_w_m2: number;
  volume_uniformity_min_over_max: number;
  volume_cv: number;
  volume_worst_glare_ratio: number;
  axial_xz: AxialSliceField;
  xy_slices: VolumeZSliceSummary[];
}

export type ControlPolicy =
  | { kind: "uniform" }
  | { kind: "static" }
  | { kind: "adaptive" }
  | {
      kind: "multi_shot";
      max_shots: number;
      max_sequence_energy_j: number;
      max_sequence_time_ms: number;
      settle_time_ms: number;
    }
  /** Fields default on the server (15°, 0.25) when absent. */
  | { kind: "sector_mask"; margin_deg?: number; min_on_fraction?: number };

export interface ControlConstraints {
  min_diffuse_well_fraction: number;
  min_michelson_contrast: number;
  max_glare_ratio_gamma: number;
  max_well_fraction: number;
  max_optical_power_w: number;
  max_electrical_power_w: number;
  exposure_bounds_ms: [number, number];
  power_penalty_lambda: number;
  pwm_bits?: number | null;
}

export interface RowConstraintViolation {
  rig_id: string;
  pose_id: string;
  pose_index: number;
  camera_id: string;
  sample_index: number;
  constraint_kind: string;
  slack_value: number;
}

export interface ControlValidationSummary {
  feasible: boolean;
  worst_glare_e: number;
  worst_glare_ratio: number;
  min_contrast: number;
  min_diffuse_well_fraction: number;
  max_well_fraction: number;
  total_optical_power_w: number;
  total_electrical_power_w: number;
  total_capture_time_ms: number;
  total_energy_j: number;
  violations: RowConstraintViolation[];
}

export interface ShotCommand {
  shot_index: number;
  exposure_ms: number;
  continuous_drives: number[];
  quantized_drives: number[];
  pwm_counts: number[];
  optical_power_w: number;
  electrical_power_w: number;
}

export interface PoseControlEntry {
  pose_id: string;
  pose_index: number;
  shots: ShotCommand[];
}

export interface ControlSolution {
  policy: ControlPolicy;
  feasible: boolean;
  quantized_feasible: boolean;
  channel_ids: string[];
  per_pose_commands: PoseControlEntry[];
  train_validation: ControlValidationSummary;
  heldout_validation: ControlValidationSummary;
  solve_time_ms: number;
}

export type CandidateFamilyKind =
  | "annular_bowl"
  | "annular_cone"
  | "faceted_annulus"
  | "bowl_with_side_wall"
  | "direct_diffuse_panels"
  | "direct_ring_reference"
  | "flat_sector_table";

export interface StationOptimizationRequest {
  envelope: StationEnvelopeConstraints;
  rig_inputs: RigStationInput[];
  candidate_families: CandidateFamilyKind[];
  materials: ReflectorMaterial[];
  policy: ControlPolicy;
  constraints: ControlConstraints;
  wavelength_nm: number;
  secondary_wavelength_nm?: number | null;
  n_sectors: number;
  /** Rings of the `flat_sector_table` family (server default when absent). */
  flat_table_n_rings?: number;
  max_evaluations_per_family: number;
  seed: number;
  radiosity: RadiosityConfig;
  verify_finalists: number;
  include_secondary_rigs_in_control: boolean;
  require_zero_direct_pupil_sight: boolean;
}

export interface StationParetoPoint {
  candidate_id: string;
  family: CandidateFamilyKind;
  material_id: string;
  feasible: boolean;
  worst_glare_ratio: number;
  min_contrast: number;
  electrical_power_w: number;
  optical_power_w: number;
  optical_throughput: number;
  min_mech_clearance_mm: number;
  capture_time_ms: number;
  design: AnnularStationDesign;
}

export interface VerifiedStationFinalist {
  rank: number;
  family: CandidateFamilyKind;
  design: AnnularStationDesign;
  feasibility: {
    feasible: boolean;
    min_mech_clearance_m: number;
    min_fov_clearance_deg: number;
  };
  visibility: {
    direct_led_to_pupil_total_hits: number;
    direct_led_to_target_leaking_channels: string[];
    worst_camera_fov_occluded_fraction: number;
    max_out_of_fov_stray_w_m2: number;
  };
  control_solution: ControlSolution;
  convergence: {
    diffuse_rel_delta_2_to_3: number;
    glare_rel_delta_2_to_3: number;
    converged_within_tolerance: boolean;
  };
  secondary_rig_evals: {
    rig_id: string;
    feasible: boolean;
    worst_glare_ratio: number;
    min_contrast: number;
    required_exposure_ms: number;
    detail: string;
  }[];
  optical_throughput: number;
  electrical_power_w: number;
  optical_power_w: number;
  capture_time_ms: number;
  score: number;
}

export interface StationOptimizationResult {
  policy: ControlPolicy;
  evaluations_run: number;
  feasible_candidates_found: number;
  elapsed_ms: number;
  cancelled: boolean;
  pareto_front: StationParetoPoint[];
  finalists: VerifiedStationFinalist[];
  infeasibility_summary?: string | null;
}

export interface StationOptStatusResponse {
  job_id: string;
  status: string;
  result?: StationOptimizationResult | null;
  error?: string | null;
}

export interface StationVerifyResponse {
  detector_report: {
    rig_id: string;
    overall_completeness: number;
    worst_camera_pose_completeness: number;
    overall_rms_error_px: number;
    overall_p95_error_px: number;
    worst_rms_error_px: number;
    worst_glare_p95: number;
    worst_contrast: number;
    worst_case_label: string;
  };
  calibration_report?: {
    train_reproj_rms_px: number;
    heldout_reproj_rms_px: number;
    heldout_reproj_p95_px: number;
    max_focal_err_px: number;
    max_rel_rot_err_deg: number;
    max_rel_trans_err_mm: number;
    converged: boolean;
  } | null;
}

// ============================================================================
// Station volume study, interactive pose evaluation & flat-table search
// ============================================================================

/**
 * An `f64` that may be non-finite on the server (e.g. a glare ratio over a zero diffuse
 * signal, or a worst-case fold over no rows); JSON carries non-finite numbers as `null`.
 */
export type JsonF64 = number | null;

export type SensorTemplate = "imx287" | "imx265";

/** Working volume of the calibration target (station frame, m). */
export type WorkVolumeShape =
  | { kind: "box"; min_m: [number, number, number]; max_m: [number, number, number] }
  | { kind: "cylinder"; radius_m: number; z_min_m: number; z_max_m: number }
  | {
      kind: "frustum";
      radius_bottom_m: number;
      radius_top_m: number;
      z_min_m: number;
      z_max_m: number;
    };

/** Grid and statistics of `/api/station/volume-field` (every field has a server default). */
export interface VolumeFieldSpec {
  voxel_dims?: [number, number, number];
  axial_dims?: [number, number];
  xy_slice_dims?: [number, number];
  num_xy_slices?: number;
  max_target_tilt_deg?: number;
  include_secondary_rigs_in_bounds?: boolean;
  /** Restrict the field to this volume (the envelope's work box otherwise). */
  shape?: WorkVolumeShape;
}

/**
 * Sensor form of `/api/station/volume-field`: the all-ON field of `design` for a study sensor
 * over a working volume, as the study's volume figures compute it.
 */
export interface SensorVolumeFieldRequest {
  design: AnnularStationDesign;
  sensor: StudySensorSelection;
  /** Working volume (the study default when absent). */
  shape?: WorkVolumeShape;
  /** Wavelength, material and size of the target (the first nominal target when absent). */
  target?: StudyTargetVariant;
  /** Coarse when absent. */
  quadrature?: QuadratureSpec;
  /** Enabled (as in the study) when absent. */
  radiosity?: RadiosityConfig;
  spec?: VolumeFieldSpec;
}

/** Optional parts of an envelope-form `/api/station/volume-field` request. */
export interface StationVolumeFieldOptions {
  spec?: VolumeFieldSpec;
  /** Target material of the glare ratio (the `tricam_compact_rig` preset's when absent). */
  target_material?: TargetMaterial;
}

export interface PoseSamplerSpec {
  z_levels_m: number[];
  tilt_levels_deg: number[];
  tilt_azimuths_deg: number[];
  lateral_offset_fractions: number[];
  lateral_offset_directions_deg: number[];
  target_yaw_levels_deg: number[];
  min_clearance_above_station_m: number;
  heldout_fraction: number;
}

export interface PoseStratum {
  z_level_m: number;
  tilt_deg: number;
  tilt_azimuth_deg: number;
  lateral_offset_fraction: number;
  lateral_offset_direction_deg: number;
  yaw_deg: number;
}

export type PoseSplit = "train" | "heldout";

export interface StudyPose {
  id: string;
  stratum: PoseStratum;
  station_se3_target: Pose3;
  z_shift_m: number;
  lateral_slack_m: number;
  lateral_offset_m: number;
  split: PoseSplit;
}

export type PoseRejectReason =
  | { kind: "too_tall_for_volume"; span_m: number; volume_height_m: number }
  | { kind: "does_not_fit_laterally" };

export interface PoseReject {
  id: string;
  stratum: PoseStratum;
  reason: PoseRejectReason;
}

export interface PoseSampleSet {
  poses: StudyPose[];
  rejects: PoseReject[];
}

export type MechanicalStatus = "clear" | "reduced_volume";

export interface GateIntrusion {
  pose_id: string;
  radius_m: number;
  target_z_m: number;
  structure_z_m: number;
  structure_source: string;
  penetration_m: number;
}

export interface MechanicalGateReport {
  status: MechanicalStatus;
  clearance_m: number;
  n_poses: number;
  colliding_pose_ids: string[];
  worst?: GateIntrusion;
}

/** Parametric camera ring of the study (`pupil_ring_radii_m` × `pupils_per_ring`). */
export interface GenericSensorSpec {
  id: string;
  max_radius_m: number;
  pupil_ring_radii_m: number[];
  pupils_per_ring: number;
  convergence_point_z_m: number;
  half_fov_deg: number;
  sensor: SensorTemplate;
  f_number: number;
  exposure_ms: number;
  filter_peak_transmission: Tagged<SpectralCurve>;
}

/** Camera rig already in the station frame. */
export interface StudyRig {
  id: string;
  name: string;
  rig: CameraRig;
}

export type ContrastRequirement =
  | { kind: "absolute"; min_c_eff: number }
  | { kind: "fraction_of_native"; fraction: number };

export interface StudyTargetVariant {
  id: string;
  material: TargetMaterial;
  wavelength_nm: number;
  width_m: number;
  height_m: number;
  /** Evaluation grid `[nx, ny]`, each in [2, 21]. */
  sample_grid: [number, number];
  /** Front-face outline swept by the mechanical gate (the active area when absent). */
  housing_m?: [number, number];
  contrast: ContrastRequirement;
  pattern?: TargetPattern;
}

export interface SectorMaskParams {
  margin_deg: number;
  min_on_fraction: number;
  outline_samples: number;
}

/**
 * Illumination policy of the study. `geometric_mask` flattens `SectorMaskParams` into the
 * tagged object.
 */
export type StudyPolicy =
  | { kind: "all_on" }
  | ({ kind: "geometric_mask" } & SectorMaskParams)
  | { kind: "oracle_mask"; max_gdr: number; min_on_fraction: number }
  | { kind: "balanced_mask"; margins_deg: number[]; refine: boolean; min_on_fraction: number }
  | { kind: "per_camera_mask"; margins_deg: number[]; min_on_fraction: number };

export interface StudyPowerModel {
  well_fill_fraction: number;
  reference_exposure_ms: number;
  exposure_bounds_ms: [number, number];
  led_wall_plug_efficiency: Tagged<SpectralCurve>;
  cavity_diffuser_efficiency: Tagged<number>;
  rated_channel_electrical_w: Tagged<number>;
  /**
   * Rated electrical load per emitting area (W/m²) of a surface-emitting cell; `null`: uncapped.
   * LED channels without a cell area are not capped by it.
   */
  rated_cell_load_w_m2?: Tagged<number> | null;
  /** Rated electrical power (W) of all ON channels together; absent: uncapped. */
  rated_total_electrical_w?: Tagged<number>;
}

export type ExposureMode = "per_camera" | "shared";
export type Severity = "ok" | "degraded" | "severe";

/** Per-camera proxy limits (an unlimited bound is the largest finite `f64`). */
export interface ProxyLimits {
  min_cnr: number;
  max_glare_gradient: number;
  max_gdr: number;
  min_michelson: number;
  min_camera_uniformity: number;
}

export interface SeverityThresholds {
  exposure: ExposureMode;
  severe: ProxyLimits;
  degraded: ProxyLimits;
}

export interface StudyThresholds {
  max_gdr: number;
  min_uniformity: number;
  severity: SeverityThresholds;
}

export interface CameraKpi {
  camera_id: string;
  n_visible: number;
  visible_fraction: number;
  uniformity: number;
  max_gdr: JsonF64;
  min_c_eff: number;
  min_michelson: number;
  min_cnr: number;
  min_cnr_shared_exposure: number;
  darkest_white_e: number;
  glare_gradient: number;
  exposure_ms: number;
  shared_exposure_ms: number;
  severity: Severity;
  severe_margin: number;
  degraded_margin: number;
  /** Proxy limiting the camera (one of `proxy_names`); absent when no camera sees the target. */
  limiting?: string;
}

export interface PoseSeverity {
  n_cameras: number;
  n_severe: number;
  n_degraded: number;
  severe_margin: number;
  degraded_margin: number;
  limiting: string;
}

export interface PoseKpi {
  pose_id: string;
  n_rows: number;
  n_on: number;
  on_channel_fraction: number;
  on_area_fraction?: number;
  uniformity: number;
  irradiance_cv: number;
  camera_diffuse_uniformity: number;
  max_gdr: JsonF64;
  min_c_eff: JsonF64;
  mean_irradiance_unit_w_m2: number;
  mean_irradiance_per_radiance_sr?: number;
  global_level: number;
  max_cell_radiance_w_m2_sr?: number;
  max_channel_electrical_w: number;
  total_electrical_w: number;
  exposure_at_rated_ms: number;
  reaches_well_at_rated: boolean;
  /** Drive level bringing every camera's brightest white sample to the well fill within the longest exposure. */
  required_level?: number;
  /** Drive level used: `required_level`, or the rated-load cap when that is lower. */
  operating_level?: number;
  /** The rated loads cap the drive below `required_level` (absent when false). */
  exposure_limited?: boolean;
  /** Worst camera's achieved / target well fill (`1` unless exposure-limited). */
  min_fill_ratio?: number;
  /** Largest cell and total electrical power (W) of the ON channels at `operating_level`. */
  operating_max_channel_electrical_w?: number;
  operating_total_electrical_w?: number;
  gdr_ok: boolean;
  contrast_ok: boolean;
  uniformity_ok: boolean;
  feasible: boolean;
  margin: number;
  /** Channel ON flags in channel order. */
  mask: boolean[];
  cameras?: CameraKpi[];
  worst_camera_uniformity: number;
  min_cnr: number;
  max_glare_gradient: number;
  min_michelson: number;
  severity: PoseSeverity;
  /** Per-camera masks of a per-camera policy, in camera order. */
  camera_masks?: boolean[][];
  requires_per_camera_shots?: boolean;
}

export interface StudyCandidate {
  id: string;
  group: string;
  design: AnnularStationDesign;
  policies: StudyPolicy[];
}

export type CandidateSet = "nominal" | "sweep" | "all" | "extended";

export interface StationStudySpec {
  volume: WorkVolumeShape;
  sampler: PoseSamplerSpec;
  seed: number;
  /**
   * Parametric sensor of the study. In a request, absent takes the default sensor and `null`
   * removes it (an imported rig only); responses omit it when there is none.
   */
  generic_sensor?: GenericSensorSpec | null;
  rigs: StudyRig[];
  targets: StudyTargetVariant[];
  candidates: StudyCandidate[];
  thresholds: StudyThresholds;
  power: StudyPowerModel;
  quadrature: QuadratureSpec;
  radiosity: RadiosityConfig;
}

export interface KpiSummary {
  worst: JsonF64;
  p5: JsonF64;
  median: JsonF64;
}

export interface ZBreakdown {
  z_level_m: number;
  n_poses: number;
  feasible_share: number;
  worst_uniformity: JsonF64;
  worst_gdr: JsonF64;
  worst_c_eff: JsonF64;
  severe_share: number;
  degraded_share: number;
  median_uniformity: number;
  median_camera_uniformity: number;
  worst_camera_uniformity: JsonF64;
  min_cnr: JsonF64;
  max_glare_gradient: JsonF64;
}

/** Severity shares of one `(z, tilt)` stratum. */
export interface StratumSeverity {
  z_level_m: number;
  tilt_deg: number;
  n_pairs: number;
  severe_share: number;
  degraded_share: number;
}

export interface SeveritySummary {
  n_pairs: number;
  severe_share: number;
  degraded_share: number;
  worst_severe_margin: JsonF64;
  worst_pose_id: string;
  worst_limiting: string;
  median_degraded_margin: JsonF64;
  by_stratum: StratumSeverity[];
}

export interface WorstPose {
  pose_id: string;
  stratum: PoseStratum;
  margin: number;
  uniformity: number;
  max_gdr: JsonF64;
  min_c_eff: JsonF64;
}

export interface StudyAggregate {
  mechanical_status: MechanicalStatus;
  n_poses_total: number;
  n_poses_reachable: number;
  feasible_share_reachable: number;
  feasible_share_all: number;
  uniformity: KpiSummary;
  irradiance_cv: KpiSummary;
  camera_diffuse_uniformity: KpiSummary;
  max_gdr: KpiSummary;
  min_c_eff: KpiSummary;
  on_channel_fraction: KpiSummary;
  total_electrical_w: KpiSummary;
  exposure_at_rated_ms: KpiSummary;
  share_reaching_well_at_rated: number;
  mean_level_dynamic_range: JsonF64;
  per_z: ZBreakdown[];
  worst_pose?: WorstPose;
  severity: SeveritySummary;
  worst_camera_uniformity: KpiSummary;
  min_cnr: KpiSummary;
  max_glare_gradient: KpiSummary;
  min_michelson: KpiSummary;
}

export interface CandidateRanking {
  rank: number;
  candidate_id: string;
  group: string;
  policy: string;
  severe_share: number;
  limiting_target_id: string;
  limiting_rig_id: string;
  worst_severe_margin: JsonF64;
  degraded_share: number;
  quality: JsonF64;
  min_feasible_share: number;
  worst_uniformity: JsonF64;
  outer_radius_m: number;
  n_channels: number;
  max_median_electrical_w: JsonF64;
  mechanical_status: MechanicalStatus;
  requires_per_camera_shots?: boolean;
  extras?: string[];
}

// ---- Background jobs -------------------------------------------------------

export type JobState = "running" | "cancelling" | "completed" | "cancelled" | "failed";

export interface JobProgress {
  completed: number;
  /** 0 until the job reports its size. */
  total: number;
  label: string;
}

/** Response of every job start / cancel endpoint and base of the status responses. */
export interface JobStatus {
  job_id: string;
  state: JobState;
  progress: JobProgress;
  error?: string;
}

// ---- GET /api/station/study/defaults ----------------------------------------

export interface PolicyPreset {
  /** Canonical label: the key of the policy in study results (`PolicyAggregate.label`). */
  label: string;
  policy: StudyPolicy;
  requires_per_camera_shots: boolean;
  /**
   * One table shot implements it from pose and geometry (all-ON, geometric, balanced);
   * oracle-refined and per-camera policies are upper bounds.
   */
  implementable_single_shot: boolean;
}

/**
 * A predefined candidate with the canonical labels of its policies (in policy order). The server
 * always sends `policy_labels`; it is optional so plain `StudyCandidate`s remain assignable.
 */
export type DefaultCandidate = StudyCandidate & { policy_labels?: string[] };

export interface CandidateSetMembers {
  set: CandidateSet;
  candidate_ids: string[];
}

/** Target points whose specular footprints are returned. */
export type FootprintSelection = "center" | "outline_grid" | "all";

export interface MaskDisplay {
  /** Footprint margin (deg); the policy's (or 15°) when absent. */
  margin_deg?: number;
  /** Target grid `[nx, ny]` whose specular footprints are drawn, each in [1, 21]. */
  footprint_grid: [number, number];
  /** Outline points per footprint, at most 256. */
  outline_samples: number;
  /** `outline_grid` (the `footprint_grid` points) when absent. */
  footprints?: FootprintSelection;
}

export interface PoseEvalDefaults {
  quadrature: QuadratureSpec;
  radiosity: RadiosityConfig;
  clearance_m: number;
  mask_display: MaskDisplay;
  sample_grid_range: [number, number];
}

export interface FlatTableSearchSpec {
  n_sectors: number[];
  n_rings: number[];
  outer_radii_m: number[];
  inner_radius_m: number;
  margins_deg: number[];
  top_k: number;
  max_evals: number;
  outer_radius_bounds_m: [number, number];
  search_sample_grid: number;
  finalist_sample_grid: number;
  n_finalists: number;
}

export interface StudyDefaultsResponse {
  spec: StationStudySpec;
  /** `spec.candidates` in order, then every candidate set, deduplicated by id. */
  candidates: DefaultCandidate[];
  /** Ids of `spec.candidates` in core order (the recommended design first when listed). */
  default_candidate_ids: string[];
  candidate_sets: CandidateSetMembers[];
  policies: PolicyPreset[];
  /** Nominal targets followed by the sensitivity targets. */
  targets: StudyTargetVariant[];
  nominal_target_ids: string[];
  severity_thresholds: SeverityThresholds;
  proxy_names: string[];
  mask_margins_deg: number[];
  flat_table_search: FlatTableSearchSpec;
  pose_eval: PoseEvalDefaults;
}

// ---- POST /api/station/pose-eval --------------------------------------------

/** Sensor of a pose evaluation; generic-sensor fields default on the server. */
export type StudySensorSelection =
  | ({ kind: "generic" } & Partial<GenericSensorSpec>)
  | ({ kind: "study_rig" } & StudyRig)
  | ({ kind: "rig_input" } & RigStationInput);

export type StudyPoseSpec =
  | ({ kind: "stratum" } & PoseStratum)
  /** A pose exactly as the study sampled it (e.g. `StudyPoseRow.pose_spec`). */
  | ({ kind: "sampled" } & StudyPose)
  | { kind: "explicit"; station_se3_target: Pose3 };

export interface PoseEvalRequest {
  design: AnnularStationDesign;
  /** `all_on` when absent. */
  policy?: StudyPolicy;
  /** Geometric masks seeding an `oracle_mask` policy (flat tables only). */
  oracle_seeds?: SectorMaskParams[];
  target: StudyTargetVariant;
  /** Overrides `target.sample_grid`. */
  sample_grid?: [number, number];
  sensor: StudySensorSelection;
  volume?: WorkVolumeShape;
  pose: StudyPoseSpec;
  thresholds?: StudyThresholds;
  power?: StudyPowerModel;
  quadrature?: QuadratureSpec;
  radiosity?: RadiosityConfig;
  /** Mechanical-gate clearance (m) in [0, 0.5]. */
  clearance_m?: number;
  mask_display?: Partial<MaskDisplay>;
  /** Include the station drawing (default `true`; skip it while scrubbing poses). */
  include_drawing?: boolean;
}

export interface ResolvedStudyPose {
  /** Stratum id, or `"explicit"`. */
  id: string;
  station_se3_target: Pose3;
  tilt_deg: number;
  tilt_azimuth_deg: number;
  yaw_deg: number;
  inside_volume: boolean;
  /** The sampled pose of a stratum request. */
  sampled?: StudyPose;
}

export interface AnnularSectorExtent {
  r_inner_m: number;
  r_outer_m: number;
  phi_start_rad: number;
  phi_end_rad: number;
  z_m: number;
}

export type ChannelShape =
  | { kind: "table_cell"; extent: AnnularSectorExtent }
  | {
      kind: "rim_cell";
      phi_start_rad: number;
      phi_end_rad: number;
      base_radius_m: number;
      top_radius_m: number;
      z_bottom_m: number;
      z_top_m: number;
    }
  | {
      kind: "led";
      position_m: [number, number, number];
      aim: [number, number, number];
      emitter_radius_mm: number;
    };

/** One channel of the drawing (`ChannelShape` flattened into it). */
export type ChannelGeometry = {
  channel_id: string;
  sector_idx: number;
  ring_idx: number;
} & ChannelShape;

export interface PatchQuad {
  patch_id: string;
  sector_idx: number;
  ring_idx: number;
  vertices_m: [
    [number, number, number],
    [number, number, number],
    [number, number, number],
    [number, number, number],
  ];
  normal: [number, number, number];
}

/** One sensor camera as evaluated (station frame), the camera the glare masks use. */
export interface CameraGeometry {
  camera_id: string;
  /** Entrance-pupil centre (m). */
  position_m: [number, number, number];
  /** Unit optical axis (camera `+Z`). */
  optical_axis: [number, number, number];
  /** `T_station_from_camera`, OpenCV camera frame. */
  station_se3_camera: Pose3;
  /** `[min, max]` of `x/z` and `y/z` bounding the image; absent when not derivable. */
  tan_x_bounds?: [number, number];
  tan_y_bounds?: [number, number];
  /** Largest frustum half-angle (deg) along the image axes. */
  half_fov_deg?: number;
}

export interface StationDrawing {
  family: string;
  /** Channels in channel order. */
  channels: ChannelGeometry[];
  /** Emitting patches with their channel (`sector_idx`, `ring_idx`); empty for tables. */
  patches: PatchQuad[];
  /** Sensor cameras in rig order. */
  cameras: CameraGeometry[];
}

export interface SpecularFootprint {
  camera_id: string;
  sample_index: number;
  target_point_station_m: [number, number, number];
  mirror_dir_station: [number, number, number];
  /** Mirror-ray hit on the table plane (absent when the ray misses it). */
  table_hit_m?: [number, number];
  outline_m: [number, number][];
}

export interface CameraMask {
  camera_id: string;
  on: boolean[];
}

export interface GeometricMaskView {
  margin_deg: number;
  on: boolean[];
  /** Cells inside a specular margin that the `min_on_fraction` fallback switched back ON. */
  reenabled_by_fallback: boolean[];
  on_fraction: number;
  fallback_applied: boolean;
  n_visible_samples: number;
  /** Per-channel angular clearance (deg) to the nearest specular ray. */
  min_angular_clearance_deg: JsonF64[];
  /** Grid of the footprint points (the evaluation grid for `footprints: "all"`). */
  footprint_grid: [number, number];
  footprints: SpecularFootprint[];
}

export interface PoseMaskView {
  on: boolean[];
  on_fraction: number;
  /** Per-camera masks of a per-camera policy. */
  camera_masks: CameraMask[];
  /** Geometric mask of the pose (flat tables only). */
  geometric?: GeometricMaskView;
}

/** Per-sample signals of one camera; `null` where the camera does not see the sample. */
export interface CameraSignalMap {
  camera_id: string;
  exposure_ms: number;
  white_diffuse_e: (number | null)[];
  black_diffuse_e: (number | null)[];
  specular_e: (number | null)[];
  /** Glare-to-diffuse ratio; the largest finite `f64` over a zero diffuse signal. */
  gdr: (number | null)[];
  c_eff: (number | null)[];
}

/** Target maps, row-major over `nx × ny` samples. */
export interface PoseEvalMaps {
  nx: number;
  ny: number;
  sample_target_xy_m: [number, number][];
  /** Camera-independent irradiance (W/m²) at the policy's drive. */
  irradiance_w_m2: number[];
  cameras: CameraSignalMap[];
}

/**
 * Response of `POST /api/station/pose-eval`. Cache outcome and stage timings are reported in the
 * `x-calib-light-cache` and `server-timing` headers; the body is identical either way.
 */
export interface PoseEvalResponse {
  design_id: string;
  target_id: string;
  sensor_id: string;
  pose: ResolvedStudyPose;
  gate: MechanicalGateReport;
  channel_ids: string[];
  /** `StudyPolicy` label. */
  policy: string;
  kpi: PoseKpi;
  mask: PoseMaskView;
  maps: PoseEvalMaps;
  drawing?: StationDrawing;
}

// ---- Volume study jobs ------------------------------------------------------

export interface StudyStartRequest {
  /** Missing fields take the defaults of `StudyDefaultsResponse.spec`. */
  spec?: Partial<StationStudySpec>;
  /** Replace `spec.candidates` by a predefined set. */
  candidate_set?: CandidateSet;
  /** Rigs appended to `spec.rigs` (moved to the station frame). */
  rig_inputs?: RigStationInput[];
  /** Detector verification is CLI-only; `true` is rejected. */
  verify_detectors?: false;
}

export interface StudyTargetSummary {
  target_id: string;
  wavelength_nm: number;
  n_poses: number;
  n_rejected: number;
}

export interface StudyCandidateSummary {
  id: string;
  group: string;
  design_id: string;
  family: string;
  outer_radius_m: number;
  policies: string[];
}

export interface PolicyAggregate {
  label: string;
  policy: StudyPolicy;
  aggregate: StudyAggregate;
}

export interface StudyJobAggregates {
  candidate_id: string;
  target_id: string;
  rig_id: string;
  gate: MechanicalGateReport;
  n_rows: number;
  policies: PolicyAggregate[];
}

export interface StudySummary {
  sensor_ids: string[];
  targets: StudyTargetSummary[];
  candidates: StudyCandidateSummary[];
  ranking: CandidateRanking[];
  jobs: StudyJobAggregates[];
  cancelled: boolean;
}

export interface StudyStatusResponse extends JobStatus {
  /** Present once finished (a cancelled study carries its completed jobs). */
  result?: StudySummary;
}

export interface StudyPosesQuery {
  candidate: string;
  /** Policy label. */
  policy: string;
  target: string;
  rig: string;
}

export interface StudyPoseRow {
  pose: StudyPose;
  /** `PoseEvalRequest.pose` that evaluates exactly this pose. */
  pose_spec: StudyPoseSpec;
  kpi: PoseKpi;
}

export interface StudyPoseRowsResponse {
  candidate_id: string;
  /** Policy label. */
  policy: string;
  /** `PoseEvalRequest.policy` of the rows. */
  policy_spec: StudyPolicy;
  /** `PoseEvalRequest.oracle_seeds` (the candidate's geometric policies, as the study seeds). */
  oracle_seeds: SectorMaskParams[];
  target_id: string;
  rig_id: string;
  rows: StudyPoseRow[];
  /** Poses rejected by the mechanical gate (not evaluated). */
  unreachable: StudyPose[];
}

// ---- Flat-table search jobs -------------------------------------------------

export interface FlatTableSearchStartRequest {
  /** Targets, sensors, volume and thresholds (candidates are ignored). */
  spec?: Partial<StationStudySpec>;
  search?: Partial<FlatTableSearchSpec>;
  rig_inputs?: RigStationInput[];
}

export interface FlatTableParams {
  n_sectors: number;
  n_rings: number;
  outer_radius_m: number;
  inner_radius_m: number;
  ring_split_fractions: number[];
  ring_trim: number[];
  rotate_rz_deg: number;
}

export interface LevelPowerAtZ {
  z_level_m: number;
  n_poses: number;
  level_min: JsonF64;
  level_max: JsonF64;
  level_median: JsonF64;
  median_total_electrical_w: JsonF64;
  max_total_electrical_w: JsonF64;
  max_channel_electrical_w: JsonF64;
  /**
   * At the operating level (rated-load caps applied): median drive level, median and largest
   * hottest-cell power (W), median and largest total power (W), share of exposure-limited poses.
   */
  operating_level_median?: JsonF64;
  median_operating_cell_w?: JsonF64;
  max_operating_cell_w?: JsonF64;
  median_operating_total_w?: JsonF64;
  max_operating_total_w?: JsonF64;
  exposure_limited_share?: JsonF64;
}

export interface FlatTableJobSummary {
  policy: string;
  target_id: string;
  rig_id: string;
  wavelength_nm: number;
  severity: SeveritySummary;
  per_z: LevelPowerAtZ[];
}

export interface FlatTableEval {
  index: number;
  stage: string;
  params: FlatTableParams;
  sample_grid: number;
  best: CandidateRanking;
  rows: CandidateRanking[];
  jobs: FlatTableJobSummary[];
}

export interface FlatTableSearchResult {
  log: FlatTableEval[];
  /** Indices into `log`. */
  pareto: number[];
  finalists: FlatTableEval[];
  cancelled: boolean;
}

export interface FlatTableSearchStatusResponse extends JobStatus {
  result?: FlatTableSearchResult;
}

// ---- The cell objective: /api/cell/* (calib_light_core::cell) ----------------

export type EnclosureFace = { kind: "open" } | { kind: "matte"; reflectance: number };

export interface EnclosureFaces {
  x_min?: EnclosureFace;
  x_max?: EnclosureFace;
  y_min?: EnclosureFace;
  y_max?: EnclosureFace;
  floor?: EnclosureFace;
  ceiling?: EnclosureFace;
}

export interface CellEnclosure {
  station_se3_enclosure: Pose3;
  size_m: [number, number, number];
  reflectance: number;
  faces?: EnclosureFaces;
}

export interface CellDisc {
  id?: string;
  centre_m: [number, number, number];
  radius_m: number;
  reflectance: number;
}

export interface CellAbsorber {
  id?: string;
  area_m2: number;
  reflectance: number;
}

export type CellLightShape =
  | {
      kind: "annulus";
      inner_radius_m: number;
      outer_radius_m: number;
      edge_taper?: { inner_width_m: number; outer_width_m: number };
    }
  | { kind: "area"; size_m: [number, number] }
  | {
      kind: "led_ring";
      radius_m: number;
      count: number;
      aim_elevation_deg: number;
      fwhm_deg: number;
      phase_deg?: number;
      emitter_radius_m?: number;
    };

export interface CellLight {
  id?: string;
  station_se3_light: Pose3;
  /** Radiant power leaving the light (W). */
  power_w: number;
  optical_efficiency?: number;
  shape: CellLightShape;
}

/** A station's light as the cell objective sees it (version 1). */
export interface CellDocument {
  version?: number;
  id?: string;
  enclosure?: CellEnclosure;
  discs?: CellDisc[];
  absorbers?: CellAbsorber[];
  lights: CellLight[];
  wall_plug_efficiency?: number;
  wavelength_nm?: number;
}

/** An etendue station by its local files (read in place by the local server). */
export interface CellStationFiles {
  scene: string;
  scenario: string;
  photometric: string;
  robot_meshes?: string | null;
}

export interface CellViewPrediction {
  camera: string;
  visible: number;
  whole: number;
  expected_found: number;
  white_dn: number;
  black_dn: number;
  veil_dn: number;
  veil_max_dn: number;
  ink_white_dn: number;
  ink_black_dn: number;
  michelson: number;
  saturated: number;
  nonuniformity: number;
  blur_sigma_px: number;
  crb_rms_px: number;
  /** Light structure (a diagnostic, not in the search objective). */
  bias_rms_px: number;
  bias_after_affine_px: number;
  /** An emitter is mirrored over the pattern (a diagnostic; judged by veil, saturation and step). */
  glare: boolean;
  glare_share: number;
  /** Steepest veil step within a marker's footprint at an emitter image (DN, over a quarter radius). */
  veil_step_dn: number;
  /** That step's share of the marker's white–black difference. */
  veil_step_share: number;
  /** The veil's largest spread over one marker's footprint there (DN, a diagnostic). */
  veil_spread_dn: number;
  /** `veil_step_share` above the limit: a glint, a hard edge, a small bright source. */
  veil_step: boolean;
  /** The exposure the view was predicted at (ms). */
  exposure_ms: number;
  /** Every marker in view (with `per_marker`). */
  markers?: CellMarkerPrediction[];
}

/** One marker's figures (DN unblurred; the veil above black). */
export interface CellMarkerPrediction {
  index: number;
  pixel: [number, number];
  whole: boolean;
  white_dn: number;
  black_dn: number;
  veil_dn: number;
  saturated: boolean;
  /** Its centre's Cramér–Rao bound (px per axis; null when unmeasurable). */
  crb_px: number | null;
  /** The chance it is found (relative blur, clipping, veil step, obliquity). */
  p_detect: number;
  sigma_px: number;
  scale_px_per_m: number;
  /** Least over largest singular value of the projection (foreshortening). */
  aspect: number;
  obliquity_deg: number;
  veil_step_dn: number;
  veil_step_share: number;
  veil_spread_dn: number;
  /** Distance to the nearest emitter mirror image (m; null when none within 50 mm). */
  mirror_distance_m: number | null;
}

export interface CellScoredView {
  pose: number;
  prediction: CellViewPrediction;
  /** The lights on for this view when they are switched (absent: all). */
  lights?: string[];
}

/** How a view's exposure is set. */
export type CellExposure =
  | { type: "as_given" }
  | { type: "scaled"; scale: number }
  /** Per view: the median paper level at `white_dn` above black, no marker clipping, at most `max_ms`. */
  | { type: "auto"; white_dn: number; max_ms: number };

/** Lights switched off where a camera would see them mirrored over the pattern. */
export type CellSwitching = "static" | "per_pose" | "per_camera";

export interface CellScore {
  views: number;
  whole: number;
  expected_yield: number;
  views_lost: number;
  crb_rms_px: number;
  noise_px: number;
  /** Light structure (a diagnostic, not in the search objective). */
  bias_px: number;
  light_error_px: number;
  worst_view: [number, string] | null;
  worst_light_error_px: number;
  white_dn: number;
  black_dn: number;
  michelson: number;
  michelson_p10: number;
  veil_dn: number;
  saturated: number;
  glare_views: number;
  veil_step_views: number;
  veil_step_max_dn: number;
  veil_step_max_share: number;
  veil_spread_max_dn: number;
  blur_sigma_px: number;
  electrical_power_w: number;
  radiant_power_w: number;
}

// ---- POST /api/cell/score ----------------------------------------------------

export interface CellScoreRequest {
  /** The lights to score; without it, the station's own (its photometric document's). */
  cell?: CellDocument;
  station: CellStationFiles;
  divisions?: number;
  kappa?: number;
  structure?: boolean;
  exposure?: CellExposure;
  switching?: CellSwitching;
  switch_margin_m?: number;
  /** The cover's entry loss at each light's own incidence. */
  entry_fresnel?: boolean;
  /** Noise of the markers expected to be found (bounds weighted by the decoding chance). */
  noise_of_found?: boolean;
  per_marker?: boolean;
}

export interface CellScoreResponse {
  score: CellScore;
  views: CellScoredView[];
  solve_ms: number;
  predict_ms: number;
  outside_validated: string[];
  /** What the station's import approximated or left out. */
  notes: string[];
}

// ---- /api/cell/optimize/* ----------------------------------------------------

export type CellLightKind = "annulus" | "panel" | "led_ring";

export interface CellSearchSpace {
  max_lights?: number;
  kinds?: CellLightKind[];
  power_w?: [number, number];
  reflectance?: [number, number];
  open_faces?: boolean;
  disc_radius_m?: [number, number];
}

export interface CellSearchObjective {
  w_yield?: number;
  w_noise?: number;
  kappa?: number;
  saturation_max?: number;
  headroom?: number;
  glare_margin_m?: number;
  /** The largest veil step within a marker's footprint, as a share of its white–black difference. */
  veil_step_max_share?: number;
  veil_max_dn?: number;
  power_cap_w?: number;
}

export interface CellSearchOptions {
  space?: CellSearchSpace;
  objective?: CellSearchObjective;
  samples?: number;
  polishes?: number;
  polish_evals?: number;
  seed?: number;
  coarse_divisions?: number;
  fine_divisions?: number;
  finalists?: number;
  perturbations?: number;
  /** Points of the unit cube evaluated with the samples (earlier finalists' `u`). */
  starts?: number[][];
}

export interface CellOptimizeRequest {
  rigs: { name: string; station: CellStationFiles }[];
  /** Replaces each rig's base cell (enclosure, kit, robot) when given. */
  cell?: CellDocument | null;
  options?: CellSearchOptions | null;
}

export interface CellPenalties {
  veil_step: number;
  saturation: number;
  veil: number;
  power: number;
  keep_out: number;
}

export interface CellJudged {
  loss: number;
  penalties: CellPenalties;
  rigs: [string, CellScore][];
  electrical_power_w: number;
  radiant_power_w: number;
}

export interface CellRobustness {
  coarse_loss: number;
  fine_loss: number;
  objective_range: [number, number];
  penalty_max: CellPenalties;
  yield_range: [string, [number, number]][];
  noise_range_px: [string, [number, number]][];
}

export interface CellFinalist {
  u: number[];
  cell: CellDocument;
  judged: CellJudged;
  robustness: CellRobustness;
  outside_validated: string[];
  violations: string[];
  /** Per rig, the least distance (m) from any emitter to the target plate and the robot flange. */
  clearances: [string, { plate_m: number; flange_m: number }][];
}

export interface CellSearchResult {
  finalists: CellFinalist[];
  evaluations: number;
  elapsed_s: number;
  cancelled: boolean;
}

export interface CellSearchProgress {
  evaluations: number;
  planned: number;
  best_loss: number;
  best: CellDocument | null;
}

export interface CellOptimizeStatusResponse extends JobStatus {
  best?: CellSearchProgress;
  result?: CellSearchResult;
}
