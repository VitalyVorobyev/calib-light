mod cell_api;
mod jobs;
mod lru;
mod station_doc_api;
mod station_study_api;

use std::collections::HashMap;
use std::io::Cursor;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

use axum::extract::{DefaultBodyLimit, Path, State};
use axum::http::{StatusCode, header};
use axum::response::{IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use base64::Engine;
use base64::engine::general_purpose::STANDARD as BASE64;
use calib_light_core::camera::PlanePointNormal;
use calib_light_core::{
    AnnularStationDesign, AutoExposeResult, BrdfEvalReport, BrdfEvalRequest, CameraImageMetrics,
    CameraRig, ControlConstraints, ControlPolicy, ControlSolution, CoreError, ExclusionReport,
    GroupOptimizationResult, HardwareReplayTable, ImportedCalibration, IrradianceGrid,
    LayoutComparison, LayoutGeneratorParams, LightSource, LightingLayout, MaterialPreset,
    NamedPose, Pose3, PoseSweepResult, PresetSummary, ProjectedFeatureGt, QuadratureSpec,
    RadiosityConfig, RenderOptions, ResolvedModifier3d, ResolvedSource, RigGeneratorParams,
    RigPriority, RigStationInput, SceneConfig, SensorTemplate, SensorTilt, SensorVolumeFieldInputs,
    StationEnvelopeConstraints, StationOptimizationRequest, StationOptimizationResult,
    StudySensorSelection, StudyTargetVariant, SuiteEvalRequest, SuiteIntegralMetrics,
    SystemOptimizationRequest, SystemOptimizationResult, TargetMaterial, TargetSpec,
    TransportBuildConfig, VolumeFieldSpec, VolumeIlluminationField, WorkVolumeShape,
    build_hardware_replay_table, build_station_transport, combine_station_envelopes,
    compare_layouts, compute_target_irradiance, evaluate_exclusion_analysis,
    evaluate_lighting_suite, evaluate_pose_sweep, evaluate_volume_illumination_field,
    generate_camera_rig, generate_layout, get_preset, import_vision_calibration_json,
    list_material_presets, list_presets, nominal_targets, optimize_annular_station,
    optimize_group_scales, optimize_lighting_system, render_camera_image, resolve_world_lighting,
    sensor_volume_field, solve_station_control, suggest_camera_exposure, sweep_to_csv,
};
use calib_light_eval::{
    CalibrationRoundTripReport, CalibrationSolveConfig, DetectorEvalReport, EvalError,
    StationDetectorVerificationReport, SweepDetectorSummary, evaluate_sweep_detectors,
    evaluate_synthetic_image, run_calibration_roundtrip, verify_station_detectors,
};
use image::ImageEncoder;
use image::codecs::png::PngEncoder;
use serde::{Deserialize, Serialize};
use tower_http::cors::{Any, CorsLayer};
use tower_http::services::{ServeDir, ServeFile};

/// Structured API error response.
#[derive(Debug)]
pub struct ApiError {
    status: StatusCode,
    message: String,
}

impl ApiError {
    fn bad_request(msg: impl Into<String>) -> Self {
        Self {
            status: StatusCode::BAD_REQUEST,
            message: msg.into(),
        }
    }

    fn not_found(msg: impl Into<String>) -> Self {
        Self {
            status: StatusCode::NOT_FOUND,
            message: msg.into(),
        }
    }

    fn with_status(status: StatusCode, msg: impl Into<String>) -> Self {
        Self {
            status,
            message: msg.into(),
        }
    }

    fn internal(msg: impl Into<String>) -> Self {
        Self::with_status(StatusCode::INTERNAL_SERVER_ERROR, msg)
    }

    fn message(&self) -> &str {
        &self.message
    }
}

impl From<CoreError> for ApiError {
    fn from(err: CoreError) -> Self {
        match err {
            CoreError::NotFound(m) => Self::not_found(m),
            other => Self::bad_request(other.to_string()),
        }
    }
}

impl From<EvalError> for ApiError {
    fn from(err: EvalError) -> Self {
        Self::bad_request(err.to_string())
    }
}

impl IntoResponse for ApiError {
    fn into_response(self) -> Response {
        #[derive(Serialize)]
        struct Body {
            error: String,
        }
        (
            self.status,
            Json(Body {
                error: self.message,
            }),
        )
            .into_response()
    }
}

#[derive(Serialize)]
struct HealthResponse {
    status: &'static str,
    version: &'static str,
}

#[derive(Deserialize)]
pub struct IrradianceRequest {
    pub scene: SceneConfig,
    #[serde(default)]
    pub pose: Option<Pose3>,
    #[serde(default)]
    pub grid_nx: Option<usize>,
    #[serde(default)]
    pub grid_ny: Option<usize>,
}

#[derive(Serialize)]
pub struct ResolvedSource3d {
    #[serde(flatten)]
    pub source: ResolvedSource,
    pub cone_angle_rad: f64,
}

#[derive(Serialize)]
pub struct Camera3dInfo {
    pub id: String,
    pub name: String,
    pub world_se3_cam: Pose3,
    pub border_rays_z1: Vec<f64>,
    pub has_scheimpflug: bool,
    pub tilt_x_deg: f64,
    pub tilt_y_deg: f64,
    pub focus_distance_m: f64,
    pub posf_normal_cam: [f64; 3],
    pub posf_tilt_deg: f64,
    pub dof_near_m: f64,
    pub dof_far_m: Option<f64>,
    pub diffraction_sigma_px: f64,
    pub dof_near_center_cam: [f64; 3],
    pub dof_near_normal_cam: [f64; 3],
    pub dof_far_center_cam: [f64; 3],
    pub dof_far_normal_cam: [f64; 3],
    pub coc_criterion_px: f64,
}

#[derive(Serialize)]
pub struct IrradianceResponse {
    pub irradiance: IrradianceGrid,
    pub resolved_sources: Vec<ResolvedSource3d>,
    pub modifiers_3d: Vec<ResolvedModifier3d>,
    pub cameras_3d: Vec<Camera3dInfo>,
    pub sweep_poses: Vec<NamedPose>,
}

#[derive(Deserialize)]
pub struct RenderRequest {
    pub scene: SceneConfig,
    #[serde(default)]
    pub pose: Option<Pose3>,
    #[serde(default)]
    pub camera_id: Option<String>,
    #[serde(default)]
    pub render_options: Option<RenderOptions>,
    #[serde(default)]
    pub run_detector: bool,
}

#[derive(Serialize)]
pub struct RenderResponse {
    pub camera_id: String,
    pub width: u32,
    pub height: u32,
    pub bit_depth: u8,
    pub png_base64: String,
    pub glare_fraction_map: Vec<f32>,
    pub coc_px_map: Vec<f32>,
    pub saturated_mask: Vec<u8>,
    pub metrics: CameraImageMetrics,
    pub ground_truth_features: Vec<ProjectedFeatureGt>,
    pub detector_eval: Option<DetectorEvalReport>,
}

#[derive(Deserialize)]
pub struct SweepRequest {
    pub scene: SceneConfig,
    #[serde(default)]
    pub grid_nx: Option<usize>,
    #[serde(default)]
    pub grid_ny: Option<usize>,
    #[serde(default)]
    pub render_options: Option<RenderOptions>,
    #[serde(default)]
    pub run_detector: bool,
}

#[derive(Serialize)]
pub struct SweepResponse {
    pub sweep: PoseSweepResult,
    pub detector_summary: Option<SweepDetectorSummary>,
}

#[derive(Deserialize)]
pub struct CompareRequest {
    pub baseline: SceneConfig,
    pub candidate: SceneConfig,
    #[serde(default)]
    pub camera_id: Option<String>,
    #[serde(default)]
    pub grid_nx: Option<usize>,
    #[serde(default)]
    pub grid_ny: Option<usize>,
    #[serde(default)]
    pub render_options: Option<RenderOptions>,
    #[serde(default)]
    pub run_detector: bool,
}

#[derive(Serialize)]
pub struct CompareResponse {
    pub comparison: LayoutComparison,
    pub baseline_irradiance: IrradianceGrid,
    pub candidate_irradiance: IrradianceGrid,
    pub baseline_detector: Option<SweepDetectorSummary>,
    pub candidate_detector: Option<SweepDetectorSummary>,
    pub camera_id: String,
    pub camera_width: u32,
    pub camera_height: u32,
    pub baseline_camera_png_base64: Option<String>,
    pub candidate_camera_png_base64: Option<String>,
}

#[derive(Deserialize)]
pub struct OptimizeGroupsRequest {
    pub scene: SceneConfig,
    #[serde(default)]
    pub pose: Option<Pose3>,
    #[serde(default)]
    pub grid_nx: Option<usize>,
    #[serde(default)]
    pub grid_ny: Option<usize>,
    #[serde(default = "default_true_bool")]
    pub preserve_total_power: bool,
}

fn default_true_bool() -> bool {
    true
}

#[derive(Deserialize)]
pub struct AutoExposeRequest {
    pub scene: SceneConfig,
    #[serde(default)]
    pub camera_id: Option<String>,
    #[serde(default)]
    pub pose: Option<Pose3>,
    #[serde(default)]
    pub target_fraction: Option<f64>,
}

#[derive(Deserialize)]
pub struct ImportRequest {
    pub json_text: String,
    #[serde(default)]
    pub sensor_template: SensorTemplate,
}

#[derive(Deserialize)]
pub struct CsvExportRequest {
    pub sweep: PoseSweepResult,
}

#[derive(Serialize)]
pub struct LayoutGenerateResponse {
    pub sources: Vec<LightSource>,
}

async fn health() -> Json<HealthResponse> {
    Json(HealthResponse {
        status: "ok",
        version: env!("CARGO_PKG_VERSION"),
    })
}

async fn presets_list() -> Json<Vec<PresetSummary>> {
    Json(list_presets())
}

async fn preset_get(Path(id): Path<String>) -> Result<Json<SceneConfig>, ApiError> {
    get_preset(&id)
        .map(Json)
        .ok_or_else(|| ApiError::not_found(format!("unknown preset: {id}")))
}

async fn layout_generate(
    Json(params): Json<LayoutGeneratorParams>,
) -> Json<LayoutGenerateResponse> {
    Json(LayoutGenerateResponse {
        sources: generate_layout(&params),
    })
}

async fn irradiance_eval(
    Json(req): Json<IrradianceRequest>,
) -> Result<Json<IrradianceResponse>, ApiError> {
    let pose = req.pose.unwrap_or(req.scene.active_pose);
    let nx = req.grid_nx.unwrap_or(48).clamp(4, 256);
    let ny = req.grid_ny.unwrap_or(48).clamp(4, 256);
    let irradiance = compute_target_irradiance(&req.scene, &pose, nx, ny);

    let resolved_lighting = resolve_world_lighting(
        &req.scene.lighting,
        &req.scene.rig.world_se3_rig,
        &req.scene.rig.cameras,
        &pose,
    );
    let resolved_sources: Vec<ResolvedSource3d> = resolved_lighting
        .sources
        .into_iter()
        .map(|source| {
            let cone_angle_rad = source.beam.approx_cone_angle_rad();
            ResolvedSource3d {
                source,
                cone_angle_rad,
            }
        })
        .collect();
    let modifiers_3d = resolved_lighting.modifiers_3d;

    let (wl_weighted, power_sum) = resolved_sources.iter().fold((0.0, 0.0), |(ws, ps), s| {
        (
            ws + s.source.wavelength_nm * s.source.effective_power_w,
            ps + s.source.effective_power_w,
        )
    });
    let dom_wl_nm = if power_sum > 1.0e-9 {
        wl_weighted / power_sum
    } else {
        req.scene.lighting.ambient.wavelength_nm
    };

    let cameras_3d = req
        .scene
        .rig
        .cameras
        .iter()
        .map(|cam| {
            let world_se3_cam =
                Pose3::from_isometry(&cam.world_se3_cam(&req.scene.rig.world_se3_rig));
            let (has_scheimpflug, tilt_x_deg, tilt_y_deg) = match cam.sensor_tilt {
                SensorTilt::Identity => (false, 0.0, 0.0),
                SensorTilt::Scheimpflug { tilt_x, tilt_y } => {
                    (true, tilt_x.to_degrees(), tilt_y.to_degrees())
                }
            };
            let blur = cam.blur_model()?;
            let criterion = cam.dof_model.coc_criterion_px;
            // Without a valid lens (DoF disabled) there is no focus geometry: the focus plane
            // faces the camera at the focus distance and the depth of field is that plane.
            let s0 = cam.focus_distance_m;
            let flat: PlanePointNormal = ([0.0, 0.0, s0], [0.0, 0.0, 1.0]);
            let (posf_normal_cam, posf_tilt_deg) = blur
                .plane_of_best_focus_cam()
                .map_or(([0.0, 0.0, 1.0], 0.0), |p| (p.normal, p.tilt_deg));
            let (
                (dof_near_center_cam, dof_near_normal_cam),
                (dof_far_center_cam, dof_far_normal_cam),
            ) = blur.dof_wedge_planes_cam(criterion).unwrap_or((flat, flat));
            let (dof_near_m, dof_far_m) = blur.axial_dof_cam(criterion).unwrap_or((s0, Some(s0)));
            Ok(Camera3dInfo {
                id: cam.id.clone(),
                name: cam.name.clone(),
                world_se3_cam,
                border_rays_z1: cam.border_rays_z1(4),
                has_scheimpflug,
                tilt_x_deg,
                tilt_y_deg,
                focus_distance_m: cam.focus_distance_m,
                posf_normal_cam,
                posf_tilt_deg,
                dof_near_m,
                dof_far_m,
                diffraction_sigma_px: blur.airy_sigma_px(dom_wl_nm),
                dof_near_center_cam,
                dof_near_normal_cam,
                dof_far_center_cam,
                dof_far_normal_cam,
                coc_criterion_px: criterion,
            })
        })
        .collect::<Result<Vec<_>, CoreError>>()?;

    let sweep_poses = req.scene.pose_sweep.expand();

    Ok(Json(IrradianceResponse {
        irradiance,
        resolved_sources,
        modifiers_3d,
        cameras_3d,
        sweep_poses,
    }))
}

fn select_camera<'a>(
    scene: &'a SceneConfig,
    camera_id: Option<&str>,
) -> Result<&'a calib_light_core::CameraSpec, ApiError> {
    match camera_id {
        Some(cid) => scene
            .rig
            .cameras
            .iter()
            .find(|c| c.id == cid)
            .ok_or_else(|| ApiError::not_found(format!("camera '{cid}' not found"))),
        None => scene
            .rig
            .cameras
            .first()
            .ok_or_else(|| ApiError::bad_request("rig has zero cameras")),
    }
}

pub(crate) fn encode_gray_png_base64(
    gray_u8: &[u8],
    width: u32,
    height: u32,
) -> Result<String, ApiError> {
    let mut png_bytes = Vec::new();
    let encoder = PngEncoder::new(Cursor::new(&mut png_bytes));
    encoder
        .write_image(gray_u8, width, height, image::ExtendedColorType::L8)
        .map_err(|e| ApiError::bad_request(format!("PNG encode failed: {e}")))?;
    Ok(BASE64.encode(&png_bytes))
}

async fn material_presets_list() -> Json<Vec<MaterialPreset>> {
    Json(list_material_presets())
}

async fn material_evaluate(Json(req): Json<BrdfEvalRequest>) -> Json<BrdfEvalReport> {
    Json(req.material.evaluate_goniometer(&req))
}

async fn lighting_optimize_groups(
    Json(req): Json<OptimizeGroupsRequest>,
) -> Json<GroupOptimizationResult> {
    let pose = req.pose.unwrap_or(req.scene.active_pose);
    let nx = req.grid_nx.unwrap_or(32).clamp(6, 128);
    let ny = req.grid_ny.unwrap_or(32).clamp(6, 128);
    Json(optimize_group_scales(
        &req.scene,
        &pose,
        nx,
        ny,
        req.preserve_total_power,
    ))
}

async fn camera_auto_expose(
    Json(req): Json<AutoExposeRequest>,
) -> Result<Json<AutoExposeResult>, ApiError> {
    let pose = req.pose.unwrap_or(req.scene.active_pose);
    let cam = select_camera(&req.scene, req.camera_id.as_deref())?;
    let target_fraction = req.target_fraction.unwrap_or(0.70);
    Ok(Json(suggest_camera_exposure(
        &req.scene,
        cam,
        &pose,
        target_fraction,
    )?))
}

async fn render_frame(Json(req): Json<RenderRequest>) -> Result<Json<RenderResponse>, ApiError> {
    let pose = req.pose.unwrap_or(req.scene.active_pose);
    let camera = select_camera(&req.scene, req.camera_id.as_deref())?;
    let opts = req.render_options.unwrap_or_default();
    let compiled = req.scene.target.pattern.compile()?;
    let synth = render_camera_image(&req.scene, &compiled, camera, &pose, &opts)?;
    let png_base64 = encode_gray_png_base64(&synth.gray_u8, synth.width, synth.height)?;

    let detector_eval = if req.run_detector {
        Some(evaluate_synthetic_image(&synth, &req.scene.target.pattern)?)
    } else {
        None
    };

    Ok(Json(RenderResponse {
        camera_id: synth.camera_id,
        width: synth.width,
        height: synth.height,
        bit_depth: synth.bit_depth,
        png_base64,
        glare_fraction_map: synth.glare_fraction_map,
        coc_px_map: synth.coc_px_map,
        saturated_mask: synth.saturated_mask.into_iter().map(u8::from).collect(),
        metrics: synth.metrics,
        ground_truth_features: synth.ground_truth_features,
        detector_eval,
    }))
}

async fn run_sweep(Json(req): Json<SweepRequest>) -> Result<Json<SweepResponse>, ApiError> {
    let nx = req.grid_nx.unwrap_or(24).clamp(4, 128);
    let ny = req.grid_ny.unwrap_or(24).clamp(4, 128);
    let opts = req.render_options.unwrap_or(RenderOptions {
        supersample: 1,
        ..RenderOptions::default()
    });
    let sweep = evaluate_pose_sweep(&req.scene, nx, ny, &opts)?;
    let detector_summary = if req.run_detector {
        Some(evaluate_sweep_detectors(&req.scene, &sweep, &opts)?)
    } else {
        None
    };
    Ok(Json(SweepResponse {
        sweep,
        detector_summary,
    }))
}

async fn run_compare(Json(req): Json<CompareRequest>) -> Result<Json<CompareResponse>, ApiError> {
    let nx = req.grid_nx.unwrap_or(24).clamp(4, 128);
    let ny = req.grid_ny.unwrap_or(24).clamp(4, 128);
    let opts = req.render_options.unwrap_or(RenderOptions {
        supersample: 1,
        ..RenderOptions::default()
    });
    let comparison = compare_layouts(&req.baseline, &req.candidate, nx, ny, &opts)?;
    let baseline_irradiance =
        compute_target_irradiance(&req.baseline, &req.baseline.active_pose, 48, 48);
    let candidate_irradiance =
        compute_target_irradiance(&req.candidate, &req.baseline.active_pose, 48, 48);

    let (baseline_detector, candidate_detector) = if req.run_detector {
        let mut cand_aligned = req.candidate.clone();
        cand_aligned.pose_sweep = req.baseline.pose_sweep.clone();
        (
            Some(evaluate_sweep_detectors(
                &req.baseline,
                &comparison.baseline,
                &opts,
            )?),
            Some(evaluate_sweep_detectors(
                &cand_aligned,
                &comparison.candidate,
                &opts,
            )?),
        )
    } else {
        (None, None)
    };

    let cam_base = select_camera(&req.baseline, req.camera_id.as_deref())?;
    let cam_cand = req
        .candidate
        .rig
        .cameras
        .iter()
        .find(|c| c.id == cam_base.id)
        .or_else(|| req.candidate.rig.cameras.first())
        .ok_or_else(|| ApiError::bad_request("candidate rig has zero cameras"))?;

    let active_pose = req.baseline.active_pose;
    let compiled_base = req.baseline.target.pattern.compile()?;
    let compiled_cand = req.candidate.target.pattern.compile()?;
    let synth_base =
        render_camera_image(&req.baseline, &compiled_base, cam_base, &active_pose, &opts)?;
    let synth_cand = render_camera_image(
        &req.candidate,
        &compiled_cand,
        cam_cand,
        &active_pose,
        &opts,
    )?;
    let base_png =
        encode_gray_png_base64(&synth_base.gray_u8, synth_base.width, synth_base.height)?;
    let cand_png =
        encode_gray_png_base64(&synth_cand.gray_u8, synth_cand.width, synth_cand.height)?;

    Ok(Json(CompareResponse {
        comparison,
        baseline_irradiance,
        candidate_irradiance,
        baseline_detector,
        candidate_detector,
        camera_id: cam_base.id.clone(),
        camera_width: synth_base.width,
        camera_height: synth_base.height,
        baseline_camera_png_base64: Some(base_png),
        candidate_camera_png_base64: Some(cand_png),
    }))
}

async fn import_calibration_rs(
    Json(req): Json<ImportRequest>,
) -> Result<Json<ImportedCalibration>, ApiError> {
    let imported = import_vision_calibration_json(&req.json_text, req.sensor_template)?;
    Ok(Json(imported))
}

async fn rig_generate(Json(params): Json<RigGeneratorParams>) -> Json<CameraRig> {
    Json(generate_camera_rig(&params))
}

async fn suite_evaluate(
    Json(req): Json<SuiteEvalRequest>,
) -> Result<Json<SuiteIntegralMetrics>, ApiError> {
    Ok(Json(evaluate_lighting_suite(&req)?))
}

#[derive(Deserialize)]
pub struct OptimizeVerifyDetectorRequest {
    pub scene: SceneConfig,
    pub optimized_lighting: LightingLayout,
    #[serde(default)]
    pub camera_id: Option<String>,
    #[serde(default)]
    pub render_options: Option<RenderOptions>,
    #[serde(default)]
    pub all_poses: bool,
}

#[derive(Serialize)]
pub struct OptimizeVerifyDetectorResponse {
    pub camera_id: String,
    pub before_metrics: CameraImageMetrics,
    pub after_metrics: CameraImageMetrics,
    pub before_detector: DetectorEvalReport,
    pub after_detector: DetectorEvalReport,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub after_sweep_detector: Option<SweepDetectorSummary>,
}

async fn system_optimize(
    Json(req): Json<SystemOptimizationRequest>,
) -> Result<Json<SystemOptimizationResult>, ApiError> {
    tokio::task::spawn_blocking(move || optimize_lighting_system(&req))
        .await
        .map_err(|e| ApiError::bad_request(format!("optimization task failed: {e}")))?
        .map(Json)
        .map_err(ApiError::from)
}

async fn optimize_verify_detector(
    Json(req): Json<OptimizeVerifyDetectorRequest>,
) -> Result<Json<OptimizeVerifyDetectorResponse>, ApiError> {
    tokio::task::spawn_blocking(move || {
        let cam_before = select_camera(&req.scene, req.camera_id.as_deref())?.clone();
        let mut after_scene = req.scene.clone();
        after_scene.lighting = req.optimized_lighting;
        let cam_after = select_camera(&after_scene, req.camera_id.as_deref())?.clone();
        let compiled = req.scene.target.pattern.compile()?;
        let opts = req.render_options.unwrap_or(RenderOptions {
            supersample: 2,
            add_noise: false,
            seed: 42,
            apply_psf: true,
            apply_cover_parallax: false,
        });
        let synth_before = render_camera_image(
            &req.scene,
            &compiled,
            &cam_before,
            &req.scene.active_pose,
            &opts,
        )?;
        let synth_after = render_camera_image(
            &after_scene,
            &compiled,
            &cam_after,
            &after_scene.active_pose,
            &opts,
        )?;
        let before_detector = evaluate_synthetic_image(&synth_before, &req.scene.target.pattern)?;
        let after_detector = evaluate_synthetic_image(&synth_after, &after_scene.target.pattern)?;
        let after_sweep_detector = if req.all_poses {
            let sweep = evaluate_pose_sweep(&after_scene, 16, 16, &opts)?;
            Some(evaluate_sweep_detectors(&after_scene, &sweep, &opts)?)
        } else {
            None
        };
        Ok(OptimizeVerifyDetectorResponse {
            camera_id: cam_before.id,
            before_metrics: synth_before.metrics,
            after_metrics: synth_after.metrics,
            before_detector,
            after_detector,
            after_sweep_detector,
        })
    })
    .await
    .map_err(|e| ApiError::bad_request(format!("verify task failed: {e}")))?
    .map(Json)
}

// ============================================================================
// Annular Station, Work Volume, Exclusion, Volumetric Field & Async Jobs
// ============================================================================

#[derive(Clone, Default)]
struct AppState {
    jobs: Arc<Mutex<HashMap<String, StationOptJobEntry>>>,
    next_job_id: Arc<AtomicU64>,
    /// Caches and job stores of the interactive study endpoints.
    study: Arc<station_study_api::StudyApiState>,
    /// The cell objective's search jobs.
    cell: Arc<cell_api::CellApiState>,
}

struct StationOptJobEntry {
    status: String,
    cancel_flag: Arc<AtomicBool>,
    result: Option<StationOptimizationResult>,
    error: Option<String>,
}

#[derive(Deserialize)]
pub struct DeriveVolumeRequest {
    pub rigs: Vec<RigStationInput>,
    #[serde(default = "default_clearance_m")]
    pub mechanical_clearance_m: f64,
    #[serde(default = "default_fov_margin_deg")]
    pub fov_margin_deg: f64,
}

fn default_clearance_m() -> f64 {
    0.006
}
fn default_fov_margin_deg() -> f64 {
    2.0
}

async fn derive_volume_endpoint(
    Json(req): Json<DeriveVolumeRequest>,
) -> Result<Json<StationEnvelopeConstraints>, ApiError> {
    tokio::task::spawn_blocking(move || {
        combine_station_envelopes(&req.rigs, req.mechanical_clearance_m, req.fov_margin_deg)
    })
    .await
    .map_err(|e| ApiError::bad_request(format!("derive volume failed: {e}")))?
    .map(Json)
    .map_err(ApiError::from)
}

#[derive(Deserialize)]
pub struct StationExclusionRequest {
    pub scene: SceneConfig,
    pub design: AnnularStationDesign,
    #[serde(default)]
    pub drives: Option<Vec<f64>>,
    #[serde(default)]
    pub radiosity: RadiosityConfig,
}

async fn station_exclusion_endpoint(
    Json(req): Json<StationExclusionRequest>,
) -> Result<Json<ExclusionReport>, ApiError> {
    tokio::task::spawn_blocking(move || {
        let rig_in = RigStationInput::from_scene("active", &req.scene, RigPriority::PrimaryHard);
        let all_idx: Vec<usize> = (0..rig_in.poses.len()).collect();
        let tr = build_station_transport(
            &req.design,
            None,
            &[(&rig_in, all_idx.as_slice())],
            &TransportBuildConfig {
                radiosity: req.radiosity,
                ..TransportBuildConfig::default()
            },
        );
        let drives = req
            .drives
            .unwrap_or_else(|| vec![0.75; tr.linear_model.n_channels()]);
        let poses_ref: Vec<(&str, usize, Pose3)> = rig_in
            .poses
            .iter()
            .enumerate()
            .map(|(i, p)| (p.name.as_str(), i, p.pose))
            .collect();
        Ok::<_, ApiError>(evaluate_exclusion_analysis(
            &rig_in.id,
            &rig_in.rig,
            &poses_ref,
            rig_in.target.width_m,
            rig_in.target.height_m,
            &rig_in.target.material,
            &rig_in.tool,
            &req.design,
            &tr,
            &drives,
            5,
            5,
        ))
    })
    .await
    .map_err(|e| ApiError::bad_request(format!("exclusion failed: {e}")))?
    .map(Json)
}

/// `POST /api/station/volume-field` request, in one of two forms:
///
/// - **envelope form** (legacy): `envelope` + `drives` (+ `target_material`); the field of the
///   envelope's first rig at the given drives;
/// - **sensor form**: `sensor` + `shape` (+ `target`, `quadrature`, `radiosity`); the all-ON
///   field of the design for that sensor over the working volume, as the study's volume figures
///   compute it.
#[derive(Deserialize)]
pub struct StationVolumeFieldRequest {
    pub design: AnnularStationDesign,
    /// Grid and statistics; in the envelope form `spec.shape` optionally restricts the field to
    /// a working-volume shape (otherwise the envelope's work box is used).
    #[serde(default)]
    pub spec: VolumeFieldSpec,
    #[serde(default)]
    pub envelope: Option<StationEnvelopeConstraints>,
    #[serde(default)]
    pub drives: Option<Vec<f64>>,
    /// Envelope form: target material of the glare ratio; the `tricam_compact_rig` preset's
    /// when absent.
    #[serde(default)]
    pub target_material: Option<TargetMaterial>,
    #[serde(default)]
    pub sensor: Option<StudySensorSelection>,
    /// Sensor form: working volume (the study default when absent).
    #[serde(default)]
    pub shape: Option<WorkVolumeShape>,
    /// Sensor form: target variant (wavelength, material, size); the first nominal target when
    /// absent.
    #[serde(default)]
    pub target: Option<StudyTargetVariant>,
    /// Sensor form: quadrature (coarse when absent).
    #[serde(default)]
    pub quadrature: Option<QuadratureSpec>,
    /// Sensor form: radiosity (enabled, as in the study, when absent).
    #[serde(default)]
    pub radiosity: Option<RadiosityConfig>,
}

/// Target of the legacy volume-field request: the `tricam_compact_rig` preset's (falling back to
/// `upward_eink_mono`).
fn legacy_volume_field_target() -> Result<TargetSpec, ApiError> {
    get_preset("tricam_compact_rig")
        .or_else(|| get_preset("upward_eink_mono"))
        .map(|scene| scene.target)
        .ok_or_else(|| ApiError::internal("volume-field target preset missing"))
}

/// Envelope form of the volume-field request (behaviour of the original endpoint).
fn envelope_volume_field(
    design: &AnnularStationDesign,
    envelope: &StationEnvelopeConstraints,
    drives: &[f64],
    target_material: Option<TargetMaterial>,
    spec: &VolumeFieldSpec,
) -> Result<VolumeIlluminationField, ApiError> {
    let mut target = legacy_volume_field_target()?;
    if let Some(material) = target_material {
        target.material = material;
    }
    let dummy_rig = envelope
        .rigs
        .first()
        .map(|rv| RigStationInput {
            id: rv.rig_id.clone(),
            name: rv.rig_name.clone(),
            priority: rv.priority,
            weight: rv.weight,
            rig: rv.canonical_rig.clone(),
            target,
            poses: rv.canonical_poses.clone(),
            target_origin_offset_m: [0.0; 3],
            station_se3_rig_override: None,
            canonicalize_rig: false,
            tool: Default::default(),
        })
        .ok_or_else(|| ApiError::bad_request("envelope has zero rigs"))?;
    let tr = build_station_transport(
        design,
        Some(QuadratureSpec::coarse()),
        &[(&dummy_rig, &[0])],
        &TransportBuildConfig::default(),
    );
    Ok(evaluate_volume_illumination_field(
        design,
        &tr,
        drives,
        envelope,
        &dummy_rig.target.material,
        spec,
    ))
}

fn station_volume_field(
    req: StationVolumeFieldRequest,
) -> Result<VolumeIlluminationField, ApiError> {
    match (req.sensor, req.envelope, req.drives) {
        (Some(sensor), None, None) => {
            let target = match req.target {
                Some(target) => target,
                None => nominal_targets()
                    .into_iter()
                    .next()
                    .ok_or_else(|| ApiError::internal("no nominal target"))?,
            };
            let inputs = SensorVolumeFieldInputs {
                design: &req.design,
                target: &target,
                sensor: &sensor,
                volume: &req.shape.unwrap_or_default(),
                quadrature: req.quadrature.unwrap_or_else(QuadratureSpec::coarse),
                radiosity: req.radiosity.unwrap_or(RadiosityConfig {
                    enabled: true,
                    ..RadiosityConfig::default()
                }),
            };
            Ok(sensor_volume_field(&inputs, &req.spec)?.field)
        }
        (None, Some(envelope), Some(drives)) => envelope_volume_field(
            &req.design,
            &envelope,
            &drives,
            req.target_material,
            &req.spec,
        ),
        _ => Err(ApiError::bad_request(
            "volume field needs either `envelope` + `drives` or `sensor` (+ `shape`), not both",
        )),
    }
}

async fn station_volume_field_endpoint(
    Json(req): Json<StationVolumeFieldRequest>,
) -> Result<Json<VolumeIlluminationField>, ApiError> {
    tokio::task::spawn_blocking(move || station_volume_field(req))
        .await
        .map_err(|e| ApiError::internal(format!("volume field failed: {e}")))?
        .map(Json)
}

#[derive(Deserialize)]
pub struct StationControlRequest {
    pub design: AnnularStationDesign,
    pub rig_inputs: Vec<RigStationInput>,
    #[serde(default)]
    pub policy: ControlPolicy,
    #[serde(default)]
    pub constraints: ControlConstraints,
    #[serde(default)]
    pub radiosity: RadiosityConfig,
}

async fn station_control_endpoint(
    Json(req): Json<StationControlRequest>,
) -> Result<Json<ControlSolution>, ApiError> {
    tokio::task::spawn_blocking(move || {
        let env = combine_station_envelopes(&req.rig_inputs, 0.006, 2.0)?;
        let mut can_inputs = Vec::new();
        let mut train_all = Vec::new();
        let mut val_all = Vec::new();
        let mut all_slices = Vec::new();
        for (i, rv) in env.rigs.iter().enumerate() {
            let mut inp = req.rig_inputs[i].clone();
            inp.rig = rv.canonical_rig.clone();
            inp.poses = rv.canonical_poses.clone();
            inp.target_origin_offset_m = [0.0; 3];
            inp.canonicalize_rig = false;
            can_inputs.push(inp);
            let mut c = rv.split.train_indices.clone();
            c.extend(rv.split.validation_indices.iter().copied());
            c.sort_unstable();
            c.dedup();
            train_all.extend(rv.split.train_indices.iter().copied());
            val_all.extend(rv.split.validation_indices.iter().copied());
            all_slices.push(c);
        }
        let refs: Vec<(&RigStationInput, &[usize])> = can_inputs
            .iter()
            .zip(all_slices.iter())
            .map(|(a, b)| (a, b.as_slice()))
            .collect();
        let tr = build_station_transport(
            &req.design,
            None,
            &refs,
            &TransportBuildConfig {
                radiosity: req.radiosity,
                ..TransportBuildConfig::default()
            },
        );
        solve_station_control(
            &req.design,
            &tr.linear_model,
            &req.policy,
            &req.constraints,
            &train_all,
            &val_all,
            false,
        )
    })
    .await
    .map_err(|e| ApiError::bad_request(format!("control solve failed: {e}")))?
    .map(Json)
    .map_err(ApiError::from)
}

#[derive(Serialize)]
pub struct StationOptStartResponse {
    pub job_id: String,
    pub status: String,
}

#[derive(Serialize)]
pub struct StationOptStatusResponse {
    pub job_id: String,
    pub status: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub result: Option<StationOptimizationResult>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

async fn station_optimize_start(
    State(state): State<AppState>,
    Json(req): Json<StationOptimizationRequest>,
) -> Json<StationOptStartResponse> {
    let seq = state.next_job_id.fetch_add(1, Ordering::Relaxed) + 1;
    let job_id = format!("opt_{seq}");
    let cancel_flag = Arc::new(AtomicBool::new(false));
    {
        let mut map = state.jobs.lock().unwrap();
        if map.len() > 32 {
            map.clear();
        }
        map.insert(
            job_id.clone(),
            StationOptJobEntry {
                status: "running".into(),
                cancel_flag: Arc::clone(&cancel_flag),
                result: None,
                error: None,
            },
        );
    }

    let state_bg = state.clone();
    let jid_bg = job_id.clone();
    tokio::spawn(async move {
        let flag = Arc::clone(&cancel_flag);
        let res =
            tokio::task::spawn_blocking(move || optimize_annular_station(&req, Some(&flag))).await;
        let mut map = state_bg.jobs.lock().unwrap();
        if let Some(entry) = map.get_mut(&jid_bg) {
            match res {
                Ok(Ok(r)) => {
                    entry.status = if r.cancelled {
                        "cancelled".into()
                    } else {
                        "completed".into()
                    };
                    entry.result = Some(r);
                }
                Ok(Err(e)) => {
                    entry.status = "failed".into();
                    entry.error = Some(e.to_string());
                }
                Err(e) => {
                    entry.status = "failed".into();
                    entry.error = Some(format!("join error: {e}"));
                }
            }
        }
    });

    Json(StationOptStartResponse {
        job_id,
        status: "running".into(),
    })
}

async fn station_optimize_status(
    State(state): State<AppState>,
    Path(job_id): Path<String>,
) -> Result<Json<StationOptStatusResponse>, ApiError> {
    let map = state.jobs.lock().unwrap();
    let entry = map
        .get(&job_id)
        .ok_or_else(|| ApiError::not_found(format!("unknown job '{job_id}'")))?;
    Ok(Json(StationOptStatusResponse {
        job_id,
        status: entry.status.clone(),
        result: entry.result.clone(),
        error: entry.error.clone(),
    }))
}

async fn station_optimize_cancel(
    State(state): State<AppState>,
    Path(job_id): Path<String>,
) -> Result<Json<StationOptStartResponse>, ApiError> {
    let mut map = state.jobs.lock().unwrap();
    let entry = map
        .get_mut(&job_id)
        .ok_or_else(|| ApiError::not_found(format!("unknown job '{job_id}'")))?;
    entry.cancel_flag.store(true, Ordering::Relaxed);
    entry.status = "cancelling".into();
    Ok(Json(StationOptStartResponse {
        job_id,
        status: entry.status.clone(),
    }))
}

#[derive(Deserialize)]
pub struct StationVerifyRequest {
    pub rig_input: RigStationInput,
    pub design: AnnularStationDesign,
    pub control_solution: ControlSolution,
    #[serde(default)]
    pub pose_indices: Vec<usize>,
    #[serde(default)]
    pub render_options: Option<RenderOptions>,
    #[serde(default = "default_trials")]
    pub noise_trials: usize,
    #[serde(default)]
    pub run_calibration_roundtrip: bool,
}

fn default_trials() -> usize {
    1
}

#[derive(Serialize)]
pub struct StationVerifyResponse {
    pub detector_report: StationDetectorVerificationReport,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub calibration_report: Option<CalibrationRoundTripReport>,
}

async fn station_verify_endpoint(
    Json(req): Json<StationVerifyRequest>,
) -> Result<Json<StationVerifyResponse>, ApiError> {
    tokio::task::spawn_blocking(move || {
        let pose_idx: Vec<usize> = if req.pose_indices.is_empty() {
            (0..req.rig_input.poses.len()).collect()
        } else {
            req.pose_indices
        };
        let tr = build_station_transport(
            &req.design,
            None,
            &[(&req.rig_input, pose_idx.as_slice())],
            &TransportBuildConfig::default(),
        );
        let opts = req.render_options.unwrap_or(RenderOptions {
            supersample: 1,
            add_noise: true,
            seed: 42,
            apply_psf: true,
            apply_cover_parallax: false,
        });
        let detector_report = verify_station_detectors(
            &req.rig_input,
            &req.design,
            &tr,
            &req.control_solution,
            &pose_idx,
            &opts,
            req.noise_trials,
        )?;
        let calibration_report = if req.run_calibration_roundtrip
            && !detector_report.observation_bundle.observations.is_empty()
            && pose_idx.len() >= 3
        {
            let k = (pose_idx.len() * 3 / 4).max(1).min(pose_idx.len());
            Some(run_calibration_roundtrip(
                &detector_report.observation_bundle,
                &req.rig_input.rig,
                &req.rig_input.poses,
                &pose_idx[..k],
                &pose_idx[k..],
                &CalibrationSolveConfig::default(),
            )?)
        } else {
            None
        };
        Ok::<_, ApiError>(StationVerifyResponse {
            detector_report,
            calibration_report,
        })
    })
    .await
    .map_err(|e| ApiError::bad_request(format!("station verify failed: {e}")))?
    .map(Json)
}

#[derive(Deserialize)]
pub struct ReplayExportRequest {
    pub design: AnnularStationDesign,
    pub control_solution: ControlSolution,
    #[serde(default)]
    pub constraints: ControlConstraints,
    #[serde(default = "default_amb")]
    pub ambient_w_m2: f64,
    #[serde(default = "default_settle")]
    pub settle_ms: f64,
    #[serde(default)]
    pub is_calibrated: bool,
}

fn default_amb() -> f64 {
    0.5
}
fn default_settle() -> f64 {
    2.5
}

async fn station_replay_export(Json(req): Json<ReplayExportRequest>) -> Json<HardwareReplayTable> {
    Json(build_hardware_replay_table(
        &req.design,
        &req.control_solution,
        &req.constraints,
        req.ambient_w_m2,
        req.settle_ms,
        req.is_calibrated,
    ))
}

async fn export_csv(Json(req): Json<CsvExportRequest>) -> impl IntoResponse {
    let csv = sweep_to_csv(&req.sweep);
    (
        [
            (header::CONTENT_TYPE, "text/csv; charset=utf-8"),
            (
                header::CONTENT_DISPOSITION,
                "attachment; filename=\"calib_light_sweep.csv\"",
            ),
        ],
        csv,
    )
}

#[cfg(feature = "embed-web")]
#[derive(rust_embed::RustEmbed)]
#[folder = "../../web/dist"]
struct EmbeddedWebAssets;

#[cfg(feature = "embed-web")]
async fn serve_embedded_web(uri: axum::http::Uri) -> Response {
    let raw_path = uri.path().trim_start_matches('/');
    let req_path = if raw_path.is_empty() {
        "index.html"
    } else {
        raw_path
    };
    let asset = EmbeddedWebAssets::get(req_path).or_else(|| {
        if req_path.contains('.') {
            None
        } else {
            EmbeddedWebAssets::get("index.html")
        }
    });
    match asset {
        Some(file) => {
            let lookup = if EmbeddedWebAssets::get(req_path).is_some() {
                req_path
            } else {
                "index.html"
            };
            let mime = mime_guess::from_path(lookup).first_or_octet_stream();
            (
                StatusCode::OK,
                [(header::CONTENT_TYPE, mime.as_ref().to_string())],
                file.data,
            )
                .into_response()
        }
        None => (StatusCode::NOT_FOUND, "Not Found").into_response(),
    }
}

/// Build the complete Axum router for CalibLight API + optional static SPA directory.
pub fn build_router(static_dir: Option<PathBuf>) -> Router {
    let state = AppState::default();
    let api = Router::new()
        .route("/api/health", get(health))
        .route("/api/presets", get(presets_list))
        .route("/api/presets/{id}", get(preset_get))
        .route("/api/materials/presets", get(material_presets_list))
        .route("/api/material/evaluate", post(material_evaluate))
        .route("/api/layout/generate", post(layout_generate))
        .route("/api/rig/generate", post(rig_generate))
        .route(
            "/api/lighting/optimize-groups",
            post(lighting_optimize_groups),
        )
        .route("/api/optimize/system", post(system_optimize))
        .route(
            "/api/optimize/verify-detector",
            post(optimize_verify_detector),
        )
        .route("/api/suite/evaluate", post(suite_evaluate))
        .route("/api/camera/auto-expose", post(camera_auto_expose))
        .route("/api/irradiance", post(irradiance_eval))
        .route("/api/render", post(render_frame))
        .route("/api/sweep", post(run_sweep))
        .route("/api/compare", post(run_compare))
        .route("/api/import/calibration-rs", post(import_calibration_rs))
        .route("/api/export/csv", post(export_csv))
        .route("/api/work-volume/derive", post(derive_volume_endpoint))
        .route("/api/station/exclusion", post(station_exclusion_endpoint))
        .route(
            "/api/station/volume-field",
            post(station_volume_field_endpoint),
        )
        .route("/api/station/control", post(station_control_endpoint))
        .route("/api/station/optimize/start", post(station_optimize_start))
        .route(
            "/api/station/optimize/{job_id}",
            get(station_optimize_status),
        )
        .route(
            "/api/station/optimize/{job_id}/cancel",
            post(station_optimize_cancel),
        )
        .route("/api/station/verify", post(station_verify_endpoint))
        .route("/api/station/replay/export", post(station_replay_export))
        .merge(station_study_api::routes())
        .merge(cell_api::routes())
        .merge(station_doc_api::routes())
        .with_state(state);

    let app = match static_dir {
        Some(dir) => {
            let index = dir.join("index.html");
            let serve = ServeDir::new(dir).fallback(ServeFile::new(index));
            api.fallback_service(serve)
        }
        None => {
            #[cfg(feature = "embed-web")]
            {
                api.fallback(serve_embedded_web)
            }
            #[cfg(not(feature = "embed-web"))]
            {
                api
            }
        }
    };

    app.layer(DefaultBodyLimit::max(64 * 1024 * 1024)).layer(
        CorsLayer::new()
            .allow_origin(Any)
            .allow_methods(Any)
            .allow_headers(Any),
    )
}

#[cfg(test)]
mod tests {
    use axum::body::Body;
    use axum::http::Request;
    use calib_light_core::{PoseSweepConfig, SweepAxis, get_preset};
    use tower::ServiceExt;

    use super::*;

    async fn json_post(
        app: &Router,
        uri: &str,
        body: serde_json::Value,
    ) -> (StatusCode, serde_json::Value) {
        let req = Request::builder()
            .method("POST")
            .uri(uri)
            .header("content-type", "application/json")
            .body(Body::from(body.to_string()))
            .unwrap();
        let resp = app.clone().oneshot(req).await.unwrap();
        let status = resp.status();
        let bytes = axum::body::to_bytes(resp.into_body(), 16 * 1024 * 1024)
            .await
            .unwrap();
        let val: serde_json::Value = serde_json::from_slice(&bytes).unwrap_or_else(|e| {
            panic!(
                "POST {uri} returned status {status} non-JSON body ({e}): {}",
                String::from_utf8_lossy(&bytes)
            )
        });
        (status, val)
    }

    #[tokio::test]
    async fn api_end_to_end_smoke_test() {
        let app = build_router(None);

        // 1. Health + presets
        let resp = app
            .clone()
            .oneshot(Request::get("/api/health").body(Body::empty()).unwrap())
            .await
            .unwrap();
        assert_eq!(resp.status(), StatusCode::OK);

        let resp = app
            .clone()
            .oneshot(Request::get("/api/presets").body(Body::empty()).unwrap())
            .await
            .unwrap();
        assert_eq!(resp.status(), StatusCode::OK);
        let presets_bytes = axum::body::to_bytes(resp.into_body(), 1024 * 1024)
            .await
            .unwrap();
        let presets: Vec<PresetSummary> = serde_json::from_slice(&presets_bytes).unwrap();
        assert_eq!(presets.len(), 5);

        // 2. Irradiance + resolved 3D info
        let mut scene = get_preset("upward_eink_mono").unwrap();
        let (st, irr_val) = json_post(
            &app,
            "/api/irradiance",
            serde_json::json!({ "scene": scene, "grid_nx": 16, "grid_ny": 16 }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert_eq!(irr_val["irradiance"]["nx"], 16);
        assert_eq!(irr_val["cameras_3d"].as_array().unwrap().len(), 1);

        // 3. Render with detector evaluation
        let (st, ren_val) = json_post(
            &app,
            "/api/render",
            serde_json::json!({
                "scene": scene,
                "run_detector": true,
                "render_options": { "supersample": 2, "add_noise": false, "seed": 1, "apply_psf": true }
            }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert!(!ren_val["png_base64"].as_str().unwrap().is_empty());
        assert_eq!(ren_val["detector_eval"]["detector_name"], "puzzleboard");
        assert!(ren_val["detector_eval"]["detection_rate"].as_f64().unwrap() >= 0.85);

        // 4. Compact sweep & compare
        scene.rig.cameras[0].width_px = 120;
        scene.rig.cameras[0].height_px = 90;
        scene.rig.cameras[0].fx = 190.0;
        scene.rig.cameras[0].fy = 190.0;
        scene.rig.cameras[0].cx = 60.0;
        scene.rig.cameras[0].cy = 45.0;
        scene.pose_sweep = PoseSweepConfig::Grid {
            x_m: SweepAxis::fixed(0.0),
            y_m: SweepAxis::fixed(0.0),
            z_m: SweepAxis {
                min: 0.26,
                max: 0.34,
                steps: 2,
            },
            rx_deg: SweepAxis::fixed(0.0),
            ry_deg: SweepAxis::fixed(0.0),
            rz_deg: SweepAxis::fixed(0.0),
        };
        let (st, sw_val) = json_post(
            &app,
            "/api/sweep",
            serde_json::json!({ "scene": scene, "grid_nx": 8, "grid_ny": 8 }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert_eq!(sw_val["sweep"]["poses"].as_array().unwrap().len(), 2);

        let (st, cmp_val) = json_post(
            &app,
            "/api/compare",
            serde_json::json!({ "baseline": scene, "candidate": scene, "grid_nx": 8, "grid_ny": 8 }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert!(
            cmp_val["comparison"]["deltas"]["power_matched"]
                .as_bool()
                .unwrap()
        );
        assert!(
            !cmp_val["baseline_camera_png_base64"]
                .as_str()
                .unwrap()
                .is_empty()
        );
        assert!(
            !cmp_val["candidate_camera_png_base64"]
                .as_str()
                .unwrap()
                .is_empty()
        );

        // 4b. Material presets, BRDF evaluate, group optimize, auto-expose
        let resp = app
            .clone()
            .oneshot(
                Request::get("/api/materials/presets")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(resp.status(), StatusCode::OK);
        let mat_bytes = axum::body::to_bytes(resp.into_body(), 1024 * 1024)
            .await
            .unwrap();
        let mats: Vec<MaterialPreset> = serde_json::from_slice(&mat_bytes).unwrap();
        assert_eq!(mats.len(), 6);

        let (st, brdf_val) = json_post(
            &app,
            "/api/material/evaluate",
            serde_json::json!({
                "material": mats[0].material,
                "incident_deg": 25.0,
                "view_deg": -25.0,
                "wavelength_nm": 525.0,
                "source_pol": "unpolarized",
                "camera_pol": "unpolarized"
            }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert_eq!(brdf_val["angular_slice"].as_array().unwrap().len(), 85);

        let (st, opt_val) = json_post(
            &app,
            "/api/lighting/optimize-groups",
            serde_json::json!({ "scene": scene }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert!(opt_val["after"]["cv"].as_f64().is_some());

        let (st, exp_val) = json_post(
            &app,
            "/api/camera/auto-expose",
            serde_json::json!({ "scene": scene }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert!(exp_val["exposure_ms"].as_f64().unwrap() > 0.0);

        // 5. Importer endpoint
        let (st, imp_val) = json_post(
            &app,
            "/api/import/calibration-rs",
            serde_json::json!({
                "json_text": r#"{"kind":"planar_intrinsics","camera":{"projection":{"type":"pinhole"},"distortion":{"type":"none"},"sensor":{"type":"scheimpflug","tilt_x":0.0,"tilt_y":0.2588},"intrinsics":{"fx":1245.0,"fy":1245.0,"cx":360.0,"cy":270.0}}}"#,
                "sensor_template": "imx287"
            }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert_eq!(imp_val["rig"]["cameras"].as_array().unwrap().len(), 1);

        // 6. Rig generator, suite evaluate, and system optimize endpoints
        let (st, rig_val) = json_post(
            &app,
            "/api/rig/generate",
            serde_json::json!({
                "name": "Custom Ring 4",
                "topology": "circular_ring",
                "camera_count": 4,
                "radius_or_baseline_m": 0.06,
                "aim_z_m": 0.25,
                "sensor": "imx287",
                "focal_length_mm": 8.0,
                "f_number": 4.0,
                "scheimpflug_tilt_deg": 10.0,
                "bandpass_nm": 525.0,
                "exposure_ms": 1.0
            }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert_eq!(rig_val["cameras"].as_array().unwrap().len(), 4);

        let (st, suite_val) = json_post(
            &app,
            "/api/suite/evaluate",
            serde_json::json!({
                "setups": [
                    { "id": "s0", "name": "Compact Bench", "weight": 1.0, "enabled": true, "scene": scene }
                ],
                "shared_lighting": scene.lighting,
                "auto_expose_per_device": true,
                "use_exact_render": false
            }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert_eq!(suite_val["total_setups"], 1);

        let (st, sys_opt_val) = json_post(
            &app,
            "/api/optimize/system",
            serde_json::json!({
                "target": { "kind": "single_scene", "scene": scene, "auto_expose": true },
                "variables": { "radius_m": [0.05, 0.20], "tilt_ry_deg": [-30.0, 30.0] },
                "max_evaluations": 16
            }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert!(sys_opt_val["evaluations_run"].as_u64().unwrap() >= 1);

        let (st, ver_val) = json_post(
            &app,
            "/api/optimize/verify-detector",
            serde_json::json!({
                "scene": scene,
                "optimized_lighting": sys_opt_val["optimized_lighting"]
            }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert!(
            ver_val["after_detector"]["detection_rate"]
                .as_f64()
                .is_some()
        );
    }

    #[tokio::test]
    async fn station_endpoints_smoke() {
        let app = build_router(None);
        let tricam = calib_light_core::get_preset("tricam_compact_rig").unwrap();
        let stereo = calib_light_core::get_preset("stereo_highres_cmount").unwrap();
        let mut rig_primary = RigStationInput::from_scene(
            "tricam",
            &tricam,
            calib_light_core::RigPriority::PrimaryHard,
        );
        rig_primary.poses.truncate(1);
        let mut rig_sec = RigStationInput::from_scene(
            "stereo",
            &stereo,
            calib_light_core::RigPriority::SecondarySoft,
        );
        rig_sec.poses.truncate(1);

        // 1. /api/work-volume/derive
        let (st, env_val) = json_post(
            &app,
            "/api/work-volume/derive",
            serde_json::json!({
                "rigs": [rig_primary, rig_sec],
                "mechanical_clearance_m": 0.006,
                "fov_margin_deg": 2.0
            }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        let envelope: StationEnvelopeConstraints = serde_json::from_value(env_val).unwrap();
        assert_eq!(envelope.rigs.len(), 2);

        let design = AnnularStationDesign {
            quadrature: calib_light_core::QuadratureSpec::coarse(),
            ..AnnularStationDesign::default()
        };

        // 2. /api/station/exclusion
        let (st, excl_val) = json_post(
            &app,
            "/api/station/exclusion",
            serde_json::json!({
                "scene": tricam,
                "design": design
            }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert!(!excl_val["patch_summaries"].as_array().unwrap().is_empty());

        // 3. /api/station/volume-field
        let (st, vol_val) = json_post(
            &app,
            "/api/station/volume-field",
            serde_json::json!({
                "envelope": envelope,
                "design": design,
                "drives": vec![0.75; 16],
                "spec": {
                    "voxel_dims": [5, 5, 3],
                    "axial_dims": [16, 12],
                    "xy_slice_dims": [8, 8],
                    "num_xy_slices": 3
                }
            }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert!(vol_val["volume_mean_w_m2"].as_f64().unwrap() > 0.0);

        // 4. /api/station/control
        let (st, ctrl_val) = json_post(
            &app,
            "/api/station/control",
            serde_json::json!({
                "design": design,
                "rig_inputs": [rig_primary],
                "policy": { "kind": "static" },
                "constraints": {
                    "min_diffuse_well_fraction": 0.08,
                    "min_michelson_contrast": 0.25,
                    "max_glare_ratio_gamma": 0.65,
                    "max_well_fraction": 0.92,
                    "max_optical_power_w": 40.0,
                    "max_electrical_power_w": 120.0,
                    "exposure_bounds_ms": [0.2, 40.0],
                    "power_penalty_lambda": 0.002,
                    "pwm_bits": 10
                }
            }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        let control_sol: ControlSolution = serde_json::from_value(ctrl_val).unwrap();
        assert!(control_sol.feasible);

        // 5. /api/station/replay/export
        let (st, rep_val) = json_post(
            &app,
            "/api/station/replay/export",
            serde_json::json!({
                "design": design,
                "control_solution": control_sol,
                "constraints": ControlConstraints::default()
            }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert!(!rep_val["records"].as_array().unwrap().is_empty());

        // 6. /api/station/optimize/start + status poll + cancel
        let (st, start_val) = json_post(
            &app,
            "/api/station/optimize/start",
            serde_json::json!({
                "envelope": envelope,
                "rig_inputs": [rig_primary],
                "candidate_families": ["annular_bowl"],
                "max_evaluations_per_family": 2,
                "verify_finalists": 1
            }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        let job_id = start_val["job_id"].as_str().unwrap().to_string();

        let (st, cancel_val) = json_post(
            &app,
            &format!("/api/station/optimize/{job_id}/cancel"),
            serde_json::json!({}),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert_eq!(cancel_val["status"], "cancelling");

        let resp = app
            .clone()
            .oneshot(
                Request::get(format!("/api/station/optimize/{job_id}"))
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(resp.status(), StatusCode::OK);

        // 7. /api/station/verify (detector report only for fast smoke test)
        let (st, verify_val) = json_post(
            &app,
            "/api/station/verify",
            serde_json::json!({
                "rig_input": rig_primary,
                "design": design,
                "control_solution": control_sol,
                "pose_indices": [0],
                "render_options": {
                    "supersample": 1,
                    "add_noise": false,
                    "seed": 42,
                    "apply_psf": false,
                    "apply_cover_parallax": false
                },
                "noise_trials": 1,
                "run_calibration_roundtrip": false
            }),
        )
        .await;
        assert_eq!(st, StatusCode::OK);
        assert!(
            verify_val["detector_report"]["overall_completeness"]
                .as_f64()
                .is_some()
        );
    }

    #[cfg(feature = "embed-web")]
    #[tokio::test]
    async fn embedded_web_assets_serve_index_html() {
        let app = build_router(None);
        let resp = app
            .oneshot(Request::get("/").body(Body::empty()).unwrap())
            .await
            .unwrap();
        assert_eq!(resp.status(), StatusCode::OK);
        let body = axum::body::to_bytes(resp.into_body(), 1024 * 1024)
            .await
            .unwrap();
        let html = String::from_utf8_lossy(&body);
        assert!(html.contains("<html") || html.contains("<!doctype html"));
    }
}
