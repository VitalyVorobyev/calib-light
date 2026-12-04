use std::io::Cursor;
use std::path::PathBuf;

use axum::extract::{DefaultBodyLimit, Path};
use axum::http::{StatusCode, header};
use axum::response::{IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use base64::Engine;
use base64::engine::general_purpose::STANDARD as BASE64;
use calib_light_core::{
    AutoExposeResult, BrdfEvalReport, BrdfEvalRequest, CameraImageMetrics, CameraRig, CoreError,
    GroupOptimizationResult, ImportedCalibration, IrradianceGrid, LayoutComparison,
    LayoutGeneratorParams, LightSource, LightingLayout, MaterialPreset, NamedPose, Pose3,
    PoseSweepResult, PresetSummary, ProjectedFeatureGt, RenderOptions, ResolvedModifier3d,
    ResolvedSource, RigGeneratorParams, SceneConfig, SensorTemplate, SensorTilt, SuiteEvalRequest,
    SuiteIntegralMetrics, SystemOptimizationRequest, SystemOptimizationResult, compare_layouts,
    compute_target_irradiance, evaluate_lighting_suite, evaluate_pose_sweep, generate_camera_rig,
    generate_layout, get_preset, import_vision_calibration_json, list_material_presets,
    list_presets, optimize_group_scales, optimize_lighting_system, render_camera_image,
    resolve_world_lighting, suggest_camera_exposure, sweep_to_csv,
};
use calib_light_eval::{
    DetectorEvalReport, EvalError, SweepDetectorSummary, evaluate_sweep_detectors,
    evaluate_synthetic_image,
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
        &req.scene.rig.rig_se3_world,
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
                Pose3::from_isometry(&cam.world_se3_cam(&req.scene.rig.rig_se3_world));
            let (has_scheimpflug, tilt_x_deg, tilt_y_deg) = match cam.sensor_tilt {
                SensorTilt::Identity => (false, 0.0, 0.0),
                SensorTilt::Scheimpflug {
                    tilt_x_rad,
                    tilt_y_rad,
                } => (true, tilt_x_rad.to_degrees(), tilt_y_rad.to_degrees()),
            };
            let (_, posf_normal_cam, posf_tilt_deg) = cam.posf_plane_cam();
            let (
                (dof_near_center_cam, dof_near_normal_cam),
                (dof_far_center_cam, dof_far_normal_cam),
            ) = cam.dof_wedge_planes_cam();
            let (dof_near_m, dof_far_raw) =
                cam.on_axis_dof_bounds_m(cam.dof_model.coc_criterion_px);
            let dof_far_m = if dof_far_raw.is_finite() && dof_far_raw <= 100.0 {
                Some(dof_far_raw)
            } else {
                None
            };
            Camera3dInfo {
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
                diffraction_sigma_px: cam.diffraction_sigma_px(dom_wl_nm),
                dof_near_center_cam,
                dof_near_normal_cam,
                dof_far_center_cam,
                dof_far_normal_cam,
                coc_criterion_px: cam.dof_model.coc_criterion_px,
            }
        })
        .collect();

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

fn encode_gray_png_base64(gray_u8: &[u8], width: u32, height: u32) -> Result<String, ApiError> {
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
}

#[derive(Serialize)]
pub struct OptimizeVerifyDetectorResponse {
    pub camera_id: String,
    pub before_metrics: CameraImageMetrics,
    pub after_metrics: CameraImageMetrics,
    pub before_detector: DetectorEvalReport,
    pub after_detector: DetectorEvalReport,
}

async fn system_optimize(
    Json(req): Json<SystemOptimizationRequest>,
) -> Result<Json<SystemOptimizationResult>, ApiError> {
    Ok(Json(optimize_lighting_system(&req)?))
}

async fn optimize_verify_detector(
    Json(req): Json<OptimizeVerifyDetectorRequest>,
) -> Result<Json<OptimizeVerifyDetectorResponse>, ApiError> {
    let cam_before = select_camera(&req.scene, req.camera_id.as_deref())?;
    let mut after_scene = req.scene.clone();
    after_scene.lighting = req.optimized_lighting;
    let cam_after = select_camera(&after_scene, req.camera_id.as_deref())?;
    let compiled = req.scene.target.pattern.compile()?;
    let opts = RenderOptions {
        supersample: 2,
        add_noise: false,
        seed: 42,
        apply_psf: true,
        apply_cover_parallax: false,
    };
    let synth_before = render_camera_image(
        &req.scene,
        &compiled,
        cam_before,
        &req.scene.active_pose,
        &opts,
    )?;
    let synth_after = render_camera_image(
        &after_scene,
        &compiled,
        cam_after,
        &after_scene.active_pose,
        &opts,
    )?;
    let before_detector = evaluate_synthetic_image(&synth_before, &req.scene.target.pattern)?;
    let after_detector = evaluate_synthetic_image(&synth_after, &after_scene.target.pattern)?;
    Ok(Json(OptimizeVerifyDetectorResponse {
        camera_id: cam_before.id.clone(),
        before_metrics: synth_before.metrics,
        after_metrics: synth_after.metrics,
        before_detector,
        after_detector,
    }))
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
        .route("/api/export/csv", post(export_csv));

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
        let val: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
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
        assert_eq!(presets.len(), 4);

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
        assert_eq!(mats.len(), 5);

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
