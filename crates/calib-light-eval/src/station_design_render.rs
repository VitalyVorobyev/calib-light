//! Rendering and detection of the station-design study: one view under one light map, and every
//! view under clean light.

use calib_light_core::station_design::{
    DesignRig, DisplayPanel, LightMapOptions, StationDesign, feature_radius_m, station_view_map,
};
use calib_light_core::{
    CameraSpec, CompiledPattern, IlluminationLayer, LightingLayout, PoseSweepConfig, RenderOptions,
    SCENE_SCHEMA_VERSION, SceneConfig, TargetIlluminationMap, TargetMaterial, TargetSpec,
    render_camera_image_with_illumination,
};
use rayon::prelude::*;

use crate::station_design_eval::{DesignEvalOptions, DesignStudyInputs, DetectionStats, ViewIndex};
use crate::{EvalError, evaluate_synthetic_image};

/// A detection further than this from its feature (px) is a wrong identity, not an error.
const GROSS_ERROR_PX: f64 = 1.0;

fn view_seed(base: u64, parts: &[&str], trial: usize) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325_u64 ^ base;
    for part in parts {
        for b in part.bytes().chain(std::iter::once(0xff)) {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
    }
    h ^ (trial as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15)
}

/// Scene of one rig and pattern in the dark: the light comes from illumination maps.
fn dark_scene(rig: &DesignRig, pattern: usize, panel: &DisplayPanel) -> SceneConfig {
    let mut lighting = LightingLayout::default();
    lighting.ambient.irradiance_w_m2.value = 0.0;
    SceneConfig {
        schema_version: SCENE_SCHEMA_VERSION,
        name: rig.id.clone(),
        description: String::new(),
        rig: rig.rig.clone(),
        target: TargetSpec {
            width_m: panel.active_m[0],
            height_m: panel.active_m[1],
            material: TargetMaterial::e_ink_reflective_default(),
            pattern: rig.patterns[pattern].pattern.clone(),
        },
        lighting,
        active_pose: calib_light_core::Pose3::identity(),
        pose_sweep: PoseSweepConfig::Explicit { poses: Vec::new() },
    }
}

/// Everything fixed for the views of one `(rig, pattern)`.
pub(crate) struct PatternContext {
    pub(crate) scene: SceneConfig,
    pub(crate) compiled: CompiledPattern,
    pub(crate) feature_radius_m: f64,
}

pub(crate) fn contexts(
    inputs: &DesignStudyInputs,
    panel: &DisplayPanel,
) -> Result<Vec<Vec<PatternContext>>, EvalError> {
    inputs
        .rigs
        .iter()
        .map(|rig| {
            (0..rig.patterns.len())
                .map(|k| {
                    Ok(PatternContext {
                        scene: dark_scene(rig, k, panel),
                        compiled: rig.patterns[k].pattern.compile()?,
                        feature_radius_m: feature_radius_m(&rig.patterns[k].pattern),
                    })
                })
                .collect()
        })
        .collect()
}

/// Render `map` at `exposure_ms` for every trial and run the detector.
pub(crate) fn detect(
    inputs: &DesignStudyInputs,
    ctx: &PatternContext,
    view: ViewIndex,
    map: &TargetIlluminationMap,
    exposure_ms: f64,
    opts: &DesignEvalOptions,
) -> Result<DetectionStats, EvalError> {
    let rig = &inputs.rigs[view.rig];
    let pose = &inputs.poses[view.pose];
    let mut camera: CameraSpec = rig.rig.cameras[view.camera].clone();
    camera.exposure_ms = exposure_ms;
    let trials = opts.noise_trials.max(1);
    let mut stats = DetectionStats::default();
    let mut errors: Vec<[f64; 2]> = Vec::new();
    for trial in 0..trials {
        let render = RenderOptions {
            supersample: opts.supersample.clamp(1, 4),
            add_noise: true,
            seed: view_seed(
                opts.seed,
                &[
                    &rig.id,
                    &rig.patterns[view.pattern].id,
                    &pose.id,
                    &camera.id,
                ],
                trial,
            ),
            apply_psf: true,
            apply_cover_parallax: false,
        };
        let image = render_camera_image_with_illumination(
            &ctx.scene,
            &ctx.compiled,
            &camera,
            &pose.station_se3_target,
            &render,
            map,
        )?;
        let report = evaluate_synthetic_image(&image, &rig.patterns[view.pattern].pattern)?;
        stats.expected = report.expected_visible_count;
        stats.saturated_fraction = stats
            .saturated_fraction
            .max(image.metrics.saturated_fraction);
        for m in &report.matches {
            if m.radial_error_px > GROSS_ERROR_PX {
                stats.gross += 1;
            } else {
                errors.push(m.error_px);
            }
        }
    }
    stats.matched = errors.len() as f64 / trials as f64;
    if !errors.is_empty() {
        let n = errors.len() as f64;
        stats.mean_error_px = [
            errors.iter().map(|e| e[0]).sum::<f64>() / n,
            errors.iter().map(|e| e[1]).sum::<f64>() / n,
        ];
        stats.rms_px = (errors
            .iter()
            .map(|e| e[0] * e[0] + e[1] * e[1])
            .sum::<f64>()
            / n)
            .sqrt();
    }
    Ok(stats)
}

/// Station without emitters: its view map carries only the camera's response.
fn dark_station() -> StationDesign {
    let mut station = StationDesign::diffuser_table(0.1, 0.2, 0.0, 0.0);
    station.emitters.clear();
    station
}

/// Detector result of every view under clean light: uniform, glare-free, the white ink at the
/// well-fill target at the median node of the view, the black ink in the panel's own ratio.
///
/// # Errors
/// A render or detector failure.
pub fn reference_detections(
    inputs: &DesignStudyInputs,
    panel: &DisplayPanel,
    wavelength_nm: f64,
    opts: &DesignEvalOptions,
) -> Result<Vec<DetectionStats>, EvalError> {
    let ctxs = contexts(inputs, panel)?;
    let ratio = panel.diffuse_factor(panel.ink_black.value.sample(wavelength_nm), 1.0)
        / panel.diffuse_factor(panel.ink_white.value.sample(wavelength_nm), 1.0);
    let map = TargetIlluminationMap {
        nx: 2,
        ny: 2,
        width_m: panel.active_m[0],
        height_m: panel.active_m[1],
        layers: vec![IlluminationLayer {
            wavelength_nm,
            white_diffuse: vec![1.0; 4],
            black_diffuse: vec![ratio; 4],
            specular: vec![0.0; 4],
        }],
    };
    let dark = dark_station().at_wavelength(wavelength_nm);
    let coarse = LightMapOptions {
        node_step_m: 0.004,
        ..opts.map
    };
    inputs
        .views()
        .par_iter()
        .map(|&view| {
            let rig = &inputs.rigs[view.rig];
            let camera = &rig.rig.cameras[view.camera];
            let pose = &inputs.poses[view.pose];
            let response = station_view_map(
                &dark,
                panel,
                &pose.station_se3_target,
                &rig.rig,
                camera,
                &coarse,
            );
            let mut gains: Vec<f64> = response
                .gain_e_per_ms
                .into_iter()
                .filter(|g| *g > 0.0)
                .collect();
            if gains.is_empty() {
                return Ok(DetectionStats::default());
            }
            gains.sort_by(f64::total_cmp);
            let exposure_ms = opts.well_fill * camera.full_well_e.value / gains[gains.len() / 2];
            detect(
                inputs,
                &ctxs[view.rig][view.pattern],
                view,
                &map,
                exposure_ms,
                opts,
            )
        })
        .collect()
}
