use std::collections::BTreeMap;
use std::time::Instant;

use rand::rngs::StdRng;
use rand::{RngExt, SeedableRng};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::camera::CameraSpec;
use crate::error::CoreError;
use crate::geometry::Pose3;
use crate::radiometry::{IrradianceSummary, compute_target_irradiance};
use crate::scene::SceneConfig;
use crate::source::{
    AimMode, LayoutGeneratorParams, LayoutKind, LightingLayout, MountFrame, OpticalModifier,
    PolarizationState, generate_layout,
};
use crate::suite::{
    CalibrationSetupItem, SuiteEvalRequest, SuiteThresholds, evaluate_lighting_suite,
    evaluate_scene_fast_proxy,
};
use crate::synth::{RenderOptions, render_camera_image};

/// Result of per-group LED power optimization for target irradiance uniformity.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GroupOptimizationResult {
    pub group_scales: BTreeMap<String, f64>,
    pub before: IrradianceSummary,
    pub after: IrradianceSummary,
    pub total_power_w: f64,
    pub iterations: usize,
}

/// Result of automatic camera exposure solver targeting a target fraction of full-well capacity.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AutoExposeResult {
    pub exposure_ms: f64,
    pub predicted_white_dn: f64,
    pub target_white_dn: f64,
    pub saturated_fraction: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub filter_pass_warning: Option<String>,
}

fn eval_weighted_summary(
    group_grids: &[(&String, &[f64])],
    weights: &[f64],
    n_cells: usize,
) -> IrradianceSummary {
    let mut combined = vec![0.0_f64; n_cells];
    for ((_, grid), &w) in group_grids.iter().zip(weights.iter()) {
        for i in 0..n_cells {
            combined[i] += w * grid[i];
        }
    }
    IrradianceSummary::from_slice(&combined)
}

fn renormalize_power(weights: &mut [f64], base_powers: &[f64], target_power: f64) {
    if target_power <= 1e-12 {
        return;
    }
    let cur_power: f64 = weights
        .iter()
        .zip(base_powers.iter())
        .map(|(w, p)| w * p)
        .sum();
    if cur_power > 1e-12 {
        let factor = target_power / cur_power;
        for w in weights.iter_mut() {
            *w = (*w * factor).clamp(0.05, 4.0);
        }
    }
}

/// Optimize per-group LED scale multipliers using exact linear superposition to minimize
/// target irradiance coefficient of variation (`std_dev / mean`).
pub fn optimize_group_scales(
    scene: &SceneConfig,
    pose: &Pose3,
    nx: usize,
    ny: usize,
    preserve_total_power: bool,
) -> GroupOptimizationResult {
    let before_grid = compute_target_irradiance(scene, pose, nx, ny);
    let mut base_scene = scene.clone();
    base_scene.lighting.group_scales.clear();
    let unit_grid = compute_target_irradiance(&base_scene, pose, nx, ny);

    let group_ids: Vec<String> = unit_grid.per_group_w_m2.keys().cloned().collect();
    if group_ids.len() <= 1 {
        return GroupOptimizationResult {
            group_scales: scene.lighting.group_scales.clone(),
            before: before_grid.summary,
            after: before_grid.summary,
            total_power_w: before_grid.total_optical_power_w,
            iterations: 0,
        };
    }

    let n_cells = unit_grid.values_w_m2.len();
    let group_grids: Vec<(&String, &[f64])> = unit_grid
        .per_group_w_m2
        .iter()
        .map(|(k, v)| (k, v.as_slice()))
        .collect();

    let mut base_powers = vec![0.0_f64; group_ids.len()];
    for src in &scene.lighting.sources {
        if !src.enabled {
            continue;
        }
        if let Some(pos) = group_ids.iter().position(|g| g == &src.group_id) {
            base_powers[pos] += src.optical_power_w.value.max(0.0);
        }
    }

    let mut weights: Vec<f64> = group_ids
        .iter()
        .map(|g| {
            scene
                .lighting
                .group_scales
                .get(g)
                .copied()
                .unwrap_or(1.0)
                .clamp(0.05, 3.0)
        })
        .collect();

    let target_power: f64 = weights
        .iter()
        .zip(base_powers.iter())
        .map(|(w, p)| w * p)
        .sum();

    let objective = |w: &[f64]| -> f64 {
        let s = eval_weighted_summary(&group_grids, w, n_cells);
        if s.mean_w_m2 <= 1e-12 {
            1e9
        } else {
            // Minimize CV with mild penalty on worst min/max drop
            s.cv + 0.15 * (1.0 - s.uniformity_min_over_max)
        }
    };

    let iterations = 36;
    let mut best_obj = objective(&weights);

    for iter in 0..iterations {
        let step_scale = 0.55 * 0.92_f64.powi(iter as i32);
        for g_idx in 0..group_ids.len() {
            let orig = weights[g_idx];
            let mut best_g = orig;
            for dir in [-1.0, -0.5, 0.5, 1.0] {
                let mut cand = weights.clone();
                cand[g_idx] = (orig + dir * step_scale).clamp(0.05, 3.0);
                if preserve_total_power {
                    renormalize_power(&mut cand, &base_powers, target_power);
                }
                let val = objective(&cand);
                if val + 1e-9 < best_obj {
                    best_obj = val;
                    best_g = cand[g_idx];
                    weights = cand;
                }
            }
            if (best_g - orig).abs() < 1e-9 {
                weights[g_idx] = orig;
            }
        }
    }

    if preserve_total_power {
        renormalize_power(&mut weights, &base_powers, target_power);
    }

    let mut group_scales = BTreeMap::new();
    let mut total_power_w = 0.0;
    for (idx, gid) in group_ids.into_iter().enumerate() {
        let rounded = (weights[idx] * 1000.0).round() / 1000.0;
        group_scales.insert(gid, rounded);
        total_power_w += rounded * base_powers[idx];
    }

    let after = eval_weighted_summary(&group_grids, &weights, n_cells);
    GroupOptimizationResult {
        group_scales,
        before: before_grid.summary,
        after,
        total_power_w,
        iterations,
    }
}

/// Inspect active LED wavelengths against a camera's optical bandpass filter and return a warning
/// if all enabled LEDs are heavily attenuated (`< 10%` transmission).
pub fn check_filter_led_mismatch(scene: &SceneConfig, camera: &CameraSpec) -> Option<String> {
    let enabled: Vec<_> = scene
        .lighting
        .sources
        .iter()
        .filter(|s| s.enabled && scene.lighting.effective_power_w(s) > 0.0)
        .collect();
    if enabled.is_empty() {
        return Some("No active LEDs enabled in the scene.".to_string());
    }
    let max_pass = enabled
        .iter()
        .map(|s| camera.filter.transmission(s.wavelength_nm))
        .fold(0.0_f64, f64::max);
    if max_pass < 0.10 {
        let led_wl = enabled[0].wavelength_nm;
        return Some(format!(
            "Active LEDs ({led_wl:.0} nm) are blocked by camera bandpass filter ({:.1}% transmission).",
            max_pass * 100.0
        ));
    }
    None
}

/// Solve for an exposure duration (ms) that places mean white target signal near
/// `target_fraction` (default `0.70`) of ADC dynamic range above black level without saturation.
pub fn suggest_camera_exposure(
    scene: &SceneConfig,
    camera: &CameraSpec,
    pose: &Pose3,
    target_fraction: f64,
) -> Result<AutoExposeResult, CoreError> {
    let target_frac = target_fraction.clamp(0.15, 0.90);
    let max_dn = f64::from(camera.max_dn());
    let black_lvl = camera.black_level_dn.clamp(0.0, max_dn * 0.5);
    let target_white_dn = black_lvl + target_frac * (max_dn - black_lvl);
    let warning = check_filter_led_mismatch(scene, camera);

    let compiled = scene.target.pattern.compile()?;
    let opts = RenderOptions {
        supersample: 1,
        add_noise: false,
        seed: 1,
        apply_psf: false,
        apply_cover_parallax: false,
    };

    let mut probe_cam = camera.clone();
    let mut exp_ms = camera.exposure_ms.clamp(0.05, 50.0);

    // Up to 3 fast linear-scaling probes handle saturated or near-zero initial exposures.
    for _ in 0..3 {
        probe_cam.exposure_ms = exp_ms;
        let synth = render_camera_image(scene, &compiled, &probe_cam, pose, &opts)?;
        let usable = (synth.metrics.white_mean_dn - black_lvl).max(0.0);
        if synth.metrics.saturated_fraction > 0.05 {
            exp_ms = (exp_ms * 0.25).clamp(0.05, 50.0);
            continue;
        }
        if usable <= 0.5 {
            exp_ms = (exp_ms * 8.0).clamp(0.05, 50.0);
            continue;
        }
        let desired_usable = target_white_dn - black_lvl;
        let next_exp = (exp_ms * (desired_usable / usable)).clamp(0.05, 50.0);
        if (next_exp - exp_ms).abs() / exp_ms.max(1e-6) < 0.05 {
            exp_ms = next_exp;
            break;
        }
        exp_ms = next_exp;
    }

    let rounded_exp = (exp_ms * 100.0).round() / 100.0;
    probe_cam.exposure_ms = rounded_exp;
    let final_synth = render_camera_image(scene, &compiled, &probe_cam, pose, &opts)?;

    Ok(AutoExposeResult {
        exposure_ms: rounded_exp,
        predicted_white_dn: final_synth.metrics.white_mean_dn,
        target_white_dn,
        saturated_fraction: final_synth.metrics.saturated_fraction,
        filter_pass_warning: warning,
    })
}

// ============================================================================
// Multi-Objective Lighting System Optimizer
// ============================================================================

/// High-level preset profiles for system optimization weights.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum ObjectivePreset {
    #[default]
    Balanced,
    MinimizeGlare,
    MaximizeUniformity,
    LowPower,
    Custom,
}

/// Multi-objective cost function weights and budget constraints.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OptimizationObjective {
    #[serde(default)]
    pub preset: ObjectivePreset,
    #[serde(default = "default_w_contrast")]
    pub w_contrast: f64,
    #[serde(default = "default_w_glare")]
    pub w_glare: f64,
    #[serde(default = "default_w_saturation")]
    pub w_saturation: f64,
    #[serde(default = "default_w_uniformity")]
    pub w_uniformity: f64,
    #[serde(default = "default_w_crlb")]
    pub w_crlb: f64,
    #[serde(default = "default_w_power")]
    pub w_power: f64,
    /// Blend between weighted-mean (`0.0`) and minimax worst-case (`1.0`).
    #[serde(default = "default_worst_blend")]
    pub w_worst_case_blend: f64,
    #[serde(default = "default_power_budget")]
    pub power_budget_w: f64,
}

fn default_w_contrast() -> f64 {
    1.0
}
fn default_w_glare() -> f64 {
    1.2
}
fn default_w_saturation() -> f64 {
    1.5
}
fn default_w_uniformity() -> f64 {
    0.8
}
fn default_w_crlb() -> f64 {
    0.6
}
fn default_w_power() -> f64 {
    0.15
}
fn default_worst_blend() -> f64 {
    0.65
}
fn default_power_budget() -> f64 {
    8.0
}

impl Default for OptimizationObjective {
    fn default() -> Self {
        Self::from_preset(ObjectivePreset::Balanced)
    }
}

impl OptimizationObjective {
    pub fn from_preset(preset: ObjectivePreset) -> Self {
        match preset {
            ObjectivePreset::Balanced | ObjectivePreset::Custom => Self {
                preset,
                w_contrast: 1.0,
                w_glare: 1.2,
                w_saturation: 1.5,
                w_uniformity: 0.8,
                w_crlb: 0.6,
                w_power: 0.15,
                w_worst_case_blend: 0.65,
                power_budget_w: 8.0,
            },
            ObjectivePreset::MinimizeGlare => Self {
                preset,
                w_contrast: 0.9,
                w_glare: 3.0,
                w_saturation: 2.0,
                w_uniformity: 0.5,
                w_crlb: 0.5,
                w_power: 0.10,
                w_worst_case_blend: 0.80,
                power_budget_w: 8.0,
            },
            ObjectivePreset::MaximizeUniformity => Self {
                preset,
                w_contrast: 0.8,
                w_glare: 0.8,
                w_saturation: 1.2,
                w_uniformity: 2.8,
                w_crlb: 0.5,
                w_power: 0.10,
                w_worst_case_blend: 0.75,
                power_budget_w: 8.0,
            },
            ObjectivePreset::LowPower => Self {
                preset,
                w_contrast: 0.9,
                w_glare: 1.0,
                w_saturation: 1.4,
                w_uniformity: 0.6,
                w_crlb: 0.6,
                w_power: 1.4,
                w_worst_case_blend: 0.55,
                power_budget_w: 4.0,
            },
        }
    }
}

/// Decision variable bounds (`None` keeps the parameter fixed at its current value).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct OptimizationVariables {
    #[serde(default)]
    pub radius_m: Option<[f64; 2]>,
    #[serde(default)]
    pub z_m: Option<[f64; 2]>,
    #[serde(default)]
    pub fwhm_deg: Option<[f64; 2]>,
    #[serde(default)]
    pub tilt_ry_deg: Option<[f64; 2]>,
    #[serde(default)]
    pub tilt_rx_deg: Option<[f64; 2]>,
    #[serde(default)]
    pub rotate_rz_deg: Option<[f64; 2]>,
    #[serde(default)]
    pub total_power_w: Option<[f64; 2]>,
    #[serde(default)]
    pub optimize_group_scales: bool,
    #[serde(default)]
    pub diffuser_haze: Option<[f64; 2]>,
    #[serde(default)]
    pub candidate_layout_kinds: Vec<LayoutKind>,
}

/// Global/local search algorithm.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum OptimizerAlgorithm {
    /// Parallel Latin-Hypercube global search followed by bounded Nelder-Mead local polish.
    #[default]
    HybridGlobalLocal,
    /// Parallel population-based `DE/rand/1/bin` Differential Evolution.
    DifferentialEvolution,
    /// Deterministic local coordinate pattern search around the current layout.
    CoordinateSearch,
}

/// Optimization scope: single calibration scene or shared-light multi-device fleet.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum OptimizationTarget {
    SingleScene {
        scene: Box<SceneConfig>,
        #[serde(default)]
        auto_expose: bool,
    },
    DeviceFleet {
        setups: Vec<CalibrationSetupItem>,
        shared_lighting: Box<LightingLayout>,
        #[serde(default = "default_true_opt")]
        auto_expose_per_device: bool,
    },
}

fn default_true_opt() -> bool {
    true
}

/// Request payload for [`optimize_lighting_system`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SystemOptimizationRequest {
    pub target: OptimizationTarget,
    #[serde(default)]
    pub objective: OptimizationObjective,
    #[serde(default)]
    pub variables: OptimizationVariables,
    #[serde(default)]
    pub algorithm: OptimizerAlgorithm,
    #[serde(default = "default_max_evals")]
    pub max_evaluations: usize,
    #[serde(default = "default_seed")]
    pub seed: u64,
}

fn default_max_evals() -> usize {
    120
}
fn default_seed() -> u64 {
    42
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OptHistoryPoint {
    pub eval_index: usize,
    pub best_loss: f64,
    pub candidate_loss: f64,
    pub best_score_0_100: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OptimizedParamDelta {
    pub name: String,
    pub unit: String,
    pub before: f64,
    pub after: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FastMetricSnapshot {
    pub score_0_100: f64,
    pub total_power_w: f64,
    pub worst_contrast: f64,
    pub mean_contrast: f64,
    pub worst_uniformity: f64,
    pub worst_glare_p95: f64,
    pub mean_glare_p95: f64,
    pub worst_saturation: f64,
    pub worst_crlb_px: f64,
    pub worst_snr: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParetoPoint {
    pub eval_index: usize,
    pub score_0_100: f64,
    pub worst_contrast: f64,
    pub worst_glare_p95: f64,
    pub total_power_w: f64,
    pub lighting: LightingLayout,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SystemOptimizationResult {
    pub algorithm: OptimizerAlgorithm,
    pub chosen_layout_kind: LayoutKind,
    pub optimized_lighting: LightingLayout,
    pub before_loss: f64,
    pub after_loss: f64,
    pub before_metrics: FastMetricSnapshot,
    pub after_metrics: FastMetricSnapshot,
    pub evaluations_run: usize,
    pub elapsed_ms: u64,
    pub history: Vec<OptHistoryPoint>,
    pub parameter_summary: Vec<OptimizedParamDelta>,
    #[serde(default)]
    pub pareto_front: Vec<ParetoPoint>,
}

fn infer_layout_params(lighting: &LightingLayout, fallback_aim: [f64; 3]) -> LayoutGeneratorParams {
    if let Some(lp) = &lighting.layout_params {
        return lp.clone();
    }
    let count = lighting.sources.len().max(1);
    let total_w = lighting.total_optical_power_w().max(0.2);
    let first = lighting.sources.first();
    let mount = first.map_or(MountFrame::Rig, |s| s.mount.clone());
    let wavelength_nm = first.map_or(525.0, |s| s.wavelength_nm);
    let polarization = first.map_or(PolarizationState::Unpolarized, |s| s.polarization);
    let fwhm_deg = first.map_or(55.0, |s| s.beam.approx_fwhm_deg());
    let emitter_radius_mm = first.map_or(1.5, |s| s.emitter_radius_mm);
    let z_m = first.map_or(0.02, |s| s.position_m[2]);
    let radius_m = if lighting.sources.is_empty() {
        0.10
    } else {
        lighting
            .sources
            .iter()
            .map(|s| s.position_m[0].hypot(s.position_m[1]))
            .sum::<f64>()
            / (lighting.sources.len() as f64)
    }
    .max(0.02);

    let groups: std::collections::BTreeSet<&str> = lighting
        .sources
        .iter()
        .map(|s| s.group_id.as_str())
        .collect();
    let kind = if mount == MountFrame::Target {
        LayoutKind::TargetMountedRing
    } else if groups.len() >= 4 {
        LayoutKind::FourQuadrant
    } else if groups.len() == 2 {
        LayoutKind::DualBars
    } else {
        LayoutKind::Ring
    };

    LayoutGeneratorParams {
        kind,
        count,
        radius_or_spacing_m: radius_m,
        bar_length_m: 0.16,
        z_m,
        aim_point_m: fallback_aim,
        total_optical_power_w: total_w,
        wavelength_nm,
        fwhm_deg,
        mount,
        polarization,
        aim_mode: AimMode::TargetPoint,
        tilt_rx_deg: 0.0,
        tilt_ry_deg: 0.0,
        rotate_rz_deg: 0.0,
        emitter_radius_mm,
        secondary_wavelength_nm: None,
        secondary_power_fraction: 0.5,
    }
}

#[derive(Clone)]
struct VarSpec {
    name: &'static str,
    unit: &'static str,
    min: f64,
    max: f64,
    initial: f64,
    kind: VarKind,
}

#[derive(Clone, Copy)]
enum VarKind {
    RadiusM,
    ZM,
    FwhmDeg,
    TiltRyDeg,
    TiltRxDeg,
    RotateRzDeg,
    TotalPowerW,
    DiffuserHaze,
}

impl VarSpec {
    fn encode(&self, val: f64) -> f64 {
        let span = (self.max - self.min).max(1e-9);
        ((val - self.min) / span).clamp(0.0, 1.0)
    }

    fn decode(&self, u: f64) -> f64 {
        self.min + u.clamp(0.0, 1.0) * (self.max - self.min)
    }
}

fn build_var_specs(
    vars: &OptimizationVariables,
    base_lp: &LayoutGeneratorParams,
    base_lighting: &LightingLayout,
) -> Vec<VarSpec> {
    let mut out = Vec::new();
    let mut push = |bounds: Option<[f64; 2]>, name, unit, initial: f64, kind| {
        if let Some([a, b]) = bounds {
            let lo = a.min(b);
            let hi = a.max(b);
            if (hi - lo) > 1e-9 {
                out.push(VarSpec {
                    name,
                    unit,
                    min: lo,
                    max: hi,
                    initial: initial.clamp(lo, hi),
                    kind,
                });
            }
        }
    };
    push(
        vars.radius_m,
        "Radius / Spacing",
        "mm",
        base_lp.radius_or_spacing_m,
        VarKind::RadiusM,
    );
    push(vars.z_m, "Z Offset", "mm", base_lp.z_m, VarKind::ZM);
    push(
        vars.fwhm_deg,
        "Beam FWHM",
        "°",
        base_lp.fwhm_deg,
        VarKind::FwhmDeg,
    );
    push(
        vars.tilt_ry_deg,
        "Radial Tilt Ry",
        "°",
        base_lp.tilt_ry_deg,
        VarKind::TiltRyDeg,
    );
    push(
        vars.tilt_rx_deg,
        "Tangential Tilt Rx",
        "°",
        base_lp.tilt_rx_deg,
        VarKind::TiltRxDeg,
    );
    push(
        vars.rotate_rz_deg,
        "Azimuth Rz",
        "°",
        base_lp.rotate_rz_deg,
        VarKind::RotateRzDeg,
    );
    push(
        vars.total_power_w,
        "Total Optical Power",
        "W",
        base_lp.total_optical_power_w,
        VarKind::TotalPowerW,
    );

    if let Some(OpticalModifier::Diffuser { haze_fraction, .. }) = base_lighting
        .modifiers
        .iter()
        .find(|m| matches!(m, OpticalModifier::Diffuser { enabled: true, .. }))
    {
        push(
            vars.diffuser_haze,
            "Diffuser Haze",
            "%",
            *haze_fraction,
            VarKind::DiffuserHaze,
        );
    }
    out
}

fn apply_vector_to_lighting(
    u: &[f64],
    specs: &[VarSpec],
    layout_kind: LayoutKind,
    base_lp: &LayoutGeneratorParams,
    base_lighting: &LightingLayout,
) -> LightingLayout {
    let mut lp = base_lp.clone();
    lp.kind = layout_kind;
    let mut haze_override: Option<f64> = None;

    for (&val_u, spec) in u.iter().zip(specs.iter()) {
        let v = spec.decode(val_u);
        match spec.kind {
            VarKind::RadiusM => lp.radius_or_spacing_m = v,
            VarKind::ZM => lp.z_m = v,
            VarKind::FwhmDeg => lp.fwhm_deg = v,
            VarKind::TiltRyDeg => lp.tilt_ry_deg = v,
            VarKind::TiltRxDeg => lp.tilt_rx_deg = v,
            VarKind::RotateRzDeg => lp.rotate_rz_deg = v,
            VarKind::TotalPowerW => lp.total_optical_power_w = v,
            VarKind::DiffuserHaze => haze_override = Some(v.clamp(0.0, 1.0)),
        }
    }

    let sources = generate_layout(&lp);
    let mut modifiers = base_lighting.modifiers.clone();
    if let Some(haze) = haze_override {
        for m in &mut modifiers {
            if let OpticalModifier::Diffuser {
                enabled: true,
                haze_fraction,
                ..
            } = m
            {
                *haze_fraction = haze;
            }
        }
    }

    LightingLayout {
        sources,
        group_scales: BTreeMap::new(),
        ambient: base_lighting.ambient.clone(),
        layout_params: Some(lp),
        modifiers,
    }
}

fn compute_loss_and_snapshot_single(
    scene: &SceneConfig,
    lighting: &LightingLayout,
    auto_expose: bool,
    obj: &OptimizationObjective,
    grid_n: usize,
) -> Result<(f64, FastMetricSnapshot), CoreError> {
    let mut s = scene.clone();
    s.lighting = lighting.clone();
    let res = evaluate_scene_fast_proxy(&s, auto_expose, 0.70, grid_n, grid_n)?;

    let b = obj.w_worst_case_blend.clamp(0.0, 1.0);
    let eff_contrast = b * res.worst_contrast + (1.0 - b) * res.mean_contrast;
    let eff_glare = b * res.worst_glare_p95 + (1.0 - b) * res.mean_glare_p95;
    let eff_unif =
        b * res.worst_uniformity_min_over_max + (1.0 - b) * res.mean_uniformity_min_over_max;

    let loss_contrast = (1.0 - eff_contrast / 0.55).max(0.0);
    let loss_glare = eff_glare / 0.15 + 2.0 * (eff_glare - 0.15).max(0.0);
    let loss_sat = res.worst_saturation / 0.02 + 5.0 * (res.worst_saturation - 0.02).max(0.0);
    let loss_unif = (1.0 - eff_unif / 0.70).max(0.0);
    let loss_crlb = (res.worst_crlb_px / 0.10).min(4.0);
    let power_w = lighting.total_optical_power_w();
    let loss_power = power_w / obj.power_budget_w.max(0.5);
    let underexpose_pen = if res.worst_usable_signal_dn < 50.0 {
        (50.0 - res.worst_usable_signal_dn) * 0.04
    } else {
        0.0
    };

    let loss = obj.w_contrast * loss_contrast
        + obj.w_glare * loss_glare
        + obj.w_saturation * loss_sat
        + obj.w_uniformity * loss_unif
        + obj.w_crlb * loss_crlb
        + obj.w_power * loss_power
        + underexpose_pen;

    let score_0_100 = 100.0
        * (0.30 * (res.worst_contrast / 0.55).clamp(0.0, 1.0)
            + 0.25 * (1.0 - res.worst_glare_p95 / 0.35).clamp(0.0, 1.0)
            + 0.20 * (1.0 - res.worst_saturation / 0.05).clamp(0.0, 1.0)
            + 0.15 * (res.worst_uniformity_min_over_max / 0.70).clamp(0.0, 1.0)
            + 0.10 * (1.0 - (res.worst_crlb_px - 0.02) / 0.25).clamp(0.0, 1.0))
        * if res.worst_usable_signal_dn < 40.0 {
            0.25
        } else {
            1.0
        };

    Ok((
        loss,
        FastMetricSnapshot {
            score_0_100: score_0_100.clamp(0.0, 100.0),
            total_power_w: power_w,
            worst_contrast: res.worst_contrast,
            mean_contrast: res.mean_contrast,
            worst_uniformity: res.worst_uniformity_min_over_max,
            worst_glare_p95: res.worst_glare_p95,
            mean_glare_p95: res.mean_glare_p95,
            worst_saturation: res.worst_saturation,
            worst_crlb_px: res.worst_crlb_px,
            worst_snr: res.worst_snr,
        },
    ))
}

fn compute_loss_and_snapshot_fleet(
    setups: &[CalibrationSetupItem],
    lighting: &LightingLayout,
    auto_expose_per_device: bool,
    obj: &OptimizationObjective,
) -> Result<(f64, FastMetricSnapshot), CoreError> {
    let suite = evaluate_lighting_suite(&SuiteEvalRequest {
        setups: setups.to_vec(),
        shared_lighting: lighting.clone(),
        auto_expose_per_device,
        target_white_fraction: 0.70,
        use_exact_render: false,
        thresholds: SuiteThresholds::default(),
    })?;

    let b = obj.w_worst_case_blend.clamp(0.0, 1.0);
    let eff_contrast = b * suite.worst_contrast + (1.0 - b) * suite.weighted_contrast;
    let eff_glare = b * suite.worst_glare_p95 + (1.0 - b) * suite.weighted_glare_p95;
    let eff_unif = b * suite.worst_uniformity + (1.0 - b) * suite.weighted_uniformity;
    let eff_crlb = b * suite.worst_crlb_px + (1.0 - b) * suite.weighted_crlb_px;

    let loss_contrast = (1.0 - eff_contrast / 0.55).max(0.0);
    let loss_glare = eff_glare / 0.15 + 2.0 * (eff_glare - 0.15).max(0.0);
    let loss_sat = suite.worst_saturation / 0.02 + 5.0 * (suite.worst_saturation - 0.02).max(0.0);
    let loss_unif = (1.0 - eff_unif / 0.70).max(0.0);
    let loss_crlb = (eff_crlb / 0.10).min(4.0);
    let power_w = lighting.total_optical_power_w();
    let loss_power = power_w / obj.power_budget_w.max(0.5);

    let filter_pen: f64 = suite
        .setups
        .iter()
        .filter(|s| s.filter_warning.is_some())
        .count() as f64
        * 3.0;

    let loss = obj.w_contrast * loss_contrast
        + obj.w_glare * loss_glare
        + obj.w_saturation * loss_sat
        + obj.w_uniformity * loss_unif
        + obj.w_crlb * loss_crlb
        + obj.w_power * loss_power
        + filter_pen;

    Ok((
        loss,
        FastMetricSnapshot {
            score_0_100: suite.fleet_score_0_100,
            total_power_w: power_w,
            worst_contrast: suite.worst_contrast,
            mean_contrast: suite.weighted_contrast,
            worst_uniformity: suite.worst_uniformity,
            worst_glare_p95: suite.worst_glare_p95,
            mean_glare_p95: suite.weighted_glare_p95,
            worst_saturation: suite.worst_saturation,
            worst_crlb_px: suite.worst_crlb_px,
            worst_snr: suite.worst_snr,
        },
    ))
}

fn eval_target_lighting(
    target: &OptimizationTarget,
    lighting: &LightingLayout,
    obj: &OptimizationObjective,
    grid_n: usize,
) -> Result<(f64, FastMetricSnapshot), CoreError> {
    match target {
        OptimizationTarget::SingleScene { scene, auto_expose } => {
            compute_loss_and_snapshot_single(scene, lighting, *auto_expose, obj, grid_n)
        }
        OptimizationTarget::DeviceFleet {
            setups,
            auto_expose_per_device,
            ..
        } => compute_loss_and_snapshot_fleet(setups, lighting, *auto_expose_per_device, obj),
    }
}

/// Optimize LED geometry, symmetrical orientation (`Rx/Ry/Rz`), beam angle, power, and modifier
/// parameters for a single calibration setup or an entire multi-device fleet.
pub fn optimize_lighting_system(
    req: &SystemOptimizationRequest,
) -> Result<SystemOptimizationResult, CoreError> {
    let t0 = Instant::now();
    let max_evals = req.max_evaluations.clamp(12, 400);

    let (base_lighting, fallback_aim) = match &req.target {
        OptimizationTarget::SingleScene { scene, .. } => {
            (scene.lighting.clone(), scene.active_pose.translation)
        }
        OptimizationTarget::DeviceFleet {
            setups,
            shared_lighting,
            ..
        } => {
            let aim = setups
                .iter()
                .find(|s| s.enabled)
                .map_or([0.0, 0.0, 0.25], |s| s.scene.active_pose.translation);
            ((**shared_lighting).clone(), aim)
        }
    };

    let base_lp = infer_layout_params(&base_lighting, fallback_aim);
    let (before_loss, before_metrics) =
        eval_target_lighting(&req.target, &base_lighting, &req.objective, 14)?;

    let specs = build_var_specs(&req.variables, &base_lp, &base_lighting);
    let candidate_kinds = if req.variables.candidate_layout_kinds.is_empty() {
        vec![base_lp.kind]
    } else {
        req.variables.candidate_layout_kinds.clone()
    };

    if specs.is_empty() && candidate_kinds.len() <= 1 && !req.variables.optimize_group_scales {
        return Ok(SystemOptimizationResult {
            algorithm: req.algorithm,
            chosen_layout_kind: base_lp.kind,
            optimized_lighting: base_lighting,
            before_loss,
            after_loss: before_loss,
            before_metrics: before_metrics.clone(),
            after_metrics: before_metrics.clone(),
            evaluations_run: 1,
            elapsed_ms: t0.elapsed().as_millis() as u64,
            history: vec![OptHistoryPoint {
                eval_index: 0,
                best_loss: before_loss,
                candidate_loss: before_loss,
                best_score_0_100: before_metrics.score_0_100,
            }],
            parameter_summary: Vec::new(),
            pareto_front: Vec::new(),
        });
    }

    let mut rng = StdRng::seed_from_u64(req.seed);
    let dim = specs.len();
    let mut history = Vec::new();
    let mut eval_counter = 0_usize;
    let pareto_pool: std::sync::Mutex<Vec<ParetoPoint>> =
        std::sync::Mutex::new(vec![ParetoPoint {
            eval_index: 0,
            score_0_100: before_metrics.score_0_100,
            worst_contrast: before_metrics.worst_contrast,
            worst_glare_p95: before_metrics.worst_glare_p95,
            total_power_w: before_metrics.total_power_w,
            lighting: base_lighting.clone(),
        }]);

    let mut global_best_loss = before_loss;
    let mut global_best_score = before_metrics.score_0_100;
    let mut global_best_kind = base_lp.kind;
    let mut global_best_u: Vec<f64> = specs.iter().map(|s| s.encode(s.initial)).collect();
    let mut global_best_lighting = base_lighting.clone();

    let budget_per_kind = (max_evals / candidate_kinds.len().max(1)).max(8);

    for &kind in &candidate_kinds {
        let eval_vec = |u: &[f64]| -> Result<(f64, FastMetricSnapshot, LightingLayout), CoreError> {
            let clamped: Vec<f64> = u.iter().map(|v| v.clamp(0.0, 1.0)).collect();
            let layout = apply_vector_to_lighting(&clamped, &specs, kind, &base_lp, &base_lighting);
            let (loss, snap) = eval_target_lighting(&req.target, &layout, &req.objective, 10)?;
            if snap.worst_contrast > 0.10
                && let Ok(mut pool) = pareto_pool.lock()
            {
                let idx = pool.len();
                pool.push(ParetoPoint {
                    eval_index: idx,
                    score_0_100: snap.score_0_100,
                    worst_contrast: snap.worst_contrast,
                    worst_glare_p95: snap.worst_glare_p95,
                    total_power_w: snap.total_power_w,
                    lighting: layout.clone(),
                });
            }
            Ok((loss, snap, layout))
        };

        let init_u: Vec<f64> = specs.iter().map(|s| s.encode(s.initial)).collect();
        let (init_loss, init_snap, init_layout) = eval_vec(&init_u)?;
        eval_counter += 1;

        let mut best_u = init_u.clone();
        let mut best_loss = init_loss;
        let mut best_snap = init_snap;
        let mut best_layout = init_layout;

        if best_loss < global_best_loss {
            global_best_loss = best_loss;
            global_best_score = best_snap.score_0_100;
            global_best_kind = kind;
            global_best_u = best_u.clone();
            global_best_lighting = best_layout.clone();
        }
        history.push(OptHistoryPoint {
            eval_index: eval_counter,
            best_loss: global_best_loss,
            candidate_loss: best_loss,
            best_score_0_100: global_best_score,
        });

        if dim == 0 {
            continue;
        }

        let mut remaining = budget_per_kind.saturating_sub(1);

        match req.algorithm {
            OptimizerAlgorithm::HybridGlobalLocal => {
                // Stage 1: Latin-Hypercube global sampling (~55% of budget)
                let n_lhs = ((remaining as f64) * 0.55).round() as usize;
                if n_lhs > 0 {
                    let mut lhs_samples = vec![vec![0.0_f64; dim]; n_lhs];
                    for (d_idx, _) in specs.iter().enumerate() {
                        let mut perm: Vec<usize> = (0..n_lhs).collect();
                        for i in (1..n_lhs).rev() {
                            let j = rng.random_range(0..=i);
                            perm.swap(i, j);
                        }
                        for (s_idx, &bin) in perm.iter().enumerate() {
                            let jitter: f64 = rng.random();
                            lhs_samples[s_idx][d_idx] = ((bin as f64) + jitter) / (n_lhs as f64);
                        }
                    }

                    let batch: Vec<_> = lhs_samples
                        .par_iter()
                        .map(|cand_u| eval_vec(cand_u).map(|r| (cand_u.clone(), r)))
                        .collect::<Result<Vec<_>, _>>()?;

                    for (cand_u, (c_loss, c_snap, c_layout)) in batch {
                        eval_counter += 1;
                        if c_loss < best_loss {
                            best_loss = c_loss;
                            best_u = cand_u;
                            best_snap = c_snap;
                            best_layout = c_layout;
                        }
                        if best_loss < global_best_loss {
                            global_best_loss = best_loss;
                            global_best_score = best_snap.score_0_100;
                            global_best_kind = kind;
                            global_best_u = best_u.clone();
                            global_best_lighting = best_layout.clone();
                        }
                        history.push(OptHistoryPoint {
                            eval_index: eval_counter,
                            best_loss: global_best_loss,
                            candidate_loss: c_loss,
                            best_score_0_100: global_best_score,
                        });
                    }
                    remaining = remaining.saturating_sub(n_lhs);
                }

                // Stage 2: Bounded Nelder-Mead Simplex local polish
                if remaining > dim + 1 {
                    let mut simplex: Vec<(Vec<f64>, f64)> = Vec::with_capacity(dim + 1);
                    simplex.push((best_u.clone(), best_loss));
                    for (d_idx, _) in specs.iter().enumerate() {
                        let mut v = best_u.clone();
                        let delta = if v[d_idx] + 0.12 <= 1.0 { 0.12 } else { -0.12 };
                        v[d_idx] = (v[d_idx] + delta).clamp(0.0, 1.0);
                        let (l, s, ly) = eval_vec(&v)?;
                        eval_counter += 1;
                        remaining = remaining.saturating_sub(1);
                        if l < best_loss {
                            best_loss = l;
                            best_u = v.clone();
                            best_snap = s;
                            best_layout = ly;
                        }
                        if best_loss < global_best_loss {
                            global_best_loss = best_loss;
                            global_best_score = best_snap.score_0_100;
                            global_best_kind = kind;
                            global_best_u = best_u.clone();
                            global_best_lighting = best_layout.clone();
                        }
                        history.push(OptHistoryPoint {
                            eval_index: eval_counter,
                            best_loss: global_best_loss,
                            candidate_loss: l,
                            best_score_0_100: global_best_score,
                        });
                        simplex.push((v, l));
                    }

                    while remaining > 0 {
                        simplex.sort_by(|a, b| a.1.total_cmp(&b.1));
                        let f_best = simplex[0].1;
                        let f_second = simplex[dim - 1].1;
                        let f_worst = simplex[dim].1;

                        let mut centroid = vec![0.0_f64; dim];
                        for (pt, _) in simplex.iter().take(dim) {
                            for j in 0..dim {
                                centroid[j] += pt[j] / (dim as f64);
                            }
                        }
                        let mut x_refl = vec![0.0_f64; dim];
                        for j in 0..dim {
                            x_refl[j] = (centroid[j] + 1.0 * (centroid[j] - simplex[dim].0[j]))
                                .clamp(0.0, 1.0);
                        }
                        let (f_refl, s_refl, ly_refl) = eval_vec(&x_refl)?;
                        eval_counter += 1;
                        remaining = remaining.saturating_sub(1);
                        if f_refl < best_loss {
                            best_loss = f_refl;
                            best_u = x_refl.clone();
                            best_snap = s_refl;
                            best_layout = ly_refl;
                        }
                        if best_loss < global_best_loss {
                            global_best_loss = best_loss;
                            global_best_score = best_snap.score_0_100;
                            global_best_kind = kind;
                            global_best_u = best_u.clone();
                            global_best_lighting = best_layout.clone();
                        }
                        history.push(OptHistoryPoint {
                            eval_index: eval_counter,
                            best_loss: global_best_loss,
                            candidate_loss: f_refl,
                            best_score_0_100: global_best_score,
                        });

                        if f_refl < f_best && remaining > 0 {
                            let mut x_exp = vec![0.0_f64; dim];
                            for j in 0..dim {
                                x_exp[j] =
                                    (centroid[j] + 2.0 * (x_refl[j] - centroid[j])).clamp(0.0, 1.0);
                            }
                            let (f_exp, s_exp, ly_exp) = eval_vec(&x_exp)?;
                            eval_counter += 1;
                            remaining = remaining.saturating_sub(1);
                            if f_exp < f_refl {
                                simplex[dim] = (x_exp.clone(), f_exp);
                                if f_exp < best_loss {
                                    best_loss = f_exp;
                                    best_u = x_exp;
                                    best_snap = s_exp;
                                    best_layout = ly_exp;
                                }
                            } else {
                                simplex[dim] = (x_refl, f_refl);
                            }
                        } else if f_refl < f_second {
                            simplex[dim] = (x_refl, f_refl);
                        } else if remaining > 0 {
                            let mut x_cont = vec![0.0_f64; dim];
                            for j in 0..dim {
                                x_cont[j] = (centroid[j] + 0.5 * (simplex[dim].0[j] - centroid[j]))
                                    .clamp(0.0, 1.0);
                            }
                            let (f_cont, s_cont, ly_cont) = eval_vec(&x_cont)?;
                            eval_counter += 1;
                            remaining = remaining.saturating_sub(1);
                            if f_cont < f_worst {
                                simplex[dim] = (x_cont.clone(), f_cont);
                                if f_cont < best_loss {
                                    best_loss = f_cont;
                                    best_u = x_cont;
                                    best_snap = s_cont;
                                    best_layout = ly_cont;
                                }
                            } else {
                                // Shrink toward best vertex
                                let base_v = simplex[0].0.clone();
                                for item in simplex.iter_mut().skip(1) {
                                    if remaining == 0 {
                                        break;
                                    }
                                    for j in 0..dim {
                                        item.0[j] = (base_v[j] + 0.5 * (item.0[j] - base_v[j]))
                                            .clamp(0.0, 1.0);
                                    }
                                    let (fs, ss, lys) = eval_vec(&item.0)?;
                                    item.1 = fs;
                                    eval_counter += 1;
                                    remaining = remaining.saturating_sub(1);
                                    if fs < best_loss {
                                        best_loss = fs;
                                        best_u = item.0.clone();
                                        best_snap = ss;
                                        best_layout = lys;
                                    }
                                }
                            }
                        } else {
                            break;
                        }
                        if best_loss < global_best_loss {
                            global_best_loss = best_loss;
                            global_best_score = best_snap.score_0_100;
                            global_best_kind = kind;
                            global_best_u = best_u.clone();
                            global_best_lighting = best_layout.clone();
                        }
                    }
                }
            }
            OptimizerAlgorithm::DifferentialEvolution => {
                let pop_size = (dim * 4).clamp(10, 24).min(remaining.max(4));
                let mut pop_u: Vec<Vec<f64>> = Vec::with_capacity(pop_size);
                pop_u.push(best_u.clone());
                for _ in 1..pop_size {
                    let cand: Vec<f64> = (0..dim).map(|_| rng.random::<f64>()).collect();
                    pop_u.push(cand);
                }
                let pop_evals: Vec<_> = pop_u[1..]
                    .par_iter()
                    .map(|u| eval_vec(u))
                    .collect::<Result<Vec<_>, _>>()?;
                let mut pop_loss = Vec::with_capacity(pop_size);
                pop_loss.push(best_loss);
                for (idx, (l, s, ly)) in pop_evals.into_iter().enumerate() {
                    eval_counter += 1;
                    pop_loss.push(l);
                    if l < best_loss {
                        best_loss = l;
                        best_u = pop_u[idx + 1].clone();
                        best_snap = s;
                        best_layout = ly;
                    }
                    if best_loss < global_best_loss {
                        global_best_loss = best_loss;
                        global_best_score = best_snap.score_0_100;
                        global_best_kind = kind;
                        global_best_u = best_u.clone();
                        global_best_lighting = best_layout.clone();
                    }
                    history.push(OptHistoryPoint {
                        eval_index: eval_counter,
                        best_loss: global_best_loss,
                        candidate_loss: l,
                        best_score_0_100: global_best_score,
                    });
                }
                remaining = remaining.saturating_sub(pop_size.saturating_sub(1));

                let f_mut = 0.7;
                let cr = 0.85;
                while remaining >= pop_size && pop_size >= 4 {
                    let mut trials = Vec::with_capacity(pop_size);
                    for i in 0..pop_size {
                        let mut picks = [0_usize; 3];
                        let mut k = 0;
                        while k < 3 {
                            let r = rng.random_range(0..pop_size);
                            if r != i && !picks[..k].contains(&r) {
                                picks[k] = r;
                                k += 1;
                            }
                        }
                        let j_rand = rng.random_range(0..dim);
                        let mut trial = pop_u[i].clone();
                        for j in 0..dim {
                            if rng.random::<f64>() < cr || j == j_rand {
                                trial[j] = (pop_u[picks[0]][j]
                                    + f_mut * (pop_u[picks[1]][j] - pop_u[picks[2]][j]))
                                    .clamp(0.0, 1.0);
                            }
                        }
                        trials.push(trial);
                    }

                    let trial_res: Vec<_> = trials
                        .par_iter()
                        .map(|t| eval_vec(t))
                        .collect::<Result<Vec<_>, _>>()?;
                    for (i, (tl, ts, tly)) in trial_res.into_iter().enumerate() {
                        eval_counter += 1;
                        if tl <= pop_loss[i] {
                            pop_loss[i] = tl;
                            pop_u[i] = trials[i].clone();
                            if tl < best_loss {
                                best_loss = tl;
                                best_u = pop_u[i].clone();
                                best_snap = ts;
                                best_layout = tly;
                            }
                            if best_loss < global_best_loss {
                                global_best_loss = best_loss;
                                global_best_score = best_snap.score_0_100;
                                global_best_kind = kind;
                                global_best_u = best_u.clone();
                                global_best_lighting = best_layout.clone();
                            }
                        }
                        history.push(OptHistoryPoint {
                            eval_index: eval_counter,
                            best_loss: global_best_loss,
                            candidate_loss: tl,
                            best_score_0_100: global_best_score,
                        });
                    }
                    remaining = remaining.saturating_sub(pop_size);
                }
            }
            OptimizerAlgorithm::CoordinateSearch => {
                let mut step = 0.22;
                let mut cur_u = best_u.clone();
                while remaining > 0 && step >= 0.015 {
                    let mut improved = false;
                    for (d_idx, _) in specs.iter().enumerate() {
                        if remaining == 0 {
                            break;
                        }
                        let cands = [
                            {
                                let mut v = cur_u.clone();
                                v[d_idx] = (v[d_idx] + step).clamp(0.0, 1.0);
                                v
                            },
                            {
                                let mut v = cur_u.clone();
                                v[d_idx] = (v[d_idx] - step).clamp(0.0, 1.0);
                                v
                            },
                        ];
                        let take = cands.len().min(remaining);
                        let res: Vec<_> = cands[..take]
                            .par_iter()
                            .map(|u| eval_vec(u).map(|r| (u.clone(), r)))
                            .collect::<Result<Vec<_>, _>>()?;
                        remaining = remaining.saturating_sub(take);
                        for (cu, (cl, cs, cly)) in res {
                            eval_counter += 1;
                            if cl + 1e-8 < best_loss {
                                best_loss = cl;
                                best_u = cu.clone();
                                cur_u = cu;
                                best_snap = cs;
                                best_layout = cly;
                                improved = true;
                            }
                            if best_loss < global_best_loss {
                                global_best_loss = best_loss;
                                global_best_score = best_snap.score_0_100;
                                global_best_kind = kind;
                                global_best_u = best_u.clone();
                                global_best_lighting = best_layout.clone();
                            }
                            history.push(OptHistoryPoint {
                                eval_index: eval_counter,
                                best_loss: global_best_loss,
                                candidate_loss: cl,
                                best_score_0_100: global_best_score,
                            });
                        }
                    }
                    if !improved {
                        step *= 0.55;
                    }
                }
            }
        }
    }

    // Optional final per-group dimmer balance polish on SingleScene targets
    if req.variables.optimize_group_scales
        && let OptimizationTarget::SingleScene { scene, .. } = &req.target
    {
        let mut s_pol = (**scene).clone();
        s_pol.lighting = global_best_lighting.clone();
        let grp_res = optimize_group_scales(&s_pol, &s_pol.active_pose, 24, 24, true);
        if grp_res.group_scales.len() > 1 {
            let mut cand = global_best_lighting.clone();
            cand.group_scales = grp_res.group_scales;
            let (cand_loss, _) = eval_target_lighting(&req.target, &cand, &req.objective, 14)?;
            if cand_loss < global_best_loss {
                global_best_lighting = cand;
            }
        }
    }

    let (after_loss, after_metrics) =
        eval_target_lighting(&req.target, &global_best_lighting, &req.objective, 14)?;

    let mut parameter_summary = Vec::with_capacity(specs.len());
    for (idx, spec) in specs.iter().enumerate() {
        let after_val = spec.decode(global_best_u.get(idx).copied().unwrap_or(0.5));
        let (before_disp, after_disp) = match spec.kind {
            VarKind::RadiusM | VarKind::ZM => (spec.initial * 1000.0, after_val * 1000.0),
            VarKind::DiffuserHaze => (spec.initial * 100.0, after_val * 100.0),
            _ => (spec.initial, after_val),
        };
        parameter_summary.push(OptimizedParamDelta {
            name: spec.name.to_string(),
            unit: spec.unit.to_string(),
            before: before_disp,
            after: after_disp,
        });
    }

    let pareto_front = {
        let pool = pareto_pool.into_inner().unwrap_or_default();
        let mut nd: Vec<ParetoPoint> = Vec::new();
        for (i, cand) in pool.iter().enumerate() {
            let dominated = pool.iter().enumerate().any(|(j, other)| {
                if i == j {
                    return false;
                }
                let no_worse = other.worst_contrast >= cand.worst_contrast - 1e-4
                    && other.worst_glare_p95 <= cand.worst_glare_p95 + 1e-4
                    && other.total_power_w <= cand.total_power_w + 1e-3;
                let strictly_better = other.worst_contrast > cand.worst_contrast + 2e-3
                    || other.worst_glare_p95 < cand.worst_glare_p95 - 2e-3
                    || other.total_power_w < cand.total_power_w - 0.05;
                no_worse && strictly_better
            });
            if !dominated {
                nd.push(cand.clone());
            }
        }
        nd.sort_by(|a, b| a.worst_glare_p95.total_cmp(&b.worst_glare_p95));
        let mut dedup: Vec<ParetoPoint> = Vec::new();
        for pt in nd {
            let near = dedup.iter().any(|prev| {
                (prev.worst_contrast - pt.worst_contrast).abs() < 0.008
                    && (prev.worst_glare_p95 - pt.worst_glare_p95).abs() < 0.008
                    && (prev.total_power_w - pt.total_power_w).abs() < 0.1
            });
            if !near {
                dedup.push(pt);
            }
            if dedup.len() >= 10 {
                break;
            }
        }
        dedup
    };

    Ok(SystemOptimizationResult {
        algorithm: req.algorithm,
        chosen_layout_kind: global_best_kind,
        optimized_lighting: global_best_lighting,
        before_loss,
        after_loss,
        before_metrics,
        after_metrics,
        evaluations_run: eval_counter,
        elapsed_ms: t0.elapsed().as_millis() as u64,
        history,
        parameter_summary,
        pareto_front,
    })
}
