use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::camera::CameraSpec;
use crate::error::CoreError;
use crate::geometry::Pose3;
use crate::radiometry::{IrradianceSummary, compute_target_irradiance};
use crate::scene::SceneConfig;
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
