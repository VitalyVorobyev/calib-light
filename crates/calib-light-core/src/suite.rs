use std::time::Instant;

use etendue_radiometry::readout;
use nalgebra::{Point3, Vector3};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::camera::CameraSpec;
use crate::error::CoreError;
use crate::geometry::NamedPose;
use crate::metrics::evaluate_pose_sweep;
use crate::optics::CameraBlur;
use crate::optimize::{check_filter_led_mismatch, suggest_camera_exposure};
use crate::radiometry::{
    IrradianceSummary, evaluate_surface_electrons_with_baffles, source_irradiance_at_with_baffles,
};
use crate::scene::SceneConfig;
use crate::source::{LightingLayout, resolve_world_lighting};
use crate::synth::RenderOptions;

/// Single calibration device / setup entry in a multi-device suite evaluation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CalibrationSetupItem {
    pub id: String,
    pub name: String,
    #[serde(default = "default_weight")]
    pub weight: f64,
    #[serde(default = "default_true")]
    pub enabled: bool,
    pub scene: SceneConfig,
}

fn default_weight() -> f64 {
    1.0
}

fn default_true() -> bool {
    true
}

/// Pass/fail engineering thresholds for multi-setup evaluation.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SuiteThresholds {
    #[serde(default = "default_min_contrast")]
    pub min_contrast: f64,
    #[serde(default = "default_max_glare_p95")]
    pub max_glare_p95: f64,
    #[serde(default = "default_max_saturation")]
    pub max_saturation: f64,
    #[serde(default = "default_min_uniformity")]
    pub min_uniformity: f64,
    #[serde(default = "default_max_crlb_px")]
    pub max_crlb_px: f64,
    #[serde(default = "default_min_snr")]
    pub min_snr: f64,
    #[serde(default = "default_max_exposure_ms")]
    pub max_exposure_ms: f64,
}

fn default_min_contrast() -> f64 {
    0.35
}
fn default_max_glare_p95() -> f64 {
    0.18
}
fn default_max_saturation() -> f64 {
    0.02
}
fn default_min_uniformity() -> f64 {
    0.45
}
fn default_max_crlb_px() -> f64 {
    0.15
}
fn default_min_snr() -> f64 {
    15.0
}
fn default_max_exposure_ms() -> f64 {
    15.0
}

impl Default for SuiteThresholds {
    fn default() -> Self {
        Self {
            min_contrast: default_min_contrast(),
            max_glare_p95: default_max_glare_p95(),
            max_saturation: default_max_saturation(),
            min_uniformity: default_min_uniformity(),
            max_crlb_px: default_max_crlb_px(),
            min_snr: default_min_snr(),
            max_exposure_ms: default_max_exposure_ms(),
        }
    }
}

/// Request to evaluate one shared [`LightingLayout`] across multiple calibration setups.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SuiteEvalRequest {
    pub setups: Vec<CalibrationSetupItem>,
    pub shared_lighting: LightingLayout,
    #[serde(default = "default_true")]
    pub auto_expose_per_device: bool,
    #[serde(default = "default_target_white_fraction")]
    pub target_white_fraction: f64,
    #[serde(default)]
    pub use_exact_render: bool,
    #[serde(default)]
    pub thresholds: SuiteThresholds,
}

fn default_target_white_fraction() -> f64 {
    0.70
}

/// Fast physics-faithful proxy metrics for one scene (used by Fleet & System Optimizer).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FastSceneProxyResult {
    pub pose_count: usize,
    pub camera_count: usize,
    pub used_exposure_ms: f64,
    pub mean_irradiance_w_m2: f64,
    pub worst_uniformity_min_over_max: f64,
    pub mean_uniformity_min_over_max: f64,
    pub worst_contrast: f64,
    pub mean_contrast: f64,
    pub worst_usable_signal_dn: f64,
    pub worst_glare_p95: f64,
    pub mean_glare_p95: f64,
    pub worst_saturation: f64,
    pub worst_snr: f64,
    pub worst_crlb_px: f64,
    pub max_coc_px: f64,
    pub min_in_focus_fraction: f64,
}

/// Per-setup evaluation summary inside [`SuiteIntegralMetrics`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SetupEvalSummary {
    pub id: String,
    pub name: String,
    pub weight: f64,
    pub camera_count: usize,
    pub pose_count: usize,
    pub used_exposure_ms: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub filter_warning: Option<String>,
    pub worst_uniformity: f64,
    pub mean_uniformity: f64,
    pub worst_contrast: f64,
    pub mean_contrast: f64,
    pub worst_glare_p95: f64,
    pub mean_glare_p95: f64,
    pub worst_saturation: f64,
    pub worst_usable_signal_dn: f64,
    pub worst_snr: f64,
    pub worst_crlb_px: f64,
    pub max_coc_px: f64,
    pub in_focus_fraction: f64,
    pub score_0_100: f64,
    pub passed: bool,
    pub failure_reasons: Vec<String>,
}

/// Integral metrics across a set of calibration setups sharing one lighting setup.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SuiteIntegralMetrics {
    pub fleet_score_0_100: f64,
    pub passing_setups: usize,
    pub total_setups: usize,
    pub total_optical_power_w: f64,
    pub worst_setup_id: String,
    pub worst_setup_name: String,
    pub worst_contrast: f64,
    pub worst_uniformity: f64,
    pub worst_glare_p95: f64,
    pub worst_saturation: f64,
    pub worst_crlb_px: f64,
    pub worst_snr: f64,
    pub max_coc_px: f64,
    pub worst_exposure_ms: f64,
    pub weighted_contrast: f64,
    pub weighted_uniformity: f64,
    pub weighted_glare_p95: f64,
    pub weighted_crlb_px: f64,
    pub weighted_snr: f64,
    pub setups: Vec<SetupEvalSummary>,
    pub evaluated_exact: bool,
    pub elapsed_ms: u64,
}

#[derive(Clone, Copy)]
struct SamplePointCam {
    white_act_diff_per_ms: f64,
    white_act_spec_per_ms: f64,
    white_amb_per_ms: f64,
    black_act_diff_per_ms: f64,
    black_act_spec_per_ms: f64,
    black_amb_per_ms: f64,
    coc_px: f64,
    psf_sigma_px: f64,
}

fn eval_camera_pose_samples(
    scene: &SceneConfig,
    cam: &CameraSpec,
    blur: &CameraBlur,
    named_pose: &NamedPose,
    grid_dims: (usize, usize),
    resolved: &crate::source::ResolvedLighting,
    dom_wl_nm: f64,
) -> (IrradianceSummary, Vec<SamplePointCam>) {
    let (grid_nx, grid_ny) = grid_dims;
    let sources = &resolved.sources;
    let baffles = &resolved.baffles;
    let (w_m, h_m) = scene.target_dimensions_m();
    let target_iso = named_pose.pose.to_isometry();
    let n_world = (target_iso.rotation * Vector3::new(0.0, 0.0, -1.0)).normalize();
    let world_se3_cam = cam.world_se3_cam(&scene.rig.world_se3_rig);
    let cam_origin = Point3::from(world_se3_cam.translation.vector);
    let cam_rot_inv = world_se3_cam.rotation.inverse();
    let ambient_w_m2 = scene.lighting.ambient.irradiance_w_m2.value.max(0.0);
    let ambient_nm = scene.lighting.ambient.wavelength_nm;

    let mut irr_vals = Vec::with_capacity(grid_nx * grid_ny);
    let mut samples = Vec::with_capacity(grid_nx * grid_ny);

    let w_px = f64::from(cam.width_px);
    let h_px = f64::from(cam.height_px);

    // Evaluate with 1.0 ms unit exposure for exact linear auto-exposure scaling.
    let mut unit_cam = cam.clone();
    unit_cam.exposure_ms = 1.0;
    let unit_phot = unit_cam.photometry();

    for iy in 0..grid_ny {
        let fy = ((iy as f64) + 0.5) / (grid_ny as f64) - 0.5;
        let y_t = fy * h_m;
        for ix in 0..grid_nx {
            let fx = ((ix as f64) + 0.5) / (grid_nx as f64) - 0.5;
            let x_t = fx * w_m;
            let p_world = target_iso.transform_point(&Point3::new(x_t, y_t, 0.0));

            let mut e_sum = 0.0;
            for src in sources {
                e_sum += source_irradiance_at_with_baffles(src, p_world, n_world, baffles);
            }
            irr_vals.push(e_sum);

            let to_cam = cam_origin - p_world;
            if to_cam.dot(&n_world) <= 0.0 {
                continue;
            }
            let Some([u, v]) =
                cam.project_world([p_world.x, p_world.y, p_world.z], &scene.rig.world_se3_rig)
            else {
                continue;
            };
            if u < 2.0 || u > w_px - 2.0 || v < 2.0 || v > h_px - 2.0 {
                continue;
            }

            let dist = to_cam.norm().max(1.0e-5);
            let wo_world = to_cam / dist;
            let dir_cam = (cam_rot_inv * (-wo_world)).normalize();
            let p_cam_z = (dir_cam.z * dist).max(1.0e-3);
            let cos_cam = dir_cam.z.clamp(0.0, 1.0);

            let rad_w = evaluate_surface_electrons_with_baffles(
                p_world,
                n_world,
                wo_world,
                cos_cam,
                p_cam_z,
                1.0,
                sources,
                baffles,
                ambient_w_m2,
                ambient_nm,
                &scene.target.material,
                cam.polarizer,
                |c, _, wl| unit_phot.electrons_per_unit_radiance(c, wl),
            );
            let rad_b = evaluate_surface_electrons_with_baffles(
                p_world,
                n_world,
                wo_world,
                cos_cam,
                p_cam_z,
                0.0,
                sources,
                baffles,
                ambient_w_m2,
                ambient_nm,
                &scene.target.material,
                cam.polarizer,
                |c, _, wl| unit_phot.electrons_per_unit_radiance(c, wl),
            );

            let point_blur =
                blur.point_blur_or_unresolved(&Point3::from(dir_cam * dist), dom_wl_nm);
            samples.push(SamplePointCam {
                white_act_diff_per_ms: rad_w.active_diffuse_e,
                white_act_spec_per_ms: rad_w.active_specular_e,
                white_amb_per_ms: rad_w.ambient_e,
                black_act_diff_per_ms: rad_b.active_diffuse_e,
                black_act_spec_per_ms: rad_b.active_specular_e,
                black_amb_per_ms: rad_b.ambient_e,
                coc_px: point_blur.coc_px,
                psf_sigma_px: point_blur.sigma_px(),
            });
        }
    }

    (IrradianceSummary::from_slice(&irr_vals), samples)
}

/// Fast physics-faithful surface-grid proxy evaluation across all poses & cameras of `scene`.
///
/// Uses the exact same radiometric equations, multi-layer BRDF, optical modifiers, baffles,
/// sensor QE/noise, and tilted-sensor DoF/CoC as full rendering, evaluated on a `grid_nx x grid_ny`
/// target surface grid.
pub fn evaluate_scene_fast_proxy(
    scene: &SceneConfig,
    auto_expose: bool,
    target_white_fraction: f64,
    grid_nx: usize,
    grid_ny: usize,
) -> Result<FastSceneProxyResult, CoreError> {
    if scene.rig.cameras.is_empty() {
        return Err(CoreError::InvalidConfig(
            "camera rig has zero cameras".into(),
        ));
    }
    let nx = grid_nx.clamp(6, 48);
    let ny = grid_ny.clamp(6, 48);
    let poses = {
        let expanded = scene.pose_sweep.expand();
        if expanded.is_empty() {
            vec![NamedPose {
                name: "active".into(),
                pose: scene.active_pose,
            }]
        } else {
            expanded
        }
    };
    let n_feats = scene
        .target
        .pattern
        .compile()
        .map_or(64, |c| c.ground_truth_features().len().max(16));

    let mut irr_summaries = Vec::with_capacity(poses.len());
    // per_cam_pose_samples[cam_idx][pose_idx]
    let blur_models = scene
        .rig
        .cameras
        .iter()
        .map(CameraSpec::blur_model)
        .collect::<Result<Vec<_>, _>>()?;
    let mut per_cam_pose_samples: Vec<Vec<Vec<SamplePointCam>>> =
        vec![Vec::with_capacity(poses.len()); scene.rig.cameras.len()];

    for np in &poses {
        let resolved = resolve_world_lighting(
            &scene.lighting,
            &scene.rig.world_se3_rig,
            &scene.rig.cameras,
            &np.pose,
        );
        let (wl_w, p_sum) = resolved.sources.iter().fold((0.0, 0.0), |(ws, ps), s| {
            (
                ws + s.wavelength_nm * s.effective_power_w,
                ps + s.effective_power_w,
            )
        });
        let dom_wl_nm = if p_sum > 1e-9 {
            wl_w / p_sum
        } else {
            scene.lighting.ambient.wavelength_nm
        };

        let mut pose_irr = None;
        for (c_idx, cam) in scene.rig.cameras.iter().enumerate() {
            let (irr_sum, samps) = eval_camera_pose_samples(
                scene,
                cam,
                &blur_models[c_idx],
                np,
                (nx, ny),
                &resolved,
                dom_wl_nm,
            );
            if pose_irr.is_none() {
                pose_irr = Some(irr_sum);
            }
            per_cam_pose_samples[c_idx].push(samps);
        }
        if let Some(s) = pose_irr {
            irr_summaries.push(s);
        }
    }

    let target_frac = target_white_fraction.clamp(0.15, 0.90);
    let mut used_exposures = Vec::with_capacity(scene.rig.cameras.len());

    let mut sum_contrast = 0.0;
    let mut worst_contrast = f64::INFINITY;
    let mut sum_glare_p95 = 0.0;
    let mut worst_glare_p95 = 0.0_f64;
    let mut worst_saturation = 0.0_f64;
    let mut worst_usable_dn = f64::INFINITY;
    let mut worst_snr = f64::INFINITY;
    let mut worst_crlb_px = 0.0_f64;
    let mut max_coc_px = 0.0_f64;
    let mut min_in_focus_fraction = 1.0_f64;
    let mut eval_count = 0_usize;

    for (c_idx, cam) in scene.rig.cameras.iter().enumerate() {
        let chain = cam.readout();
        let full_well = chain.full_well_e;
        let gain = chain.gain_dn_per_e;
        let dark_rate = chain.dark_current_e_per_s * 1e-3;

        let exp_ms = if auto_expose {
            let mut white_e_per_ms_sum = 0.0;
            let mut n_s = 0_usize;
            for pose_samps in &per_cam_pose_samples[c_idx] {
                for s in pose_samps {
                    white_e_per_ms_sum +=
                        s.white_act_diff_per_ms + s.white_act_spec_per_ms + s.white_amb_per_ms;
                    n_s += 1;
                }
            }
            if n_s > 0 && white_e_per_ms_sum > 1e-9 {
                let mean_e_per_ms = (white_e_per_ms_sum / (n_s as f64)) + dark_rate;
                let desired_e = target_frac * full_well;
                (desired_e / mean_e_per_ms).clamp(0.05, 25.0)
            } else {
                25.0
            }
        } else {
            cam.exposure_ms.max(0.01)
        };
        used_exposures.push(exp_ms);
        let dark_e = dark_rate * exp_ms;
        let coc_crit = cam.dof_model.coc_criterion_px.max(0.1);

        for pose_samps in &per_cam_pose_samples[c_idx] {
            if pose_samps.is_empty() {
                eval_count += 1;
                worst_contrast = 0.0;
                worst_usable_dn = 0.0;
                worst_snr = 0.0;
                worst_crlb_px = worst_crlb_px.max(10.0);
                continue;
            }
            let n = pose_samps.len() as f64;
            let mut w_dn_sum = 0.0;
            let mut b_dn_sum = 0.0;
            let mut w_e_sum = 0.0;
            let mut sat_cnt = 0_usize;
            let mut glare_vals = Vec::with_capacity(pose_samps.len() * 2);
            let mut sigma_sum = 0.0;
            let mut in_focus_cnt = 0_usize;

            for s in pose_samps {
                let w_tot_e =
                    (s.white_act_diff_per_ms + s.white_act_spec_per_ms + s.white_amb_per_ms)
                        * exp_ms
                        + dark_e;
                let b_tot_e =
                    (s.black_act_diff_per_ms + s.black_act_spec_per_ms + s.black_amb_per_ms)
                        * exp_ms
                        + dark_e;

                if w_tot_e >= full_well {
                    sat_cnt += 1;
                }
                let w_clamped = w_tot_e.clamp(0.0, full_well);
                // Net DN above the black level, by etendue-radiometry's readout (held at the
                // full well and the ADC's top).
                let net_dn =
                    |e: f64| readout(e.max(0.0), 0.0, &chain).mean_dn - chain.black_level_dn;
                let w_dn = net_dn(w_tot_e).max(0.0);
                let b_dn = net_dn(b_tot_e).max(0.0);

                w_dn_sum += w_dn;
                b_dn_sum += b_dn;
                w_e_sum += w_clamped;

                let w_spec = s.white_act_spec_per_ms * exp_ms;
                let b_spec = s.black_act_spec_per_ms * exp_ms;
                if w_tot_e > 1e-6 {
                    glare_vals.push((w_spec / w_tot_e).clamp(0.0, 1.0));
                }
                if b_tot_e > 1e-6 {
                    glare_vals.push((b_spec / b_tot_e).clamp(0.0, 1.0));
                }
                sigma_sum += s.psf_sigma_px;
                max_coc_px = max_coc_px.max(s.coc_px);
                if s.coc_px <= coc_crit {
                    in_focus_cnt += 1;
                }
            }

            let w_mean_dn = w_dn_sum / n;
            let b_mean_dn = b_dn_sum / n;
            let usable_dn = (w_mean_dn - b_mean_dn).max(0.0);
            let contrast = if w_mean_dn + b_mean_dn > 1e-6 {
                usable_dn / (w_mean_dn + b_mean_dn)
            } else {
                0.0
            };
            let mean_w_e = w_e_sum / n;
            // The white signal's SNR by EMVA 1288 (etendue-radiometry): the dark electrons are
            // noise, not signal, and the quantisation counts.
            let snr = readout((mean_w_e - dark_e).max(0.0), exp_ms * 1e-3, &chain).snr;
            glare_vals.sort_by(|a, b| a.total_cmp(b));
            let glare_p95 = if glare_vals.is_empty() {
                0.0
            } else {
                let idx = ((glare_vals.len() - 1) as f64 * 0.95).round() as usize;
                glare_vals[idx]
            };
            let sat_frac = (sat_cnt as f64) / n;
            let in_focus = (in_focus_cnt as f64) / n;
            let mean_sigma = (sigma_sum / n).max(cam.psf_sigma_px.value);
            let crlb_px = if usable_dn > 1.0 {
                let mid_e = 0.5 * (mean_w_e + (b_mean_dn / gain));
                let sigma_dn = readout(mid_e, 0.0, &chain).variance_dn2.sqrt();
                let edge_w = (2.0 * mean_sigma).max(1.0);
                (sigma_dn * edge_w) / (usable_dn * (n_feats as f64).sqrt())
            } else {
                10.0
            };

            eval_count += 1;
            sum_contrast += contrast;
            worst_contrast = worst_contrast.min(contrast);
            sum_glare_p95 += glare_p95;
            worst_glare_p95 = worst_glare_p95.max(glare_p95);
            worst_saturation = worst_saturation.max(sat_frac);
            worst_usable_dn = worst_usable_dn.min(usable_dn);
            worst_snr = worst_snr.min(snr);
            worst_crlb_px = worst_crlb_px.max(crlb_px);
            min_in_focus_fraction = min_in_focus_fraction.min(in_focus);
        }
    }

    let n_poses = irr_summaries.len().max(1) as f64;
    let mean_irradiance_w_m2 = irr_summaries.iter().map(|s| s.mean_w_m2).sum::<f64>() / n_poses;
    let worst_uniformity = irr_summaries
        .iter()
        .map(|s| s.uniformity_min_over_max)
        .fold(f64::INFINITY, f64::min);
    let mean_uniformity = irr_summaries
        .iter()
        .map(|s| s.uniformity_min_over_max)
        .sum::<f64>()
        / n_poses;

    let denom = eval_count.max(1) as f64;
    let max_used_exp = used_exposures.into_iter().fold(0.0_f64, f64::max);

    Ok(FastSceneProxyResult {
        pose_count: poses.len(),
        camera_count: scene.rig.cameras.len(),
        used_exposure_ms: max_used_exp,
        mean_irradiance_w_m2,
        worst_uniformity_min_over_max: if worst_uniformity.is_finite() {
            worst_uniformity
        } else {
            0.0
        },
        mean_uniformity_min_over_max: mean_uniformity,
        worst_contrast: if worst_contrast.is_finite() {
            worst_contrast
        } else {
            0.0
        },
        mean_contrast: sum_contrast / denom,
        worst_usable_signal_dn: if worst_usable_dn.is_finite() {
            worst_usable_dn
        } else {
            0.0
        },
        worst_glare_p95,
        mean_glare_p95: sum_glare_p95 / denom,
        worst_saturation,
        worst_snr: if worst_snr.is_finite() {
            worst_snr
        } else {
            0.0
        },
        worst_crlb_px,
        max_coc_px,
        min_in_focus_fraction,
    })
}

fn score_setup_0_100(
    worst_contrast: f64,
    worst_glare_p95: f64,
    worst_saturation: f64,
    worst_uniformity: f64,
    worst_crlb_px: f64,
    worst_usable_dn: f64,
    has_filter_mismatch: bool,
) -> f64 {
    let s_contrast = (worst_contrast / 0.55).clamp(0.0, 1.0);
    let s_glare = (1.0 - worst_glare_p95 / 0.35).clamp(0.0, 1.0);
    let s_sat = (1.0 - worst_saturation / 0.05).clamp(0.0, 1.0);
    let s_unif = (worst_uniformity / 0.70).clamp(0.0, 1.0);
    let s_crlb = (1.0 - (worst_crlb_px - 0.02) / 0.25).clamp(0.0, 1.0);

    let mut score =
        100.0 * (0.30 * s_contrast + 0.25 * s_glare + 0.20 * s_sat + 0.15 * s_unif + 0.10 * s_crlb);
    if has_filter_mismatch || worst_usable_dn < 40.0 {
        score *= 0.25;
    }
    score.clamp(0.0, 100.0)
}

struct ThresholdMetrics<'a> {
    worst_contrast: f64,
    worst_glare_p95: f64,
    worst_saturation: f64,
    worst_uniformity: f64,
    worst_crlb_px: f64,
    worst_snr: f64,
    used_exposure_ms: f64,
    filter_warning: Option<&'a String>,
}

fn check_thresholds(th: &SuiteThresholds, m: &ThresholdMetrics<'_>) -> Vec<String> {
    let mut reasons = Vec::new();
    if let Some(w) = m.filter_warning {
        reasons.push(w.clone());
    }
    if m.worst_contrast < th.min_contrast {
        reasons.push(format!(
            "Contrast {:.1}% < {:.1}%",
            m.worst_contrast * 100.0,
            th.min_contrast * 100.0
        ));
    }
    if m.worst_glare_p95 > th.max_glare_p95 {
        reasons.push(format!(
            "Glare p95 {:.1}% > {:.1}%",
            m.worst_glare_p95 * 100.0,
            th.max_glare_p95 * 100.0
        ));
    }
    if m.worst_saturation > th.max_saturation {
        reasons.push(format!(
            "Saturation {:.1}% > {:.1}%",
            m.worst_saturation * 100.0,
            th.max_saturation * 100.0
        ));
    }
    if m.worst_uniformity < th.min_uniformity {
        reasons.push(format!(
            "Uniformity {:.1}% < {:.1}%",
            m.worst_uniformity * 100.0,
            th.min_uniformity * 100.0
        ));
    }
    if m.worst_crlb_px > th.max_crlb_px {
        reasons.push(format!(
            "CRLB {:.3} px > {:.3} px",
            m.worst_crlb_px, th.max_crlb_px
        ));
    }
    if m.worst_snr < th.min_snr {
        reasons.push(format!("SNR {:.1} < {:.1}", m.worst_snr, th.min_snr));
    }
    if m.used_exposure_ms > th.max_exposure_ms {
        reasons.push(format!(
            "Exposure {:.1} ms > {:.1} ms",
            m.used_exposure_ms, th.max_exposure_ms
        ));
    }
    reasons
}

/// Evaluate one shared [`LightingLayout`] across all enabled calibration setups in `req.setups`.
pub fn evaluate_lighting_suite(req: &SuiteEvalRequest) -> Result<SuiteIntegralMetrics, CoreError> {
    let t0 = Instant::now();
    let enabled: Vec<&CalibrationSetupItem> = req.setups.iter().filter(|s| s.enabled).collect();
    if enabled.is_empty() {
        return Err(CoreError::InvalidConfig(
            "suite requires at least one enabled calibration setup".into(),
        ));
    }

    let summaries: Vec<SetupEvalSummary> = enabled
        .par_iter()
        .map(|item| -> Result<SetupEvalSummary, CoreError> {
            let mut scene = item.scene.clone();
            scene.lighting = req.shared_lighting.clone();

            let filter_warning = scene
                .rig
                .cameras
                .iter()
                .find_map(|cam| check_filter_led_mismatch(&scene, cam));

            if req.use_exact_render {
                if req.auto_expose_per_device {
                    for cam_idx in 0..scene.rig.cameras.len() {
                        let cam_clone = scene.rig.cameras[cam_idx].clone();
                        if let Ok(ae) = suggest_camera_exposure(
                            &scene,
                            &cam_clone,
                            &scene.active_pose,
                            req.target_white_fraction,
                        ) {
                            scene.rig.cameras[cam_idx].exposure_ms = ae.exposure_ms;
                        }
                    }
                }
                let sweep = evaluate_pose_sweep(
                    &scene,
                    16,
                    16,
                    &RenderOptions {
                        supersample: 1,
                        add_noise: false,
                        seed: 1,
                        apply_psf: true,
                        apply_cover_parallax: false,
                    },
                )?;
                let sum = &sweep.summary;
                let mean_unif = sweep
                    .poses
                    .iter()
                    .map(|p| p.irradiance.uniformity_min_over_max)
                    .sum::<f64>()
                    / (sweep.poses.len().max(1) as f64);
                let mut max_coc = 0.0_f64;
                let mut min_infocus = 1.0_f64;
                for p in &sweep.poses {
                    for c in &p.cameras {
                        max_coc = max_coc.max(c.max_coc_px);
                        min_infocus = min_infocus.min(c.in_focus_fraction);
                    }
                }
                let used_exp = scene
                    .rig
                    .cameras
                    .iter()
                    .map(|c| c.exposure_ms)
                    .fold(0.0_f64, f64::max);
                let score = score_setup_0_100(
                    sum.worst_contrast,
                    sum.worst_glare_p95,
                    sum.worst_saturation,
                    sum.worst_uniformity_min_over_max,
                    sum.worst_crlb_px,
                    sum.worst_usable_signal_dn,
                    filter_warning.is_some(),
                );
                let failure_reasons = check_thresholds(
                    &req.thresholds,
                    &ThresholdMetrics {
                        worst_contrast: sum.worst_contrast,
                        worst_glare_p95: sum.worst_glare_p95,
                        worst_saturation: sum.worst_saturation,
                        worst_uniformity: sum.worst_uniformity_min_over_max,
                        worst_crlb_px: sum.worst_crlb_px,
                        worst_snr: sum.worst_snr,
                        used_exposure_ms: used_exp,
                        filter_warning: filter_warning.as_ref(),
                    },
                );
                Ok(SetupEvalSummary {
                    id: item.id.clone(),
                    name: item.name.clone(),
                    weight: item.weight.max(0.01),
                    camera_count: sum.camera_count,
                    pose_count: sum.pose_count,
                    used_exposure_ms: used_exp,
                    filter_warning,
                    worst_uniformity: sum.worst_uniformity_min_over_max,
                    mean_uniformity: mean_unif,
                    worst_contrast: sum.worst_contrast,
                    mean_contrast: sum.mean_contrast,
                    worst_glare_p95: sum.worst_glare_p95,
                    mean_glare_p95: sum.mean_glare_p95,
                    worst_saturation: sum.worst_saturation,
                    worst_usable_signal_dn: sum.worst_usable_signal_dn,
                    worst_snr: sum.worst_snr,
                    worst_crlb_px: sum.worst_crlb_px,
                    max_coc_px: max_coc,
                    in_focus_fraction: min_infocus,
                    score_0_100: score,
                    passed: failure_reasons.is_empty(),
                    failure_reasons,
                })
            } else {
                let fast = evaluate_scene_fast_proxy(
                    &scene,
                    req.auto_expose_per_device,
                    req.target_white_fraction,
                    14,
                    14,
                )?;
                let score = score_setup_0_100(
                    fast.worst_contrast,
                    fast.worst_glare_p95,
                    fast.worst_saturation,
                    fast.worst_uniformity_min_over_max,
                    fast.worst_crlb_px,
                    fast.worst_usable_signal_dn,
                    filter_warning.is_some(),
                );
                let failure_reasons = check_thresholds(
                    &req.thresholds,
                    &ThresholdMetrics {
                        worst_contrast: fast.worst_contrast,
                        worst_glare_p95: fast.worst_glare_p95,
                        worst_saturation: fast.worst_saturation,
                        worst_uniformity: fast.worst_uniformity_min_over_max,
                        worst_crlb_px: fast.worst_crlb_px,
                        worst_snr: fast.worst_snr,
                        used_exposure_ms: fast.used_exposure_ms,
                        filter_warning: filter_warning.as_ref(),
                    },
                );
                Ok(SetupEvalSummary {
                    id: item.id.clone(),
                    name: item.name.clone(),
                    weight: item.weight.max(0.01),
                    camera_count: fast.camera_count,
                    pose_count: fast.pose_count,
                    used_exposure_ms: fast.used_exposure_ms,
                    filter_warning,
                    worst_uniformity: fast.worst_uniformity_min_over_max,
                    mean_uniformity: fast.mean_uniformity_min_over_max,
                    worst_contrast: fast.worst_contrast,
                    mean_contrast: fast.mean_contrast,
                    worst_glare_p95: fast.worst_glare_p95,
                    mean_glare_p95: fast.mean_glare_p95,
                    worst_saturation: fast.worst_saturation,
                    worst_usable_signal_dn: fast.worst_usable_signal_dn,
                    worst_snr: fast.worst_snr,
                    worst_crlb_px: fast.worst_crlb_px,
                    max_coc_px: fast.max_coc_px,
                    in_focus_fraction: fast.min_in_focus_fraction,
                    score_0_100: score,
                    passed: failure_reasons.is_empty(),
                    failure_reasons,
                })
            }
        })
        .collect::<Result<Vec<_>, _>>()?;

    let total_weight: f64 = summaries.iter().map(|s| s.weight).sum::<f64>().max(1e-9);
    let min_score = summaries
        .iter()
        .map(|s| s.score_0_100)
        .fold(f64::INFINITY, f64::min);
    let weighted_score = summaries
        .iter()
        .map(|s| s.score_0_100 * s.weight)
        .sum::<f64>()
        / total_weight;
    let fleet_score_0_100 = 0.60 * min_score + 0.40 * weighted_score;

    let worst_setup = summaries
        .iter()
        .min_by(|a, b| a.score_0_100.total_cmp(&b.score_0_100))
        .expect("summaries non-empty");

    let passing_setups = summaries.iter().filter(|s| s.passed).count();

    Ok(SuiteIntegralMetrics {
        fleet_score_0_100,
        passing_setups,
        total_setups: summaries.len(),
        total_optical_power_w: req.shared_lighting.total_optical_power_w(),
        worst_setup_id: worst_setup.id.clone(),
        worst_setup_name: worst_setup.name.clone(),
        worst_contrast: summaries
            .iter()
            .map(|s| s.worst_contrast)
            .fold(f64::INFINITY, f64::min),
        worst_uniformity: summaries
            .iter()
            .map(|s| s.worst_uniformity)
            .fold(f64::INFINITY, f64::min),
        worst_glare_p95: summaries
            .iter()
            .map(|s| s.worst_glare_p95)
            .fold(0.0_f64, f64::max),
        worst_saturation: summaries
            .iter()
            .map(|s| s.worst_saturation)
            .fold(0.0_f64, f64::max),
        worst_crlb_px: summaries
            .iter()
            .map(|s| s.worst_crlb_px)
            .fold(0.0_f64, f64::max),
        worst_snr: summaries
            .iter()
            .map(|s| s.worst_snr)
            .fold(f64::INFINITY, f64::min),
        max_coc_px: summaries
            .iter()
            .map(|s| s.max_coc_px)
            .fold(0.0_f64, f64::max),
        worst_exposure_ms: summaries
            .iter()
            .map(|s| s.used_exposure_ms)
            .fold(0.0_f64, f64::max),
        weighted_contrast: summaries
            .iter()
            .map(|s| s.mean_contrast * s.weight)
            .sum::<f64>()
            / total_weight,
        weighted_uniformity: summaries
            .iter()
            .map(|s| s.mean_uniformity * s.weight)
            .sum::<f64>()
            / total_weight,
        weighted_glare_p95: summaries
            .iter()
            .map(|s| s.mean_glare_p95 * s.weight)
            .sum::<f64>()
            / total_weight,
        weighted_crlb_px: summaries
            .iter()
            .map(|s| s.worst_crlb_px * s.weight)
            .sum::<f64>()
            / total_weight,
        weighted_snr: summaries
            .iter()
            .map(|s| s.worst_snr * s.weight)
            .sum::<f64>()
            / total_weight,
        setups: summaries,
        evaluated_exact: req.use_exact_render,
        elapsed_ms: t0.elapsed().as_millis() as u64,
    })
}
