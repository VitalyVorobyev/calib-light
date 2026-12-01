use std::fmt::Write;

use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::error::CoreError;
use crate::geometry::Pose3;
use crate::radiometry::{IrradianceSummary, compute_target_irradiance};
use crate::scene::SceneConfig;
use crate::synth::{CameraImageMetrics, RenderOptions, render_camera_image};

/// Evaluation of one target pose across target irradiance and every camera in the rig.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PoseEvalResult {
    pub pose_index: usize,
    pub pose_name: String,
    pub pose: Pose3,
    pub irradiance: IrradianceSummary,
    pub cameras: Vec<CameraImageMetrics>,
    pub worst_camera_contrast: f64,
    pub worst_camera_usable_signal_dn: f64,
    pub worst_camera_glare_p95: f64,
    pub worst_camera_saturation: f64,
    pub worst_camera_snr: f64,
    pub worst_camera_crlb_px: f64,
    pub min_visible_gt_features: usize,
}

/// Aggregate summary across all poses and all cameras in a pose sweep.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SweepAggregateSummary {
    pub pose_count: usize,
    pub camera_count: usize,
    pub total_optical_power_w: f64,
    pub is_radiometrically_calibrated: bool,
    pub mean_irradiance_w_m2: f64,
    pub worst_uniformity_min_over_max: f64,
    pub mean_contrast: f64,
    pub worst_contrast: f64,
    pub mean_usable_signal_dn: f64,
    pub worst_usable_signal_dn: f64,
    pub mean_glare_p95: f64,
    pub worst_glare_p95: f64,
    pub worst_saturation: f64,
    pub worst_snr: f64,
    pub worst_active_to_ambient: f64,
    pub worst_crlb_px: f64,
    pub min_visible_gt_features: usize,
    pub worst_pose_index: usize,
}

/// Complete pose sweep output.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PoseSweepResult {
    pub poses: Vec<PoseEvalResult>,
    pub summary: SweepAggregateSummary,
}

/// Delta summary between Baseline (A) and Candidate (B) evaluated over the exact same poses.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ComparisonDeltas {
    pub total_power_a_w: f64,
    pub total_power_b_w: f64,
    pub power_matched: bool,
    pub delta_worst_uniformity: f64,
    pub delta_worst_contrast: f64,
    pub delta_worst_usable_signal_dn: f64,
    pub delta_worst_glare_p95: f64,
    pub delta_worst_saturation: f64,
    pub delta_worst_snr: f64,
    pub delta_worst_crlb_px: f64,
    pub delta_mean_contrast: f64,
}

/// Side-by-side comparison of two lighting layouts over identical rig & target poses.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LayoutComparison {
    pub baseline: PoseSweepResult,
    pub candidate: PoseSweepResult,
    pub shared_irradiance_max_w_m2: f64,
    pub deltas: ComparisonDeltas,
}

/// Evaluate `scene` across all poses in `scene.pose_sweep`.
pub fn evaluate_pose_sweep(
    scene: &SceneConfig,
    grid_nx: usize,
    grid_ny: usize,
    render_opts: &RenderOptions,
) -> Result<PoseSweepResult, CoreError> {
    let poses = scene.pose_sweep.expand();
    if poses.is_empty() {
        return Err(CoreError::InvalidConfig(
            "pose sweep expanded to zero poses".into(),
        ));
    }
    if scene.rig.cameras.is_empty() {
        return Err(CoreError::InvalidConfig(
            "camera rig has zero cameras".into(),
        ));
    }
    let compiled = scene.target.pattern.compile()?;

    // For fast sweeps, cap supersampling to 1 if caller passed 2+ only when explicitly desired;
    // respect caller's RenderOptions faithfully here.
    let evals: Vec<PoseEvalResult> = poses
        .par_iter()
        .enumerate()
        .map(|(pose_index, np)| -> Result<PoseEvalResult, CoreError> {
            let irr = compute_target_irradiance(scene, &np.pose, grid_nx, grid_ny);
            let mut cam_metrics = Vec::with_capacity(scene.rig.cameras.len());
            for cam in &scene.rig.cameras {
                let mut cam_opts = *render_opts;
                cam_opts.seed = render_opts.seed.wrapping_add((pose_index as u64) * 31);
                let img = render_camera_image(scene, &compiled, cam, &np.pose, &cam_opts)?;
                cam_metrics.push(img.metrics);
            }

            let worst_camera_contrast = cam_metrics
                .iter()
                .map(|m| m.michelson_contrast)
                .fold(f64::INFINITY, f64::min);
            let worst_camera_usable_signal_dn = cam_metrics
                .iter()
                .map(|m| m.usable_signal_dn)
                .fold(f64::INFINITY, f64::min);
            let worst_camera_glare_p95 = cam_metrics
                .iter()
                .map(|m| m.p95_glare_fraction)
                .fold(0.0_f64, f64::max);
            let worst_camera_saturation = cam_metrics
                .iter()
                .map(|m| m.saturated_fraction)
                .fold(0.0_f64, f64::max);
            let worst_camera_snr = cam_metrics
                .iter()
                .map(|m| m.snr_white)
                .fold(f64::INFINITY, f64::min);
            let worst_camera_crlb_px = cam_metrics
                .iter()
                .map(|m| m.crlb_proxy_px)
                .fold(0.0_f64, f64::max);
            let min_visible_gt_features = cam_metrics
                .iter()
                .map(|m| m.visible_gt_features)
                .min()
                .unwrap_or(0);

            Ok(PoseEvalResult {
                pose_index,
                pose_name: np.name.clone(),
                pose: np.pose,
                irradiance: irr.summary,
                cameras: cam_metrics,
                worst_camera_contrast,
                worst_camera_usable_signal_dn,
                worst_camera_glare_p95,
                worst_camera_saturation,
                worst_camera_snr,
                worst_camera_crlb_px,
                min_visible_gt_features,
            })
        })
        .collect::<Result<Vec<_>, _>>()?;

    let n_poses = evals.len() as f64;
    let mean_irradiance_w_m2 = evals.iter().map(|e| e.irradiance.mean_w_m2).sum::<f64>() / n_poses;
    let worst_uniformity_min_over_max = evals
        .iter()
        .map(|e| e.irradiance.uniformity_min_over_max)
        .fold(f64::INFINITY, f64::min);
    let mean_contrast = evals
        .iter()
        .flat_map(|e| e.cameras.iter().map(|c| c.michelson_contrast))
        .sum::<f64>()
        / ((evals.len() * scene.rig.cameras.len()) as f64);
    let (worst_pose_index, worst_contrast) = evals
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| a.worst_camera_contrast.total_cmp(&b.worst_camera_contrast))
        .map(|(i, e)| (i, e.worst_camera_contrast))
        .unwrap_or((0, 0.0));
    let mean_usable_signal_dn = evals
        .iter()
        .flat_map(|e| e.cameras.iter().map(|c| c.usable_signal_dn))
        .sum::<f64>()
        / ((evals.len() * scene.rig.cameras.len()) as f64);
    let worst_usable_signal_dn = evals
        .iter()
        .map(|e| e.worst_camera_usable_signal_dn)
        .fold(f64::INFINITY, f64::min);
    let mean_glare_p95 = evals
        .iter()
        .flat_map(|e| e.cameras.iter().map(|c| c.p95_glare_fraction))
        .sum::<f64>()
        / ((evals.len() * scene.rig.cameras.len()) as f64);
    let worst_glare_p95 = evals
        .iter()
        .map(|e| e.worst_camera_glare_p95)
        .fold(0.0_f64, f64::max);
    let worst_saturation = evals
        .iter()
        .map(|e| e.worst_camera_saturation)
        .fold(0.0_f64, f64::max);
    let worst_snr = evals
        .iter()
        .map(|e| e.worst_camera_snr)
        .fold(f64::INFINITY, f64::min);
    let worst_active_to_ambient = evals
        .iter()
        .flat_map(|e| e.cameras.iter().map(|c| c.active_to_ambient_ratio))
        .fold(f64::INFINITY, f64::min);
    let worst_crlb_px = evals
        .iter()
        .map(|e| e.worst_camera_crlb_px)
        .fold(0.0_f64, f64::max);
    let min_visible_gt_features = evals
        .iter()
        .map(|e| e.min_visible_gt_features)
        .min()
        .unwrap_or(0);

    Ok(PoseSweepResult {
        poses: evals,
        summary: SweepAggregateSummary {
            pose_count: poses.len(),
            camera_count: scene.rig.cameras.len(),
            total_optical_power_w: scene.lighting.total_optical_power_w(),
            is_radiometrically_calibrated: scene.lighting.is_radiometrically_calibrated(),
            mean_irradiance_w_m2,
            worst_uniformity_min_over_max,
            mean_contrast,
            worst_contrast,
            mean_usable_signal_dn,
            worst_usable_signal_dn,
            mean_glare_p95,
            worst_glare_p95,
            worst_saturation,
            worst_snr,
            worst_active_to_ambient,
            worst_crlb_px,
            min_visible_gt_features,
            worst_pose_index,
        },
    })
}

/// Compare two candidate configurations (`baseline` vs `candidate`) over the **exact same poses**
/// (using `baseline.pose_sweep` for both).
pub fn compare_layouts(
    baseline: &SceneConfig,
    candidate: &SceneConfig,
    grid_nx: usize,
    grid_ny: usize,
    render_opts: &RenderOptions,
) -> Result<LayoutComparison, CoreError> {
    let mut cand_aligned = candidate.clone();
    cand_aligned.pose_sweep = baseline.pose_sweep.clone();

    let res_a = evaluate_pose_sweep(baseline, grid_nx, grid_ny, render_opts)?;
    let res_b = evaluate_pose_sweep(&cand_aligned, grid_nx, grid_ny, render_opts)?;

    let max_a = res_a
        .poses
        .iter()
        .map(|p| p.irradiance.max_w_m2)
        .fold(0.0_f64, f64::max);
    let max_b = res_b
        .poses
        .iter()
        .map(|p| p.irradiance.max_w_m2)
        .fold(0.0_f64, f64::max);
    let shared_irradiance_max_w_m2 = max_a.max(max_b);

    let pa = res_a.summary.total_optical_power_w;
    let pb = res_b.summary.total_optical_power_w;
    let power_matched = (pa - pb).abs() <= 0.02 * pa.max(pb).max(1e-6);

    let deltas = ComparisonDeltas {
        total_power_a_w: pa,
        total_power_b_w: pb,
        power_matched,
        delta_worst_uniformity: res_b.summary.worst_uniformity_min_over_max
            - res_a.summary.worst_uniformity_min_over_max,
        delta_worst_contrast: res_b.summary.worst_contrast - res_a.summary.worst_contrast,
        delta_worst_usable_signal_dn: res_b.summary.worst_usable_signal_dn
            - res_a.summary.worst_usable_signal_dn,
        delta_worst_glare_p95: res_b.summary.worst_glare_p95 - res_a.summary.worst_glare_p95,
        delta_worst_saturation: res_b.summary.worst_saturation - res_a.summary.worst_saturation,
        delta_worst_snr: res_b.summary.worst_snr - res_a.summary.worst_snr,
        delta_worst_crlb_px: res_b.summary.worst_crlb_px - res_a.summary.worst_crlb_px,
        delta_mean_contrast: res_b.summary.mean_contrast - res_a.summary.mean_contrast,
    };

    Ok(LayoutComparison {
        baseline: res_a,
        candidate: res_b,
        shared_irradiance_max_w_m2,
        deltas,
    })
}

/// Format a [`PoseSweepResult`] into a CSV string with one row per `(pose, camera)`.
pub fn sweep_to_csv(sweep: &PoseSweepResult) -> String {
    let mut csv = String::from(
        "pose_index,pose_name,camera_id,irr_min_w_m2,irr_mean_w_m2,irr_max_w_m2,irr_uniformity_min_max,white_mean_dn,black_mean_dn,usable_signal_dn,michelson_contrast,weber_contrast,snr_white,mean_glare_frac,p95_glare_frac,saturated_frac,active_to_ambient,visible_gt_features,crlb_proxy_px\n",
    );
    for pose in &sweep.poses {
        for cam in &pose.cameras {
            let _ = writeln!(
                csv,
                "{},\"{}\",{},{:.4},{:.4},{:.4},{:.4},{:.2},{:.2},{:.2},{:.4},{:.4},{:.2},{:.4},{:.4},{:.4},{:.3},{},{:.5}",
                pose.pose_index,
                pose.pose_name.replace('"', "\"\""),
                cam.camera_id,
                pose.irradiance.min_w_m2,
                pose.irradiance.mean_w_m2,
                pose.irradiance.max_w_m2,
                pose.irradiance.uniformity_min_over_max,
                cam.white_mean_dn,
                cam.black_mean_dn,
                cam.usable_signal_dn,
                cam.michelson_contrast,
                cam.weber_contrast,
                cam.snr_white,
                cam.mean_glare_fraction,
                cam.p95_glare_fraction,
                cam.saturated_fraction,
                cam.active_to_ambient_ratio,
                cam.visible_gt_features,
                cam.crlb_proxy_px,
            );
        }
    }
    csv
}
