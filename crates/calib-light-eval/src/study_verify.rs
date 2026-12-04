use std::collections::{BTreeMap, HashMap};

use calib_light_core::{
    AnnularStationDesign, CameraSpec, ControlSolution, NamedPose, Pose3, PreparedOccluder,
    RenderOptions, RigStationInput, SceneConfig, SegmentClass, StationTransport, SyntheticImage,
    TargetFeatureGt, build_pose_occluders, query_segment_visibility,
    render_camera_image_with_resolved,
};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::{DetectorEvalReport, EvalError, evaluate_synthetic_image};

/// Single observed 2D-3D feature correspondence exported for calibration round-trip.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CalibrationObservation {
    pub feature_id: String,
    pub pose_id: String,
    pub pose_index: usize,
    pub camera_id: String,
    pub position_target_m: [f64; 3],
    pub detected_uv: [f64; 2],
    pub gt_uv: [f64; 2],
    /// Estimated isotropic pixel standard deviation (`px`) for weighted bundle adjustment.
    pub sigma_px: f64,
}

/// Complete `vision-calibration`-compatible observation bundle across poses and cameras.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CalibrationObservationBundle {
    pub rig_id: String,
    pub frame_convention: String,
    pub target_normal_local: [f64; 3],
    pub observations: Vec<CalibrationObservation>,
}

/// Per-(rig, pose, camera) summary from station detector verification.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraPoseDetectorVerification {
    pub pose_id: String,
    pub pose_index: usize,
    pub camera_id: String,
    pub expected_visible_count: usize,
    pub fused_matched_count: usize,
    pub unmatched_false_detections: usize,
    pub clipped_roi_count: usize,
    pub motion_rejected_count: usize,
    pub completeness: f64,
    pub mean_bias_px: [f64; 2],
    pub rms_error_px: f64,
    pub p95_error_px: f64,
    pub max_error_px: f64,
    pub contrast: f64,
    pub snr_white: f64,
    pub saturation_fraction: f64,
    pub p95_glare_fraction: f64,
}

/// Per-feature precision vs bias decomposition across repeated deterministic noise trials.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FeatureTrialStability {
    pub feature_id: String,
    pub camera_id: String,
    pub pose_id: String,
    pub trial_count: usize,
    pub mean_bias_px: [f64; 2],
    pub random_precision_rms_px: f64,
}

/// Aggregate multi-pose, multi-camera, multi-trial detector verification report.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StationDetectorVerificationReport {
    pub rig_id: String,
    pub noise_trials: usize,
    pub total_expected_observations: usize,
    pub total_matched_observations: usize,
    pub total_false_detections: usize,
    pub total_clipped_rois: usize,
    pub total_motion_rejected: usize,
    pub overall_completeness: f64,
    pub worst_camera_pose_completeness: f64,
    pub mean_bias_px: [f64; 2],
    pub overall_rms_error_px: f64,
    pub overall_p95_error_px: f64,
    pub worst_rms_error_px: f64,
    pub mean_random_precision_px: f64,
    pub worst_glare_p95: f64,
    pub worst_saturation: f64,
    pub worst_contrast: f64,
    pub worst_case_label: String,
    pub per_camera_pose: Vec<CameraPoseDetectorVerification>,
    pub feature_stability: Vec<FeatureTrialStability>,
    pub observation_bundle: CalibrationObservationBundle,
}

fn check_roi_saturated_and_glare(synth: &SyntheticImage, uv: [f64; 2]) -> (bool, f64) {
    let w = synth.width as isize;
    let h = synth.height as isize;
    let cx = uv[0].round() as isize;
    let cy = uv[1].round() as isize;
    let mut sat = false;
    let mut glare_max = 0.0_f64;
    for dy in -2..=2 {
        for dx in -2..=2 {
            let x = cx + dx;
            let y = cy + dy;
            if x >= 0 && x < w && y >= 0 && y < h {
                let idx = (y as usize) * (synth.width as usize) + (x as usize);
                if synth.saturated_mask[idx] {
                    sat = true;
                }
                glare_max = glare_max.max(f64::from(synth.glare_fraction_map[idx]));
            }
        }
    }
    (sat, glare_max)
}

fn filter_visible_gt_features(
    synth: &SyntheticImage,
    cam: &CameraSpec,
    rig_se3_world: &Pose3,
    target_pose: &Pose3,
    occluders: &[PreparedOccluder],
) -> Vec<TargetFeatureGt> {
    let target_iso = target_pose.to_isometry();
    let pupil = cam.entrance_pupil_world(rig_se3_world);
    let w = f64::from(cam.width_px);
    let h = f64::from(cam.height_px);
    let mut out = Vec::new();
    for gt in &synth.ground_truth_features {
        if gt.pixel_uv[0] < 1.0
            || gt.pixel_uv[0] >= w - 1.0
            || gt.pixel_uv[1] < 1.0
            || gt.pixel_uv[1] >= h - 1.0
        {
            continue;
        }
        let p_w = target_iso.transform_point(&nalgebra::Point3::from(gt.position_target_m));
        if occluders.is_empty()
            || query_segment_visibility(SegmentClass::TargetToPupil, p_w, pupil, occluders).visible
        {
            out.push(TargetFeatureGt {
                id: gt.id.clone(),
                numeric_id: gt.numeric_id,
                grid_coord: gt.grid_coord,
                position_target_m: gt.position_target_m,
            });
        }
    }
    out
}

/// Evaluate real detectors (`ringgrid` with photometric refinement or `PuzzleBoard`) across all
/// specified `pose_indices` and cameras of `rig_in`, supporting single-shot and multi-shot fusion
/// plus repeated deterministic noise trials to separate bias from random precision.
#[allow(clippy::too_many_arguments)]
pub fn verify_station_detectors(
    rig_in: &RigStationInput,
    design: &AnnularStationDesign,
    transport: &StationTransport,
    control: &ControlSolution,
    pose_indices: &[usize],
    render_opts: &RenderOptions,
    noise_trials: usize,
) -> Result<StationDetectorVerificationReport, EvalError> {
    let compiled = rig_in.target.pattern.compile()?;
    let n_trials = noise_trials.clamp(1, 16);
    let poses_to_run: Vec<usize> = if pose_indices.is_empty() {
        (0..rig_in.poses.len()).collect()
    } else {
        pose_indices.to_vec()
    };

    // Map pose_index -> PoseControlEntry
    let cmd_map: HashMap<usize, &_> = control
        .per_pose_commands
        .iter()
        .map(|p| (p.pose_index, p))
        .collect();
    let fallback_cmd = control.per_pose_commands.first();

    let mut base_scene = SceneConfig {
        schema_version: calib_light_core::SCENE_SCHEMA_VERSION,
        name: rig_in.name.clone(),
        description: design.name.clone(),
        rig: rig_in.rig.clone(),
        target: rig_in.target.clone(),
        lighting: Default::default(),
        active_pose: rig_in
            .poses
            .first()
            .map_or_else(Pose3::identity, |np| np.pose),
        pose_sweep: calib_light_core::PoseSweepConfig::Explicit {
            poses: rig_in.poses.clone(),
        },
    };
    base_scene.lighting.ambient.irradiance_w_m2.value = 0.5;
    base_scene.lighting.ambient.wavelength_nm = 550.0;

    // Parallelize across (pose_idx, cam_idx)
    let tasks: Vec<(usize, usize)> = poses_to_run
        .iter()
        .flat_map(|&pi| (0..rig_in.rig.cameras.len()).map(move |ci| (pi, ci)))
        .collect();

    type TrialFeatureObs = (String, [f64; 2], [f64; 3], [f64; 2], f64);
    type PerFeatureShotObsMap = BTreeMap<String, Vec<([f64; 2], [f64; 2], f64)>>;

    struct TaskOutput {
        summary: CameraPoseDetectorVerification,
        trials_obs: Vec<TrialFeatureObs>, // (fid, gt_uv, pos_t, det_uv, sigma)
        trial_series: HashMap<String, Vec<[f64; 2]>>,
        gt_uv_map: HashMap<String, [f64; 2]>,
    }

    let task_results: Vec<TaskOutput> = tasks
        .par_iter()
        .map(|&(p_idx, cam_idx)| -> Result<TaskOutput, EvalError> {
            let NamedPose {
                name: pose_id,
                pose,
            } = &rig_in.poses[p_idx];
            let base_cam = &rig_in.rig.cameras[cam_idx];
            let occluders = build_pose_occluders(
                design,
                &transport.resolved_geom,
                &rig_in.rig,
                pose,
                rig_in.target.width_m,
                rig_in.target.height_m,
                &rig_in.tool,
            );
            let render_occluders: Vec<PreparedOccluder> = occluders
                .iter()
                .filter(|o| o.id() != "reflector_shell")
                .cloned()
                .collect();
            let pose_cmd = cmd_map.get(&p_idx).copied().or(fallback_cmd);
            let shots = pose_cmd.map(|c| c.shots.as_slice()).unwrap_or(&[]);

            let mut expected_vis_count = 0_usize;
            let mut gt_pos_map: HashMap<String, [f64; 3]> = HashMap::new();
            let mut gt_uv_map: HashMap<String, [f64; 2]> = HashMap::new();
            let mut trial_series: HashMap<String, Vec<[f64; 2]>> = HashMap::new();
            let mut first_trial_obs = Vec::new();
            let mut false_det_sum = 0_usize;
            let mut clipped_sum = 0_usize;
            let mut motion_rej_sum = 0_usize;
            let mut last_contrast = 0.0_f64;
            let mut last_snr = 0.0_f64;
            let mut last_sat = 0.0_f64;
            let mut last_glare = 0.0_f64;

            for trial in 0..n_trials {
                let mut shot_reports: Vec<(DetectorEvalReport, SyntheticImage, f64)> =
                    Vec::with_capacity(shots.len().max(1));

                if shots.is_empty() {
                    let mut opts = *render_opts;
                    opts.seed = render_opts.seed.wrapping_add(
                        (p_idx as u64) * 97 + (cam_idx as u64) * 17 + (trial as u64) * 1009,
                    );
                    let sources = transport.to_render_sources_for_pose(
                        design,
                        &rig_in.rig.rig_se3_world,
                        &rig_in.rig.cameras,
                        pose,
                        &vec![0.5; transport.linear_model.n_channels()],
                    );
                    let synth = render_camera_image_with_resolved(
                        &base_scene,
                        &compiled,
                        base_cam,
                        pose,
                        &opts,
                        &sources,
                        &[],
                        &render_occluders,
                    )?;
                    let rep = evaluate_synthetic_image(&synth, &rig_in.target.pattern)?;
                    shot_reports.push((rep, synth, 1.0));
                } else {
                    for sc in shots {
                        let mut cam_shot = base_cam.clone();
                        cam_shot.exposure_ms = sc.exposure_ms;
                        let mut opts = *render_opts;
                        opts.seed = render_opts.seed.wrapping_add(
                            (p_idx as u64) * 97
                                + (cam_idx as u64) * 17
                                + (sc.shot_index as u64) * 7
                                + (trial as u64) * 1009,
                        );
                        let sources = transport.to_render_sources_for_pose(
                            design,
                            &rig_in.rig.rig_se3_world,
                            &rig_in.rig.cameras,
                            pose,
                            &sc.quantized_drives,
                        );
                        let synth = render_camera_image_with_resolved(
                            &base_scene,
                            &compiled,
                            &cam_shot,
                            pose,
                            &opts,
                            &sources,
                            &[],
                            &render_occluders,
                        )?;
                        let rep = evaluate_synthetic_image(&synth, &rig_in.target.pattern)?;
                        shot_reports.push((rep, synth, sc.exposure_ms));
                    }
                }

                if trial == 0 {
                    let vis_gt = filter_visible_gt_features(
                        &shot_reports[0].1,
                        base_cam,
                        &rig_in.rig.rig_se3_world,
                        pose,
                        &occluders,
                    );
                    expected_vis_count = vis_gt.len();
                    for gt in vis_gt {
                        gt_pos_map.insert(gt.id.clone(), gt.position_target_m);
                    }
                    for gt in &shot_reports[0].1.ground_truth_features {
                        gt_uv_map.insert(gt.id.clone(), gt.pixel_uv);
                    }
                }

                // Multi-shot fusion per feature ID with saturation/glare/motion-inconsistency rejection
                let mut per_feat_obs: PerFeatureShotObsMap = BTreeMap::new();
                for (rep, synth, _exp) in &shot_reports {
                    false_det_sum += rep.unmatched_detections.len();
                    last_contrast = rep.rms_error_px.min(0.0) + synth.metrics.michelson_contrast;
                    last_snr = synth.metrics.snr_white;
                    last_sat = last_sat.max(synth.metrics.saturated_fraction);
                    last_glare = last_glare.max(synth.metrics.p95_glare_fraction);

                    let base_sigma = synth.metrics.crlb_proxy_px.clamp(0.01, 1.0);
                    for m in &rep.matches {
                        if !gt_pos_map.contains_key(&m.id) {
                            continue;
                        }
                        let (is_sat, glare_f) = check_roi_saturated_and_glare(synth, m.detected_px);
                        if is_sat {
                            if trial == 0 {
                                clipped_sum += 1;
                            }
                            continue;
                        }
                        let weight_sigma = base_sigma * (1.0 + 3.0 * glare_f);
                        per_feat_obs.entry(m.id.clone()).or_default().push((
                            m.detected_px,
                            m.gt_px,
                            weight_sigma,
                        ));
                    }
                }

                for (fid, obs_list) in per_feat_obs {
                    if obs_list.is_empty() {
                        continue;
                    }
                    // Motion-consistency check across shots: reject outlier > 1.5 px from shot median
                    let (fused_uv, gt_uv, sigma_eff) = if obs_list.len() == 1 {
                        obs_list[0]
                    } else {
                        let mut xs: Vec<f64> = obs_list.iter().map(|o| o.0[0]).collect();
                        let mut ys: Vec<f64> = obs_list.iter().map(|o| o.0[1]).collect();
                        xs.sort_by(|a, b| a.total_cmp(b));
                        ys.sort_by(|a, b| a.total_cmp(b));
                        let med_x = xs[xs.len() / 2];
                        let med_y = ys[ys.len() / 2];

                        let mut w_sum = 0.0;
                        let mut ux_sum = 0.0;
                        let mut uy_sum = 0.0;
                        for &(det, _, sig) in &obs_list {
                            let d_med = (det[0] - med_x).hypot(det[1] - med_y);
                            if d_med > 1.5 {
                                if trial == 0 {
                                    motion_rej_sum += 1;
                                }
                                continue;
                            }
                            let w = 1.0 / (sig * sig).max(1e-6);
                            w_sum += w;
                            ux_sum += w * det[0];
                            uy_sum += w * det[1];
                        }
                        if w_sum > 0.0 {
                            (
                                [ux_sum / w_sum, uy_sum / w_sum],
                                obs_list[0].1,
                                (1.0 / w_sum).sqrt(),
                            )
                        } else {
                            obs_list[0]
                        }
                    };

                    trial_series.entry(fid.clone()).or_default().push(fused_uv);
                    if trial == 0 {
                        let pos_t = gt_pos_map[&fid];
                        first_trial_obs.push((fid, gt_uv, pos_t, fused_uv, sigma_eff));
                    }
                }
            }

            let matched = first_trial_obs.len();
            let completeness = if expected_vis_count > 0 {
                (matched as f64 / expected_vis_count as f64).clamp(0.0, 1.0)
            } else {
                1.0
            };
            let (mean_bias_px, rms_error_px, p95_error_px, max_error_px) = if matched == 0 {
                ([0.0, 0.0], f64::NAN, f64::NAN, f64::NAN)
            } else {
                let n = matched as f64;
                let mut sx = 0.0;
                let mut sy = 0.0;
                let mut s2 = 0.0;
                let mut rads = Vec::with_capacity(matched);
                for (_, gt_uv, _, det_uv, _) in &first_trial_obs {
                    let dx = det_uv[0] - gt_uv[0];
                    let dy = det_uv[1] - gt_uv[1];
                    let r = dx.hypot(dy);
                    sx += dx;
                    sy += dy;
                    s2 += r * r;
                    rads.push(r);
                }
                rads.sort_by(|a, b| a.total_cmp(b));
                let i95 = (((rads.len() - 1) as f64) * 0.95).round() as usize;
                (
                    [sx / n, sy / n],
                    (s2 / n).sqrt(),
                    rads[i95],
                    *rads.last().unwrap_or(&0.0),
                )
            };

            Ok(TaskOutput {
                summary: CameraPoseDetectorVerification {
                    pose_id: pose_id.clone(),
                    pose_index: p_idx,
                    camera_id: base_cam.id.clone(),
                    expected_visible_count: expected_vis_count,
                    fused_matched_count: matched,
                    unmatched_false_detections: false_det_sum / n_trials,
                    clipped_roi_count: clipped_sum,
                    motion_rejected_count: motion_rej_sum,
                    completeness,
                    mean_bias_px,
                    rms_error_px,
                    p95_error_px,
                    max_error_px,
                    contrast: last_contrast,
                    snr_white: last_snr,
                    saturation_fraction: last_sat,
                    p95_glare_fraction: last_glare,
                },
                trials_obs: first_trial_obs,
                trial_series,
                gt_uv_map,
            })
        })
        .collect::<Result<Vec<_>, _>>()?;

    // Aggregate across all poses & cameras
    let mut total_exp = 0_usize;
    let mut total_matched = 0_usize;
    let mut total_false = 0_usize;
    let mut total_clipped = 0_usize;
    let mut total_motion = 0_usize;
    let mut worst_comp = 1.0_f64;
    let mut worst_rms = 0.0_f64;
    let mut worst_glare = 0.0_f64;
    let mut worst_sat = 0.0_f64;
    let mut worst_contrast = f64::INFINITY;
    let mut worst_label = "none".to_string();

    let mut all_rads = Vec::new();
    let mut sum_dx = 0.0_f64;
    let mut sum_dy = 0.0_f64;
    let mut sum_sq = 0.0_f64;
    let mut per_camera_pose = Vec::with_capacity(task_results.len());
    let mut observations = Vec::new();
    let mut feature_stability = Vec::new();
    let mut prec_sum = 0.0_f64;
    let mut prec_cnt = 0_usize;

    for out in task_results {
        let s = &out.summary;
        total_exp += s.expected_visible_count;
        total_matched += s.fused_matched_count;
        total_false += s.unmatched_false_detections;
        total_clipped += s.clipped_roi_count;
        total_motion += s.motion_rejected_count;
        worst_comp = worst_comp.min(s.completeness);
        worst_glare = worst_glare.max(s.p95_glare_fraction);
        worst_sat = worst_sat.max(s.saturation_fraction);
        worst_contrast = worst_contrast.min(s.contrast);
        if s.rms_error_px.is_finite() && s.rms_error_px > worst_rms {
            worst_rms = s.rms_error_px;
            worst_label = format!("{} @ {}", s.camera_id, s.pose_id);
        }

        for (fid, gt_uv, pos_t, det_uv, sig) in out.trials_obs {
            let dx = det_uv[0] - gt_uv[0];
            let dy = det_uv[1] - gt_uv[1];
            let r = dx.hypot(dy);
            sum_dx += dx;
            sum_dy += dy;
            sum_sq += r * r;
            all_rads.push(r);
            observations.push(CalibrationObservation {
                feature_id: fid,
                pose_id: s.pose_id.clone(),
                pose_index: s.pose_index,
                camera_id: s.camera_id.clone(),
                position_target_m: pos_t,
                detected_uv: det_uv,
                gt_uv,
                sigma_px: sig,
            });
        }

        if n_trials >= 2 {
            for (fid, pts) in out.trial_series {
                if pts.len() < 2 {
                    continue;
                }
                let m = pts.len() as f64;
                let mx = pts.iter().map(|p| p[0]).sum::<f64>() / m;
                let my = pts.iter().map(|p| p[1]).sum::<f64>() / m;
                let var = pts
                    .iter()
                    .map(|p| (p[0] - mx).powi(2) + (p[1] - my).powi(2))
                    .sum::<f64>()
                    / m;
                let prec = var.sqrt();
                prec_sum += prec;
                prec_cnt += 1;
                let gt_uv = out.gt_uv_map.get(&fid).copied().unwrap_or([mx, my]);
                feature_stability.push(FeatureTrialStability {
                    feature_id: fid,
                    camera_id: s.camera_id.clone(),
                    pose_id: s.pose_id.clone(),
                    trial_count: pts.len(),
                    mean_bias_px: [mx - gt_uv[0], my - gt_uv[1]],
                    random_precision_rms_px: prec,
                });
            }
        }
        per_camera_pose.push(out.summary);
    }

    all_rads.sort_by(|a, b| a.total_cmp(b));
    let overall_comp = if total_exp > 0 {
        (total_matched as f64 / total_exp as f64).clamp(0.0, 1.0)
    } else {
        1.0
    };
    let n_obs = all_rads.len().max(1) as f64;
    let p95 = if all_rads.is_empty() {
        f64::NAN
    } else {
        all_rads[(((all_rads.len() - 1) as f64) * 0.95).round() as usize]
    };

    Ok(StationDetectorVerificationReport {
        rig_id: rig_in.id.clone(),
        noise_trials: n_trials,
        total_expected_observations: total_exp,
        total_matched_observations: total_matched,
        total_false_detections: total_false,
        total_clipped_rois: total_clipped,
        total_motion_rejected: total_motion,
        overall_completeness: overall_comp,
        worst_camera_pose_completeness: worst_comp,
        mean_bias_px: [sum_dx / n_obs, sum_dy / n_obs],
        overall_rms_error_px: if all_rads.is_empty() {
            f64::NAN
        } else {
            (sum_sq / n_obs).sqrt()
        },
        overall_p95_error_px: p95,
        worst_rms_error_px: worst_rms,
        mean_random_precision_px: if prec_cnt > 0 {
            prec_sum / (prec_cnt as f64)
        } else {
            0.0
        },
        worst_glare_p95: worst_glare,
        worst_saturation: worst_sat,
        worst_contrast: if worst_contrast.is_finite() {
            worst_contrast
        } else {
            0.0
        },
        worst_case_label: worst_label,
        per_camera_pose,
        feature_stability,
        observation_bundle: CalibrationObservationBundle {
            rig_id: rig_in.id.clone(),
            frame_convention: "opencv_pinhole_brown_conrady5_scheimpflug".into(),
            target_normal_local: [0.0, 0.0, -1.0],
            observations,
        },
    })
}
