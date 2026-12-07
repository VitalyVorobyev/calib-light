use std::collections::{BTreeMap, HashMap};

use calib_light_core::{CameraRig, CameraSpec, DistortionModel, NamedPose, Pose3, SensorTilt};
use nalgebra::{
    DMatrix, DVector, Isometry3, Point2, Point3, Translation3, UnitQuaternion, Vector3,
};
use serde::{Deserialize, Serialize};

use crate::EvalError;
use crate::study_verify::{CalibrationObservation, CalibrationObservationBundle};

/// Configuration for the self-contained pure-Rust multi-camera calibration round-trip solver.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CalibrationSolveConfig {
    #[serde(default = "default_true")]
    pub fit_intrinsics: bool,
    #[serde(default = "default_true")]
    pub fit_distortion: bool,
    #[serde(default)]
    pub fit_k3: bool,
    #[serde(default)]
    pub fit_scheimpflug: bool,
    #[serde(default = "default_true")]
    pub fit_extrinsics: bool,
    #[serde(default = "default_max_iters")]
    pub max_iters: usize,
    /// Optional initial perturbation applied to GT seed to verify basin of convergence (e.g. `0.02` = 2% focal perturbation).
    #[serde(default = "default_init_perturb")]
    pub init_perturb_scale: f64,
}

fn default_true() -> bool {
    true
}
fn default_max_iters() -> usize {
    25
}
fn default_init_perturb() -> f64 {
    0.015
}

impl Default for CalibrationSolveConfig {
    fn default() -> Self {
        Self {
            fit_intrinsics: true,
            fit_distortion: true,
            fit_k3: false,
            fit_scheimpflug: false,
            fit_extrinsics: true,
            max_iters: default_max_iters(),
            init_perturb_scale: default_init_perturb(),
        }
    }
}

/// Per-camera parameter error against independent synthetic ground truth.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraCalibrationDrift {
    pub camera_id: String,
    pub dfx_px: f64,
    pub dfy_px: f64,
    pub dcx_px: f64,
    pub dcy_px: f64,
    pub distortion_field_rms_px: f64,
    pub rel_rot_err_deg: f64,
    pub rel_trans_err_mm: f64,
    pub scheimpflug_tilt_err_deg: f64,
}

/// Full report of the calibration round-trip against independent ground truth.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CalibrationRoundTripReport {
    pub rig_id: String,
    pub train_poses_count: usize,
    pub heldout_poses_count: usize,
    pub heldout_poses_failed: usize,
    pub train_observations: usize,
    pub heldout_observations: usize,
    pub lm_iterations: usize,
    pub train_reproj_rms_px: f64,
    pub heldout_reproj_rms_px: f64,
    pub heldout_reproj_p95_px: f64,
    pub max_focal_err_px: f64,
    pub max_pp_err_px: f64,
    pub max_distortion_field_rms_px: f64,
    pub max_rel_rot_err_deg: f64,
    pub max_rel_trans_err_mm: f64,
    pub converged: bool,
    pub per_camera: Vec<CameraCalibrationDrift>,
    pub fitted_rig: CameraRig,
}

fn se3_exp(delta: &[f64]) -> Isometry3<f64> {
    let rot = UnitQuaternion::from_scaled_axis(Vector3::new(delta[0], delta[1], delta[2]));
    let tr = Translation3::new(delta[3], delta[4], delta[5]);
    Isometry3::from_parts(tr, rot)
}

fn project_camera_local(cam: &CameraSpec, p_rig: Point3<f64>) -> Option<[f64; 2]> {
    let p_cam = cam.cam_se3_rig.to_isometry().transform_point(&p_rig);
    if p_cam.z <= 1e-4 {
        return None;
    }
    let n = Point2::new(p_cam.x / p_cam.z, p_cam.y / p_cam.z);
    let d = cam.distortion.distort(n);
    let s = cam.sensor_tilt.normalized_to_sensor(d).ok()?;
    Some([cam.fx * s.x + cam.cx, cam.fy * s.y + cam.cy])
}

fn distortion_rms_against(gt: &CameraSpec, fit: &CameraSpec) -> f64 {
    let mut sq_sum = 0.0;
    let mut cnt = 0_usize;
    let w = f64::from(gt.width_px).max(64.0);
    let h = f64::from(gt.height_px).max(64.0);
    for iy in 0..5 {
        let v = (iy as f64 + 0.5) / 5.0 * h;
        for ix in 0..5 {
            let u = (ix as f64 + 0.5) / 5.0 * w;
            let n = Point2::new((u - gt.cx) / gt.fx.max(1.0), (v - gt.cy) / gt.fy.max(1.0));
            let dg = gt.distortion.distort(n);
            let df = fit.distortion.distort(n);
            let du = (df.x - dg.x) * gt.fx;
            let dv = (df.y - dg.y) * gt.fy;
            sq_sum += du * du + dv * dv;
            cnt += 1;
        }
    }
    (sq_sum / (cnt.max(1) as f64)).sqrt()
}

/// Solve 6-DoF rig-to-target pose for one held-out pose via damped Gauss-Newton.
fn solve_pose_lm(
    rig: &CameraRig,
    cam_map: &HashMap<String, usize>,
    obs: &[&CalibrationObservation],
    init_pose: &Pose3,
) -> Option<(Pose3, Vec<f64>)> {
    if obs.len() < 4 {
        return None;
    }
    let mut iso = init_pose.to_isometry();
    let mut lambda = 1e-3_f64;

    let eval_res = |pose_iso: &Isometry3<f64>| -> Option<(DVector<f64>, f64)> {
        let mut r = Vec::with_capacity(obs.len() * 2);
        let mut cost = 0.0;
        for o in obs {
            let &ci = cam_map.get(&o.camera_id)?;
            let p_rig = pose_iso.transform_point(&Point3::from(o.position_target_m));
            let proj = project_camera_local(&rig.cameras[ci], p_rig)?;
            let inv_s = 1.0 / o.sigma_px.max(0.05);
            let rx = (proj[0] - o.detected_uv[0]) * inv_s;
            let ry = (proj[1] - o.detected_uv[1]) * inv_s;
            cost += rx * rx + ry * ry;
            r.push(rx);
            r.push(ry);
        }
        Some((DVector::from_vec(r), cost))
    };

    let (mut cur_r, mut cur_cost) = eval_res(&iso)?;
    for _ in 0..15 {
        let m = cur_r.len();
        let mut j_mat = DMatrix::<f64>::zeros(m, 6);
        let eps = 1e-6;
        for k in 0..6 {
            let mut d = [0.0_f64; 6];
            d[k] = eps;
            let iso_p = se3_exp(&d) * iso;
            if let Some((rp, _)) = eval_res(&iso_p) {
                let col = (&rp - &cur_r) / eps;
                j_mat.set_column(k, &col);
            }
        }
        let mut jtj = j_mat.transpose() * &j_mat;
        for k in 0..6 {
            jtj[(k, k)] += lambda * (1.0 + jtj[(k, k)]);
        }
        let g = j_mat.transpose() * &cur_r;
        if let Some(step) = jtj.lu().solve(&(-g)) {
            if step.norm() < 1e-8 {
                break;
            }
            let cand_iso = se3_exp(step.as_slice()) * iso;
            if let Some((cand_r, cand_cost)) = eval_res(&cand_iso)
                && cand_cost < cur_cost
            {
                iso = cand_iso;
                cur_r = cand_r;
                cur_cost = cand_cost;
                lambda = (lambda * 0.3).max(1e-7);
                continue;
            }
        }
        lambda *= 5.0;
    }

    let mut rad_errs = Vec::with_capacity(obs.len());
    for o in obs {
        let ci = cam_map[&o.camera_id];
        let p_rig = iso.transform_point(&Point3::from(o.position_target_m));
        let proj = project_camera_local(&rig.cameras[ci], p_rig)?;
        rad_errs.push((proj[0] - o.detected_uv[0]).hypot(proj[1] - o.detected_uv[1]));
    }
    Some((Pose3::from_isometry(&iso), rad_errs))
}

/// Run a multi-camera planar calibration round-trip from an observation bundle and compare
/// recovered intrinsics, distortion, extrinsics, and held-out pose projections against ground truth.
pub fn run_calibration_roundtrip(
    bundle: &CalibrationObservationBundle,
    gt_rig: &CameraRig,
    gt_poses: &[NamedPose],
    train_pose_indices: &[usize],
    heldout_pose_indices: &[usize],
    cfg: &CalibrationSolveConfig,
) -> Result<CalibrationRoundTripReport, EvalError> {
    if gt_rig.cameras.is_empty() {
        return Err(EvalError::InvalidConfig(
            "ground truth rig has zero cameras".into(),
        ));
    }
    if bundle.observations.is_empty() {
        return Err(EvalError::InvalidConfig(
            "observation bundle is empty".into(),
        ));
    }

    let cam_map: HashMap<String, usize> = gt_rig
        .cameras
        .iter()
        .enumerate()
        .map(|(i, c)| (c.id.clone(), i))
        .collect();

    let mut train_by_pose: BTreeMap<usize, Vec<&CalibrationObservation>> = BTreeMap::new();
    let mut val_by_pose: BTreeMap<usize, Vec<&CalibrationObservation>> = BTreeMap::new();
    for o in &bundle.observations {
        if !cam_map.contains_key(&o.camera_id) {
            continue;
        }
        if train_pose_indices.is_empty() || train_pose_indices.contains(&o.pose_index) {
            train_by_pose.entry(o.pose_index).or_default().push(o);
        } else if heldout_pose_indices.contains(&o.pose_index) {
            val_by_pose.entry(o.pose_index).or_default().push(o);
        }
    }
    if train_by_pose.is_empty() {
        return Err(EvalError::InvalidConfig(
            "no training observations match active cameras/poses".into(),
        ));
    }

    // Initialize perturbed camera rig & poses
    let mut rig = gt_rig.clone();
    let p_sc = cfg.init_perturb_scale.clamp(0.0, 0.15);
    for (ci, cam) in rig.cameras.iter_mut().enumerate() {
        if cfg.fit_intrinsics && p_sc > 0.0 {
            let sign = if ci % 2 == 0 { 1.0 } else { -1.0 };
            cam.fx *= 1.0 + sign * p_sc;
            cam.fy *= 1.0 - sign * p_sc * 0.8;
            cam.cx += sign * p_sc * 60.0;
            cam.cy -= sign * p_sc * 40.0;
        }
        if cfg.fit_distortion && p_sc > 0.0 {
            if let DistortionModel::BrownConrady5 {
                ref mut k1,
                ref mut k2,
                ref mut p1,
                ref mut p2,
                ..
            } = cam.distortion
            {
                *k1 *= 0.85;
                *k2 *= 0.85;
                *p1 = 0.0;
                *p2 = 0.0;
            } else {
                cam.distortion = DistortionModel::BrownConrady5 {
                    k1: 0.0,
                    k2: 0.0,
                    k3: 0.0,
                    p1: 0.0,
                    p2: 0.0,
                    iters: 12,
                };
            }
        }
        if cfg.fit_extrinsics && ci > 0 && p_sc > 0.0 {
            let d = [
                0.008 * p_sc * 20.0,
                -0.006 * p_sc * 20.0,
                0.004 * p_sc * 20.0,
                0.0015,
                -0.001,
                0.001,
            ];
            let iso = se3_exp(&d) * cam.cam_se3_rig.to_isometry();
            cam.cam_se3_rig = Pose3::from_isometry(&iso);
        }
    }

    let train_pose_list: Vec<usize> = train_by_pose.keys().copied().collect();
    let mut pose_isos: Vec<Isometry3<f64>> = train_pose_list
        .iter()
        .map(|&pi| {
            let base = gt_poses
                .get(pi)
                .map_or_else(Isometry3::identity, |np| np.pose.to_isometry());
            if p_sc > 0.0 {
                se3_exp(&[
                    0.015 * p_sc * 20.0,
                    -0.012 * p_sc * 20.0,
                    0.0,
                    0.001,
                    -0.001,
                    0.002,
                ]) * base
            } else {
                base
            }
        })
        .collect();

    // Parameter layout indexing helper
    let n_cams = rig.cameras.len();
    let intrinsics_per_cam = if cfg.fit_intrinsics { 4 } else { 0 };
    let dist_per_cam = if cfg.fit_distortion {
        if cfg.fit_k3 { 5 } else { 4 }
    } else {
        0
    };
    let tilt_per_cam = if cfg.fit_scheimpflug { 2 } else { 0 };
    let cam_param_stride = intrinsics_per_cam + dist_per_cam + tilt_per_cam;
    let ext_params = if cfg.fit_extrinsics && n_cams > 1 {
        (n_cams - 1) * 6
    } else {
        0
    };
    let pose_params = train_pose_list.len() * 6;
    let total_params = n_cams * cam_param_stride + ext_params + pose_params;

    let train_obs_flat: Vec<(usize, &CalibrationObservation)> = train_pose_list
        .iter()
        .enumerate()
        .flat_map(|(local_pi, &orig_pi)| {
            train_by_pose[&orig_pi].iter().map(move |&o| (local_pi, o))
        })
        .collect();

    let eval_bundle_res =
        |r_rig: &CameraRig, r_poses: &[Isometry3<f64>]| -> Option<(DVector<f64>, f64)> {
            let mut r = Vec::with_capacity(train_obs_flat.len() * 2);
            let mut cost = 0.0;
            for &(local_pi, o) in &train_obs_flat {
                let ci = cam_map[&o.camera_id];
                let p_rig = r_poses[local_pi].transform_point(&Point3::from(o.position_target_m));
                let proj = project_camera_local(&r_rig.cameras[ci], p_rig)?;
                let inv_s = 1.0 / o.sigma_px.max(0.05);
                let rx = (proj[0] - o.detected_uv[0]) * inv_s;
                let ry = (proj[1] - o.detected_uv[1]) * inv_s;
                cost += rx * rx + ry * ry;
                r.push(rx);
                r.push(ry);
            }
            Some((DVector::from_vec(r), cost))
        };

    let apply_step = |base_rig: &CameraRig,
                      base_poses: &[Isometry3<f64>],
                      step: &[f64]|
     -> (CameraRig, Vec<Isometry3<f64>>) {
        let mut out_rig = base_rig.clone();
        let mut out_poses = base_poses.to_vec();
        for (ci, cam) in out_rig.cameras.iter_mut().enumerate() {
            let mut off = ci * cam_param_stride;
            if cfg.fit_intrinsics {
                cam.fx = (cam.fx + step[off]).max(50.0);
                cam.fy = (cam.fy + step[off + 1]).max(50.0);
                cam.cx += step[off + 2];
                cam.cy += step[off + 3];
                off += 4;
            }
            if cfg.fit_distortion {
                if let DistortionModel::BrownConrady5 {
                    ref mut k1,
                    ref mut k2,
                    ref mut k3,
                    ref mut p1,
                    ref mut p2,
                    ..
                } = cam.distortion
                {
                    *k1 += step[off];
                    *k2 += step[off + 1];
                    *p1 += step[off + 2];
                    *p2 += step[off + 3];
                    if cfg.fit_k3 {
                        *k3 += step[off + 4];
                    }
                }
                off += dist_per_cam;
            }
            if cfg.fit_scheimpflug {
                let (tx, ty) = match cam.sensor_tilt {
                    SensorTilt::Identity => (0.0, 0.0),
                    SensorTilt::Scheimpflug {
                        tilt_x_rad,
                        tilt_y_rad,
                    } => (tilt_x_rad, tilt_y_rad),
                };
                cam.sensor_tilt = SensorTilt::Scheimpflug {
                    tilt_x_rad: (tx + step[off]).clamp(-0.6, 0.6),
                    tilt_y_rad: (ty + step[off + 1]).clamp(-0.6, 0.6),
                };
            }
        }
        if cfg.fit_extrinsics && n_cams > 1 {
            let base_ext = n_cams * cam_param_stride;
            for (ci, cam) in out_rig.cameras.iter_mut().enumerate().take(n_cams).skip(1) {
                let off = base_ext + (ci - 1) * 6;
                let iso = se3_exp(&step[off..off + 6]) * cam.cam_se3_rig.to_isometry();
                cam.cam_se3_rig = Pose3::from_isometry(&iso);
            }
        }
        let base_pose_off = n_cams * cam_param_stride + ext_params;
        for (pi, pose) in out_poses.iter_mut().enumerate() {
            let off = base_pose_off + pi * 6;
            *pose = se3_exp(&step[off..off + 6]) * (*pose);
        }
        (out_rig, out_poses)
    };

    let mut obs_by_cam: Vec<Vec<usize>> = vec![Vec::new(); n_cams];
    let mut obs_by_pose: Vec<Vec<usize>> = vec![Vec::new(); train_pose_list.len()];
    for (obs_idx, &(local_pi, o)) in train_obs_flat.iter().enumerate() {
        let ci = cam_map[&o.camera_id];
        obs_by_cam[ci].push(obs_idx);
        obs_by_pose[local_pi].push(obs_idx);
    }

    let (mut cur_r, mut cur_cost) = eval_bundle_res(&rig, &pose_isos).ok_or_else(|| {
        EvalError::DetectorFailure("initial calibration projection failed".into())
    })?;
    let mut lambda = 1e-2_f64;
    let mut iters_run = 0_usize;
    let m_obs = cur_r.len();

    if total_params > 0 {
        let base_ext = n_cams * cam_param_stride;
        let base_pose_off = base_ext + ext_params;
        for it in 0..cfg.max_iters.clamp(1, 50) {
            iters_run = it + 1;
            let mut j_mat = DMatrix::<f64>::zeros(m_obs, total_params);
            for p_col in 0..total_params {
                let eps =
                    if p_col < base_ext && (p_col % cam_param_stride) < 4 && cfg.fit_intrinsics {
                        1e-3
                    } else {
                        1e-6
                    };
                if p_col < base_ext {
                    let ci = p_col / cam_param_stride;
                    let local_k = p_col % cam_param_stride;
                    let mut p_cam = rig.cameras[ci].clone();
                    let mut k_off = 0;
                    if cfg.fit_intrinsics {
                        if local_k < 4 {
                            match local_k {
                                0 => p_cam.fx = (p_cam.fx + eps).max(50.0),
                                1 => p_cam.fy = (p_cam.fy + eps).max(50.0),
                                2 => p_cam.cx += eps,
                                _ => p_cam.cy += eps,
                            }
                        }
                        k_off += 4;
                    }
                    if cfg.fit_distortion {
                        if local_k >= k_off && local_k < k_off + dist_per_cam {
                            let dk = local_k - k_off;
                            if let DistortionModel::BrownConrady5 {
                                ref mut k1,
                                ref mut k2,
                                ref mut k3,
                                ref mut p1,
                                ref mut p2,
                                ..
                            } = p_cam.distortion
                            {
                                match dk {
                                    0 => *k1 += eps,
                                    1 => *k2 += eps,
                                    2 => *p1 += eps,
                                    3 => *p2 += eps,
                                    _ => *k3 += eps,
                                }
                            }
                        }
                        k_off += dist_per_cam;
                    }
                    if cfg.fit_scheimpflug && local_k >= k_off {
                        let tk = local_k - k_off;
                        let (tx, ty) = match p_cam.sensor_tilt {
                            SensorTilt::Identity => (0.0, 0.0),
                            SensorTilt::Scheimpflug {
                                tilt_x_rad,
                                tilt_y_rad,
                            } => (tilt_x_rad, tilt_y_rad),
                        };
                        p_cam.sensor_tilt = SensorTilt::Scheimpflug {
                            tilt_x_rad: if tk == 0 {
                                (tx + eps).clamp(-0.6, 0.6)
                            } else {
                                tx
                            },
                            tilt_y_rad: if tk == 1 {
                                (ty + eps).clamp(-0.6, 0.6)
                            } else {
                                ty
                            },
                        };
                    }
                    for &obs_idx in &obs_by_cam[ci] {
                        let (local_pi, o) = train_obs_flat[obs_idx];
                        let p_rig =
                            pose_isos[local_pi].transform_point(&Point3::from(o.position_target_m));
                        if let Some(proj) = project_camera_local(&p_cam, p_rig) {
                            let inv_s = 1.0 / o.sigma_px.max(0.05);
                            let rx = (proj[0] - o.detected_uv[0]) * inv_s;
                            let ry = (proj[1] - o.detected_uv[1]) * inv_s;
                            j_mat[(obs_idx * 2, p_col)] = (rx - cur_r[obs_idx * 2]) / eps;
                            j_mat[(obs_idx * 2 + 1, p_col)] = (ry - cur_r[obs_idx * 2 + 1]) / eps;
                        }
                    }
                } else if p_col < base_pose_off {
                    let ci = 1 + (p_col - base_ext) / 6;
                    let axis = (p_col - base_ext) % 6;
                    let mut p_cam = rig.cameras[ci].clone();
                    let mut d6 = [0.0_f64; 6];
                    d6[axis] = eps;
                    let iso = se3_exp(&d6) * p_cam.cam_se3_rig.to_isometry();
                    p_cam.cam_se3_rig = Pose3::from_isometry(&iso);
                    for &obs_idx in &obs_by_cam[ci] {
                        let (local_pi, o) = train_obs_flat[obs_idx];
                        let p_rig =
                            pose_isos[local_pi].transform_point(&Point3::from(o.position_target_m));
                        if let Some(proj) = project_camera_local(&p_cam, p_rig) {
                            let inv_s = 1.0 / o.sigma_px.max(0.05);
                            let rx = (proj[0] - o.detected_uv[0]) * inv_s;
                            let ry = (proj[1] - o.detected_uv[1]) * inv_s;
                            j_mat[(obs_idx * 2, p_col)] = (rx - cur_r[obs_idx * 2]) / eps;
                            j_mat[(obs_idx * 2 + 1, p_col)] = (ry - cur_r[obs_idx * 2 + 1]) / eps;
                        }
                    }
                } else {
                    let local_pi = (p_col - base_pose_off) / 6;
                    let axis = (p_col - base_pose_off) % 6;
                    let mut d6 = [0.0_f64; 6];
                    d6[axis] = eps;
                    let p_iso = se3_exp(&d6) * pose_isos[local_pi];
                    for &obs_idx in &obs_by_pose[local_pi] {
                        let (_, o) = train_obs_flat[obs_idx];
                        let ci = cam_map[&o.camera_id];
                        let p_rig = p_iso.transform_point(&Point3::from(o.position_target_m));
                        if let Some(proj) = project_camera_local(&rig.cameras[ci], p_rig) {
                            let inv_s = 1.0 / o.sigma_px.max(0.05);
                            let rx = (proj[0] - o.detected_uv[0]) * inv_s;
                            let ry = (proj[1] - o.detected_uv[1]) * inv_s;
                            j_mat[(obs_idx * 2, p_col)] = (rx - cur_r[obs_idx * 2]) / eps;
                            j_mat[(obs_idx * 2 + 1, p_col)] = (ry - cur_r[obs_idx * 2 + 1]) / eps;
                        }
                    }
                }
            }
            let mut jtj = j_mat.transpose() * &j_mat;
            for k in 0..total_params {
                jtj[(k, k)] += lambda * (1.0 + jtj[(k, k)]);
            }
            let g = j_mat.transpose() * &cur_r;
            if let Some(step) = jtj.lu().solve(&(-g)) {
                let step_norm = step.norm();
                let (cand_rig, cand_poses) = apply_step(&rig, &pose_isos, step.as_slice());
                if let Some((cand_r, cand_cost)) = eval_bundle_res(&cand_rig, &cand_poses)
                    && cand_cost <= cur_cost
                {
                    let rel_impr = (cur_cost - cand_cost) / cur_cost.max(1e-9);
                    rig = cand_rig;
                    pose_isos = cand_poses;
                    cur_r = cand_r;
                    cur_cost = cand_cost;
                    lambda = (lambda * 0.35).max(1e-7);
                    if step_norm < 1e-7 || rel_impr < 1e-7 {
                        break;
                    }
                    continue;
                }
            }
            lambda *= 5.0;
        }
    }

    // Compute final training RMS in raw pixels
    let mut train_sq = 0.0;
    for &(local_pi, o) in &train_obs_flat {
        let ci = cam_map[&o.camera_id];
        let p_rig = pose_isos[local_pi].transform_point(&Point3::from(o.position_target_m));
        if let Some(proj) = project_camera_local(&rig.cameras[ci], p_rig) {
            let r2 = (proj[0] - o.detected_uv[0]).powi(2) + (proj[1] - o.detected_uv[1]).powi(2);
            train_sq += r2;
        }
    }
    let train_reproj_rms_px = (train_sq / (train_obs_flat.len().max(1) as f64)).sqrt();

    // Evaluate held-out poses via PnP
    let mut heldout_errs = Vec::new();
    let mut heldout_failed = 0_usize;
    let mut heldout_obs_count = 0_usize;
    for (&pi, obs) in &val_by_pose {
        heldout_obs_count += obs.len();
        let init_p = gt_poses.get(pi).map_or_else(Pose3::identity, |np| np.pose);
        if let Some((_, errs)) = solve_pose_lm(&rig, &cam_map, obs, &init_p) {
            heldout_errs.extend(errs);
        } else {
            heldout_failed += 1;
        }
    }
    heldout_errs.sort_by(|a, b| a.total_cmp(b));
    let heldout_reproj_rms_px = if heldout_errs.is_empty() {
        train_reproj_rms_px
    } else {
        (heldout_errs.iter().map(|e| e * e).sum::<f64>() / (heldout_errs.len() as f64)).sqrt()
    };
    let heldout_reproj_p95_px = if heldout_errs.is_empty() {
        train_reproj_rms_px
    } else {
        heldout_errs[(((heldout_errs.len() - 1) as f64) * 0.95).round() as usize]
    };

    // Align gauge on cam_0 and compare parameters against GT
    let align_rig_gt = gt_rig.cameras[0].cam_se3_rig.to_isometry().inverse()
        * rig.cameras[0].cam_se3_rig.to_isometry();

    let mut per_camera = Vec::with_capacity(n_cams);
    let mut max_focal_err = 0.0_f64;
    let mut max_pp_err = 0.0_f64;
    let mut max_dist_rms = 0.0_f64;
    let mut max_rot_deg = 0.0_f64;
    let mut max_trans_mm = 0.0_f64;

    for (gt_c, fit_c) in gt_rig.cameras.iter().zip(rig.cameras.iter()) {
        let dfx = (fit_c.fx - gt_c.fx).abs();
        let dfy = (fit_c.fy - gt_c.fy).abs();
        let dcx = (fit_c.cx - gt_c.cx).abs();
        let dcy = (fit_c.cy - gt_c.cy).abs();
        let dist_rms = distortion_rms_against(gt_c, fit_c);

        let fit_aligned = fit_c.cam_se3_rig.to_isometry() * align_rig_gt.inverse();
        let delta_ext = gt_c.cam_se3_rig.to_isometry() * fit_aligned.inverse();
        let rot_deg = delta_ext.rotation.angle().to_degrees();
        let trans_mm = delta_ext.translation.vector.norm() * 1000.0;

        let (gtx, gty) = match gt_c.sensor_tilt {
            SensorTilt::Identity => (0.0, 0.0),
            SensorTilt::Scheimpflug {
                tilt_x_rad,
                tilt_y_rad,
            } => (tilt_x_rad, tilt_y_rad),
        };
        let (ftx, fty) = match fit_c.sensor_tilt {
            SensorTilt::Identity => (0.0, 0.0),
            SensorTilt::Scheimpflug {
                tilt_x_rad,
                tilt_y_rad,
            } => (tilt_x_rad, tilt_y_rad),
        };
        let tilt_err = (ftx - gtx).hypot(fty - gty).to_degrees();

        max_focal_err = max_focal_err.max(dfx).max(dfy);
        max_pp_err = max_pp_err.max(dcx).max(dcy);
        max_dist_rms = max_dist_rms.max(dist_rms);
        max_rot_deg = max_rot_deg.max(rot_deg);
        max_trans_mm = max_trans_mm.max(trans_mm);

        per_camera.push(CameraCalibrationDrift {
            camera_id: gt_c.id.clone(),
            dfx_px: dfx,
            dfy_px: dfy,
            dcx_px: dcx,
            dcy_px: dcy,
            distortion_field_rms_px: dist_rms,
            rel_rot_err_deg: rot_deg,
            rel_trans_err_mm: trans_mm,
            scheimpflug_tilt_err_deg: tilt_err,
        });
    }

    Ok(CalibrationRoundTripReport {
        rig_id: gt_rig.name.clone(),
        train_poses_count: train_by_pose.len(),
        heldout_poses_count: val_by_pose.len(),
        heldout_poses_failed: heldout_failed,
        train_observations: train_obs_flat.len(),
        heldout_observations: heldout_obs_count,
        lm_iterations: iters_run,
        train_reproj_rms_px,
        heldout_reproj_rms_px,
        heldout_reproj_p95_px,
        max_focal_err_px: max_focal_err,
        max_pp_err_px: max_pp_err,
        max_distortion_field_rms_px: max_dist_rms,
        max_rel_rot_err_deg: max_rot_deg,
        max_rel_trans_err_mm: max_trans_mm,
        converged: heldout_failed == 0 && train_reproj_rms_px < 1.5,
        per_camera,
        fitted_rig: rig,
    })
}
