use nalgebra::{Point3, Vector3};
use serde::{Deserialize, Serialize};

use crate::camera::{CameraRig, CameraSpec};
use crate::error::CoreError;
use crate::geometry::{NamedPose, Pose3};
use crate::importer::canonicalize_rig_to_station_frame;
use crate::scene::{SceneConfig, TargetSpec};

/// Priority level of a camera rig when combining multiple setups onto one illumination station.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum RigPriority {
    /// Must satisfy all geometric, visibility, and photometric hard gates.
    #[default]
    PrimaryHard,
    /// Secondary/advisory setup (e.g. stereo pair); tracked in reports and soft penalties without blocking primary station feasibility unless explicitly promoted.
    SecondarySoft,
}

/// Simplified mechanical envelope behind the calibration target for cobot wrist/tool keep-out checks.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ToolEnvelopeSpec {
    /// Board substrate thickness along `+Z_target` behind the front face (m).
    #[serde(default = "default_target_thickness_m")]
    pub target_thickness_m: f64,
    /// Cylindrical cobot wrist/flange keep-out radius behind the target (m).
    #[serde(default = "default_wrist_radius_m")]
    pub wrist_radius_m: f64,
    /// Axial extent of the wrist/flange behind the target along `+Z_target` (m).
    #[serde(default = "default_wrist_height_m")]
    pub wrist_height_m: f64,
}

fn default_target_thickness_m() -> f64 {
    0.012
}
fn default_wrist_radius_m() -> f64 {
    0.036
}
fn default_wrist_height_m() -> f64 {
    0.090
}

impl Default for ToolEnvelopeSpec {
    fn default() -> Self {
        Self {
            target_thickness_m: default_target_thickness_m(),
            wrist_radius_m: default_wrist_radius_m(),
            wrist_height_m: default_wrist_height_m(),
        }
    }
}

/// Input specification for deriving a rig's work volume and station mechanical constraints.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RigStationInput {
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub priority: RigPriority,
    #[serde(default = "default_weight")]
    pub weight: f64,
    pub rig: CameraRig,
    pub target: TargetSpec,
    /// Target poses (`rig_se3_target` before canonicalization, or `station_se3_target` if `canonicalize_rig == false`).
    pub poses: Vec<NamedPose>,
    /// Optional explicit offset from imported target origin to target center (m).
    #[serde(default)]
    pub target_origin_offset_m: [f64; 3],
    /// Optional fixed transform `T_station_from_rig` overriding automatic centroid canonicalization.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub station_se3_rig_override: Option<Pose3>,
    #[serde(default = "default_true")]
    pub canonicalize_rig: bool,
    #[serde(default)]
    pub tool: ToolEnvelopeSpec,
}

fn default_weight() -> f64 {
    1.0
}
fn default_true() -> bool {
    true
}

impl RigStationInput {
    /// Build a [`RigStationInput`] directly from an existing [`SceneConfig`].
    pub fn from_scene(id: impl Into<String>, scene: &SceneConfig, priority: RigPriority) -> Self {
        let mut poses = scene.pose_sweep.expand();
        if poses.is_empty() {
            poses.push(NamedPose {
                name: "active".into(),
                pose: scene.active_pose,
            });
        }
        Self {
            id: id.into(),
            name: scene.name.clone(),
            priority,
            weight: 1.0,
            rig: scene.rig.clone(),
            target: scene.target.clone(),
            poses,
            target_origin_offset_m: [0.0, 0.0, 0.0],
            station_se3_rig_override: None,
            canonicalize_rig: true,
            tool: ToolEnvelopeSpec::default(),
        }
    }
}

/// Radial keep-out / sweep sample at height `z_m` in Station coordinates.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RadialEnvelopeSample {
    pub z_m: f64,
    /// Outer envelope radius of all camera FOV border rays at `z_m` (m).
    pub fov_outer_radius_m: f64,
    /// Outer radius of camera lens housings near `z_m` (m).
    pub housing_outer_radius_m: f64,
    /// Outer radial extent reached by swept calibration targets at/near `z_m` (m).
    pub target_sweep_outer_radius_m: f64,
    /// Minimum clear inner aperture radius required at `z_m` so housings & FOV stay unobstructed (m).
    pub required_clear_inner_radius_m: f64,
}

/// Summary statistics of the observed calibration target trajectory in Station coordinates.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PoseDistributionStats {
    pub pose_count: usize,
    pub z_min_m: f64,
    pub z_max_m: f64,
    pub z_p50_m: f64,
    pub corner_z_min_m: f64,
    pub corner_z_max_m: f64,
    pub r_center_max_m: f64,
    pub r_corner_max_m: f64,
    pub tilt_min_deg: f64,
    pub tilt_p50_deg: f64,
    pub tilt_p95_deg: f64,
    pub tilt_max_deg: f64,
    pub x_bounds_m: [f64; 2],
    pub y_bounds_m: [f64; 2],
    pub min_visible_cameras: usize,
    pub mean_visible_cameras: f64,
    pub mean_in_focus_fraction: f64,
}

/// Deterministic stratified split of calibration poses into train, held-out validation, and fast coarse-search subsets.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct StratifiedPoseSplit {
    pub train_indices: Vec<usize>,
    pub validation_indices: Vec<usize>,
    pub coarse_opt_indices: Vec<usize>,
}

/// Derived 3D work volume and mechanical boundary profile for a single camera rig.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DerivedRigWorkVolume {
    pub rig_id: String,
    pub rig_name: String,
    pub priority: RigPriority,
    pub weight: f64,
    pub station_se3_rig: Pose3,
    pub canonical_rig: CameraRig,
    pub canonical_poses: Vec<NamedPose>,
    pub ring_radius_mean_m: f64,
    pub convergence_deg_mean: f64,
    pub optical_z_bounds_m: [f64; 2],
    pub optical_r_max_m: f64,
    pub pose_stats: PoseDistributionStats,
    pub radial_profile: Vec<RadialEnvelopeSample>,
    /// `[r_m, min_z_ceiling_m]` upper height bound induced by swept target corners + tool clearance.
    pub ceiling_by_radius: Vec<[f64; 2]>,
    pub split: StratifiedPoseSplit,
    /// Bounding box `[[x_min, x_max], [y_min, y_max], [z_min, z_max]]` of the 3D optical visibility voxel grid.
    pub voxel_bounds_m: [[f64; 2]; 3],
    pub voxel_dims: [usize; 3],
    pub voxel_visible_cam_counts: Vec<u8>,
    pub voxel_in_focus_mask: Vec<bool>,
}

/// Combined mechanical & optical envelope constraints across all participating rigs on one station.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StationEnvelopeConstraints {
    /// `[z_m, required_inner_radius_m]` monotonic-height keep-out curve for central aperture/baffle lip.
    pub inner_keepout_profile: Vec<[f64; 2]>,
    /// `[r_m, max_allowed_z_m]` upper structural height ceiling induced by primary-rig swept targets/tools.
    pub upper_ceiling_profile: Vec<[f64; 2]>,
    /// Combined active work-volume bounding box `[[x_min, x_max], [y_min, y_max], [z_min, z_max]]` across primary rigs.
    pub primary_work_box_m: [[f64; 2]; 3],
    /// Combined active work-volume bounding box including secondary rigs (if any).
    pub full_work_box_m: [[f64; 2]; 3],
    pub max_station_outer_radius_m: f64,
    pub max_station_height_m: f64,
    pub mechanical_clearance_m: f64,
    pub fov_margin_deg: f64,
    pub rigs: Vec<DerivedRigWorkVolume>,
}

impl StationEnvelopeConstraints {
    /// Query minimum required clear inner radius at axial height `z_m` by linear interpolation.
    pub fn min_inner_radius_at_z(&self, z_m: f64) -> f64 {
        interp_profile(&self.inner_keepout_profile, z_m).unwrap_or(0.04)
    }

    /// Query maximum allowed structural height `z_m` at radial coordinate `r_m`.
    pub fn max_ceiling_z_at_r(&self, r_m: f64) -> f64 {
        interp_profile(&self.upper_ceiling_profile, r_m).unwrap_or(self.max_station_height_m)
    }
}

fn interp_profile(pts: &[[f64; 2]], x: f64) -> Option<f64> {
    if pts.is_empty() {
        return None;
    }
    if x <= pts[0][0] {
        return Some(pts[0][1]);
    }
    let last = pts.len() - 1;
    if x >= pts[last][0] {
        return Some(pts[last][1]);
    }
    for win in pts.windows(2) {
        let x0 = win[0][0];
        let x1 = win[1][0];
        if x <= x1 {
            let dx = (x1 - x0).max(1e-12);
            let t = ((x - x0) / dx).clamp(0.0, 1.0);
            return Some(win[0][1] + t * (win[1][1] - win[0][1]));
        }
    }
    Some(pts[last][1])
}

/// Deterministically stratify calibration poses by `(z, tilt, azimuth)` into training, held-out
/// validation, and compact farthest-point coarse optimization subsets.
pub fn stratify_calibration_poses(
    poses: &[NamedPose],
    val_fraction: f64,
    coarse_count: usize,
    seed: u64,
) -> StratifiedPoseSplit {
    let n = poses.len();
    if n == 0 {
        return StratifiedPoseSplit {
            train_indices: Vec::new(),
            validation_indices: Vec::new(),
            coarse_opt_indices: Vec::new(),
        };
    }
    if n <= 2 {
        let all: Vec<usize> = (0..n).collect();
        return StratifiedPoseSplit {
            train_indices: all.clone(),
            validation_indices: all.clone(),
            coarse_opt_indices: all,
        };
    }

    // Score each pose by (z_m, tilt_deg, azimuth_rad) for deterministic stratification.
    let features: Vec<(usize, f64, f64, f64, [f64; 4])> = poses
        .iter()
        .enumerate()
        .map(|(i, np)| {
            let iso = np.pose.to_isometry();
            let t = iso.translation.vector;
            let n_world = (iso.rotation * Vector3::new(0.0, 0.0, -1.0)).normalize();
            let tilt = n_world.z.abs().clamp(0.0, 1.0).acos().to_degrees();
            let az = t.y.atan2(t.x);
            (i, t.z, tilt, az, [t.x, t.y, t.z, tilt * 0.005])
        })
        .collect();

    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| {
        let fa = &features[a];
        let fb = &features[b];
        fa.1.total_cmp(&fb.1)
            .then_with(|| fa.2.total_cmp(&fb.2))
            .then_with(|| fa.3.total_cmp(&fb.3))
            .then_with(|| ((a as u64 ^ seed) % 97).cmp(&((b as u64 ^ seed) % 97)))
    });

    let val_frac = val_fraction.clamp(0.10, 0.45);
    let target_val = ((n as f64) * val_frac).round().max(1.0) as usize;
    let stride = (n / target_val.max(1)).max(2);

    let mut validation_indices = Vec::new();
    let mut train_indices = Vec::new();
    for (rank, &idx) in order.iter().enumerate() {
        if rank % stride == 1 && validation_indices.len() < target_val {
            validation_indices.push(idx);
        } else {
            train_indices.push(idx);
        }
    }
    if validation_indices.is_empty()
        && let Some(idx) = train_indices.pop()
    {
        validation_indices.push(idx);
    }
    train_indices.sort_unstable();
    validation_indices.sort_unstable();

    // Farthest-point sampling inside `train_indices` for fast coarse outer search.
    let k_coarse = coarse_count.clamp(1, train_indices.len());
    let mut coarse = Vec::with_capacity(k_coarse);
    // Seed with min-z and max-z training poses first if available.
    let mut best_min_z = train_indices[0];
    let mut best_max_z = train_indices[0];
    for &idx in &train_indices {
        if features[idx].1 < features[best_min_z].1 {
            best_min_z = idx;
        }
        if features[idx].1 > features[best_max_z].1 {
            best_max_z = idx;
        }
    }
    coarse.push(best_min_z);
    if best_max_z != best_min_z && coarse.len() < k_coarse {
        coarse.push(best_max_z);
    }
    while coarse.len() < k_coarse {
        let mut far_idx = None;
        let mut far_d2 = -1.0_f64;
        for &cand in &train_indices {
            if coarse.contains(&cand) {
                continue;
            }
            let fc = features[cand].4;
            let min_d2 = coarse
                .iter()
                .map(|&chosen| {
                    let fk = features[chosen].4;
                    (0..4).map(|d| (fc[d] - fk[d]).powi(2)).sum::<f64>()
                })
                .fold(f64::INFINITY, f64::min);
            if min_d2 > far_d2 {
                far_d2 = min_d2;
                far_idx = Some(cand);
            }
        }
        if let Some(idx) = far_idx {
            coarse.push(idx);
        } else {
            break;
        }
    }
    coarse.sort_unstable();

    StratifiedPoseSplit {
        train_indices,
        validation_indices,
        coarse_opt_indices: coarse,
    }
}

fn percentile_sorted(sorted: &[f64], q: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx = (((sorted.len() - 1) as f64) * q.clamp(0.0, 1.0)).round() as usize;
    sorted[idx]
}

/// Derive a rig's canonical Station-frame work volume, optical visibility/DoF grid, and mechanical
/// clearance profile from calibrated cameras and observed/planned poses.
pub fn derive_rig_work_volume(
    input: &RigStationInput,
    voxel_dims: [usize; 3],
) -> Result<DerivedRigWorkVolume, CoreError> {
    if input.rig.cameras.is_empty() {
        return Err(CoreError::InvalidConfig(format!(
            "rig '{}' has zero cameras",
            input.id
        )));
    }
    if input.poses.is_empty() {
        return Err(CoreError::InvalidConfig(format!(
            "rig '{}' has zero poses",
            input.id
        )));
    }

    // Apply target origin centering offset if the imported board origin is at a corner.
    let centered_poses =
        crate::importer::offset_target_poses(&input.poses, input.target_origin_offset_m);

    let (station_se3_rig, mut canonical_rig, canonical_poses, ring_r_mean, conv_mean) =
        if let Some(override_pose) = input.station_se3_rig_override {
            let iso_st_rig = override_pose.to_isometry();
            let iso_rig_st = iso_st_rig.inverse();
            let mut rig = input.rig.clone();
            rig.world_se3_rig = Pose3::identity();
            let mut r_sum = 0.0;
            let mut c_sum = 0.0;
            for cam in &mut rig.cameras {
                let c_st = cam.cam_se3_rig.to_isometry() * iso_rig_st;
                cam.cam_se3_rig = Pose3::from_isometry(&c_st);
                let w_c = c_st.inverse();
                r_sum += w_c.translation.vector.x.hypot(w_c.translation.vector.y);
                let z_dir = (w_c.rotation * Vector3::z()).normalize();
                c_sum += z_dir.z.clamp(-1.0, 1.0).acos().to_degrees();
            }
            let n = rig.cameras.len() as f64;
            let poses = centered_poses
                .iter()
                .map(|np| NamedPose {
                    name: np.name.clone(),
                    pose: Pose3::from_isometry(&(iso_st_rig * np.pose.to_isometry())),
                })
                .collect();
            (override_pose, rig, poses, r_sum / n, c_sum / n)
        } else if input.canonicalize_rig {
            let canon = canonicalize_rig_to_station_frame(&input.rig, &centered_poses);
            (
                canon.summary.station_se3_rig,
                canon.rig,
                canon.poses,
                canon.summary.ring_radius_mean_m,
                canon.summary.convergence_deg_mean,
            )
        } else {
            let mut rig = input.rig.clone();
            rig.world_se3_rig = Pose3::identity();
            let n = rig.cameras.len() as f64;
            let mut r_sum = 0.0;
            let mut c_sum = 0.0;
            for cam in &rig.cameras {
                let w_c = cam.world_se3_cam(&Pose3::identity());
                r_sum += w_c.translation.vector.x.hypot(w_c.translation.vector.y);
                let z_dir = (w_c.rotation * Vector3::z()).normalize();
                c_sum += z_dir.z.clamp(-1.0, 1.0).acos().to_degrees();
            }
            (Pose3::identity(), rig, centered_poses, r_sum / n, c_sum / n)
        };

    // Ensure focus distance matches median target working distance if uninitialized or stale.
    let mut z_centers: Vec<f64> = canonical_poses
        .iter()
        .map(|p| p.pose.translation[2])
        .collect();
    z_centers.sort_by(|a, b| a.total_cmp(b));
    let z_med = percentile_sorted(&z_centers, 0.50).max(0.05);
    for cam in &mut canonical_rig.cameras {
        if cam.focus_distance_m <= 0.04 {
            let o = cam.world_se3_cam(&Pose3::identity()).translation.vector;
            cam.focus_distance_m = (Vector3::new(0.0, 0.0, z_med) - o).norm().max(0.05);
        }
    }

    let blur_models = canonical_rig
        .cameras
        .iter()
        .map(CameraSpec::blur_model)
        .collect::<Result<Vec<_>, _>>()?;

    let hw = 0.5 * input.target.width_m.max(0.01);
    let hh = 0.5 * input.target.height_m.max(0.01);
    let target_corners = [
        Point3::new(-hw, -hh, 0.0),
        Point3::new(hw, -hh, 0.0),
        Point3::new(hw, hh, 0.0),
        Point3::new(-hw, hh, 0.0),
    ];

    let mut x_min = f64::INFINITY;
    let mut x_max = f64::NEG_INFINITY;
    let mut y_min = f64::INFINITY;
    let mut y_max = f64::NEG_INFINITY;
    let mut z_min_corner = f64::INFINITY;
    let mut z_max_corner = f64::NEG_INFINITY;
    let mut r_center_max = 0.0_f64;
    let mut r_corner_max = 0.0_f64;
    let mut tilts = Vec::with_capacity(canonical_poses.len());
    let mut vis_cams_list = Vec::with_capacity(canonical_poses.len());
    let mut in_focus_sum = 0.0_f64;

    // Sample points on target + wrist behind target to build radial ceiling map.
    let n_r_bins = 24_usize;
    let r_bin_max = 0.48_f64;
    let dr_bin = r_bin_max / (n_r_bins as f64);
    let mut ceiling_bins = vec![f64::INFINITY; n_r_bins];

    let rig_id_pose = Pose3::identity();
    for np in &canonical_poses {
        let iso = np.pose.to_isometry();
        let t = iso.translation.vector;
        r_center_max = r_center_max.max(t.x.hypot(t.y));
        let n_world = (iso.rotation * Vector3::new(0.0, 0.0, -1.0)).normalize();
        tilts.push(n_world.z.abs().clamp(0.0, 1.0).acos().to_degrees());

        for c in &target_corners {
            let pw = iso.transform_point(c);
            x_min = x_min.min(pw.x);
            x_max = x_max.max(pw.x);
            y_min = y_min.min(pw.y);
            y_max = y_max.max(pw.y);
            z_min_corner = z_min_corner.min(pw.z);
            z_max_corner = z_max_corner.max(pw.z);
            r_corner_max = r_corner_max.max(pw.x.hypot(pw.y));
        }

        // Sweep board + tool points for ceiling-by-radius envelope.
        for iy in 0..=4 {
            let fy = (iy as f64) / 4.0 - 0.5;
            for ix in 0..=4 {
                let fx = (ix as f64) / 4.0 - 0.5;
                for &zt in &[0.0, input.tool.target_thickness_m.max(0.0)] {
                    let pw = iso.transform_point(&Point3::new(
                        fx * input.target.width_m,
                        fy * input.target.height_m,
                        zt,
                    ));
                    let r = pw.x.hypot(pw.y);
                    let bin = ((r / dr_bin).floor() as usize).min(n_r_bins - 1);
                    ceiling_bins[bin] = ceiling_bins[bin].min(pw.z);
                }
            }
        }
        // Wrist cylinder behind target along +Z_target.
        let wr = input.tool.wrist_radius_m.max(0.0);
        let wh = input.tool.wrist_height_m.max(0.0);
        if wr > 1e-4 && wh > 1e-4 {
            for iz in 0..=2 {
                let zt = input.tool.target_thickness_m + (iz as f64) * 0.5 * wh;
                for ia in 0..8 {
                    let ang = std::f64::consts::TAU * (ia as f64) / 8.0;
                    let pw = iso.transform_point(&Point3::new(wr * ang.cos(), wr * ang.sin(), zt));
                    let r = pw.x.hypot(pw.y);
                    let bin = ((r / dr_bin).floor() as usize).min(n_r_bins - 1);
                    ceiling_bins[bin] = ceiling_bins[bin].min(pw.z);
                }
            }
        }

        // Camera visibility & DoF fraction on target center + 4 mid-edge points.
        let mut cam_vis = 0_usize;
        let mut infocus_samples = 0_usize;
        let mut total_samples = 0_usize;
        for (cam, blur) in canonical_rig.cameras.iter().zip(&blur_models) {
            let mut pts_in = 0_usize;
            let w_c = cam.world_se3_cam(&rig_id_pose);
            let cam_o = Point3::from(w_c.translation.vector);
            let cam_r_inv = w_c.rotation.inverse();
            let w_px = f64::from(cam.width_px);
            let h_px = f64::from(cam.height_px);
            for &[tx, ty] in &[
                [0.0, 0.0],
                [-0.35 * hw, -0.35 * hh],
                [0.35 * hw, -0.35 * hh],
                [0.35 * hw, 0.35 * hh],
                [-0.35 * hw, 0.35 * hh],
            ] {
                let pw = iso.transform_point(&Point3::new(tx, ty, 0.0));
                if (cam_o - pw).dot(&n_world) <= 0.0 {
                    continue;
                }
                if let Some([u, v]) = cam.project_world([pw.x, pw.y, pw.z], &rig_id_pose)
                    && u >= 1.0
                    && u <= w_px - 1.0
                    && v >= 1.0
                    && v <= h_px - 1.0
                {
                    pts_in += 1;
                    total_samples += 1;
                    let to_p = pw - cam_o;
                    let p_cam = cam_r_inv * to_p;
                    let coc = blur.coc_px(&Point3::from(p_cam));
                    if coc <= cam.dof_model.coc_criterion_px {
                        infocus_samples += 1;
                    }
                }
            }
            if pts_in >= 1 {
                cam_vis += 1;
            }
        }
        vis_cams_list.push(cam_vis);
        if total_samples > 0 {
            in_focus_sum += (infocus_samples as f64) / (total_samples as f64);
        }
    }

    tilts.sort_by(|a, b| a.total_cmp(b));
    let pose_stats = PoseDistributionStats {
        pose_count: canonical_poses.len(),
        z_min_m: z_centers.first().copied().unwrap_or(0.0),
        z_max_m: z_centers.last().copied().unwrap_or(0.0),
        z_p50_m: z_med,
        corner_z_min_m: z_min_corner,
        corner_z_max_m: z_max_corner,
        r_center_max_m: r_center_max,
        r_corner_max_m: r_corner_max,
        tilt_min_deg: tilts.first().copied().unwrap_or(0.0),
        tilt_p50_deg: percentile_sorted(&tilts, 0.50),
        tilt_p95_deg: percentile_sorted(&tilts, 0.95),
        tilt_max_deg: tilts.last().copied().unwrap_or(0.0),
        x_bounds_m: [x_min, x_max],
        y_bounds_m: [y_min, y_max],
        min_visible_cameras: vis_cams_list.iter().copied().min().unwrap_or(0),
        mean_visible_cameras: (vis_cams_list.iter().sum::<usize>() as f64)
            / (vis_cams_list.len().max(1) as f64),
        mean_in_focus_fraction: in_focus_sum / (canonical_poses.len().max(1) as f64),
    };

    // Build ceiling curve (monotone or exact envelope over radial bins, filling unoccupied outer bins).
    let mut ceiling_by_radius = Vec::with_capacity(n_r_bins);
    for (bin, &val) in ceiling_bins.iter().enumerate() {
        let r_mid = ((bin as f64) + 0.5) * dr_bin;
        if val.is_finite() {
            ceiling_by_radius.push([r_mid, val]);
        }
    }

    // Build 3D optical visibility & DoF voxel grid around observed pose box.
    let pad_xy = 0.035;
    let z_lo = (pose_stats.z_min_m * 0.72).max(0.04);
    let z_hi = (pose_stats.z_max_m * 1.18).max(z_lo + 0.05);
    let max_xy = x_min
        .abs()
        .max(x_max.abs())
        .max(y_min.abs())
        .max(y_max.abs())
        .max(0.06)
        + pad_xy;
    let voxel_bounds_m = [[-max_xy, max_xy], [-max_xy, max_xy], [z_lo, z_hi]];
    let nx = voxel_dims[0].clamp(4, 32);
    let ny = voxel_dims[1].clamp(4, 32);
    let nz = voxel_dims[2].clamp(4, 32);
    let mut voxel_visible_cam_counts = Vec::with_capacity(nx * ny * nz);
    let mut voxel_in_focus_mask = Vec::with_capacity(nx * ny * nz);

    let mut opt_z_min = f64::INFINITY;
    let mut opt_z_max = f64::NEG_INFINITY;
    let mut opt_r_max = 0.0_f64;

    for iz in 0..nz {
        let z = z_lo + (z_hi - z_lo) * ((iz as f64) + 0.5) / (nz as f64);
        for iy in 0..ny {
            let y = -max_xy + (2.0 * max_xy) * ((iy as f64) + 0.5) / (ny as f64);
            for ix in 0..nx {
                let x = -max_xy + (2.0 * max_xy) * ((ix as f64) + 0.5) / (nx as f64);
                let mut vis = 0_u8;
                let mut sharp = 0_usize;
                for (cam, blur) in canonical_rig.cameras.iter().zip(&blur_models) {
                    if let Some([u, v]) = cam.project_world([x, y, z], &rig_id_pose)
                        && u >= 0.0
                        && u < f64::from(cam.width_px)
                        && v >= 0.0
                        && v < f64::from(cam.height_px)
                    {
                        vis += 1;
                        let w_c = cam.world_se3_cam(&rig_id_pose);
                        let p_cam = w_c.inverse().transform_point(&Point3::new(x, y, z));
                        let coc = blur.coc_px(&p_cam);
                        if coc <= cam.dof_model.coc_criterion_px * 1.5 {
                            sharp += 1;
                        }
                    }
                }
                if vis >= canonical_rig.cameras.len().min(2) as u8 {
                    opt_z_min = opt_z_min.min(z);
                    opt_z_max = opt_z_max.max(z);
                    opt_r_max = opt_r_max.max(x.hypot(y));
                }
                voxel_visible_cam_counts.push(vis);
                voxel_in_focus_mask.push(vis > 0 && sharp * 2 >= (vis as usize));
            }
        }
    }
    if !opt_z_min.is_finite() {
        opt_z_min = pose_stats.z_min_m;
        opt_z_max = pose_stats.z_max_m;
        opt_r_max = pose_stats.r_corner_max_m;
    }

    // Build radial profile over z in [0, z_hi].
    let n_z_samples = 25_usize;
    let mut radial_profile = Vec::with_capacity(n_z_samples);
    for iz in 0..n_z_samples {
        let z = z_hi * (iz as f64) / ((n_z_samples - 1) as f64);
        let mut fov_r = 0.0_f64;
        let mut housing_r = 0.0_f64;

        for cam in &canonical_rig.cameras {
            let w_c = cam.world_se3_cam(&rig_id_pose);
            let o = w_c.translation.vector;
            let z_axis = (w_c.rotation * Vector3::z()).normalize();
            let h_c = cam.housing_length_m.max(0.01);
            let r_c = cam.housing_radius_m.max(0.005);
            if z >= o.z - h_c - 0.015 && z <= o.z + 0.015 {
                housing_r = housing_r.max(o.x.hypot(o.y) + r_c);
            }

            let rays = cam.border_rays_z1(4);
            for chunk in rays.as_chunks::<3>().0 {
                let dir_cam = Vector3::new(chunk[0], chunk[1], chunk[2]).normalize();
                let dir_w = (w_c.rotation * dir_cam).normalize();
                if dir_w.z > 0.05 && z >= o.z {
                    let t_ray = (z - o.z) / dir_w.z;
                    let p_z = o + dir_w * t_ray;
                    fov_r = fov_r.max(p_z.x.hypot(p_z.y));
                } else if z >= o.z - 0.01 && z <= o.z + 0.02 {
                    fov_r = fov_r.max(o.x.hypot(o.y));
                }
            }
            // Include front aperture rim along optical axis
            if z >= o.z && z <= o.z + 0.01 {
                fov_r = fov_r.max(o.x.hypot(o.y) + z_axis.x.hypot(z_axis.y) * 0.01);
            }
        }

        let target_r = if z >= pose_stats.corner_z_min_m && z <= pose_stats.corner_z_max_m {
            pose_stats.r_corner_max_m
        } else {
            0.0
        };
        let req_inner = fov_r.max(housing_r);
        radial_profile.push(RadialEnvelopeSample {
            z_m: z,
            fov_outer_radius_m: fov_r,
            housing_outer_radius_m: housing_r,
            target_sweep_outer_radius_m: target_r,
            required_clear_inner_radius_m: req_inner,
        });
    }

    let split = stratify_calibration_poses(&canonical_poses, 0.25, 8, 42);

    Ok(DerivedRigWorkVolume {
        rig_id: input.id.clone(),
        rig_name: input.name.clone(),
        priority: input.priority,
        weight: input.weight.max(0.01),
        station_se3_rig,
        canonical_rig,
        canonical_poses,
        ring_radius_mean_m: ring_r_mean,
        convergence_deg_mean: conv_mean,
        optical_z_bounds_m: [opt_z_min, opt_z_max],
        optical_r_max_m: opt_r_max,
        pose_stats,
        radial_profile,
        ceiling_by_radius,
        split,
        voxel_bounds_m,
        voxel_dims: [nx, ny, nz],
        voxel_visible_cam_counts,
        voxel_in_focus_mask,
    })
}

/// Combine multiple rig work volumes into unified Station mechanical keep-out and ceiling curves.
pub fn combine_station_envelopes(
    inputs: &[RigStationInput],
    mechanical_clearance_m: f64,
    fov_margin_deg: f64,
) -> Result<StationEnvelopeConstraints, CoreError> {
    if inputs.is_empty() {
        return Err(CoreError::InvalidConfig(
            "cannot combine envelopes from zero rigs".into(),
        ));
    }
    let clearance = mechanical_clearance_m.max(0.0);
    let fov_tan = fov_margin_deg.clamp(0.0, 20.0).to_radians().tan();

    let mut derived = Vec::with_capacity(inputs.len());
    for inp in inputs {
        derived.push(derive_rig_work_volume(inp, [12, 12, 12])?);
    }

    let has_primary = derived
        .iter()
        .any(|d| d.priority == RigPriority::PrimaryHard);

    let mut primary_box = [
        [f64::INFINITY, f64::NEG_INFINITY],
        [f64::INFINITY, f64::NEG_INFINITY],
        [f64::INFINITY, f64::NEG_INFINITY],
    ];
    let mut full_box = primary_box;

    let mut max_z_primary = 0.25_f64;
    let mut max_z_all = 0.25_f64;
    for d in &derived {
        let is_pri = !has_primary || d.priority == RigPriority::PrimaryHard;
        let b = d.voxel_bounds_m;
        for axis in 0..3 {
            full_box[axis][0] = full_box[axis][0].min(b[axis][0]);
            full_box[axis][1] = full_box[axis][1].max(b[axis][1]);
            if is_pri {
                primary_box[axis][0] = primary_box[axis][0].min(b[axis][0]);
                primary_box[axis][1] = primary_box[axis][1].max(b[axis][1]);
            }
        }
        max_z_all = max_z_all.max(d.pose_stats.corner_z_max_m + 0.05);
        if is_pri {
            max_z_primary = max_z_primary.max(d.pose_stats.corner_z_max_m + 0.05);
        }
    }

    // Inner keep-out profile: z from 0 to 0.18 m, combining all PrimaryHard (or all if no primary) rigs.
    let n_z = 19_usize;
    let mut inner_keepout_profile = Vec::with_capacity(n_z);
    for iz in 0..n_z {
        let z = 0.18 * (iz as f64) / ((n_z - 1) as f64);
        let mut r_req = 0.035_f64;
        for d in &derived {
            if has_primary && d.priority != RigPriority::PrimaryHard {
                continue;
            }
            let pts: Vec<[f64; 2]> = d
                .radial_profile
                .iter()
                .map(|s| [s.z_m, s.required_clear_inner_radius_m])
                .collect();
            let r_rig = interp_profile(&pts, z).unwrap_or(0.0) + z.max(0.0) * fov_tan + clearance;
            r_req = r_req.max(r_rig);
        }
        inner_keepout_profile.push([z, r_req]);
    }

    // Upper ceiling profile across r in [0.02, 0.36] m from swept targets/tools of PrimaryHard rigs.
    let n_r = 18_usize;
    let mut upper_ceiling_profile = Vec::with_capacity(n_r);
    for ir in 0..n_r {
        let r = 0.02 + 0.34 * (ir as f64) / ((n_r - 1) as f64);
        let mut min_z = max_z_primary;
        for d in &derived {
            if has_primary && d.priority != RigPriority::PrimaryHard {
                continue;
            }
            for &[rc, zc] in &d.ceiling_by_radius {
                if (rc - r).abs() <= 0.022 {
                    min_z = min_z.min((zc - clearance).max(0.0));
                }
            }
        }
        upper_ceiling_profile.push([r, min_z]);
    }

    Ok(StationEnvelopeConstraints {
        inner_keepout_profile,
        upper_ceiling_profile,
        primary_work_box_m: primary_box,
        full_work_box_m: full_box,
        max_station_outer_radius_m: 0.36,
        max_station_height_m: max_z_all,
        mechanical_clearance_m: clearance,
        fov_margin_deg,
        rigs: derived,
    })
}
