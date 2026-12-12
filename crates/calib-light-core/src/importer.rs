use std::path::Path;

use nalgebra::{Isometry3, Matrix3, Rotation3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};

use crate::camera::{
    CameraRig, CameraSpec, DistortionModel, OpticalFilter, SensorTilt, imx265_with_50mm_cmount,
    imx287_with_8mm_smount,
};
use crate::error::CoreError;
use crate::geometry::{NamedPose, Pose3};
use crate::material::TargetMaterial;
use crate::pattern::{RingGridCoding, RingGridLattice, TargetPattern};
use crate::scene::TargetSpec;
use crate::units::{Provenance, Tagged};

/// Sensor template used to supply uncalibrated radiometric/physical defaults when importing
/// geometric camera calibration exports from `vision-calibration`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum SensorTemplate {
    #[default]
    Imx287,
    Imx265,
}

/// Result of importing a `vision-calibration` JSON export.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ImportedCalibration {
    pub rig: CameraRig,
    pub poses: Vec<NamedPose>,
    pub warnings: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inferred_target: Option<TargetSpec>,
    #[serde(default)]
    pub target_origin_offset_m: [f64; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub canonicalization: Option<CanonicalizedRigSummary>,
}

/// Summary metrics from canonicalizing a camera rig into a centered Station frame.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CanonicalizedRigSummary {
    /// Rigid transform `T_station_from_rig` mapping raw Rig coordinates into canonical Station frame.
    pub station_se3_rig: Pose3,
    pub ring_radius_min_m: f64,
    pub ring_radius_mean_m: f64,
    pub ring_radius_max_m: f64,
    pub z_spread_m: f64,
    pub convergence_deg_mean: f64,
    pub optical_convergence_z_m: f64,
}

/// Complete canonicalized rig and pose set in Station frame.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CanonicalizedRig {
    pub summary: CanonicalizedRigSummary,
    pub rig: CameraRig,
    pub poses: Vec<NamedPose>,
}

/// Options for importing a `vision-calibration` JSON export.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct ImportOptions {
    #[serde(default)]
    pub sensor_template: SensorTemplate,
    #[serde(default)]
    pub image_size_override: Option<[u32; 2]>,
    #[serde(default)]
    pub target_origin_offset_m: [f64; 3],
    #[serde(default)]
    pub canonicalize_station_frame: bool,
}

#[derive(Debug, Deserialize)]
struct GenericExport {
    kind: Option<String>,
    camera: Option<VcCameraParams>,
    cameras: Option<Vec<VcCameraParams>>,
    cam_se3_rig: Option<Vec<Pose3>>,
    rig_se3_target: Option<Vec<Pose3>>,
    cam_se3_target: Option<Vec<Pose3>>,
}

#[derive(Debug, Deserialize)]
struct VcCameraParams {
    intrinsics: VcIntrinsics,
    distortion: VcDistortion,
    sensor: VcSensor,
}

#[derive(Debug, Deserialize)]
struct VcIntrinsics {
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
}

#[derive(Debug, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
enum VcDistortion {
    None,
    BrownConrady5 {
        k1: f64,
        k2: f64,
        k3: f64,
        p1: f64,
        p2: f64,
        #[serde(default = "default_iters")]
        iters: u32,
    },
    Rational {
        k1: f64,
        k2: f64,
        k3: f64,
        p1: f64,
        p2: f64,
        #[serde(default = "default_iters")]
        iters: u32,
    },
    ThinPrism {
        k1: f64,
        k2: f64,
        k3: f64,
        p1: f64,
        p2: f64,
        #[serde(default = "default_iters")]
        iters: u32,
    },
    #[serde(other)]
    Other,
}

fn default_iters() -> u32 {
    12
}

#[derive(Debug, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
enum VcSensor {
    Identity,
    Scheimpflug {
        #[serde(alias = "tau_x")]
        tilt_x: f64,
        #[serde(alias = "tau_y")]
        tilt_y: f64,
    },
    #[serde(other)]
    Other,
}

fn convert_camera(
    idx: usize,
    vc: &VcCameraParams,
    cam_se3_rig: Pose3,
    template: SensorTemplate,
    warnings: &mut Vec<String>,
) -> CameraSpec {
    let mut cam = match template {
        SensorTemplate::Imx287 => {
            imx287_with_8mm_smount(format!("cam_{idx}"), format!("Camera {idx} (Imported)"))
        }
        SensorTemplate::Imx265 => {
            imx265_with_50mm_cmount(format!("cam_{idx}"), format!("Camera {idx} (Imported)"))
        }
    };
    cam.fx = vc.intrinsics.fx;
    cam.fy = vc.intrinsics.fy;
    cam.cx = vc.intrinsics.cx;
    cam.cy = vc.intrinsics.cy;
    cam.focal_length_mm = Tagged::measured(
        (cam.fx * cam.pixel_pitch_um.value) / 1000.0,
        Some("Derived from imported calibrated fx and template pixel pitch".into()),
    );

    // If the principal point lies outside the template resolution, infer a plausible even sensor size.
    if cam.cx * 2.0 > (cam.width_px as f64) * 1.15 || cam.cy * 2.0 > (cam.height_px as f64) * 1.15 {
        let est_w = ((cam.cx * 2.0).round() as u32).max(64);
        let est_h = ((cam.cy * 2.0).round() as u32).max(64);
        warnings.push(format!(
            "cam_{idx}: principal point ({:.1}, {:.1}) exceeded template {}x{}; adjusted resolution to {}x{}",
            cam.cx, cam.cy, cam.width_px, cam.height_px, est_w, est_h
        ));
        cam.width_px = est_w;
        cam.height_px = est_h;
    }

    cam.distortion = match vc.distortion {
        VcDistortion::None => DistortionModel::None,
        VcDistortion::BrownConrady5 {
            k1,
            k2,
            k3,
            p1,
            p2,
            iters,
        } => DistortionModel::BrownConrady5 {
            k1,
            k2,
            k3,
            p1,
            p2,
            iters: iters.max(8),
        },
        VcDistortion::Rational {
            k1,
            k2,
            k3,
            p1,
            p2,
            iters,
        } => {
            warnings.push(format!(
                "cam_{idx}: rational distortion denominator terms (k4..k6) omitted; kept k1..k3, p1..p2"
            ));
            DistortionModel::BrownConrady5 {
                k1,
                k2,
                k3,
                p1,
                p2,
                iters: iters.max(8),
            }
        }
        VcDistortion::ThinPrism {
            k1,
            k2,
            k3,
            p1,
            p2,
            iters,
        } => {
            warnings.push(format!(
                "cam_{idx}: thin-prism terms (s1..s4) omitted; kept k1..k3, p1..p2"
            ));
            DistortionModel::BrownConrady5 {
                k1,
                k2,
                k3,
                p1,
                p2,
                iters: iters.max(8),
            }
        }
        VcDistortion::Other => {
            warnings.push(format!(
                "cam_{idx}: unsupported distortion model mapped to None"
            ));
            DistortionModel::None
        }
    };

    cam.sensor_tilt = match vc.sensor {
        VcSensor::Identity => SensorTilt::Identity,
        VcSensor::Scheimpflug { tilt_x, tilt_y } => SensorTilt::Scheimpflug {
            tilt_x_rad: tilt_x,
            tilt_y_rad: tilt_y,
        },
        VcSensor::Other => {
            warnings.push(format!(
                "cam_{idx}: unsupported sensor homography model mapped to Identity"
            ));
            SensorTilt::Identity
        }
    };

    let f_est_mm = (cam.fx * cam.pixel_pitch_um.value) / 1000.0;
    cam.focal_length_mm = Tagged::measured(
        f_est_mm,
        Some("Derived from imported calibrated fx and template pixel pitch".into()),
    );
    cam.cam_se3_rig = cam_se3_rig;
    let _ = Provenance::Measured;
    cam
}

/// Canonicalize an arbitrary `CameraRig` (e.g. anchored at `cam_0`) and its target poses into a
/// centered Station frame:
/// - Origin at camera optical-center centroid,
/// - `+Z` along normalized mean camera optical axis,
/// - `+X` aligned with `cam_0 - centroid` projected orthogonal to `+Z`.
pub fn canonicalize_rig_to_station_frame(rig: &CameraRig, poses: &[NamedPose]) -> CanonicalizedRig {
    if rig.cameras.is_empty() {
        return CanonicalizedRig {
            summary: CanonicalizedRigSummary {
                station_se3_rig: Pose3::identity(),
                ring_radius_min_m: 0.0,
                ring_radius_mean_m: 0.0,
                ring_radius_max_m: 0.0,
                z_spread_m: 0.0,
                convergence_deg_mean: 0.0,
                optical_convergence_z_m: 0.25,
            },
            rig: rig.clone(),
            poses: poses.to_vec(),
        };
    }

    let mut origins = Vec::with_capacity(rig.cameras.len());
    let mut z_dirs = Vec::with_capacity(rig.cameras.len());
    let rig_identity = Pose3::identity();
    for cam in &rig.cameras {
        let w_c = cam.world_se3_cam(&rig_identity);
        origins.push(w_c.translation.vector);
        z_dirs.push((w_c.rotation * Vector3::z()).normalize());
    }

    let n_f = origins.len() as f64;
    let centroid = origins.iter().fold(Vector3::zeros(), |acc, o| acc + o) / n_f;
    let z_sum = z_dirs.iter().fold(Vector3::zeros(), |acc, z| acc + z);
    let z_axis = if z_sum.norm_squared() > 1e-12 {
        z_sum.normalize()
    } else {
        Vector3::z()
    };

    let mut x_hint = origins[0] - centroid;
    x_hint -= z_axis * x_hint.dot(&z_axis);
    let x_axis = if x_hint.norm_squared() > 1e-12 {
        x_hint.normalize()
    } else {
        let fallback = if z_axis.x.abs() < 0.9 {
            Vector3::x()
        } else {
            Vector3::y()
        };
        z_axis.cross(&fallback).normalize()
    };
    let y_axis = z_axis.cross(&x_axis).normalize();

    // Rows of R_station_from_rig are x_axis^T, y_axis^T, z_axis^T so p_st = R * (p_rig - centroid).
    let r_st_rig_mat =
        Matrix3::from_rows(&[x_axis.transpose(), y_axis.transpose(), z_axis.transpose()]);
    let rot_st_rig =
        UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(r_st_rig_mat));
    let t_st_rig = -(rot_st_rig * centroid);
    let iso_st_rig = Isometry3::from_parts(Translation3::from(t_st_rig), rot_st_rig);
    let iso_rig_st = iso_st_rig.inverse();
    let station_se3_rig = Pose3::from_isometry(&iso_st_rig);

    let mut out_rig = rig.clone();
    out_rig.rig_se3_world = Pose3::identity();
    let mut radii = Vec::with_capacity(rig.cameras.len());
    let mut zs = Vec::with_capacity(rig.cameras.len());
    let mut conv_degs = Vec::with_capacity(rig.cameras.len());
    let mut z_foci = Vec::new();

    for cam in &mut out_rig.cameras {
        let cam_se3_st = cam.cam_se3_rig.to_isometry() * iso_rig_st;
        cam.cam_se3_rig = Pose3::from_isometry(&cam_se3_st);
        let st_se3_cam = cam_se3_st.inverse();
        let o_st = st_se3_cam.translation.vector;
        let z_st = (st_se3_cam.rotation * Vector3::z()).normalize();
        let r = o_st.x.hypot(o_st.y);
        radii.push(r);
        zs.push(o_st.z);
        let conv_rad = z_st.z.clamp(-1.0, 1.0).acos();
        conv_degs.push(conv_rad.to_degrees());
        if conv_rad > 0.5_f64.to_radians() && r > 1e-4 {
            z_foci.push(r / conv_rad.tan());
        }
    }

    let out_poses: Vec<NamedPose> = poses
        .iter()
        .map(|np| NamedPose {
            name: np.name.clone(),
            pose: Pose3::from_isometry(&(iso_st_rig * np.pose.to_isometry())),
        })
        .collect();

    let r_min = radii.iter().copied().fold(f64::INFINITY, f64::min);
    let r_max = radii.iter().copied().fold(0.0_f64, f64::max);
    let r_mean = radii.iter().sum::<f64>() / n_f;
    let z_min = zs.iter().copied().fold(f64::INFINITY, f64::min);
    let z_max = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let conv_mean = conv_degs.iter().sum::<f64>() / n_f;
    let z_conv = if z_foci.is_empty() {
        0.25
    } else {
        z_foci.iter().sum::<f64>() / (z_foci.len() as f64)
    };

    CanonicalizedRig {
        summary: CanonicalizedRigSummary {
            station_se3_rig,
            ring_radius_min_m: if r_min.is_finite() { r_min } else { 0.0 },
            ring_radius_mean_m: r_mean,
            ring_radius_max_m: r_max,
            z_spread_m: if z_max >= z_min { z_max - z_min } else { 0.0 },
            convergence_deg_mean: conv_mean,
            optical_convergence_z_m: z_conv,
        },
        rig: out_rig,
        poses: out_poses,
    }
}

/// Shift target poses from a corner-referenced target frame `(0,0,0)` to a centered target frame
/// offset by `origin_offset_m` (`p_raw = origin_offset_m + p_centered`).
pub fn offset_target_poses(poses: &[NamedPose], origin_offset_m: [f64; 3]) -> Vec<NamedPose> {
    if origin_offset_m.iter().all(|v| v.abs() < 1e-12) {
        return poses.to_vec();
    }
    let off = Isometry3::translation(origin_offset_m[0], origin_offset_m[1], origin_offset_m[2]);
    poses
        .iter()
        .map(|np| NamedPose {
            name: np.name.clone(),
            pose: Pose3::from_isometry(&(np.pose.to_isometry() * off)),
        })
        .collect()
}

/// Import a `vision-calibration` export JSON with explicit options (resolution override, target
/// origin centering offset, and optional canonical Station-frame centering).
pub fn import_vision_calibration_with_options(
    json_text: &str,
    opts: &ImportOptions,
) -> Result<ImportedCalibration, CoreError> {
    let mut imported = import_vision_calibration_json(json_text, opts.sensor_template)?;
    if let Some([w, h]) = opts.image_size_override {
        for cam in &mut imported.rig.cameras {
            cam.width_px = w.max(32);
            cam.height_px = h.max(32);
        }
    }
    imported.target_origin_offset_m = opts.target_origin_offset_m;
    imported.poses = offset_target_poses(&imported.poses, opts.target_origin_offset_m);
    if opts.canonicalize_station_frame {
        let canon = canonicalize_rig_to_station_frame(&imported.rig, &imported.poses);
        imported.rig = canon.rig;
        imported.poses = canon.poses;
        imported.canonicalization = Some(canon.summary);
    }
    // Recompute median working focus distance after centering & canonicalization.
    let mut z_vals: Vec<f64> = imported
        .poses
        .iter()
        .map(|p| p.pose.translation[2])
        .filter(|&z| z > 0.04)
        .collect();
    if !z_vals.is_empty() {
        z_vals.sort_by(|a, b| a.total_cmp(b));
        let median_z = z_vals[z_vals.len() / 2].clamp(0.05, 5.0);
        for cam in &mut imported.rig.cameras {
            let origin = cam.world_se3_cam(&Pose3::identity()).translation.vector;
            cam.focus_distance_m = (Vector3::new(0.0, 0.0, median_z) - origin).norm().max(0.05);
        }
    }
    Ok(imported)
}

#[derive(Debug, Deserialize)]
struct RingGridBoardV3 {
    #[serde(default)]
    pitch_mm: Option<f64>,
    #[serde(default)]
    rows: Option<u32>,
    #[serde(default)]
    long_row_cols: Option<u32>,
    #[serde(default)]
    marker_outer_radius_mm: Option<f64>,
    #[serde(default)]
    marker_inner_radius_mm: Option<f64>,
    #[serde(default)]
    ring_width_mm: Option<f64>,
}

#[derive(Debug, Deserialize)]
struct DatasetCameraMeta {
    width_px: Option<u32>,
    height_px: Option<u32>,
}

#[derive(Debug, Deserialize)]
struct DatasetTargetWrapper {
    spec: Option<DatasetTargetSpec>,
}

#[derive(Debug, Deserialize)]
struct DatasetTargetSpec {
    kind: Option<String>,
    lattice: Option<DatasetLattice>,
    marker: Option<DatasetMarker>,
    coding: Option<DatasetCoding>,
}

#[derive(Debug, Deserialize)]
struct DatasetLattice {
    kind: Option<String>,
    rows: Option<u32>,
    long_row_cols: Option<u32>,
    pitch_mm: Option<f64>,
}

#[derive(Debug, Deserialize)]
struct DatasetMarker {
    outer_radius_mm: Option<f64>,
    inner_radius_mm: Option<f64>,
}

#[derive(Debug, Deserialize)]
struct DatasetCoding {
    kind: Option<String>,
    ring_width_mm: Option<f64>,
}

#[derive(Debug, Deserialize)]
struct CompanionDatasetJson {
    cameras: Option<Vec<DatasetCameraMeta>>,
    target: Option<DatasetTargetWrapper>,
    board_path: Option<String>,
    split: Option<CompanionSplit>,
}

#[derive(Debug, Deserialize)]
struct CompanionSplit {
    tile_width: Option<u32>,
    tile_height: Option<u32>,
}

#[derive(Debug, Deserialize)]
struct CompanionSpecJson {
    cameras: Option<Vec<CompanionSpecCam>>,
}

#[derive(Debug, Deserialize)]
struct CompanionSpecCam {
    pixel_pitch_um: Option<f64>,
    resolution_px: Option<[u32; 2]>,
}

fn infer_ringgrid_target_and_offset(pattern: TargetPattern) -> Option<(TargetSpec, [f64; 3])> {
    let layout = pattern.to_ringgrid_layout().ok()?;
    let (min_xy, max_xy) = layout.marker_bounds_mm()?;
    let cx_m = 0.5 * f64::from(min_xy[0] + max_xy[0]) * 1.0e-3;
    let cy_m = 0.5 * f64::from(min_xy[1] + max_xy[1]) * 1.0e-3;
    let ext_m = f64::from(layout.outer_draw_radius_mm()) * 1.0e-3;
    let width_m = f64::from(max_xy[0] - min_xy[0]) * 1.0e-3 + 2.0 * ext_m + 0.008;
    let height_m = f64::from(max_xy[1] - min_xy[1]) * 1.0e-3 + 2.0 * ext_m + 0.008;
    Some((
        TargetSpec {
            width_m,
            height_m,
            material: TargetMaterial::e_ink_reflective_default(),
            pattern,
        },
        [cx_m, cy_m, 0.0],
    ))
}

/// Import a `vision-calibration` `export.json` file from disk, automatically scanning parent
/// directories for companion `dataset.json`, `board_ringgrid.json`, or `spec.json` metadata
/// (image size, pixel pitch, RingGrid dimensions, and board centering offset).
pub fn import_vision_calibration_path(
    export_path: &Path,
    template: SensorTemplate,
    canonicalize_station_frame: bool,
) -> Result<ImportedCalibration, CoreError> {
    let json_text = std::fs::read_to_string(export_path).map_err(|e| {
        CoreError::ImportError(format!("failed to read {}: {e}", export_path.display()))
    })?;

    let mut image_size: Option<[u32; 2]> = None;
    let mut pixel_pitch_um: Option<f64> = None;
    let mut inferred_target: Option<TargetSpec> = None;
    let mut origin_offset = [0.0_f64; 3];

    let mut search_dir = export_path.parent();
    for _ in 0..5 {
        let Some(dir) = search_dir else { break };
        let ds_path = dir.join("dataset.json");
        if ds_path.exists()
            && let Ok(txt) = std::fs::read_to_string(&ds_path)
            && let Ok(ds) = serde_json::from_str::<CompanionDatasetJson>(&txt)
        {
            if image_size.is_none() {
                if let Some(cams) = &ds.cameras
                    && let Some(c0) = cams.first()
                    && let (Some(w), Some(h)) = (c0.width_px, c0.height_px)
                {
                    image_size = Some([w, h]);
                } else if let Some(sp) = &ds.split
                    && let (Some(w), Some(h)) = (sp.tile_width, sp.tile_height)
                {
                    image_size = Some([w, h]);
                }
            }
            if inferred_target.is_none()
                && let Some(t) = &ds.target
                && let Some(spec) = &t.spec
                && spec.kind.as_deref() == Some("ring_grid")
                && let (Some(lat), Some(mk)) = (&spec.lattice, &spec.marker)
                && let (Some(rows), Some(cols), Some(pitch_mm), Some(r_out), Some(r_in)) = (
                    lat.rows,
                    lat.long_row_cols,
                    lat.pitch_mm,
                    mk.outer_radius_mm,
                    mk.inner_radius_mm,
                )
            {
                let lattice = match lat.kind.as_deref() {
                    Some("rect") => RingGridLattice::Rect,
                    _ => RingGridLattice::Hex,
                };
                let coding = match spec.coding.as_ref().and_then(|c| c.kind.as_deref()) {
                    Some("plain_origin_dots") => RingGridCoding::PlainOriginDots,
                    _ => RingGridCoding::Coded,
                };
                let rw_m = spec
                    .coding
                    .as_ref()
                    .and_then(|c| c.ring_width_mm)
                    .map(|v| v * 1.0e-3);
                let pat = TargetPattern::RingGrid {
                    lattice,
                    coding,
                    rows,
                    long_row_cols: cols,
                    pitch_m: pitch_mm * 1.0e-3,
                    outer_radius_m: r_out * 1.0e-3,
                    inner_radius_m: r_in * 1.0e-3,
                    ring_width_m: rw_m,
                };
                if let Some((ts, off)) = infer_ringgrid_target_and_offset(pat) {
                    inferred_target = Some(ts);
                    origin_offset = off;
                }
            }
            if inferred_target.is_none()
                && let Some(bp) = &ds.board_path
            {
                let board_file = dir.join(bp);
                if board_file.exists()
                    && let Ok(btxt) = std::fs::read_to_string(&board_file)
                    && let Ok(b) = serde_json::from_str::<RingGridBoardV3>(&btxt)
                    && let (Some(pitch), Some(rows), Some(cols), Some(ro), Some(ri)) = (
                        b.pitch_mm,
                        b.rows,
                        b.long_row_cols,
                        b.marker_outer_radius_mm,
                        b.marker_inner_radius_mm,
                    )
                {
                    let pat = TargetPattern::RingGrid {
                        lattice: RingGridLattice::Hex,
                        coding: RingGridCoding::Coded,
                        rows,
                        long_row_cols: cols,
                        pitch_m: pitch * 1.0e-3,
                        outer_radius_m: ro * 1.0e-3,
                        inner_radius_m: ri * 1.0e-3,
                        ring_width_m: b.ring_width_mm.map(|v| v * 1.0e-3),
                    };
                    if let Some((ts, off)) = infer_ringgrid_target_and_offset(pat) {
                        inferred_target = Some(ts);
                        origin_offset = off;
                    }
                }
            }
        }

        let spec_path = dir.join("spec.json");
        if spec_path.exists()
            && let Ok(txt) = std::fs::read_to_string(&spec_path)
            && let Ok(sp) = serde_json::from_str::<CompanionSpecJson>(&txt)
            && let Some(cams) = &sp.cameras
            && let Some(c0) = cams.first()
        {
            if image_size.is_none() {
                image_size = c0.resolution_px;
            }
            if pixel_pitch_um.is_none() {
                pixel_pitch_um = c0.pixel_pitch_um;
            }
        }

        search_dir = dir.parent();
    }

    let mut imported = import_vision_calibration_with_options(
        &json_text,
        &ImportOptions {
            sensor_template: template,
            image_size_override: image_size,
            target_origin_offset_m: origin_offset,
            canonicalize_station_frame,
        },
    )?;

    if let Some(pitch) = pixel_pitch_um {
        for cam in &mut imported.rig.cameras {
            cam.pixel_pitch_um =
                Tagged::datasheet(pitch, Some("Companion spec.json pixel pitch".into()));
            cam.focal_length_mm = Tagged::measured(
                (cam.fx * pitch) / 1000.0,
                Some("Derived from imported fx and spec.json pixel pitch".into()),
            );
        }
    }

    // Standard 405 nm bandpass annotation if none set on multi-camera calibration imports.
    if imported.rig.cameras.len() >= 3 {
        for cam in &mut imported.rig.cameras {
            if matches!(cam.filter, OpticalFilter::None) {
                cam.filter = OpticalFilter::Bandpass {
                    center_nm: 405.0,
                    fwhm_nm: 20.0,
                    peak_transmission: 0.90,
                    out_of_band_od: 3.0,
                };
            }
        }
    }

    imported.inferred_target = inferred_target;
    Ok(imported)
}

/// Import a `vision-calibration` export JSON (`rig_extrinsics`, `planar_intrinsics`,
/// `rig_handeye`, `rig_laserline_device`, `rig_handeye_laserline`) into a [`CameraRig`] and pose list.
pub fn import_vision_calibration_json(
    json_text: &str,
    template: SensorTemplate,
) -> Result<ImportedCalibration, CoreError> {
    let parsed: GenericExport = serde_json::from_str(json_text)
        .map_err(|e| CoreError::ImportError(format!("invalid JSON export: {e}")))?;
    let mut warnings = Vec::new();
    let kind_label = parsed
        .kind
        .clone()
        .unwrap_or_else(|| "imported_rig".to_string());

    let (cameras, poses) = if let Some(cams) = parsed.cameras {
        let extrinsics = parsed.cam_se3_rig.unwrap_or_default();
        if !extrinsics.is_empty() && extrinsics.len() != cams.len() {
            return Err(CoreError::ImportError(format!(
                "camera count ({}) does not match cam_se3_rig count ({})",
                cams.len(),
                extrinsics.len()
            )));
        }
        let converted = cams
            .iter()
            .enumerate()
            .map(|(i, c)| {
                let ext = extrinsics.get(i).copied().unwrap_or_else(Pose3::identity);
                convert_camera(i, c, ext, template, &mut warnings)
            })
            .collect();
        let poses: Vec<NamedPose> = parsed
            .rig_se3_target
            .unwrap_or_default()
            .into_iter()
            .enumerate()
            .map(|(i, p)| NamedPose {
                name: format!("view_{i:03}"),
                pose: p,
            })
            .collect();
        (converted, poses)
    } else if let Some(cam) = parsed.camera {
        let converted = vec![convert_camera(
            0,
            &cam,
            Pose3::identity(),
            template,
            &mut warnings,
        )];
        let poses: Vec<NamedPose> = parsed
            .cam_se3_target
            .unwrap_or_default()
            .into_iter()
            .enumerate()
            .map(|(i, p)| NamedPose {
                name: format!("view_{i:03}"),
                pose: p,
            })
            .collect();
        (converted, poses)
    } else {
        return Err(CoreError::ImportError(
            "expected either `cameras` or `camera` in export JSON".into(),
        ));
    };

    if cameras.is_empty() {
        return Err(CoreError::ImportError(
            "imported export has zero cameras".into(),
        ));
    }

    let mut cameras = cameras;
    let mut z_vals: Vec<f64> = poses
        .iter()
        .map(|p| p.pose.translation[2])
        .filter(|&z| z > 0.05)
        .collect();
    if !z_vals.is_empty() {
        z_vals.sort_by(|a, b| a.total_cmp(b));
        let median_z = z_vals[z_vals.len() / 2].clamp(0.05, 5.0);
        for cam in &mut cameras {
            cam.focus_distance_m = median_z;
        }
    }

    Ok(ImportedCalibration {
        rig: CameraRig {
            name: format!("Imported ({kind_label})"),
            rig_se3_world: Pose3::identity(),
            cameras,
        },
        poses,
        warnings,
        inferred_target: None,
        target_origin_offset_m: [0.0, 0.0, 0.0],
        canonicalization: None,
    })
}
