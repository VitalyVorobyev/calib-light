use serde::{Deserialize, Serialize};

use crate::camera::{
    CameraRig, CameraSpec, DistortionModel, SensorTilt, imx265_with_50mm_cmount,
    imx287_with_8mm_smount,
};
use crate::error::CoreError;
use crate::geometry::{NamedPose, Pose3};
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
    })
}
