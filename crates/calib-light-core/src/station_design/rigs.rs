//! The camera rigs of the station-design study, in the station frame: nominal models built from
//! round numbers, and the preparation of rigs imported from calibration exports.

use std::f64::consts::TAU;

use nalgebra::{Isometry3, Matrix3, Rotation3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};

use super::panel::{ring_grid_16x10, ring_grid_25x15, ring_grid_33x19};
use super::poses::PoseGroup;
use crate::camera::{
    CameraRig, CameraSpec, DistortionModel, OpticalFilter, SensorTilt, imx287_with_8mm_smount,
};
use crate::geometry::Pose3;
use crate::importer::canonicalize_rig_to_station_frame;
use crate::pattern::TargetPattern;
use crate::units::Tagged;

/// Which kind of rig a [`DesignRig`] is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RigKind {
    /// Six tilted cameras on a hexagon, Scheimpflug sensors, six 405 nm line lasers.
    SixCamera,
    /// Three nearly parallel cameras on a triangle, cropped sensors.
    ThreeCamera,
    /// A nominal long-range six-camera ring (etendue's `ring6_laser_long`, invented, not a real
    /// device): 175…275 mm, best at 250 mm.
    LongSixCamera,
}

/// A pattern shown to a rig.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NamedPattern {
    pub id: String,
    pub pattern: TargetPattern,
}

/// A rig in the station frame with the patterns it is shown.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DesignRig {
    pub id: String,
    pub kind: RigKind,
    /// Station-frame rig (`world_se3_rig` is the identity, the pupil centroid the origin).
    pub rig: CameraRig,
    pub patterns: Vec<NamedPattern>,
}

impl RigKind {
    /// Height (m) the cameras are focused at unless a working range says otherwise: the middle
    /// of the real procedure's envelope, the nominal ring's optimum.
    pub fn default_focus_m(self) -> f64 {
        match self {
            Self::SixCamera => 0.140,
            Self::ThreeCamera => 0.175,
            Self::LongSixCamera => 0.250,
        }
    }

    /// Number of cameras.
    pub fn camera_count(self) -> usize {
        match self {
            Self::SixCamera | Self::LongSixCamera => 6,
            Self::ThreeCamera => 3,
        }
    }

    /// Image size `[width, height]` (px).
    pub fn image_size_px(self) -> [u32; 2] {
        match self {
            Self::SixCamera | Self::LongSixCamera => [720, 540],
            Self::ThreeCamera => [494, 433],
        }
    }

    /// The pose envelope of the rig's real procedure, if it has one.
    pub fn real_pose_group(self) -> Option<PoseGroup> {
        match self {
            Self::SixCamera => Some(PoseGroup::RealRig6),
            Self::ThreeCamera => Some(PoseGroup::RealRig3),
            Self::LongSixCamera => None,
        }
    }

    /// The ring grids shown to the rig.
    pub fn patterns(self) -> Vec<NamedPattern> {
        let named = |id: &str, pattern| NamedPattern {
            id: id.into(),
            pattern,
        };
        match self {
            Self::SixCamera | Self::LongSixCamera => vec![named("rings_33x19", ring_grid_33x19())],
            Self::ThreeCamera => vec![
                named("rings_25x15", ring_grid_25x15()),
                named("rings_16x10", ring_grid_16x10()),
            ],
        }
    }

    /// Default id of the rig.
    pub fn default_id(self) -> &'static str {
        match self {
            Self::SixCamera => "rig6",
            Self::ThreeCamera => "rig3",
            Self::LongSixCamera => "long6",
        }
    }
}

impl DesignRig {
    /// Focus every camera on the point of its optical axis at `height_m` above the pupil plane.
    pub fn focus_at(&mut self, height_m: f64) {
        for cam in &mut self.rig.cameras {
            let station_se3_cam = cam.cam_se3_rig.to_isometry().inverse();
            let axis = station_se3_cam.rotation * Vector3::z();
            let rise = height_m - station_se3_cam.translation.vector.z;
            cam.focus_distance_m = (rise / axis.z.max(0.2)).max(0.03);
        }
    }
}

/// Focus at [`RigKind::default_focus_m`], drop any filter (none is documented for the rigs) and
/// set the image size.
fn finish_rig(mut rig: CameraRig, kind: RigKind) -> DesignRig {
    let [width, height] = kind.image_size_px();
    for cam in &mut rig.cameras {
        cam.filter = OpticalFilter::None;
        cam.width_px = width;
        cam.height_px = height;
    }
    let mut design = DesignRig {
        id: kind.default_id().into(),
        kind,
        rig,
        patterns: kind.patterns(),
    };
    design.focus_at(kind.default_focus_m());
    design
}

/// Prepare a rig imported from a calibration export: move it to the station frame (pupil centroid
/// at the origin, mean optical axis `+Z`, camera 0 toward `+X`) and apply [`RigKind`]'s focus and
/// image size.
pub fn prepare_imported_rig(rig: &CameraRig, kind: RigKind) -> DesignRig {
    finish_rig(canonicalize_rig_to_station_frame(rig, &[]).rig, kind)
}

/// Lens and layout of a nominal rig.
struct NominalLayout {
    count: usize,
    /// Radius (m) of the circle of the entrance pupils.
    pupil_radius_m: f64,
    /// Lean of each optical axis toward the station axis (deg).
    tilt_deg: f64,
    f_px: f64,
    focal_length_mm: f64,
    f_number: f64,
    k1: f64,
    k2: f64,
    sensor_tilt: SensorTilt,
}

impl NominalLayout {
    fn of(kind: RigKind) -> Self {
        match kind {
            RigKind::SixCamera => Self {
                count: 6,
                pupil_radius_m: 0.066,
                tilt_deg: 22.6,
                f_px: 1150.0,
                focal_length_mm: 1150.0 * 6.9e-3,
                f_number: 4.0,
                k1: -0.41,
                k2: 0.12,
                sensor_tilt: SensorTilt::Scheimpflug {
                    tilt_x: (-5.0_f64).to_radians(),
                    tilt_y: 0.0,
                },
            },
            RigKind::ThreeCamera => Self {
                count: 3,
                pupil_radius_m: 0.041,
                tilt_deg: 4.0,
                f_px: 715.0,
                focal_length_mm: 715.0 * 6.9e-3,
                f_number: 4.0,
                k1: -0.35,
                k2: 0.12,
                sensor_tilt: SensorTilt::Identity,
            },
            // etendue `examples/library/rigs/ring6_laser_long.json`: pupils on a 103.6 mm ring,
            // axes 22.5° to the rig axis meeting 250 mm ahead of the pupils, 12 mm f/8 lenses,
            // fx 1831.7 px, k1 −0.40, k2 0.15, sensor tilt_x −10.35°.
            RigKind::LongSixCamera => Self {
                count: 6,
                pupil_radius_m: 0.1036,
                tilt_deg: 22.5,
                f_px: 1_831.735_467_938_962_3,
                focal_length_mm: 12.0,
                f_number: 8.0,
                k1: -0.40,
                k2: 0.15,
                sensor_tilt: SensorTilt::Scheimpflug {
                    tilt_x: -0.180_623_858_017_927_94,
                    tilt_y: 0.0,
                },
            },
        }
    }
}

/// Nominal camera `index` of `layout`: pupil at azimuth `phi`, optical axis leaning toward the
/// station axis, image "down" pointing radially outward (as on the real rigs and etendue's
/// `tangential_cw` rings).
fn nominal_camera(index: usize, phi: f64, layout: &NominalLayout) -> CameraSpec {
    let (sp, cp) = phi.sin_cos();
    let (st, ct) = layout.tilt_deg.to_radians().sin_cos();
    let z = Vector3::new(-st * cp, -st * sp, ct);
    let y = Vector3::new(ct * cp, ct * sp, st);
    let x = y.cross(&z);
    let rotation = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(
        Matrix3::from_columns(&[x, y, z]),
    ));
    let r = layout.pupil_radius_m;
    let station_se3_cam = Isometry3::from_parts(Translation3::new(r * cp, r * sp, 0.0), rotation);
    let mut cam = imx287_with_8mm_smount(format!("cam_{index}"), format!("Nominal camera {index}"));
    cam.fx = layout.f_px;
    cam.fy = layout.f_px;
    cam.focal_length_mm = Tagged::assumed(
        layout.focal_length_mm,
        Some("Nominal focal length of the study's rig".into()),
    );
    cam.f_number = Tagged::assumed(
        layout.f_number,
        Some("Nominal aperture of the study's rig".into()),
    );
    cam.distortion = DistortionModel::BrownConrady5 {
        k1: layout.k1,
        k2: layout.k2,
        k3: 0.0,
        p1: 0.0,
        p2: 0.0,
        iters: 12,
    };
    cam.sensor_tilt = layout.sensor_tilt;
    cam.cam_se3_rig = Pose3::from_isometry(&station_se3_cam.inverse());
    cam
}

/// Nominal rig of `kind`.
///
/// Six-camera rig: pupils on a hexagon of radius 66 mm, each camera tilted 22.6° toward the axis
/// (the axes cross 158 mm up), 720 × 540 px at 6.9 µm, `f = 1150 px`, `k1 = −0.41`, sensor tilted
/// −5° about the image `x` axis, f/4. Three-camera rig: pupils on a triangle of circumradius
/// 41 mm, 4° convergence, 494 × 433 px, `f = 715 px`, `k1 = −0.35`, f/4. Long-range ring: etendue's
/// `ring6_laser_long` (pupils on a 103.6 mm hexagon, 22.5°, 12 mm f/8, `f = 1832 px`, sensor
/// tilted −10.35°). The principal points are centred.
pub fn nominal_rig(kind: RigKind) -> DesignRig {
    let layout = NominalLayout::of(kind);
    let cameras = (0..layout.count)
        .map(|i| nominal_camera(i, TAU * i as f64 / layout.count as f64, &layout))
        .collect();
    let mut design = finish_rig(
        CameraRig {
            name: format!(
                "Nominal {}-camera rig ({})",
                layout.count,
                kind.default_id()
            ),
            world_se3_rig: Pose3::identity(),
            cameras,
        },
        kind,
    );
    let [w, h] = kind.image_size_px();
    for cam in &mut design.rig.cameras {
        cam.cx = 0.5 * f64::from(w);
        cam.cy = 0.5 * f64::from(h);
    }
    design
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nominal_six_camera_rig_has_the_stated_geometry() {
        let rig = nominal_rig(RigKind::SixCamera);
        assert_eq!(rig.rig.cameras.len(), 6);
        for cam in &rig.rig.cameras {
            let pose = cam.world_se3_cam(&rig.rig.world_se3_rig);
            let o = pose.translation.vector;
            assert!((o.x.hypot(o.y) - 0.066).abs() < 1e-12 && o.z.abs() < 1e-12);
            let axis = pose.rotation * Vector3::z();
            assert!((axis.z.acos().to_degrees() - 22.6).abs() < 1e-9);
            // The axis meets the station axis 158 mm up.
            let t = o.x.hypot(o.y) / axis.x.hypot(axis.y);
            assert!(((o + axis * t).z - 0.1586).abs() < 5e-4);
            // Image "down" points outward.
            let down = pose.rotation * Vector3::y();
            assert!(down.x * o.x + down.y * o.y > 0.0);
            assert!((cam.focus_distance_m - 0.140 / 22.6_f64.to_radians().cos()).abs() < 1e-9);
            assert_eq!([cam.width_px, cam.height_px], [720, 540]);
        }
        assert_eq!(rig.patterns.len(), 1);
    }

    #[test]
    fn nominal_long_ring_follows_etendue_s_design() {
        let rig = nominal_rig(RigKind::LongSixCamera);
        assert_eq!(rig.id, "long6");
        assert_eq!(rig.rig.cameras.len(), 6);
        for cam in &rig.rig.cameras {
            let pose = cam.world_se3_cam(&rig.rig.world_se3_rig);
            let o = pose.translation.vector;
            assert!((o.x.hypot(o.y) - 0.1036).abs() < 1e-12);
            let axis = pose.rotation * Vector3::z();
            // The axes meet the station axis 250 mm ahead of the pupils.
            let t = o.x.hypot(o.y) / axis.x.hypot(axis.y);
            assert!(((o + axis * t).z - 0.250).abs() < 1e-3);
            assert_eq!(cam.f_number.value, 8.0);
            assert_eq!(cam.focal_length_mm.value, 12.0);
            assert!((cam.focus_distance_m - 0.250 / 22.5_f64.to_radians().cos()).abs() < 1e-9);
        }
    }

    #[test]
    fn imported_rigs_are_centred_and_take_the_kind_s_image_size() {
        // A nominal rig moved away from the station frame comes back to it.
        let nominal = nominal_rig(RigKind::ThreeCamera);
        let shift = Isometry3::translation(0.3, -0.2, 0.1);
        let mut moved = nominal.rig.clone();
        for cam in &mut moved.cameras {
            cam.cam_se3_rig = Pose3::from_isometry(&(cam.cam_se3_rig.to_isometry() * shift));
            cam.width_px = 720;
        }
        let back = prepare_imported_rig(&moved, RigKind::ThreeCamera);
        assert_eq!(back.patterns.len(), 2);
        for (a, b) in back.rig.cameras.iter().zip(&nominal.rig.cameras) {
            let pa = a.world_se3_cam(&Pose3::identity()).translation.vector;
            let pb = b.world_se3_cam(&Pose3::identity()).translation.vector;
            assert!((pa - pb).norm() < 1e-9);
            assert_eq!([a.width_px, a.height_px], [494, 433]);
            assert!((a.focus_distance_m - b.focus_distance_m).abs() < 1e-9);
        }
    }
}
