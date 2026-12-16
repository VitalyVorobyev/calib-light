//! Hard gates of a station: mechanical clearance to the swept target housing, and no emitter in
//! or near a camera's field of view.

use std::f64::consts::TAU;

use nalgebra::{Point3, Vector3};
use serde::{Deserialize, Serialize};

use super::design::StationDesign;
use super::emitter::StationEmitter;
use super::poses::DesignPose;
use crate::camera::{CameraRig, CameraSpec};

/// Smallest admissible distance (m) between the housing and any emitter.
pub const MIN_CLEARANCE_M: f64 = 0.010;
/// Smallest admissible angle (deg) between a camera's field of view and an emitter that faces
/// its pupil: what a short lens hood can shade.
pub const MIN_DIRECT_MARGIN_DEG: f64 = 15.0;
/// Body radius (m) assumed around an LED ring's centre line.
const LED_BODY_RADIUS_M: f64 = 0.012;

/// Gate values of one station.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct StationGates {
    /// Smallest distance (m) from the swept housing to an emitter (negative: they intersect).
    pub clearance_m: f64,
    /// Smallest angle (deg) from the edge of a field of view to an emitter point that faces the
    /// pupil (negative: the camera sees the emitter); `None` when no emitter faces a pupil.
    pub direct_margin_deg: Option<f64>,
}

impl StationGates {
    pub fn clearance_ok(&self) -> bool {
        self.clearance_m >= MIN_CLEARANCE_M
    }

    pub fn direct_view_ok(&self) -> bool {
        self.direct_margin_deg
            .is_none_or(|m| m >= MIN_DIRECT_MARGIN_DEG)
    }

    pub fn pass(&self) -> bool {
        self.clearance_ok() && self.direct_view_ok()
    }
}

/// Distance (m) from a station-frame point to an emitter's surface (to an LED ring's body).
fn distance_to_emitter(emitter: &StationEmitter, p: &Point3<f64>) -> f64 {
    let r = p.x.hypot(p.y);
    match emitter {
        StationEmitter::Revolved(e) => e.distance_to_rz(r, p.z),
        StationEmitter::LedRing(e) => (r - e.radius_m).hypot(p.z - e.z_m) - LED_BODY_RADIUS_M,
    }
}

/// Smallest distance (m) between the housing outline `housing_m` at `poses` and the emitters.
pub fn housing_clearance_m(
    station: &StationDesign,
    housing_m: [f64; 2],
    poses: &[DesignPose],
) -> f64 {
    const N: usize = 12;
    let mut min = f64::INFINITY;
    for pose in poses {
        let iso = pose.station_se3_target.to_isometry();
        for j in 0..=N {
            for i in 0..=N {
                let local = Point3::new(
                    (i as f64 / N as f64 - 0.5) * housing_m[0],
                    (j as f64 / N as f64 - 0.5) * housing_m[1],
                    0.0,
                );
                let p = iso * local;
                for emitter in &station.emitters {
                    min = min.min(distance_to_emitter(emitter, &p));
                }
            }
        }
    }
    min
}

/// Half field of view (rad) of `camera` along the image diagonal.
pub fn half_diagonal_fov_rad(camera: &CameraSpec) -> f64 {
    let (w, h) = (f64::from(camera.width_px), f64::from(camera.height_px));
    [
        (0.0, 0.0),
        (w - 1.0, 0.0),
        (0.0, h - 1.0),
        (w - 1.0, h - 1.0),
    ]
    .into_iter()
    .filter_map(|(u, v)| camera.unproject_pixel_cam_ray(u, v).ok())
    .map(|ray| (ray.z / ray.norm()).clamp(-1.0, 1.0).acos())
    .fold(0.0, f64::max)
}

/// Emitter points with their outward normals (the direction of strongest emission).
fn emitter_points(emitter: &StationEmitter) -> Vec<(Point3<f64>, Vector3<f64>)> {
    match emitter {
        StationEmitter::Revolved(e) => {
            let dr = e.end_rz_m[0] - e.start_rz_m[0];
            let dz = e.end_rz_m[1] - e.start_rz_m[1];
            let len = dr.hypot(dz).max(1e-12);
            let mut out = Vec::new();
            for i in 0..=8 {
                let s = i as f64 / 8.0;
                for k in 0..72 {
                    let (sp, cp) = (TAU * k as f64 / 72.0).sin_cos();
                    let r = e.start_rz_m[0] + s * dr;
                    out.push((
                        Point3::new(r * cp, r * sp, e.start_rz_m[1] + s * dz),
                        Vector3::new(-dz * cp, -dz * sp, dr) / len,
                    ));
                }
            }
            out
        }
        StationEmitter::LedRing(e) => (0..e.n_leds).map(|k| e.led_frame(k)).collect(),
    }
}

/// Smallest angle (deg) from the edge of a field of view to an emitter point facing that
/// camera's pupil.
pub fn direct_view_margin_deg(station: &StationDesign, rig: &CameraRig) -> Option<f64> {
    let mut min: Option<f64> = None;
    for camera in &rig.cameras {
        let pose = camera.world_se3_cam(&rig.world_se3_rig);
        let pupil = Point3::from(pose.translation.vector);
        let axis = pose.rotation * Vector3::z();
        let half_fov = half_diagonal_fov_rad(camera);
        for emitter in &station.emitters {
            for (q, normal) in emitter_points(emitter) {
                let to_pupil = pupil - q;
                let dist = to_pupil.norm();
                // Facing: more than half a degree above the emitter's own horizon.
                if dist < 1e-9 || normal.dot(&to_pupil) / dist < 0.01 {
                    continue;
                }
                let off_axis = (-to_pupil.dot(&axis) / dist).clamp(-1.0, 1.0).acos();
                let margin = (off_axis - half_fov).to_degrees();
                min = Some(min.map_or(margin, |m: f64| m.min(margin)));
            }
        }
    }
    min
}

/// Both gates of `station` for the rigs and poses of a study.
pub fn evaluate_gates(
    station: &StationDesign,
    housing_m: [f64; 2],
    poses: &[DesignPose],
    rigs: &[&CameraRig],
) -> StationGates {
    StationGates {
        clearance_m: housing_clearance_m(station, housing_m, poses),
        direct_margin_deg: rigs
            .iter()
            .filter_map(|rig| direct_view_margin_deg(station, rig))
            .min_by(f64::total_cmp),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::station_design::poses::{DesignPose, WorkingRange, range_poses, real_envelope_rig6};
    use crate::station_design::rigs::{RigKind, nominal_rig};

    const HOUSING: [f64; 2] = [0.173, 0.2362];

    /// The six-camera ring's working range, 75…175 mm.
    fn rig6_poses() -> Vec<DesignPose> {
        range_poses(
            "rig6",
            &WorkingRange::new(0.075, 0.175, 0.14, 5),
            [0.139425, 0.2028],
        )
        .unwrap()
    }

    #[test]
    fn flat_table_clears_the_volume_and_faces_no_pupil() {
        let table = StationDesign::diffuser_table(0.125, 0.350, 0.0, 0.0);
        let poses = rig6_poses();
        let rig = nominal_rig(RigKind::SixCamera);
        let gates = evaluate_gates(&table, HOUSING, &poses, &[&rig.rig]);
        // At 75 mm, 24° and the lateral limit the housing's lowest corner comes down to 16 mm.
        assert!(
            gates.clearance_m > 0.012 && gates.clearance_m < 0.025,
            "{}",
            gates.clearance_m
        );
        assert_eq!(gates.direct_margin_deg, None);
        assert!(gates.pass());
    }

    #[test]
    fn a_tall_cone_inside_the_sweep_fails_the_clearance_gate() {
        let cone = StationDesign::indirect_cone(0.13, 0.22, 0.15);
        let poses = rig6_poses();
        let in_volume = housing_clearance_m(&cone, HOUSING, &poses);
        assert!(in_volume < MIN_CLEARANCE_M, "{in_volume}");
        // The six-camera procedure keeps the target on the axis and higher: more room.
        assert!(housing_clearance_m(&cone, HOUSING, &real_envelope_rig6()) > in_volume);
    }

    #[test]
    fn a_wall_in_the_field_of_view_fails_the_direct_gate() {
        let rig = nominal_rig(RigKind::SixCamera);
        let fov = half_diagonal_fov_rad(&rig.rig.cameras[0]).to_degrees();
        assert!(fov > 20.0 && fov < 32.0, "{fov}");
        let low = StationDesign::diffuser_canopy(0.125, 0.35, 0.05);
        let tall = StationDesign::diffuser_canopy(0.125, 0.35, 0.60);
        let m_low = direct_view_margin_deg(&low, &rig.rig).unwrap();
        let m_tall = direct_view_margin_deg(&tall, &rig.rig).unwrap();
        assert!(
            m_low > MIN_DIRECT_MARGIN_DEG && m_tall < 0.0,
            "{m_low} {m_tall}"
        );
    }
}
