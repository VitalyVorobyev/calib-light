//! The planar target frame, and its conversion to the ecosystem target frame.
//!
//! # CalibLight's target frame
//!
//! A planar target lies in the `z = 0` plane of its own frame and is centred on its feature
//! lattice ([`crate::pattern`]: the cell grid of a PuzzleBoard, the bounding box of the ring
//! centres of a RingGrid):
//!
//! - `+X` is print-right and `+Y` is **print-down** (the pattern's row direction), so
//!   `+Z = X × Y` points into the print;
//! - the front (patterned, reflective) face faces **`−Z`**: its outward normal is
//!   [`TARGET_FRONT_NORMAL`] `= (0, 0, −1)`.
//!
//! A target at `cam_se3_target = (I, [0, 0, d])` is therefore `d` in front of an OpenCV camera,
//! faces it and reads un-mirrored. This is also the orientation of calib-targets' board space
//! (x right, y down), so the target poses of a `vision-calibration` export are used as they are
//! ([`crate::importer`]); only their origin is shifted (`target_origin_offset_m`).
//!
//! # The ecosystem target frame
//!
//! etendue (`etendue-synth::board`) and lab-ui (`TargetBoard`) use a target frame that faces
//! **`+Z`** with print-down along **`−Y`**. The two frames share their origin and `X` axis and
//! differ by a half-turn about `X`:
//!
//! ```text
//! ecosystem_target_se3_target = Rx(π):   (x, y, z) ↦ (x, −y, −z)
//! ```
//!
//! `Rx(π)` is its own inverse. Convert with the functions of this module, never with an ad-hoc
//! sign flip. They do not move the origin: etendue centres a board on its printed extent,
//! CalibLight on its feature lattice, so a board with asymmetric margins needs that offset too.

use calib_light_physics::geometry::Pose3;
use nalgebra::{Isometry3, Translation3, UnitQuaternion};

/// Outward normal of the target's front (patterned, reflective) face, in the target frame.
pub const TARGET_FRONT_NORMAL: [f64; 3] = [0.0, 0.0, -1.0];

/// `ecosystem_target_se3_target`: the half-turn `Rx(π)` that maps CalibLight target coordinates
/// to the ecosystem target frame (front face `+Z`, print-down `−Y`). It is its own inverse, so it
/// is also `target_se3_ecosystem_target`.
pub fn ecosystem_target_se3_target() -> Isometry3<f64> {
    // Quaternion of Rx(π): (qx, qy, qz, qw) = (1, 0, 0, 0), exact.
    let rx_pi = UnitQuaternion::new_unchecked(nalgebra::Quaternion::new(0.0, 1.0, 0.0, 0.0));
    Isometry3::from_parts(Translation3::identity(), rx_pi)
}

/// A point in CalibLight's target frame, expressed in the ecosystem target frame.
pub fn target_point_to_ecosystem(p: [f64; 3]) -> [f64; 3] {
    [p[0], -p[1], -p[2]]
}

/// A point in the ecosystem target frame, expressed in CalibLight's target frame.
pub fn target_point_from_ecosystem(p: [f64; 3]) -> [f64; 3] {
    [p[0], -p[1], -p[2]]
}

/// `a_se3_target` (CalibLight target) → `a_se3_ecosystem_target`, for any frame `a`
/// (`world_se3_target`, `station_se3_target`, `cam_se3_target`, …).
pub fn pose_to_ecosystem(a_se3_target: &Pose3) -> Pose3 {
    // a_se3_eco = a_se3_target · target_se3_eco, and target_se3_eco = Rx(π).
    Pose3::from_isometry(&(a_se3_target.to_isometry() * ecosystem_target_se3_target()))
}

/// `a_se3_ecosystem_target` → `a_se3_target` (CalibLight target): the inverse of
/// [`pose_to_ecosystem`].
pub fn pose_from_ecosystem(a_se3_ecosystem_target: &Pose3) -> Pose3 {
    // a_se3_target = a_se3_eco · eco_se3_target, and eco_se3_target = Rx(π).
    Pose3::from_isometry(&(a_se3_ecosystem_target.to_isometry() * ecosystem_target_se3_target()))
}

#[cfg(test)]
mod tests {
    use nalgebra::{Point3, Vector3};

    use super::*;

    fn close(a: [f64; 3], b: [f64; 3]) -> bool {
        a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-12)
    }

    #[test]
    fn the_half_turn_maps_the_front_normal_to_plus_z_and_print_down_to_minus_y() {
        let t = ecosystem_target_se3_target();
        let n = t.transform_vector(&Vector3::from(TARGET_FRONT_NORMAL));
        assert!((n - Vector3::z()).norm() < 1e-15);
        let down = t.transform_vector(&Vector3::y());
        assert!((down + Vector3::y()).norm() < 1e-15);
        let right = t.transform_vector(&Vector3::x());
        assert!((right - Vector3::x()).norm() < 1e-15);
        // Its own inverse.
        assert!((t * t).rotation.angle() < 1e-15);
    }

    #[test]
    fn point_conversion_agrees_with_the_transform_and_round_trips() {
        let p = [0.031, -0.017, 0.004];
        let q = ecosystem_target_se3_target().transform_point(&Point3::from(p));
        assert!(close(target_point_to_ecosystem(p), [q.x, q.y, q.z]));
        assert!(close(
            target_point_from_ecosystem(target_point_to_ecosystem(p)),
            p
        ));
    }

    #[test]
    fn a_converted_pose_puts_every_feature_at_the_same_world_point() {
        let world_se3_target =
            Pose3::from_xyz_deg_translation(170.0, 12.0, -35.0, [0.02, -0.05, 0.31]);
        let world_se3_eco = pose_to_ecosystem(&world_se3_target);
        for p in [[0.0, 0.0, 0.0], [0.05, 0.02, 0.0], [-0.04, 0.03, 0.0]] {
            let a = world_se3_target.transform_point(p);
            let b = world_se3_eco.transform_point(target_point_to_ecosystem(p));
            assert!(close(a, b), "{a:?} != {b:?}");
        }
        // The front normal points the same way in the world.
        let n_cl = world_se3_target.transform_vector(TARGET_FRONT_NORMAL);
        let n_eco = world_se3_eco.transform_vector([0.0, 0.0, 1.0]);
        assert!(close(n_cl, n_eco));
        // And back.
        let back = pose_from_ecosystem(&world_se3_eco);
        let q0 = world_se3_target.to_isometry();
        let q1 = back.to_isometry();
        assert!((q0.translation.vector - q1.translation.vector).norm() < 1e-15);
        assert!(q0.rotation.angle_to(&q1.rotation) < 1e-12);
    }
}
