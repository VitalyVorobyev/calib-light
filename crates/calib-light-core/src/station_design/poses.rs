//! Target poses of the station-design study: the required volume, weighted toward its core, and
//! the pose envelopes of the two real calibration procedures.

use nalgebra::{Isometry3, Translation3, Vector3};
use serde::{Deserialize, Serialize};

use crate::error::CoreError;
use crate::geometry::Pose3;
use crate::study_volume::{PoseSamplerSpec, PoseStratum, WorkVolumeShape, sample_study_poses};

/// Where a pose comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PoseGroup {
    /// The required volume: cylinder of radius 150 mm, z = 50…300 mm, tilt up to 24°.
    Volume,
    /// The six-camera procedure: target on the axis, 90…194 mm up, tilted 0°, 10° and 20°.
    RealRig6,
    /// The three-camera procedure: rotations of 12° and 24° about a point 170 mm up.
    RealRig3,
}

/// One target pose in the station frame.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DesignPose {
    pub id: String,
    pub group: PoseGroup,
    pub station_se3_target: Pose3,
    /// Height of the target centre (m), tilt of its normal (deg), the azimuth it leans toward
    /// (deg) and the centre's distance from the axis (m).
    pub z_m: f64,
    pub tilt_deg: f64,
    pub tilt_azimuth_deg: f64,
    pub lateral_m: f64,
    /// Weight in the aggregates, `1` in the core of the volume.
    pub weight: f64,
}

/// Weight of a volume pose: 1 in the core (100…250 mm up, tilt up to 12°, centred), falling
/// linearly to 0.4 at the floor and the ceiling, to 0.5 at 24° and to 0.5 at the lateral limit;
/// the three factors multiply (0.1 in the worst corner).
pub fn border_weight(z_m: f64, tilt_deg: f64, lateral_fraction: f64) -> f64 {
    let dz = ((z_m - 0.05).min(0.30 - z_m) / 0.05).clamp(0.0, 1.0);
    let dt = ((tilt_deg - 12.0) / 12.0).clamp(0.0, 1.0);
    (0.4 + 0.6 * dz) * (1.0 - 0.5 * dt) * (1.0 - 0.5 * lateral_fraction.clamp(0.0, 1.0))
}

/// Sampler of the required volume: 6 heights × (level + 2 tilts × 3 azimuths) × (centred + the
/// lateral limit in 2 directions).
pub fn volume_sampler() -> PoseSamplerSpec {
    PoseSamplerSpec {
        z_levels_m: vec![0.05, 0.10, 0.15, 0.20, 0.25, 0.30],
        tilt_levels_deg: vec![0.0, 12.0, 24.0],
        tilt_azimuths_deg: vec![0.0, 90.0, 225.0],
        lateral_offset_fractions: vec![0.0, 1.0],
        lateral_offset_directions_deg: vec![0.0, 180.0],
        target_yaw_levels_deg: vec![0.0],
        ..PoseSamplerSpec::default()
    }
}

/// Poses of the required volume for an active area `active_m`: the whole active area stays inside
/// the cylinder, so tilted poses at the floor and the ceiling move inward
/// ([`sample_study_poses`]).
///
/// # Errors
/// The active area does not fit the volume.
pub fn volume_poses(active_m: [f64; 2]) -> Result<Vec<DesignPose>, CoreError> {
    let set = sample_study_poses(
        &volume_sampler(),
        &WorkVolumeShape::default(),
        active_m[0],
        active_m[1],
        0,
    )?;
    Ok(set
        .poses
        .into_iter()
        .map(|p| {
            let t = p.station_se3_target.translation;
            DesignPose {
                id: p.id,
                group: PoseGroup::Volume,
                station_se3_target: p.station_se3_target,
                z_m: t[2],
                tilt_deg: p.stratum.tilt_deg,
                tilt_azimuth_deg: p.stratum.tilt_azimuth_deg,
                lateral_m: t[0].hypot(t[1]),
                weight: border_weight(t[2], p.stratum.tilt_deg, p.stratum.lateral_offset_fraction),
            }
        })
        .collect())
}

fn explicit_pose(
    group: PoseGroup,
    tag: &str,
    centre_m: [f64; 3],
    tilt_deg: f64,
    tilt_azimuth_deg: f64,
) -> DesignPose {
    let stratum = PoseStratum {
        z_level_m: centre_m[2],
        tilt_deg,
        tilt_azimuth_deg,
        lateral_offset_fraction: 0.0,
        lateral_offset_direction_deg: 0.0,
        yaw_deg: 0.0,
    };
    let iso = Isometry3::from_parts(
        Translation3::from(Vector3::from(centre_m)),
        stratum.rotation(),
    );
    DesignPose {
        id: format!(
            "{tag}_z{:03.0}_t{tilt_deg:.0}_a{tilt_azimuth_deg:.0}",
            centre_m[2] * 1e3
        ),
        group,
        station_se3_target: Pose3::from_isometry(&iso),
        z_m: centre_m[2],
        tilt_deg,
        tilt_azimuth_deg,
        lateral_m: centre_m[0].hypot(centre_m[1]),
        weight: 1.0,
    }
}

/// Envelope of the six-camera procedure: the target centred on the axis at five heights from 90
/// to 194 mm, level and tilted 10° and 20° toward two azimuths each (the azimuths alternate with
/// height so that all four directions occur).
pub fn real_envelope_rig6() -> Vec<DesignPose> {
    let mut out = Vec::new();
    for (i, z) in [0.090, 0.115, 0.140, 0.165, 0.194].into_iter().enumerate() {
        out.push(explicit_pose(
            PoseGroup::RealRig6,
            "rig6",
            [0.0, 0.0, z],
            0.0,
            0.0,
        ));
        for tilt in [10.0, 20.0] {
            for k in 0..2 {
                let azimuth = 90.0 * ((i + 2 * k) % 4) as f64 + 45.0 * (i % 2) as f64;
                out.push(explicit_pose(
                    PoseGroup::RealRig6,
                    "rig6",
                    [0.0, 0.0, z],
                    tilt,
                    azimuth,
                ));
            }
        }
    }
    out
}

/// Envelope of the three-camera procedure: tilts of 12° and 24° toward four azimuths, the target
/// centre 40 mm off the axis at 168 and 178 mm.
pub fn real_envelope_rig3() -> Vec<DesignPose> {
    let mut out = Vec::new();
    for (i, tilt) in [12.0, 24.0].into_iter().enumerate() {
        for k in 0..4 {
            let azimuth = 90.0 * k as f64 + 45.0 * i as f64;
            let (s, c) = (azimuth + 90.0_f64).to_radians().sin_cos();
            let z = if k % 2 == 0 { 0.168 } else { 0.178 };
            out.push(explicit_pose(
                PoseGroup::RealRig3,
                "rig3",
                [0.04 * c, 0.04 * s, z],
                tilt,
                azimuth,
            ));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn weights_fall_toward_the_border() {
        assert_eq!(border_weight(0.15, 0.0, 0.0), 1.0);
        assert!((border_weight(0.05, 0.0, 0.0) - 0.4).abs() < 1e-12);
        assert!((border_weight(0.30, 24.0, 1.0) - 0.1).abs() < 1e-12);
        assert!((border_weight(0.075, 18.0, 0.0) - 0.7 * 0.75).abs() < 1e-12);
    }

    #[test]
    fn volume_poses_keep_the_active_area_inside_the_cylinder() {
        let active = [0.139425, 0.2028];
        let poses = volume_poses(active).expect("fits");
        assert_eq!(poses.len(), 6 * (3 + 2 * 3 * 3));
        let shape = WorkVolumeShape::default();
        for pose in &poses {
            let iso = pose.station_se3_target.to_isometry();
            for (sx, sy) in [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)] {
                let c = iso * nalgebra::Point3::new(sx * active[0], sy * active[1], 0.0);
                assert!(
                    shape.contains([c.x, c.y, c.z - 1e-9])
                        || shape.contains([c.x, c.y, c.z + 1e-9])
                );
            }
            assert!(pose.weight > 0.09 && pose.weight <= 1.0);
            // The front normal (0, 0, −1) leans by the tilt.
            let n = iso.rotation * Vector3::new(0.0, 0.0, -1.0);
            assert!((n.z.abs().acos().to_degrees() - pose.tilt_deg).abs() < 1e-9);
        }
    }

    #[test]
    fn real_envelopes_have_the_recorded_extent() {
        let rig6 = real_envelope_rig6();
        assert_eq!(rig6.len(), 25);
        assert!(
            rig6.iter()
                .all(|p| p.lateral_m == 0.0 && p.tilt_deg <= 20.0)
        );
        let rig3 = real_envelope_rig3();
        assert_eq!(rig3.len(), 8);
        assert!(rig3.iter().all(|p| (p.lateral_m - 0.04).abs() < 1e-12));
        let mut ids: Vec<&str> = rig6.iter().chain(&rig3).map(|p| p.id.as_str()).collect();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), 33);
    }
}
