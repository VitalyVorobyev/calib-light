//! Target poses of the station-design study: each sensor's working range, weighted toward its
//! core, and the pose envelopes of the two real calibration procedures.

use nalgebra::{Isometry3, Translation3, Vector3};
use serde::{Deserialize, Serialize};

use crate::error::CoreError;
use crate::geometry::Pose3;
use crate::study_volume::{PoseSamplerSpec, PoseStratum, WorkVolumeShape, sample_study_poses};

/// Radius (m) of the cylinder the active area stays inside: it sets the lateral offsets.
pub const LATERAL_LIMIT_RADIUS_M: f64 = 0.150;

/// Where a pose comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PoseGroup {
    /// The working range of one sensor ([`DesignPose::sensor`]), seen by that sensor only.
    WorkingRange,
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
    /// The sensor whose working range the pose belongs to.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sensor: Option<String>,
    pub station_se3_target: Pose3,
    /// Height of the target centre (m), tilt of its normal (deg), the azimuth it leans toward
    /// (deg) and the centre's distance from the axis (m).
    pub z_m: f64,
    pub tilt_deg: f64,
    pub tilt_azimuth_deg: f64,
    pub lateral_m: f64,
    /// Weight in the aggregates, `1` in the core of the working range.
    pub weight: f64,
}

fn default_levels() -> usize {
    5
}

fn default_max_tilt() -> f64 {
    24.0
}

fn default_border() -> f64 {
    0.2
}

/// Working range of one sensor: the heights of the target centre above the plane of the
/// entrance pupils (the station frame's `z`), the height the cameras are focused at, and how the
/// range is sampled and weighted.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WorkingRange {
    pub z_min_m: f64,
    pub z_max_m: f64,
    /// Height (m) of the point on each camera's axis it is focused on: the sensor's optimum.
    pub focus_m: f64,
    /// Number of equally spaced heights from `z_min_m` to `z_max_m`.
    #[serde(default = "default_levels")]
    pub z_levels: usize,
    /// Largest tilt (deg); the levels are 0, half of it and all of it.
    #[serde(default = "default_max_tilt")]
    pub max_tilt_deg: f64,
    /// Width of the border at each end of the range, as a fraction of the range, over which the
    /// weight falls to 0.4.
    #[serde(default = "default_border")]
    pub border_fraction: f64,
}

impl WorkingRange {
    /// A range of `z_levels` heights, tilt up to 24°, the border a fifth of the range.
    pub fn new(z_min_m: f64, z_max_m: f64, focus_m: f64, z_levels: usize) -> Self {
        Self {
            z_min_m,
            z_max_m,
            focus_m,
            z_levels,
            max_tilt_deg: default_max_tilt(),
            border_fraction: default_border(),
        }
    }

    /// # Errors
    /// An empty or non-finite range, a focus outside it, or fewer than one level.
    pub fn validate(&self) -> Result<(), CoreError> {
        let finite = [self.z_min_m, self.z_max_m, self.focus_m, self.max_tilt_deg]
            .iter()
            .all(|v| v.is_finite());
        if !finite
            || self.z_min_m <= 0.0
            || self.z_max_m < self.z_min_m
            || self.z_levels == 0
            || !(0.0..90.0).contains(&self.max_tilt_deg)
            || !(0.0..=0.5).contains(&self.border_fraction)
        {
            return Err(CoreError::InvalidConfig(format!(
                "invalid working range {self:?}"
            )));
        }
        Ok(())
    }

    /// Whether the height `z_m` lies in the range (to 0.1 mm).
    pub fn contains(&self, z_m: f64) -> bool {
        z_m >= self.z_min_m - 1e-4 && z_m <= self.z_max_m + 1e-4
    }

    /// The sampled heights (m).
    pub fn heights_m(&self) -> Vec<f64> {
        if self.z_levels == 1 {
            return vec![0.5 * (self.z_min_m + self.z_max_m)];
        }
        // Rounded to the micrometre, so that 75…175 mm in five steps is 100 mm and not 99.999….
        (0..self.z_levels)
            .map(|i| {
                let z = self.z_min_m
                    + (self.z_max_m - self.z_min_m) * i as f64 / (self.z_levels - 1) as f64;
                (z * 1e6).round() / 1e6
            })
            .collect()
    }

    /// The sampled tilts (deg).
    pub fn tilts_deg(&self) -> [f64; 3] {
        [0.0, 0.5 * self.max_tilt_deg, self.max_tilt_deg]
    }

    /// Weight of a pose: 1 in the core (inside the border, tilt up to half the largest, centred),
    /// falling linearly to 0.4 at the ends of the range, to 0.5 at the largest tilt and to 0.5 at
    /// the lateral limit; the three factors multiply (0.1 in the worst corner). Over 50…300 mm
    /// with a border of a fifth this is the volume study's weight.
    pub fn weight(&self, z_m: f64, tilt_deg: f64, lateral_fraction: f64) -> f64 {
        let border = self.border_fraction * (self.z_max_m - self.z_min_m);
        let dz = if border > 0.0 {
            ((z_m - self.z_min_m).min(self.z_max_m - z_m) / border).clamp(0.0, 1.0)
        } else {
            1.0
        };
        let half = 0.5 * self.max_tilt_deg;
        let dt = if half > 0.0 {
            ((tilt_deg - half) / half).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (0.4 + 0.6 * dz) * (1.0 - 0.5 * dt) * (1.0 - 0.5 * lateral_fraction.clamp(0.0, 1.0))
    }

    /// Sampler of the range: every height × (level + 2 tilts × 3 azimuths) × (centred + the
    /// lateral limit in 2 directions).
    pub fn sampler(&self) -> PoseSamplerSpec {
        PoseSamplerSpec {
            z_levels_m: self.heights_m(),
            tilt_levels_deg: self.tilts_deg().to_vec(),
            tilt_azimuths_deg: vec![0.0, 90.0, 225.0],
            lateral_offset_fractions: vec![0.0, 1.0],
            lateral_offset_directions_deg: vec![0.0, 180.0],
            target_yaw_levels_deg: vec![0.0],
            ..PoseSamplerSpec::default()
        }
    }
}

/// Poses of `sensor`'s working range for an active area `active_m`. The target centre sits at
/// the sampled heights; the whole active area stays inside a cylinder of radius
/// [`LATERAL_LIMIT_RADIUS_M`], which sets the lateral offset ([`sample_study_poses`]).
///
/// # Errors
/// An invalid range, or an active area that does not fit the cylinder.
pub fn range_poses(
    sensor: &str,
    range: &WorkingRange,
    active_m: [f64; 2],
) -> Result<Vec<DesignPose>, CoreError> {
    range.validate()?;
    // The height is not constrained beyond keeping the active area above the pupil plane.
    let shape = WorkVolumeShape::Cylinder {
        radius_m: LATERAL_LIMIT_RADIUS_M,
        z_min_m: 0.0,
        z_max_m: range.z_max_m + 1.0,
    };
    let set = sample_study_poses(&range.sampler(), &shape, active_m[0], active_m[1], 0)?;
    if let Some(reject) = set.rejects.first() {
        return Err(CoreError::InvalidConfig(format!(
            "pose {} of {sensor} does not fit: {:?}",
            reject.id, reject.reason
        )));
    }
    Ok(set
        .poses
        .into_iter()
        .map(|p| {
            let t = p.station_se3_target.translation;
            DesignPose {
                id: format!("{sensor}_{}", p.id),
                group: PoseGroup::WorkingRange,
                sensor: Some(sensor.to_string()),
                station_se3_target: p.station_se3_target,
                z_m: t[2],
                tilt_deg: p.stratum.tilt_deg,
                tilt_azimuth_deg: p.stratum.tilt_azimuth_deg,
                lateral_m: t[0].hypot(t[1]),
                weight: range.weight(t[2], p.stratum.tilt_deg, p.stratum.lateral_offset_fraction),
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
        sensor: None,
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
        // Over 50…300 mm: the volume study's weights.
        let volume = WorkingRange::new(0.05, 0.30, 0.175, 6);
        assert_eq!(volume.weight(0.15, 0.0, 0.0), 1.0);
        assert!((volume.weight(0.05, 0.0, 0.0) - 0.4).abs() < 1e-12);
        assert!((volume.weight(0.30, 24.0, 1.0) - 0.1).abs() < 1e-12);
        assert!((volume.weight(0.075, 18.0, 0.0) - 0.7 * 0.75).abs() < 1e-12);
        // Over 75…175 mm the border is 20 mm wide.
        let rig6 = WorkingRange::new(0.075, 0.175, 0.14, 5);
        assert_eq!(rig6.heights_m(), vec![0.075, 0.1, 0.125, 0.15, 0.175]);
        assert!((rig6.weight(0.085, 0.0, 0.0) - 0.7).abs() < 1e-12);
        assert_eq!(rig6.weight(0.1, 12.0, 0.0), 1.0);
        assert!(rig6.contains(0.175) && !rig6.contains(0.176));
        assert!(WorkingRange::new(0.2, 0.1, 0.15, 3).validate().is_err());
    }

    #[test]
    fn range_poses_sit_at_the_range_s_heights_inside_the_lateral_limit() {
        let active = [0.139425, 0.2028];
        let range = WorkingRange::new(0.075, 0.175, 0.14, 5);
        let poses = range_poses("rig6", &range, active).expect("fits");
        assert_eq!(poses.len(), 5 * (3 + 2 * 3 * 3));
        let heights = range.heights_m();
        let mut ids: Vec<&str> = poses.iter().map(|p| p.id.as_str()).collect();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), poses.len());
        for pose in &poses {
            assert_eq!(pose.sensor.as_deref(), Some("rig6"));
            assert!(pose.id.starts_with("rig6_"));
            assert!(heights.iter().any(|z| (z - pose.z_m).abs() < 1e-12));
            let iso = pose.station_se3_target.to_isometry();
            for (sx, sy) in [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)] {
                let c = iso * nalgebra::Point3::new(sx * active[0], sy * active[1], 0.0);
                assert!(c.x.hypot(c.y) <= LATERAL_LIMIT_RADIUS_M + 1e-9 && c.z > 0.0);
            }
            assert!(pose.weight > 0.09 && pose.weight <= 1.0);
            // The front normal (0, 0, −1) leans by the tilt.
            let n = iso.rotation * Vector3::new(0.0, 0.0, -1.0);
            assert!((n.z.abs().acos().to_degrees() - pose.tilt_deg).abs() < 1e-9);
        }
        assert!(poses.iter().any(|p| p.lateral_m > 0.03));
    }

    #[test]
    fn real_envelopes_have_the_recorded_extent() {
        let rig6 = real_envelope_rig6();
        assert_eq!(rig6.len(), 25);
        assert!(
            rig6.iter()
                .all(|p| p.lateral_m == 0.0 && p.tilt_deg <= 20.0 && p.sensor.is_none())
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
