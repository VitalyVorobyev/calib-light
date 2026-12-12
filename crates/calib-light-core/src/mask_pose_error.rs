//! Sensitivity of the geometric mask policies to an error of the pose they are computed from.
//!
//! The controller only knows the target pose through the robot (or a pose estimate), so the
//! mask is computed from a *believed* pose `p' = δ ∘ p` while the light falls on the true pose
//! `p`. For every reachable study pose and every offset `δ`, the policy's mask is built exactly
//! as the study builds it, but from `p'` — geometric masks from the believed frame, and the
//! `balanced` choice (and its refinement) from the response model at `p'` — and the KPIs are
//! evaluated at `p` with that mask.

use std::sync::atomic::{AtomicBool, Ordering};

use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::error::CoreError;
use crate::geometry::Pose3;
use crate::station_study::{JobModel, SeveritySummary, StationStudySpec, aggregate, job_gate};
use crate::study_kpi::{StudyPolicy, balanced_mask, evaluate_pose_kpi};
use crate::study_volume::StudyPose;

/// Pose error of the mask input: a rotation about the target origin followed by a translation,
/// both in the station frame.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MaskPoseOffset {
    pub label: String,
    pub translation_m: [f64; 3],
    /// Rotation vector (deg) about the station axes.
    pub rotation_deg: [f64; 3],
}

impl MaskPoseOffset {
    /// The believed pose of a target at `pose` (`station_se3_target`).
    pub fn apply(&self, pose: &Pose3) -> Pose3 {
        let iso = pose.to_isometry();
        let rot =
            UnitQuaternion::from_scaled_axis(Vector3::from(self.rotation_deg).map(f64::to_radians));
        let t = iso.translation.vector + Vector3::from(self.translation_m);
        Pose3::from_isometry(&Isometry3::from_parts(
            Translation3::from(t),
            rot * iso.rotation,
        ))
    }

    /// Four offsets, each a `shift_m` shift combined with a `tilt_deg` tilt that moves the
    /// specular footprints the same way: `±x` with `±` rotation about `y`, `±y` with `∓`
    /// rotation about `x`.
    pub fn standard_set(shift_m: f64, tilt_deg: f64) -> Vec<Self> {
        let mm = shift_m * 1e3;
        [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)]
            .into_iter()
            .map(|(sx, sy): (f64, f64)| {
                let axis = if sx != 0.0 { "x" } else { "y" };
                let sign = if sx + sy > 0.0 { "+" } else { "-" };
                Self {
                    label: format!("{sign}{axis} {mm:.0} mm / {tilt_deg:.0} deg"),
                    translation_m: [sx * shift_m, sy * shift_m, 0.0],
                    rotation_deg: [-sy * tilt_deg, sx * tilt_deg, 0.0],
                }
            })
            .collect()
    }
}

/// Severity of one `(candidate, policy, offset, target, sensor)` with the mask computed from the
/// believed pose.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MaskPoseErrorRow {
    pub candidate_id: String,
    pub policy: String,
    pub offset: String,
    pub target_id: String,
    pub rig_id: String,
    pub severity: SeveritySummary,
}

/// Mask policies of a candidate that depend on the pose (geometric and balanced masks).
fn pose_dependent(policy: &StudyPolicy) -> bool {
    matches!(
        policy,
        StudyPolicy::GeometricMask(_) | StudyPolicy::BalancedMask { .. }
    )
}

/// Evaluate every geometric and balanced policy of every candidate of `spec` with masks
/// computed from the poses perturbed by each of `offsets` (see the module documentation).
/// Jobs run in parallel; rows are in candidate, target, sensor, policy, offset order. Returns
/// `None` when `cancel` is raised.
///
/// # Errors
/// Invalid spec or policy inputs.
pub fn mask_pose_error_study(
    spec: &StationStudySpec,
    offsets: &[MaskPoseOffset],
    cancel: Option<&AtomicBool>,
) -> Result<Option<Vec<MaskPoseErrorRow>>, CoreError> {
    spec.validate()?;
    let pose_sets = spec.pose_sets()?;
    let mut jobs = Vec::new();
    for (c, candidate) in spec.candidates.iter().enumerate() {
        if !candidate.policies.iter().any(pose_dependent) {
            continue;
        }
        for (t, target) in spec.targets.iter().enumerate() {
            for (rig_id, rig) in spec.sensors_at(target.wavelength_nm)? {
                jobs.push((c, t, rig_id, rig));
            }
        }
    }
    let results: Vec<Option<Result<Vec<MaskPoseErrorRow>, CoreError>>> = jobs
        .par_iter()
        .map(|(c, t, rig_id, rig)| {
            if cancel.is_some_and(|f| f.load(Ordering::Relaxed)) {
                return None;
            }
            let candidate = &spec.candidates[*c];
            let target = &spec.targets[*t];
            let poses = &pose_sets[*t].poses;
            let gate = job_gate(spec, candidate, target, poses);
            let reachable: Vec<&StudyPose> =
                poses.iter().filter(|p| gate.is_reachable(&p.id)).collect();
            let believed: Vec<StudyPose> = offsets
                .iter()
                .flat_map(|o| {
                    reachable.iter().map(move |p| StudyPose {
                        station_se3_target: o.apply(&p.station_se3_target),
                        ..(*p).clone()
                    })
                })
                .collect();
            let all: Vec<&StudyPose> = reachable.iter().copied().chain(&believed).collect();
            let job = JobModel::build(spec, candidate, target, rig_id, rig, &all);
            let ctx = job.context(spec, target);
            let n = reachable.len();
            let mut rows = Vec::new();
            for policy in candidate.policies.iter().filter(|p| pose_dependent(p)) {
                for (k, offset) in offsets.iter().enumerate() {
                    let mut kpis = Vec::with_capacity(n);
                    for (i, pose) in reachable.iter().enumerate() {
                        let ib = n * (k + 1) + i;
                        let mask = match policy {
                            StudyPolicy::GeometricMask(params) => {
                                match job.geometric_mask(target, ib, params) {
                                    Ok(m) => m,
                                    Err(e) => return Some(Err(e)),
                                }
                            }
                            StudyPolicy::BalancedMask {
                                margins_deg,
                                refine,
                                min_on_fraction,
                            } => {
                                let ladder = match job.geometric_ladder(target, ib, margins_deg) {
                                    Ok(l) => l,
                                    Err(e) => return Some(Err(e)),
                                };
                                let floor = job.emitters.on_floor(*min_on_fraction);
                                balanced_mask(&ctx, &job.pose_rows[ib], &ladder, *refine, &floor)
                            }
                            _ => continue,
                        };
                        kpis.push(evaluate_pose_kpi(
                            &ctx,
                            &pose.id,
                            &job.pose_rows[i],
                            &job.irradiance[i].e_w_m2,
                            mask,
                        ));
                    }
                    rows.push(MaskPoseErrorRow {
                        candidate_id: candidate.id.clone(),
                        policy: policy.label(),
                        offset: offset.label.clone(),
                        target_id: target.id.clone(),
                        rig_id: rig_id.clone(),
                        severity: aggregate(&kpis, poses, &gate).severity,
                    });
                }
            }
            Some(Ok(rows))
        })
        .collect();
    if results.iter().any(Option::is_none) {
        return Ok(None);
    }
    let mut out = Vec::new();
    for rows in results.into_iter().flatten() {
        out.extend(rows?);
    }
    Ok(Some(out))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_shift_and_tilt_about_the_target_origin() {
        let pose = Pose3::from_xyz_deg_translation(0.0, 0.0, 0.0, [0.01, 0.02, 0.2]);
        let set = MaskPoseOffset::standard_set(0.002, 1.0);
        assert_eq!(set.len(), 4);
        let p = set[0].apply(&pose);
        assert!((p.translation[0] - 0.012).abs() < 1e-12);
        assert!((p.translation[2] - 0.2).abs() < 1e-12);
        // The +x offset tilts about +y by 1°: the target normal turns by 1°.
        let n0 = pose.transform_vector([0.0, 0.0, -1.0]);
        let n1 = p.transform_vector([0.0, 0.0, -1.0]);
        let cos = n0.iter().zip(&n1).map(|(a, b)| a * b).sum::<f64>();
        assert!((cos.acos().to_degrees() - 1.0).abs() < 1e-9);
        // Zero offset is the identity.
        let zero = MaskPoseOffset {
            label: "0".into(),
            translation_m: [0.0; 3],
            rotation_deg: [0.0; 3],
        };
        assert_eq!(zero.apply(&pose).translation, pose.translation);
    }
}
