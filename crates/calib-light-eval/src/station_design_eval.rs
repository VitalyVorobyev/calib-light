//! Detector objective of the station-design study: the real ring-grid detector on rendered
//! images of every `(rig, pattern, pose, camera)` view under a station, against the same view
//! under clean light with the same noise.
//!
//! A station is run at one fixed exposure per rig (static light, no per-pose control): the
//! exposure at which the brightest view of the rig reaches the well-fill target (at the 90th
//! percentile of its white ink plus glare: smaller mirror images saturate). Detector results
//! on these synthetic images rank stations; they are not a prediction of accuracy on real images.

use calib_light_core::station_design::{
    DesignPose, DesignRig, DisplayPanel, LightMapOptions, PoseGroup, StationDesign, ViewLevels,
    station_view_map,
};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::EvalError;
pub use crate::station_design_render::reference_detections;
use crate::station_design_render::{contexts, detect};
use crate::study_detectors::DetectorOutcomeClasses;

/// Options of the detector objective.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct DesignEvalOptions {
    pub noise_trials: usize,
    pub seed: u64,
    pub supersample: u8,
    pub map: LightMapOptions,
    /// Fraction of full well the brightest view of a rig reaches.
    pub well_fill: f64,
    /// A view whose clean-light render matches fewer features says nothing about the light.
    pub min_reference_matches: f64,
    pub classes: DetectorOutcomeClasses,
}

impl Default for DesignEvalOptions {
    fn default() -> Self {
        Self {
            noise_trials: 1,
            seed: 11,
            supersample: 2,
            map: LightMapOptions::default(),
            well_fill: 0.85,
            min_reference_matches: 20.0,
            classes: DetectorOutcomeClasses::default(),
        }
    }
}

/// Rigs and poses of a study. A working-range pose is seen by its own sensor only, the envelope
/// of a real procedure by the rigs of its kind.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DesignStudyInputs {
    pub rigs: Vec<DesignRig>,
    pub poses: Vec<DesignPose>,
}

/// One `(rig, pattern, pose, camera)` view, by index into [`DesignStudyInputs`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct ViewIndex {
    pub rig: usize,
    pub pattern: usize,
    pub pose: usize,
    pub camera: usize,
}

impl DesignStudyInputs {
    /// Every view of the study, in rig, pattern, pose, camera order.
    pub fn views(&self) -> Vec<ViewIndex> {
        let mut out = Vec::new();
        for (rig, r) in self.rigs.iter().enumerate() {
            for pattern in 0..r.patterns.len() {
                for (pose, p) in self.poses.iter().enumerate() {
                    let seen = match p.group {
                        PoseGroup::WorkingRange => p.sensor.as_deref() == Some(r.id.as_str()),
                        group => r.kind.real_pose_group() == Some(group),
                    };
                    if !seen {
                        continue;
                    }
                    for camera in 0..r.rig.cameras.len() {
                        out.push(ViewIndex {
                            rig,
                            pattern,
                            pose,
                            camera,
                        });
                    }
                }
            }
        }
        out
    }
}

/// Outcome class of a view.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ViewClass {
    /// As good as clean light.
    Ok,
    /// Measurably worse than clean light.
    Degraded,
    /// Features lost or biased.
    Severe,
    /// The detector fails under clean light too: no information about the station.
    Uninformative,
}

/// Detector statistics of one render set.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct DetectionStats {
    /// Features inside the image.
    pub expected: usize,
    /// Matched features with an error below 1 px, mean over the trials.
    pub matched: f64,
    /// Detections with a wrong identity (error above 1 px), summed over the trials.
    pub gross: usize,
    pub mean_error_px: [f64; 2],
    pub rms_px: f64,
    pub saturated_fraction: f64,
}

/// Detector outcome of one view under one station.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ViewOutcome {
    pub view: ViewIndex,
    pub rig_id: String,
    pub pattern_id: String,
    pub pose_id: String,
    pub camera_id: String,
    pub group: PoseGroup,
    pub z_m: f64,
    pub tilt_deg: f64,
    pub lateral_m: f64,
    pub weight: f64,
    /// Levels in electrons per millisecond at unit drive.
    pub levels: ViewLevels,
    /// Fraction of full well of the median white ink at the rig's exposure.
    pub white_well_fraction: f64,
    pub reference: DetectionStats,
    pub station: DetectionStats,
    /// Matched features over the clean-light render's.
    pub retained: f64,
    pub excess_rms_px: f64,
    /// Shift of the mean error from the clean-light render's (px).
    pub bias_shift_px: f64,
    pub class: ViewClass,
}

/// A station on one panel over the views of a study.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StationEvaluation {
    pub station_id: String,
    pub panel_id: String,
    /// Per rig: the exposure (ms) at unit drive that puts its brightest view at the well-fill
    /// target. Exposure × drive is what the station needs.
    pub exposure_ms_at_unit_drive: Vec<(String, f64)>,
    pub views: Vec<ViewOutcome>,
}

/// Exposure (ms) at unit drive per rig: the brightest view (90th percentile of white ink plus
/// glare) at the well-fill target.
fn rig_exposures(
    station: &StationDesign,
    panel: &DisplayPanel,
    inputs: &DesignStudyInputs,
    views: &[ViewIndex],
    opts: &DesignEvalOptions,
) -> Vec<f64> {
    let coarse = LightMapOptions {
        node_step_m: 0.002,
        ..opts.map
    };
    let peaks: Vec<(usize, f64)> = views
        .par_iter()
        .map(|view| {
            let rig = &inputs.rigs[view.rig];
            let map = station_view_map(
                station,
                panel,
                &inputs.poses[view.pose].station_se3_target,
                &rig.rig,
                &rig.rig.cameras[view.camera],
                &coarse,
            );
            (view.rig, map.levels(0.002).bright_e_per_ms)
        })
        .collect();
    inputs
        .rigs
        .iter()
        .enumerate()
        .map(|(i, rig)| {
            let peak = peaks
                .iter()
                .filter(|(r, _)| *r == i)
                .map(|(_, p)| *p)
                .fold(0.0, f64::max);
            let full_well = rig.rig.cameras[0].full_well_e.value;
            if peak > 0.0 {
                opts.well_fill * full_well / peak
            } else {
                0.0
            }
        })
        .collect()
}

/// Compare a station's detections of a view with the clean-light ones: share of the features
/// kept, excess RMS error, shift of the mean error (px) and the outcome class.
///
/// A wrong identity counts against the station only beyond those the detector makes under clean
/// light (far from focus it makes some under any light).
pub fn classify(
    reference: &DetectionStats,
    station: &DetectionStats,
    opts: &DesignEvalOptions,
) -> (f64, f64, f64, ViewClass) {
    let retained = if reference.matched > 0.0 {
        station.matched / reference.matched
    } else {
        0.0
    };
    let excess_rms_px = station.rms_px - reference.rms_px;
    let bias_shift_px = (station.mean_error_px[0] - reference.mean_error_px[0])
        .hypot(station.mean_error_px[1] - reference.mean_error_px[1]);
    let violates = |min_ratio: f64, max_rms: f64, max_bias: f64| {
        retained < min_ratio || excess_rms_px > max_rms || bias_shift_px > max_bias
    };
    let (severe, degraded) = (&opts.classes.severe, &opts.classes.degraded);
    let class = if reference.matched < opts.min_reference_matches {
        ViewClass::Uninformative
    } else if station.matched == 0.0
        || station.gross > reference.gross
        || violates(
            severe.min_completeness_ratio,
            severe.max_excess_rms_px,
            severe.max_excess_bias_px,
        )
    {
        ViewClass::Severe
    } else if violates(
        degraded.min_completeness_ratio,
        degraded.max_excess_rms_px,
        degraded.max_excess_bias_px,
    ) {
        ViewClass::Degraded
    } else {
        ViewClass::Ok
    };
    (retained, excess_rms_px, bias_shift_px, class)
}

impl StationEvaluation {
    /// Classify every view again with `opts` (for an evaluation read from a file).
    pub fn reclassify(&mut self, opts: &DesignEvalOptions) {
        for view in &mut self.views {
            let (retained, excess_rms_px, bias_shift_px, class) =
                classify(&view.reference, &view.station, opts);
            view.retained = retained;
            view.excess_rms_px = excess_rms_px;
            view.bias_shift_px = bias_shift_px;
            view.class = class;
        }
    }
}

/// Evaluate `station` (at unit drive) on `panel` over the views of `inputs`, against
/// `references` ([`reference_detections`], same order as [`DesignStudyInputs::views`]).
///
/// # Errors
/// A render or detector failure, or `references` of the wrong length.
pub fn evaluate_station(
    station: &StationDesign,
    panel: &DisplayPanel,
    inputs: &DesignStudyInputs,
    references: &[DetectionStats],
    opts: &DesignEvalOptions,
) -> Result<StationEvaluation, EvalError> {
    let views = inputs.views();
    if references.len() != views.len() {
        return Err(EvalError::DetectorFailure(format!(
            "{} reference detections for {} views",
            references.len(),
            views.len()
        )));
    }
    let ctxs = contexts(inputs, panel)?;
    let exposures = rig_exposures(station, panel, inputs, &views, opts);
    let outcomes: Vec<ViewOutcome> = views
        .par_iter()
        .zip(references)
        .map(|(&view, reference)| {
            let rig = &inputs.rigs[view.rig];
            let camera = &rig.rig.cameras[view.camera];
            let pose = &inputs.poses[view.pose];
            let ctx = &ctxs[view.rig][view.pattern];
            let exposure_ms = exposures[view.rig];
            let informative = reference.matched >= opts.min_reference_matches;
            let map = station_view_map(
                station,
                panel,
                &pose.station_se3_target,
                &rig.rig,
                camera,
                &opts.map,
            );
            let levels = map.levels(ctx.feature_radius_m);
            let detection = if informative && exposure_ms > 0.0 {
                detect(inputs, ctx, view, &map.map, exposure_ms, opts)?
            } else {
                DetectionStats::default()
            };
            let (retained, excess_rms_px, bias_shift_px, class) =
                classify(reference, &detection, opts);
            Ok(ViewOutcome {
                view,
                rig_id: rig.id.clone(),
                pattern_id: rig.patterns[view.pattern].id.clone(),
                pose_id: pose.id.clone(),
                camera_id: camera.id.clone(),
                group: pose.group,
                z_m: pose.z_m,
                tilt_deg: pose.tilt_deg,
                lateral_m: pose.lateral_m,
                weight: pose.weight,
                white_well_fraction: levels.white_median_e_per_ms * exposure_ms
                    / camera.full_well_e.value,
                levels,
                reference: reference.clone(),
                station: detection,
                retained,
                excess_rms_px,
                bias_shift_px,
                class,
            })
        })
        .collect::<Result<_, EvalError>>()?;
    Ok(StationEvaluation {
        station_id: station.id.clone(),
        panel_id: panel.id.clone(),
        exposure_ms_at_unit_drive: inputs
            .rigs
            .iter()
            .zip(&exposures)
            .map(|(rig, e)| (rig.id.clone(), *e))
            .collect(),
        views: outcomes,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use calib_light_core::station_design::{
        RigKind, nominal_rig, real_envelope_rig3, real_envelope_rig6,
    };

    fn inputs() -> DesignStudyInputs {
        let mut poses = real_envelope_rig6();
        poses.truncate(2);
        poses.extend(real_envelope_rig3().into_iter().take(1));
        DesignStudyInputs {
            rigs: vec![
                nominal_rig(RigKind::SixCamera),
                nominal_rig(RigKind::ThreeCamera),
            ],
            poses,
        }
    }

    #[test]
    fn a_procedure_is_seen_by_its_own_rig_only() {
        let inputs = inputs();
        let views = inputs.views();
        // Six cameras on two poses with one pattern, three on one pose with two patterns.
        assert_eq!(views.len(), 6 * 2 + 3 * 2);
        assert!(views.iter().all(|v| {
            Some(inputs.poses[v.pose].group) == inputs.rigs[v.rig].kind.real_pose_group()
        }));
    }

    #[test]
    fn a_working_range_is_seen_by_its_own_sensor_only() {
        use calib_light_core::station_design::{WorkingRange, range_poses};
        let active = DisplayPanel::inkpad_lite_nominal().active_m;
        let mut poses =
            range_poses("long6", &WorkingRange::new(0.25, 0.25, 0.25, 1), active).unwrap();
        poses.truncate(2);
        poses.extend(real_envelope_rig6().into_iter().take(1));
        let inputs = DesignStudyInputs {
            rigs: vec![
                nominal_rig(RigKind::SixCamera),
                nominal_rig(RigKind::LongSixCamera),
            ],
            poses,
        };
        let views = inputs.views();
        // rig6 sees its procedure's pose, long6 its two range poses and no procedure.
        assert_eq!(views.len(), 6 + 6 * 2);
        for v in &views {
            let pose = &inputs.poses[v.pose];
            match inputs.rigs[v.rig].id.as_str() {
                "rig6" => assert_eq!(pose.group, PoseGroup::RealRig6),
                _ => assert_eq!(pose.sensor.as_deref(), Some("long6")),
            }
        }
    }

    #[test]
    fn classes_follow_the_clean_light_detections() {
        let opts = DesignEvalOptions::default();
        let stats = |matched: f64, gross: usize, rms_px: f64| DetectionStats {
            expected: 100,
            matched,
            gross,
            rms_px,
            ..DetectionStats::default()
        };
        let reference = stats(100.0, 1, 0.05);
        let class = |station: &DetectionStats| classify(&reference, station, &opts).3;
        assert_eq!(class(&stats(99.0, 1, 0.06)), ViewClass::Ok);
        assert_eq!(class(&stats(90.0, 0, 0.05)), ViewClass::Degraded);
        assert_eq!(class(&stats(99.0, 1, 0.10)), ViewClass::Degraded);
        assert_eq!(class(&stats(70.0, 1, 0.05)), ViewClass::Severe);
        // One wrong identity more than under clean light.
        assert_eq!(class(&stats(99.0, 2, 0.05)), ViewClass::Severe);
        assert_eq!(
            classify(&stats(10.0, 0, 0.05), &stats(10.0, 0, 0.05), &opts).3,
            ViewClass::Uninformative
        );
    }

    #[test]
    fn a_wide_table_is_evaluated_against_clean_light_at_a_fixed_exposure() {
        let mut inputs = inputs();
        inputs.rigs.remove(0);
        let panel = DisplayPanel::inkpad_lite_nominal();
        let station = StationDesign::diffuser_table(0.125, 0.350, 0.0, 0.0);
        let opts = DesignEvalOptions {
            map: LightMapOptions {
                node_step_m: 0.002,
                ..LightMapOptions::default()
            },
            ..DesignEvalOptions::default()
        };
        let references = reference_detections(&inputs, &panel, 405.0, &opts).unwrap();
        assert_eq!(references.len(), 6);
        assert!(
            references
                .iter()
                .all(|r| r.matched >= 20.0 && r.rms_px < 0.2)
        );
        let evaluation = evaluate_station(&station, &panel, &inputs, &references, &opts).unwrap();
        let exposure = evaluation.exposure_ms_at_unit_drive[0].1;
        assert!(exposure > 0.0);
        for view in &evaluation.views {
            assert_ne!(view.class, ViewClass::Uninformative);
            assert!(view.white_well_fraction > 0.2 && view.white_well_fraction < 0.86);
            assert!(view.station.saturated_fraction < 0.01);
            assert!(view.retained > 0.5, "{}", view.retained);
        }
        // Without the references the evaluation is refused.
        assert!(evaluate_station(&station, &panel, &inputs, &references[1..], &opts).is_err());
    }
}
