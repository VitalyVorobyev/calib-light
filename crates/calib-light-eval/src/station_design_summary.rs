//! Weighted aggregates of a station evaluation.

use serde::{Deserialize, Serialize};

use crate::station_design_eval::{StationEvaluation, ViewClass, ViewOutcome};

/// Weighted aggregate of a set of views.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct OutcomeSummary {
    pub n_views: usize,
    pub n_informative: usize,
    /// Weighted shares of the informative views.
    pub ok_share: f64,
    pub degraded_share: f64,
    pub severe_share: f64,
    /// Weighted mean and smallest share of the clean-light features that are kept.
    pub retained_mean: f64,
    pub retained_min: f64,
    /// Weighted mean excess RMS error and largest bias shift (px).
    pub excess_rms_mean_px: f64,
    pub bias_shift_max_px: f64,
    /// Detections with a wrong identity.
    pub gross: usize,
    /// Weighted means of the share of the pattern on a mirror edge and of the glare over the
    /// white level.
    pub mirror_edge_share: f64,
    pub veil_ratio: f64,
    /// Smallest and median well fraction of the white ink at the fixed exposure.
    pub white_well_min: f64,
    pub white_well_median: f64,
    pub saturated_max: f64,
}

/// Aggregate the views of `evaluation` that `keep` selects.
pub fn summarize(
    evaluation: &StationEvaluation,
    keep: impl Fn(&ViewOutcome) -> bool,
) -> OutcomeSummary {
    let views: Vec<&ViewOutcome> = evaluation.views.iter().filter(|v| keep(v)).collect();
    let informative: Vec<&ViewOutcome> = views
        .iter()
        .copied()
        .filter(|v| v.class != ViewClass::Uninformative)
        .collect();
    let total: f64 = informative.iter().map(|v| v.weight).sum();
    let mean = |f: &dyn Fn(&ViewOutcome) -> f64| {
        if total > 0.0 {
            informative.iter().map(|v| v.weight * f(v)).sum::<f64>() / total
        } else {
            0.0
        }
    };
    let share = |class: ViewClass| mean(&|v| f64::from(u8::from(v.class == class)));
    let mut wells: Vec<f64> = informative.iter().map(|v| v.white_well_fraction).collect();
    wells.sort_by(f64::total_cmp);
    OutcomeSummary {
        n_views: views.len(),
        n_informative: informative.len(),
        ok_share: share(ViewClass::Ok),
        degraded_share: share(ViewClass::Degraded),
        severe_share: share(ViewClass::Severe),
        retained_mean: mean(&|v| v.retained),
        retained_min: informative
            .iter()
            .map(|v| v.retained)
            .fold(f64::INFINITY, f64::min),
        excess_rms_mean_px: mean(&|v| v.excess_rms_px),
        bias_shift_max_px: informative
            .iter()
            .map(|v| v.bias_shift_px)
            .fold(0.0, f64::max),
        gross: informative.iter().map(|v| v.station.gross).sum(),
        mirror_edge_share: mean(&|v| v.levels.mirror_edge_share),
        veil_ratio: mean(&|v| v.levels.veil_ratio_median),
        white_well_min: wells.first().copied().unwrap_or(0.0),
        white_well_median: wells.get(wells.len() / 2).copied().unwrap_or(0.0),
        saturated_max: informative
            .iter()
            .map(|v| v.station.saturated_fraction)
            .fold(0.0, f64::max),
    }
}

/// Weight of the degraded share in a sensor's loss: a degraded view counts a quarter of a severe
/// one.
pub const DEGRADED_WEIGHT: f64 = 0.25;

/// Loss of a set of views in percent: the weighted severe share plus [`DEGRADED_WEIGHT`] times the
/// weighted degraded share (0 is as good as clean light everywhere). `None` without informative
/// views.
pub fn loss_pct(summary: &OutcomeSummary) -> Option<f64> {
    (summary.n_informative > 0)
        .then_some(100.0 * (summary.severe_share + DEGRADED_WEIGHT * summary.degraded_share))
}

/// One sensor's aggregate under a station.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SensorScore {
    pub sensor: String,
    pub summary: OutcomeSummary,
    pub loss_pct: Option<f64>,
}

/// The aggregate of every sensor in `sensors` over its own views of `evaluation`.
pub fn sensor_scores(evaluation: &StationEvaluation, sensors: &[&str]) -> Vec<SensorScore> {
    sensors
        .iter()
        .map(|id| {
            let summary = summarize(evaluation, |v| v.rig_id == *id);
            SensorScore {
                sensor: (*id).to_string(),
                loss_pct: loss_pct(&summary),
                summary,
            }
        })
        .collect()
}

/// The joint score of a station: its worst sensor's loss and that sensor. `None` when a sensor
/// has no informative view (the station cannot be judged for it).
pub fn joint_loss(scores: &[SensorScore]) -> Option<(f64, String)> {
    let mut worst: Option<(f64, String)> = None;
    for s in scores {
        let loss = s.loss_pct?;
        if worst.as_ref().is_none_or(|(w, _)| loss > *w) {
            worst = Some((loss, s.sensor.clone()));
        }
    }
    worst
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::station_design_eval::{DetectionStats, ViewIndex};
    use calib_light_core::station_design::{PoseGroup, ViewLevels};

    fn view(rig: &str, class: ViewClass, weight: f64) -> ViewOutcome {
        ViewOutcome {
            view: ViewIndex {
                rig: 0,
                pattern: 0,
                pose: 0,
                camera: 0,
            },
            rig_id: rig.into(),
            pattern_id: "p".into(),
            pose_id: "z".into(),
            camera_id: "c".into(),
            group: PoseGroup::WorkingRange,
            z_m: 0.1,
            tilt_deg: 0.0,
            lateral_m: 0.0,
            weight,
            levels: ViewLevels::default(),
            white_well_fraction: 0.5,
            reference: DetectionStats::default(),
            station: DetectionStats::default(),
            retained: 1.0,
            excess_rms_px: 0.0,
            bias_shift_px: 0.0,
            class,
        }
    }

    #[test]
    fn the_joint_score_is_the_worst_sensor_s_loss() {
        let evaluation = StationEvaluation {
            station_id: "s".into(),
            panel_id: "p".into(),
            exposure_ms_at_unit_drive: Vec::new(),
            views: vec![
                view("a", ViewClass::Ok, 1.0),
                view("a", ViewClass::Degraded, 1.0),
                view("b", ViewClass::Severe, 1.0),
                view("b", ViewClass::Ok, 3.0),
                view("b", ViewClass::Uninformative, 5.0),
            ],
        };
        let scores = sensor_scores(&evaluation, &["a", "b"]);
        assert!((scores[0].loss_pct.unwrap() - 12.5).abs() < 1e-9);
        assert!((scores[1].loss_pct.unwrap() - 25.0).abs() < 1e-9);
        assert_eq!(joint_loss(&scores), Some((25.0, "b".to_string())));
        let missing = sensor_scores(&evaluation, &["a", "c"]);
        assert_eq!(joint_loss(&missing), None);
    }
}
