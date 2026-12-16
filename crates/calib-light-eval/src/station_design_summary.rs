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
