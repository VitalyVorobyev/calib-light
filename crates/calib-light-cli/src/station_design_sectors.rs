//! Fixed per-sensor sector patterns on the best static table: would switching a few sectors of
//! the table off for each sensor (one pattern per sensor, not per pose) beat the best all-on
//! station?

use anyhow::{Context, Result};
use calib_light_core::station_design::{
    AzimuthSectors, DisplayPanel, StationEmitter, annulus_lights, fixed_sector_pattern,
};
use calib_light_eval::station_design_summary::{OutcomeSummary, loss_pct, summarize};
use serde::{Deserialize, Serialize};

use crate::station_design::{StationResult, Study};

/// Margin (deg) of the geometric masks the patterns are derived from: the volume study's.
pub const PATTERN_MARGIN_DEG: f64 = 15.0;
/// A sector is off in a pattern when the masks switch it off in at least this share of the
/// sensor's pose weight.
pub const PATTERN_THRESHOLDS: [f64; 2] = [0.25, 0.5];

/// One pattern on one sensor.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PatternOutcome {
    pub sensor: String,
    pub station_id: String,
    pub threshold: f64,
    pub edge_taper_deg: f64,
    pub n_on: usize,
    pub summary: OutcomeSummary,
    pub loss_pct: Option<f64>,
}

/// One sensor's best choice: the all-on table or its best pattern.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SensorChoice {
    pub sensor: String,
    pub static_loss_pct: Option<f64>,
    pub best_pattern: Option<PatternOutcome>,
}

impl SensorChoice {
    /// The better of the all-on table and the best pattern.
    pub fn loss_pct(&self) -> Option<f64> {
        let pattern = self.best_pattern.as_ref().and_then(|p| p.loss_pct);
        match (self.static_loss_pct, pattern) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }
}

/// The sector-pattern study.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SectorStudy {
    pub n_sectors: usize,
    /// The table the patterns are cut from (the best all-on flat table).
    pub base_id: String,
    /// The best all-on station of all, and its joint loss.
    pub best_static_id: String,
    pub best_static_joint_pct: f64,
    pub patterns: Vec<PatternOutcome>,
    pub choices: Vec<SensorChoice>,
    /// Worst sensor's loss when every sensor gets its best pattern (or the all-on table).
    pub joint_with_patterns_pct: Option<f64>,
}

/// Run the study on the first panel.
///
/// # Errors
/// No flat table among the results, or an evaluation failure.
pub fn sector_study(
    study: &Study,
    results: &[StationResult],
    (label, panel): &(String, DisplayPanel),
    n_sectors: usize,
) -> Result<SectorStudy> {
    let on_panel: Vec<&StationResult> =
        results.iter().filter(|r| r.panel_label == *label).collect();
    let best = |keep: &dyn Fn(&StationResult) -> bool| {
        on_panel
            .iter()
            .copied()
            .filter(|r| keep(r))
            .min_by(|a, b| a.joint_loss().total_cmp(&b.joint_loss()))
    };
    let best_static = best(&|_| true).context("no station evaluated")?;
    let base = best(&|r| r.station.emitters.len() == 1 && annulus_lights(&r.station).is_some())
        .context("no flat table among the evaluated stations")?;
    let Some(StationEmitter::Revolved(table)) = base.station.emitters.first() else {
        unreachable!("a flat table is one revolved emitter");
    };
    let r_m = [table.start_rz_m[0], table.end_rz_m[0]];
    let soft_edge_deg = 0.5 * 360.0 / n_sectors.max(1) as f64;
    let mut patterns = Vec::new();
    let mut choices = Vec::new();
    for (index, rig) in study.rigs.iter().enumerate() {
        let poses = study.sensor_poses(index, panel)?;
        let mut seen: Vec<Vec<bool>> = Vec::new();
        let mut mine: Vec<PatternOutcome> = Vec::new();
        for threshold in PATTERN_THRESHOLDS {
            let pattern = fixed_sector_pattern(
                r_m,
                n_sectors,
                rig,
                &poses,
                panel.active_m,
                PATTERN_MARGIN_DEG,
                threshold,
            )?;
            if pattern.on.iter().all(|o| *o) || seen.contains(&pattern.on) {
                continue;
            }
            seen.push(pattern.on.clone());
            for edge_taper_deg in [0.0, soft_edge_deg] {
                let sectors = AzimuthSectors {
                    edge_taper_deg,
                    ..pattern.clone()
                };
                let station = base.station.clone().with_sectors(sectors);
                let evaluation = study.evaluate_on_sensor(&station, index, label, panel)?;
                let summary = summarize(&evaluation, |_| true);
                mine.push(PatternOutcome {
                    sensor: rig.id.clone(),
                    station_id: station.id.clone(),
                    threshold,
                    edge_taper_deg,
                    n_on: pattern.on.iter().filter(|o| **o).count(),
                    loss_pct: loss_pct(&summary),
                    summary,
                });
            }
        }
        let static_loss_pct = base
            .scores
            .iter()
            .find(|s| s.sensor == rig.id)
            .and_then(|s| s.loss_pct);
        let best_pattern = mine
            .iter()
            .filter(|p| p.loss_pct.is_some())
            .min_by(|a, b| {
                a.loss_pct
                    .unwrap_or(f64::INFINITY)
                    .total_cmp(&b.loss_pct.unwrap_or(f64::INFINITY))
            })
            .cloned();
        choices.push(SensorChoice {
            sensor: rig.id.clone(),
            static_loss_pct,
            best_pattern,
        });
        patterns.extend(mine);
    }
    let joint_with_patterns_pct = choices
        .iter()
        .map(SensorChoice::loss_pct)
        .try_fold(0.0_f64, |acc, l| l.map(|l| acc.max(l)));
    Ok(SectorStudy {
        n_sectors,
        base_id: base.station.id.clone(),
        best_static_id: best_static.station.id.clone(),
        best_static_joint_pct: best_static.joint_loss(),
        patterns,
        choices,
        joint_with_patterns_pct,
    })
}
