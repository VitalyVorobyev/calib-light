//! Budgeted sizing search over flat sector tables under the volume study's severity objective.
//!
//! A grid over the discrete variables (sector count, ring count, outer radius) is followed by a
//! deterministic coordinate polish of the continuous variables (outer radius, rotation, interior
//! ring splits, ring trims) of the best `top_k` grid points, both on a coarse target sample grid;
//! the best `n_finalists` designs are then re-evaluated on a fine sample grid. Every evaluation
//! is a full [`run_station_study`] of the design on the study's targets and sensors with the
//! implementable single-shot policies (all-ON and the geometric `balanced` mask); finalists also
//! get the `balanced_oracle` bound. Designs are compared with the study's severity order
//! ([`severity_cmp`]: severe share, worst severe margin, degraded share, quality, outer radius,
//! channels, power). The full log, its Pareto set and the finalists are returned.

use std::cmp::Ordering;
use std::sync::atomic::{AtomicBool, Ordering as AtomicOrdering};

use serde::{Deserialize, Serialize};

use crate::annular_geom::{AnnularStationDesign, StationCandidateFamily};
use crate::error::CoreError;
use crate::sector_mask::SectorMaskParams;
use crate::station_study::{
    CandidateRanking, SeveritySummary, StationStudyReport, StationStudySpec, StudyProgress,
    run_station_study, severity_cmp, severity_key_cmp, simplest_equivalent,
};
use crate::study_candidates::{
    MASK_MARGINS_DEG, StudyCandidate, TABLE_INNER_RADIUS_M, flat_table_candidate,
};
use crate::study_kpi::StudyPolicy;

/// Search space, sample grids and budget of [`optimize_flat_table`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct FlatTableSearchSpec {
    pub n_sectors: Vec<usize>,
    pub n_rings: Vec<usize>,
    pub outer_radii_m: Vec<f64>,
    /// Inner radius (m) of every searched table.
    pub inner_radius_m: f64,
    /// Margin ladder (deg) of the `balanced` geometric mask policy.
    pub margins_deg: Vec<f64>,
    /// Grid points polished.
    pub top_k: usize,
    /// Maximum number of design evaluations of the grid and polish stages.
    pub max_evals: usize,
    /// Admissible outer radius during the polish (m).
    pub outer_radius_bounds_m: [f64; 2],
    /// Target sample-grid columns of the grid and polish stages (rows follow the active-area
    /// aspect, see [`sample_grid_for`]).
    pub search_sample_grid: usize,
    /// Target sample-grid columns of the finalist stage.
    pub finalist_sample_grid: usize,
    /// Distinct designs re-evaluated on the finalist grid (with the `balanced_oracle` bound),
    /// plus the simplest design as good as the best (within [`SIMPLEST_SEVERE_TOL`] /
    /// [`SIMPLEST_DEGRADED_TOL`]) if it is not among them.
    pub n_finalists: usize,
}

impl Default for FlatTableSearchSpec {
    fn default() -> Self {
        Self {
            n_sectors: vec![1, 6, 8, 12, 16],
            n_rings: vec![1, 2, 3],
            outer_radii_m: vec![0.20, 0.25, 0.30, 0.35, 0.40],
            inner_radius_m: TABLE_INNER_RADIUS_M,
            margins_deg: MASK_MARGINS_DEG.to_vec(),
            top_k: 3,
            max_evals: 120,
            outer_radius_bounds_m: [0.20, 0.45],
            search_sample_grid: 9,
            finalist_sample_grid: 17,
            n_finalists: 3,
        }
    }
}

/// Tolerances of "as good as the best" (severe and degraded share, absolute) when the simplest
/// such design joins the finalists.
pub const SIMPLEST_SEVERE_TOL: f64 = 0.005;
pub const SIMPLEST_DEGRADED_TOL: f64 = 0.05;

/// Sample grid `[nx, ny]` of a `width_m × height_m` target with `nx` columns: rows follow the
/// aspect, at least 2.
pub fn sample_grid_for(nx: usize, width_m: f64, height_m: f64) -> [usize; 2] {
    let ny = (nx as f64 * height_m / width_m.max(1e-9)).round() as usize;
    [nx, ny.max(2)]
}

/// `spec` with every target sampled on `nx` columns.
pub fn with_sample_grid(spec: &StationStudySpec, nx: usize) -> StationStudySpec {
    let mut out = spec.clone();
    for t in &mut out.targets {
        t.sample_grid = sample_grid_for(nx, t.width_m, t.height_m);
    }
    out
}

fn default_inner_radius_m() -> f64 {
    TABLE_INNER_RADIUS_M
}

/// Free parameters of one table.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlatTableParams {
    pub n_sectors: usize,
    pub n_rings: usize,
    pub outer_radius_m: f64,
    /// Inner radius (m).
    #[serde(default = "default_inner_radius_m")]
    pub inner_radius_m: f64,
    /// Interior ring boundaries as fractions of `[inner, outer]` (strictly increasing in `(0, 1)`).
    pub ring_split_fractions: Vec<f64>,
    /// Radiance trim per ring in `[0, 1]`.
    pub ring_trim: Vec<f64>,
    pub rotate_rz_deg: f64,
}

impl FlatTableParams {
    /// Untrimmed, unrotated table with equal-width rings.
    pub fn grid_point(
        n_sectors: usize,
        n_rings: usize,
        inner_radius_m: f64,
        outer_radius_m: f64,
    ) -> Self {
        Self {
            n_sectors,
            n_rings,
            outer_radius_m,
            inner_radius_m,
            ring_split_fractions: (1..n_rings).map(|m| m as f64 / n_rings as f64).collect(),
            ring_trim: vec![1.0; n_rings],
            rotate_rz_deg: 0.0,
        }
    }

    /// Stable id encoding every parameter (the inner radius only when it is not the default).
    pub fn id(&self) -> String {
        let list = |v: &[f64]| {
            v.iter()
                .map(|x| format!("{x:.3}"))
                .collect::<Vec<_>>()
                .join("-")
        };
        let inner = if (self.inner_radius_m - TABLE_INNER_RADIUS_M).abs() > 1e-9 {
            format!("_i{:.0}", self.inner_radius_m * 1000.0)
        } else {
            String::new()
        };
        format!(
            "table_n{}_m{}_o{:.0}{inner}_s[{}]_t[{}]_r{:.2}",
            self.n_sectors,
            self.n_rings,
            self.outer_radius_m * 1000.0,
            list(&self.ring_split_fractions),
            list(&self.ring_trim),
            self.rotate_rz_deg
        )
    }

    /// The station design of these parameters (id [`FlatTableParams::id`]).
    pub fn design(&self) -> AnnularStationDesign {
        let mut design = flat_table_candidate(
            self.n_sectors,
            self.n_rings,
            self.outer_radius_m,
            false,
            None,
        );
        if let StationCandidateFamily::FlatSectorTable {
            inner_radius_m,
            ring_split_radii_m,
            ring_trim,
            rotate_rz_deg,
            ..
        } = &mut design.family
        {
            *inner_radius_m = self.inner_radius_m;
            let span = self.outer_radius_m - self.inner_radius_m;
            *ring_split_radii_m = self
                .ring_split_fractions
                .iter()
                .map(|f| self.inner_radius_m + f * span)
                .collect();
            *ring_trim = self.ring_trim.clone();
            *rotate_rz_deg = self.rotate_rz_deg;
        }
        design.id = self.id();
        design.name = design.id.clone();
        design
    }

    /// Study candidate of the design with `policies`.
    pub fn candidate(&self, policies: Vec<StudyPolicy>) -> StudyCandidate {
        StudyCandidate {
            id: self.id(),
            group: "search".into(),
            design: self.design(),
            policies,
        }
    }

    /// Coordinate moves of size `scale` (`1` = initial step), in deterministic order. Rotation
    /// moves need at least two sectors and trim moves at least two rings (a single trim only
    /// rescales the level).
    fn neighbours(&self, scale: f64, bounds: [f64; 2]) -> Vec<FlatTableParams> {
        let mut out = Vec::new();
        let mut push = |p: FlatTableParams| {
            if p.is_valid(bounds) && p != *self {
                out.push(p);
            }
        };
        for sign in [-1.0, 1.0] {
            push(Self {
                outer_radius_m: self.outer_radius_m + sign * 0.025 * scale,
                ..self.clone()
            });
            if self.n_sectors > 1 {
                push(Self {
                    rotate_rz_deg: self.rotate_rz_deg
                        + sign * 0.25 * scale * 360.0 / self.n_sectors as f64,
                    ..self.clone()
                });
            }
            for i in 0..self.ring_split_fractions.len() {
                let mut p = self.clone();
                p.ring_split_fractions[i] += sign * 0.05 * scale;
                push(p);
            }
            if self.n_rings > 1 {
                for i in 0..self.ring_trim.len() {
                    let mut p = self.clone();
                    p.ring_trim[i] = (p.ring_trim[i] + sign * 0.1 * scale).clamp(0.0, 1.0);
                    push(p);
                }
            }
        }
        out
    }

    fn is_valid(&self, bounds: [f64; 2]) -> bool {
        let f = &self.ring_split_fractions;
        (bounds[0]..=bounds[1]).contains(&self.outer_radius_m)
            && self.outer_radius_m > self.inner_radius_m
            && f.first().is_none_or(|&x| x > 0.0)
            && f.last().is_none_or(|&x| x < 1.0)
            && f.windows(2).all(|w| w[0] < w[1])
            && self.ring_trim.iter().any(|&t| t > 0.0)
    }
}

/// The implementable single-shot policies of the search: all-ON and the geometric `balanced`
/// mask over `margins_deg`; with `bound`, also the `balanced_oracle` bound (greedy refinement
/// on the study's own response model).
pub fn search_policies(margins_deg: &[f64], bound: bool) -> Vec<StudyPolicy> {
    let min_on_fraction = SectorMaskParams::default().min_on_fraction;
    let balanced = |refine| StudyPolicy::BalancedMask {
        margins_deg: margins_deg.to_vec(),
        refine,
        min_on_fraction,
    };
    let mut out = vec![StudyPolicy::AllOn, balanced(false)];
    if bound {
        out.push(balanced(true));
    }
    out
}

/// Drive level, exposure and power of one height level of one job.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LevelPowerAtZ {
    pub z_level_m: f64,
    /// Reachable poses at this height.
    pub n_poses: usize,
    /// Smallest and largest global drive level reaching the well fill at the reference exposure
    /// (unit: rated channel drive).
    pub level_min: f64,
    pub level_max: f64,
    /// Median global drive level over the reachable poses.
    #[serde(default)]
    pub level_median: f64,
    /// Median and largest total electrical power (W) at the global level.
    pub median_total_electrical_w: f64,
    pub max_total_electrical_w: f64,
    /// Largest electrical power of one channel (cell) (W).
    pub max_channel_electrical_w: f64,
    /// At the operating level (rated-load caps applied, every camera filled within the longest
    /// exposure when the caps allow): median drive level, median and largest hottest-cell power
    /// (W), median and largest total power (W), and the share of exposure-limited poses.
    #[serde(default)]
    pub operating_level_median: f64,
    #[serde(default)]
    pub median_operating_cell_w: f64,
    #[serde(default)]
    pub max_operating_cell_w: f64,
    #[serde(default)]
    pub median_operating_total_w: f64,
    #[serde(default)]
    pub max_operating_total_w: f64,
    #[serde(default)]
    pub exposure_limited_share: f64,
}

/// One `(policy, target, sensor)` job of an evaluated design.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlatTableJobSummary {
    pub policy: String,
    pub target_id: String,
    pub rig_id: String,
    pub wavelength_nm: f64,
    pub severity: SeveritySummary,
    /// By height level, ascending.
    pub per_z: Vec<LevelPowerAtZ>,
}

/// One evaluated design.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlatTableEval {
    /// Evaluation index (order of evaluation; finalists are numbered after the log).
    pub index: usize,
    /// `grid`, `polish` or `finalist`.
    pub stage: String,
    pub params: FlatTableParams,
    /// Target sample-grid columns of the evaluation.
    #[serde(default)]
    pub sample_grid: usize,
    /// Best implementable single-shot row (all-ON or `balanced`) under [`severity_cmp`].
    pub best: CandidateRanking,
    /// Every policy row of the design, in [`severity_cmp`] order (finalists include the
    /// `balanced_oracle` bound).
    #[serde(default)]
    pub rows: Vec<CandidateRanking>,
    /// Per `(policy, target, sensor)`.
    #[serde(default)]
    pub jobs: Vec<FlatTableJobSummary>,
}

/// Result of [`optimize_flat_table`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlatTableSearchResult {
    /// Every grid and polish evaluation, in order.
    pub log: Vec<FlatTableEval>,
    /// Indices into `log` of the non-dominated designs (severe share ↓, degraded share ↓, outer
    /// radius ↓, channels ↓, power ↓).
    pub pareto: Vec<usize>,
    /// The best distinct designs of the log re-evaluated on the finalist grid, in
    /// [`severity_cmp`] order of their best row.
    #[serde(default)]
    pub finalists: Vec<FlatTableEval>,
    pub cancelled: bool,
}

/// Whether `a` dominates `b` on all five objectives (strictly on one).
fn dominates(a: &CandidateRanking, b: &CandidateRanking) -> bool {
    let ge = [
        a.severe_share <= b.severe_share,
        a.degraded_share <= b.degraded_share,
        a.outer_radius_m <= b.outer_radius_m,
        a.n_channels <= b.n_channels,
        a.max_median_electrical_w <= b.max_median_electrical_w,
    ];
    let gt = [
        a.severe_share < b.severe_share,
        a.degraded_share < b.degraded_share,
        a.outer_radius_m < b.outer_radius_m,
        a.n_channels < b.n_channels,
        a.max_median_electrical_w < b.max_median_electrical_w,
    ];
    ge.iter().all(|&x| x) && gt.iter().any(|&x| x)
}

/// Per `(policy, target, sensor)` severity and per-height level and power of `candidate_id`.
fn job_summaries(report: &StationStudyReport, candidate_id: &str) -> Vec<FlatTableJobSummary> {
    let mut out = Vec::new();
    for job in report
        .jobs
        .iter()
        .filter(|j| j.candidate_id == candidate_id)
    {
        let wavelength_nm = report
            .spec
            .targets
            .iter()
            .find(|t| t.id == job.target_id)
            .map_or(0.0, |t| t.wavelength_nm);
        let z_of = |pose_id: &str| {
            report
                .poses
                .iter()
                .find(|tp| tp.target_id == job.target_id)
                .and_then(|tp| tp.poses.poses.iter().find(|p| p.id == pose_id))
                .map(|p| p.stratum.z_level_m)
        };
        for policy in &job.policies {
            let mut by_z: Vec<(f64, Vec<&crate::study_kpi::PoseKpi>)> = Vec::new();
            for kpi in &policy.poses {
                let Some(z) = z_of(&kpi.pose_id) else {
                    continue;
                };
                match by_z.iter_mut().find(|(zz, _)| (zz - z).abs() < 1e-9) {
                    Some((_, v)) => v.push(kpi),
                    None => by_z.push((z, vec![kpi])),
                }
            }
            by_z.sort_by(|a, b| a.0.total_cmp(&b.0));
            let per_z = by_z
                .into_iter()
                .map(|(z_level_m, kpis)| {
                    let mut total: Vec<f64> = kpis.iter().map(|k| k.total_electrical_w).collect();
                    total.sort_by(f64::total_cmp);
                    let mut levels: Vec<f64> = kpis
                        .iter()
                        .map(|k| k.global_level)
                        .filter(|l| *l > 0.0)
                        .collect();
                    levels.sort_by(f64::total_cmp);
                    let sorted = |f: fn(&crate::study_kpi::PoseKpi) -> f64| {
                        let mut v: Vec<f64> = kpis.iter().map(|k| f(k)).collect();
                        v.sort_by(f64::total_cmp);
                        v
                    };
                    let median = |v: &[f64]| v.get(v.len() / 2).copied().unwrap_or(0.0);
                    let op_level = sorted(|k| k.operating_level);
                    let op_cell = sorted(|k| k.operating_max_channel_electrical_w);
                    let op_total = sorted(|k| k.operating_total_electrical_w);
                    LevelPowerAtZ {
                        z_level_m,
                        n_poses: kpis.len(),
                        level_min: levels.iter().copied().reduce(f64::min).unwrap_or(0.0),
                        level_max: levels.iter().copied().fold(0.0, f64::max),
                        level_median: levels.get(levels.len() / 2).copied().unwrap_or(0.0),
                        median_total_electrical_w: total[total.len() / 2],
                        max_total_electrical_w: total.last().copied().unwrap_or(0.0),
                        max_channel_electrical_w: kpis
                            .iter()
                            .map(|k| k.max_channel_electrical_w)
                            .fold(0.0, f64::max),
                        operating_level_median: median(&op_level),
                        median_operating_cell_w: median(&op_cell),
                        max_operating_cell_w: op_cell.last().copied().unwrap_or(0.0),
                        median_operating_total_w: median(&op_total),
                        max_operating_total_w: op_total.last().copied().unwrap_or(0.0),
                        exposure_limited_share: kpis.iter().filter(|k| k.exposure_limited).count()
                            as f64
                            / kpis.len().max(1) as f64,
                    }
                })
                .collect();
            out.push(FlatTableJobSummary {
                policy: policy.label.clone(),
                target_id: job.target_id.clone(),
                rig_id: job.rig_id.clone(),
                wavelength_nm,
                severity: policy.aggregate.severity.clone(),
                per_z,
            });
        }
    }
    out
}

/// Study driver of the search: the spec and its cancellation and progress hooks.
struct Evaluator<'a> {
    spec: &'a StationStudySpec,
    cancel: Option<&'a AtomicBool>,
    progress: Option<&'a (dyn Fn(&StudyProgress) + Sync)>,
}

impl Evaluator<'_> {
    /// Evaluate `params` (one study run, jobs in parallel) with `policies` on `sample_grid`
    /// columns; `None` if the run was cancelled. Evaluations are numbered from `first_index`.
    fn batch(
        &self,
        params: &[FlatTableParams],
        policies: &[StudyPolicy],
        stage: &str,
        sample_grid: usize,
        first_index: usize,
    ) -> Result<Option<Vec<FlatTableEval>>, CoreError> {
        if params.is_empty() {
            return Ok(Some(Vec::new()));
        }
        let mut sub = with_sample_grid(self.spec, sample_grid);
        sub.candidates = params
            .iter()
            .map(|p| p.candidate(policies.to_vec()))
            .collect();
        let report = run_station_study(&sub, self.cancel, self.progress)?;
        if report.cancelled {
            return Ok(None);
        }
        let mut out = Vec::with_capacity(params.len());
        for p in params {
            let id = p.id();
            let rows: Vec<CandidateRanking> = report
                .ranking
                .iter()
                .filter(|r| r.candidate_id == id)
                .cloned()
                .collect();
            let Some(best) = rows
                .iter()
                .filter(|r| r.policy == "all_on" || r.policy == "balanced")
                .min_by(|a, b| severity_cmp(a, b))
                .cloned()
            else {
                continue;
            };
            out.push(FlatTableEval {
                index: first_index + out.len(),
                stage: stage.into(),
                params: p.clone(),
                sample_grid,
                best,
                rows,
                jobs: job_summaries(&report, &id),
            });
        }
        Ok(Some(out))
    }
}

/// [`optimize_flat_table_with_progress`] without progress reports.
///
/// # Errors
/// Propagates study errors (invalid spec).
pub fn optimize_flat_table(
    spec: &StationStudySpec,
    search: &FlatTableSearchSpec,
    cancel: Option<&AtomicBool>,
) -> Result<FlatTableSearchResult, CoreError> {
    optimize_flat_table_with_progress(spec, search, cancel, None)
}

/// Search flat tables for `spec` (its targets, sensors, volume, thresholds; its candidate list
/// is ignored). Deterministic: the grid is evaluated in one study run; the polish moves each
/// seed to its best strictly improving neighbour (all neighbours of a step in one run), halving
/// the step when none improves; the finalists are evaluated in one run. Stops after
/// `search.max_evals` grid and polish evaluations, or when `cancel` is raised (finalists are
/// then skipped).
///
/// # Errors
/// Propagates study errors (invalid spec).
pub fn optimize_flat_table_with_progress(
    spec: &StationStudySpec,
    search: &FlatTableSearchSpec,
    cancel: Option<&AtomicBool>,
    progress: Option<&(dyn Fn(&StudyProgress) + Sync)>,
) -> Result<FlatTableSearchResult, CoreError> {
    let policies = search_policies(&search.margins_deg, false);
    let coarse = search.search_sample_grid;
    let eval = Evaluator {
        spec,
        cancel,
        progress,
    };
    let is_cancelled = || cancel.is_some_and(|c| c.load(AtomicOrdering::Relaxed));
    let mut log: Vec<FlatTableEval> = Vec::new();
    let mut cancelled = false;

    let mut grid: Vec<FlatTableParams> = Vec::new();
    for &n in &search.n_sectors {
        for &m in &search.n_rings {
            for &o in &search.outer_radii_m {
                let p = FlatTableParams::grid_point(n, m, search.inner_radius_m, o);
                if o > search.inner_radius_m && !grid.contains(&p) {
                    grid.push(p);
                }
            }
        }
    }
    grid.truncate(search.max_evals);
    match eval.batch(&grid, &policies, "grid", coarse, 0)? {
        Some(evals) => log.extend(evals),
        None => cancelled = true,
    }

    let mut seeds: Vec<usize> = (0..log.len()).collect();
    seeds.sort_by(|&a, &b| severity_cmp(&log[a].best, &log[b].best));
    seeds.truncate(search.top_k);
    for seed in seeds {
        let mut current = log[seed].clone();
        let mut scale = 1.0;
        while scale >= 0.25 && !cancelled {
            let budget = search.max_evals.saturating_sub(log.len());
            let fresh: Vec<FlatTableParams> = current
                .params
                .neighbours(scale, search.outer_radius_bounds_m)
                .into_iter()
                .filter(|p| log.iter().all(|e| e.params != *p))
                .take(budget)
                .collect();
            if budget == 0 {
                break;
            }
            if is_cancelled() {
                cancelled = true;
                break;
            }
            let Some(evals) = eval.batch(&fresh, &policies, "polish", coarse, log.len())? else {
                cancelled = true;
                break;
            };
            log.extend(evals);
            let step = current
                .params
                .neighbours(scale, search.outer_radius_bounds_m)
                .into_iter()
                .filter_map(|p| log.iter().find(|e| e.params == p))
                .min_by(|a, b| severity_cmp(&a.best, &b.best))
                .filter(|e| severity_key_cmp(&e.best, &current.best) == Ordering::Less)
                .cloned();
            match step {
                Some(next) => current = next,
                None => scale *= 0.5,
            }
        }
    }

    let pareto = (0..log.len())
        .filter(|&i| !log.iter().any(|other| dominates(&other.best, &log[i].best)))
        .collect();

    let mut finalists = Vec::new();
    if !cancelled && search.n_finalists > 0 {
        let mut order: Vec<usize> = (0..log.len()).collect();
        order.sort_by(|&a, &b| severity_cmp(&log[a].best, &log[b].best));
        let mut picked: Vec<FlatTableParams> = order
            .iter()
            .take(search.n_finalists)
            .map(|&i| log[i].params.clone())
            .collect();
        // Plus the simplest design as good as the best (if not already a finalist).
        let ranked: Vec<CandidateRanking> = order
            .iter()
            .enumerate()
            .map(|(rank, &i)| CandidateRanking {
                rank: rank + 1,
                ..log[i].best.clone()
            })
            .collect();
        if let Some(simple) =
            simplest_equivalent(&ranked, SIMPLEST_SEVERE_TOL, SIMPLEST_DEGRADED_TOL)
            && let Some(e) = log.iter().find(|e| e.params.id() == simple.candidate_id)
            && !picked.contains(&e.params)
        {
            picked.push(e.params.clone());
        }
        let bound = search_policies(&search.margins_deg, true);
        match eval.batch(
            &picked,
            &bound,
            "finalist",
            search.finalist_sample_grid,
            log.len(),
        )? {
            Some(mut evals) => {
                evals.sort_by(|a, b| severity_cmp(&a.best, &b.best));
                finalists = evals;
            }
            None => cancelled = true,
        }
    }
    Ok(FlatTableSearchResult {
        log,
        pareto,
        finalists,
        cancelled,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sample_grid_rows_follow_the_aspect() {
        assert_eq!(sample_grid_for(17, 0.2, 0.15), [17, 13]);
        assert_eq!(sample_grid_for(3, 1.0, 0.1), [3, 2]);
    }

    #[test]
    fn neighbours_skip_moves_without_effect() {
        let bounds = [0.20, 0.45];
        let single = FlatTableParams::grid_point(1, 1, TABLE_INNER_RADIUS_M, 0.30);
        // One sector, one ring: only the outer radius moves.
        let moves = single.neighbours(1.0, bounds);
        assert_eq!(moves.len(), 2);
        assert!(
            moves
                .iter()
                .all(|p| p.rotate_rz_deg == 0.0 && p.ring_trim == [1.0])
        );
        let table = FlatTableParams::grid_point(8, 2, TABLE_INNER_RADIUS_M, 0.30);
        let moves = table.neighbours(1.0, bounds);
        // Radius ±, rotation ±, split ±, trims − (trim + is clamped to the same design).
        assert_eq!(moves.len(), 8);
        assert!(moves.iter().all(|p| p.is_valid(bounds) && *p != table));
    }

    #[test]
    fn inner_radius_enters_the_id_and_the_design() {
        let p = FlatTableParams::grid_point(8, 2, TABLE_INNER_RADIUS_M, 0.30);
        assert_eq!(p.id(), "table_n8_m2_o300_s[0.500]_t[1.000-1.000]_r0.00");
        let small = FlatTableParams {
            inner_radius_m: 0.105,
            ..p.clone()
        };
        assert!(small.id().contains("_i105_"));
        let StationCandidateFamily::FlatSectorTable {
            inner_radius_m,
            ring_split_radii_m,
            ..
        } = small.design().family
        else {
            panic!("flat table");
        };
        assert!((inner_radius_m - 0.105).abs() < 1e-12);
        assert!((ring_split_radii_m[0] - 0.2025).abs() < 1e-12);
        // Old JSON without the inner radius keeps the study default.
        let json = serde_json::to_value(&p).expect("json");
        let mut obj = json.as_object().expect("object").clone();
        obj.remove("inner_radius_m");
        let back: FlatTableParams = serde_json::from_value(obj.into()).expect("back");
        assert_eq!(back, p);
    }
}
