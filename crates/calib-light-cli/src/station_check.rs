//! Checks of `table-sizing` on a short list of designs (the recommended station, the search's
//! top finalist and the single-channel table at 350 mm and at the smallest searched radius):
//! severity and electrical power under the rated-load cap on the nominal and sensitivity targets,
//! the inner-radius and mask-pose-error sensitivity, the detector check, and
//! `recommended_design.json`.

use std::fmt::Write as _;

use anyhow::Result;
use calib_light_core::{
    CandidateRanking, CandidateSet, FlatTableParams, FlatTableSearchResult, FlatTableSearchSpec,
    MaskPoseErrorRow, MaskPoseOffset, PoseKpi, RECOMMENDED_CANDIDATE_ID, RecommendedStation,
    SeverityThresholds, StationStudyReport, StationStudySpec, StudyCandidate, StudyPolicy,
    StudyPowerModel, StudyProgress, mask_pose_error_study, rank_candidates, recommended_station,
    recommended_table_params, run_station_study, search_policies, sensitivity_targets,
    with_sample_grid,
};
use calib_light_eval::{StudyDetectorReport, StudyDetectorSelection, verify_study_poses};
use serde::{Deserialize, Serialize};

/// One checked design: a stable id, a short label and its table parameters.
#[derive(Debug, Clone, PartialEq)]
pub struct CheckDesign {
    pub id: String,
    pub label: String,
    pub params: FlatTableParams,
}

impl CheckDesign {
    fn of(params: FlatTableParams, what: &str) -> Self {
        Self {
            id: params.id(),
            label: format!(
                "{}×{} r{:.0}{what}",
                params.n_sectors,
                params.n_rings,
                params.outer_radius_m * 1e3
            ),
            params,
        }
    }

    /// Study candidate with `policies` (the design carries the check id).
    fn candidate(&self, policies: Vec<StudyPolicy>) -> StudyCandidate {
        let mut c = self.params.candidate(policies);
        c.id = self.id.clone();
        c.design.id = self.id.clone();
        c.design.name = self.id.clone();
        c
    }

    /// The same design with inner radius `inner_m`.
    fn with_inner(&self, inner_m: f64) -> Self {
        Self {
            id: format!("{}_i{:.0}", self.id, inner_m * 1e3),
            label: format!("{} i{:.0}", self.label, inner_m * 1e3),
            params: FlatTableParams {
                inner_radius_m: inner_m,
                ..self.params.clone()
            },
        }
    }
}

/// The checked designs: the recommended station, the search's top finalist (if different), and
/// the single-channel table at 350 mm and at the smallest searched outer radius.
pub fn check_designs(search: &FlatTableSearchResult) -> Vec<CheckDesign> {
    let rec = recommended_table_params();
    let mut out = vec![CheckDesign {
        id: RECOMMENDED_CANDIDATE_ID.into(),
        label: "8×3 r350 (recommended)".into(),
        params: rec.clone(),
    }];
    let mut push = |d: CheckDesign| {
        if out.iter().all(|q| q.id != d.id && q.params != d.params) {
            out.push(d);
        }
    };
    if let Some(top) = search.finalists.first() {
        push(CheckDesign::of(top.params.clone(), " (search top)"));
    }
    push(CheckDesign::of(
        FlatTableParams::grid_point(1, 1, rec.inner_radius_m, 0.35),
        "",
    ));
    let smallest = search
        .log
        .iter()
        .map(|e| e.params.outer_radius_m)
        .fold(f64::INFINITY, f64::min);
    if smallest.is_finite() {
        push(CheckDesign::of(
            FlatTableParams::grid_point(1, 1, rec.inner_radius_m, smallest),
            "",
        ));
    }
    out
}

fn margins() -> Vec<f64> {
    FlatTableSearchSpec::default().margins_deg
}

fn progress(stage: &'static str) -> impl Fn(&StudyProgress) + Sync {
    move |p: &StudyProgress| {
        if p.completed_jobs.is_multiple_of(50) || p.completed_jobs == p.total_jobs {
            eprintln!(
                "[{stage} {}/{}] {}",
                p.completed_jobs, p.total_jobs, p.label
            );
        }
    }
}

fn pct(x: f64) -> String {
    format!("{:.1}", 100.0 * x)
}

/// Worst severe and degraded share of `id` under `policy` over the jobs whose target and sensor
/// satisfy `keep`.
fn worst(
    report: &StationStudyReport,
    id: &str,
    policy: &str,
    keep: &dyn Fn(&str, &str) -> bool,
) -> (f64, f64) {
    report
        .jobs
        .iter()
        .filter(|j| j.candidate_id == id && keep(&j.target_id, &j.rig_id))
        .flat_map(|j| j.policies.iter().filter(|p| p.label == policy))
        .fold((0.0_f64, 0.0_f64), |(s, d), p| {
            (
                s.max(p.aggregate.severity.severe_share),
                d.max(p.aggregate.severity.degraded_share),
            )
        })
}

fn cell((s, d): (f64, f64)) -> String {
    format!("{} / {}", pct(s), pct(d))
}

/// Electrical power and drive level of one design and policy at one wavelength (nominal
/// targets, every sensor, every reachable pose), at the operating level of the capped power
/// model.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PolicyPower {
    pub candidate_id: String,
    pub policy: String,
    pub wavelength_nm: f64,
    pub n_poses: usize,
    /// Hottest-cell power (W): median and largest over the poses.
    pub median_cell_w: f64,
    pub peak_cell_w: f64,
    /// Total power (W) of the ON cells: median and largest over the poses.
    pub median_total_w: f64,
    pub peak_total_w: f64,
    /// Share of exposure-limited poses and the worst achieved / target well fill.
    pub exposure_limited_share: f64,
    pub min_fill_ratio: f64,
    /// Median operating drive level per height level (ascending z) and the max / min of these
    /// medians (drive range the controller covers over the volume).
    pub z_levels_m: Vec<f64>,
    pub median_level_per_z: Vec<f64>,
    pub level_range_over_z: f64,
}

fn median(v: &mut [f64]) -> f64 {
    v.sort_by(f64::total_cmp);
    v.get(v.len() / 2).copied().unwrap_or(0.0)
}

/// [`PolicyPower`] of `id` under `policy` at `wavelength_nm` over the jobs whose target satisfies
/// `keep`; `None` without poses.
fn policy_power(
    report: &StationStudyReport,
    id: &str,
    policy: &str,
    wavelength_nm: f64,
    keep: &dyn Fn(&str) -> bool,
) -> Option<PolicyPower> {
    let z_of = |target_id: &str, pose_id: &str| {
        report
            .poses
            .iter()
            .find(|tp| tp.target_id == target_id)
            .and_then(|tp| tp.poses.poses.iter().find(|p| p.id == pose_id))
            .map(|p| p.stratum.z_level_m)
    };
    let mut kpis: Vec<(f64, &PoseKpi)> = Vec::new();
    for job in report.jobs.iter().filter(|j| {
        j.candidate_id == id
            && keep(&j.target_id)
            && report
                .spec
                .targets
                .iter()
                .any(|t| t.id == j.target_id && (t.wavelength_nm - wavelength_nm).abs() < 0.5)
    }) {
        for p in job.policies.iter().filter(|p| p.label == policy) {
            kpis.extend(
                p.poses
                    .iter()
                    .filter_map(|k| z_of(&job.target_id, &k.pose_id).map(|z| (z, k))),
            );
        }
    }
    if kpis.is_empty() {
        return None;
    }
    let mut zs: Vec<f64> = kpis.iter().map(|(z, _)| *z).collect();
    zs.sort_by(f64::total_cmp);
    zs.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    let median_level_per_z: Vec<f64> = zs
        .iter()
        .map(|z| {
            let mut v: Vec<f64> = kpis
                .iter()
                .filter(|(zz, k)| (zz - z).abs() < 1e-9 && k.operating_level > 0.0)
                .map(|(_, k)| k.operating_level)
                .collect();
            median(&mut v)
        })
        .collect();
    let lo = median_level_per_z
        .iter()
        .copied()
        .filter(|&l| l > 0.0)
        .fold(f64::INFINITY, f64::min);
    let hi = median_level_per_z.iter().copied().fold(0.0, f64::max);
    let mut cells: Vec<f64> = kpis
        .iter()
        .map(|(_, k)| k.operating_max_channel_electrical_w)
        .collect();
    let mut totals: Vec<f64> = kpis
        .iter()
        .map(|(_, k)| k.operating_total_electrical_w)
        .collect();
    let n = kpis.len();
    Some(PolicyPower {
        candidate_id: id.into(),
        policy: policy.into(),
        wavelength_nm,
        n_poses: n,
        median_cell_w: median(&mut cells),
        peak_cell_w: cells.last().copied().unwrap_or(0.0),
        median_total_w: median(&mut totals),
        peak_total_w: totals.last().copied().unwrap_or(0.0),
        exposure_limited_share: kpis.iter().filter(|(_, k)| k.exposure_limited).count() as f64
            / n as f64,
        min_fill_ratio: kpis
            .iter()
            .map(|(_, k)| k.min_fill_ratio)
            .fold(1.0, f64::min),
        z_levels_m: zs,
        median_level_per_z,
        level_range_over_z: if lo.is_finite() { hi / lo } else { 0.0 },
    })
}

/// The recommended station and its evaluation (`recommended_design.json`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RecommendedDesign {
    pub station: RecommendedStation,
    /// Power model the evaluation used (rated-load cap included).
    pub power_model: StudyPowerModel,
    pub sensor_ids: Vec<String>,
    pub severity_model: SeverityThresholds,
    /// Target sample-grid columns of the evaluation.
    pub sample_grid: usize,
    /// Baseline, optional and bound policy rows on the nominal targets (worst target and
    /// sensor).
    pub evaluation: Vec<CandidateRanking>,
    /// Severe / degraded share per sensitivity target and policy (worst sensor).
    pub sensitivity: Vec<SensitivityShare>,
    /// Electrical power per policy and wavelength (nominal targets, every sensor).
    pub power: Vec<PolicyPower>,
    /// The search's own pick (simplest finalist as good as the top one), for the record.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub search_pick: Option<CandidateRanking>,
}

/// Severe and degraded share of one policy on one target variant (worst sensor).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SensitivityShare {
    pub policy: String,
    pub target_id: String,
    pub severe_share: f64,
    pub degraded_share: f64,
}

/// Station check: the [`check_designs`] with `all_on`, `balanced` and the `balanced_oracle`
/// bound on the nominal and sensitivity targets (capped power model of `spec`). Returns the
/// report section and the recommended design record.
pub fn station_check(
    spec: &StationStudySpec,
    search: &FlatTableSearchResult,
    search_pick: Option<CandidateRanking>,
    grid: usize,
) -> Result<(String, RecommendedDesign)> {
    let designs = check_designs(search);
    let policies = search_policies(&margins(), true);
    let mut check = with_sample_grid(
        &StationStudySpec {
            targets: spec
                .targets
                .iter()
                .cloned()
                .chain(sensitivity_targets())
                .collect(),
            ..spec.clone()
        },
        grid,
    );
    check.candidates = designs
        .iter()
        .map(|d| d.candidate(policies.clone()))
        .collect();
    let report = run_station_study(&check, None, Some(&progress("station check")))?;
    let nominal_ids: Vec<&str> = spec.targets.iter().map(|t| t.id.as_str()).collect();
    let is_nominal = |t: &str| nominal_ids.contains(&t);
    let extra = sensitivity_targets();
    let sensors = spec.sensor_ids();
    let generic = spec.generic_sensor.as_ref().map(|g| g.id.clone());
    let is_real = |r: &str| generic.as_deref() != Some(r);
    let has_real = sensors.iter().any(|s| is_real(s));

    let mut md = format!(
        "\n## Station check (rated-load cap; {grid} sample columns)\n\nPower model: rated cell \
         load {}, total cap {}, longest exposure {} ms. A pose whose required drive (every camera \
         at the well fill within the longest exposure) exceeds the cap runs at the cap; the \
         cameras that need more light stay below the well fill. Severe / degraded % of `(pose, \
         camera)` pairs, worst over the targets named and the sensors.\n\n| design | policy | \
         nominal |",
        spec.power
            .rated_cell_load_w_m2
            .as_ref()
            .map_or("none".to_string(), |l| format!(
                "{:.2} W/cm²",
                l.value * 1e-4
            )),
        spec.power
            .rated_total_electrical_w
            .as_ref()
            .map_or("none".to_string(), |t| format!("{:.0} W", t.value)),
        spec.power.exposure_bounds_ms[1],
    );
    if has_real {
        md.push_str(" nominal, real rigs |");
    }
    for t in &extra {
        let _ = write!(md, " {} |", t.id);
    }
    md.push_str("\n|---|---|---|");
    if has_real {
        md.push_str("---|");
    }
    for _ in &extra {
        md.push_str("---|");
    }
    md.push('\n');
    for d in &designs {
        for p in &policies {
            let label = p.label();
            let _ = write!(
                md,
                "| {} | {label} | {} |",
                d.label,
                cell(worst(&report, &d.id, &label, &|t, _| is_nominal(t)))
            );
            if has_real {
                let _ = write!(
                    md,
                    " {} |",
                    cell(worst(&report, &d.id, &label, &|t, r| is_nominal(t) && is_real(r)))
                );
            }
            for t in &extra {
                let _ = write!(
                    md,
                    " {} |",
                    cell(worst(&report, &d.id, &label, &|x, _| x == t.id))
                );
            }
            md.push('\n');
        }
    }

    // Power.
    let mut powers = Vec::new();
    for d in &designs {
        for p in &policies {
            for wl in [405.0, 525.0] {
                if let Some(pp) = policy_power(&report, &d.id, &p.label(), wl, &is_nominal) {
                    powers.push((d.label.clone(), pp));
                }
            }
        }
    }
    let zs = powers
        .first()
        .map(|(_, p)| p.z_levels_m.clone())
        .unwrap_or_default();
    md.push_str(
        "\nElectrical power at the operating level (nominal targets, every sensor and reachable \
         pose): hottest cell and total, median and peak over the poses; exposure-limited share; \
         worst achieved / target well fill; median drive level per height and its range over \
         z.\n\n| design | policy | λ nm | cell median W | cell peak W | total median W | total \
         peak W | limited % | worst fill |",
    );
    for z in &zs {
        let _ = write!(md, " level z{:.0} |", z * 1e3);
    }
    md.push_str(" range over z |\n|---|---|---|---|---|---|---|---|---|");
    for _ in &zs {
        md.push_str("---|");
    }
    md.push_str("---|\n");
    for (label, p) in &powers {
        let _ = write!(
            md,
            "| {label} | {} | {:.0} | {:.1} | {:.1} | {:.1} | {:.1} | {} | {:.2} |",
            p.policy,
            p.wavelength_nm,
            p.median_cell_w,
            p.peak_cell_w,
            p.median_total_w,
            p.peak_total_w,
            pct(p.exposure_limited_share),
            p.min_fill_ratio
        );
        for l in &p.median_level_per_z {
            let _ = write!(md, " {l:.2} |");
        }
        let _ = writeln!(md, " {:.2} |", p.level_range_over_z);
    }

    // The recommended station's record.
    let station = recommended_station();
    let nominal_jobs: Vec<_> = report
        .jobs
        .iter()
        .filter(|j| is_nominal(&j.target_id))
        .cloned()
        .collect();
    let evaluation = rank_candidates(&check, &nominal_jobs)
        .into_iter()
        .filter(|r| r.candidate_id == RECOMMENDED_CANDIDATE_ID)
        .collect();
    let sensitivity = policies
        .iter()
        .flat_map(|p| {
            let label = p.label();
            let report = &report;
            extra.iter().map(move |t| {
                let (s, d) = worst(report, RECOMMENDED_CANDIDATE_ID, &label, &|x, _| x == t.id);
                SensitivityShare {
                    policy: label.clone(),
                    target_id: t.id.clone(),
                    severe_share: s,
                    degraded_share: d,
                }
            })
        })
        .collect();
    let rec = RecommendedDesign {
        station,
        power_model: spec.power.clone(),
        sensor_ids: sensors,
        severity_model: spec.thresholds.severity.clone(),
        sample_grid: grid,
        evaluation,
        sensitivity,
        power: powers
            .into_iter()
            .map(|(_, p)| p)
            .filter(|p| p.candidate_id == RECOMMENDED_CANDIDATE_ID)
            .collect(),
        search_pick,
    };
    Ok((md, rec))
}

/// Sensitivity beyond the target variants: inner radius 105 mm and the mask pose error
/// (±2 mm / ±1°, mask input only) of the [`check_designs`], nominal targets.
pub fn sensitivity(
    spec: &StationStudySpec,
    search: &FlatTableSearchResult,
    grid: usize,
) -> Result<(String, Vec<MaskPoseErrorRow>)> {
    let designs = check_designs(search);
    let policies = search_policies(&margins(), false);
    let mut inner_spec = with_sample_grid(spec, grid);
    let inner: Vec<CheckDesign> = designs.iter().map(|d| d.with_inner(0.105)).collect();
    inner_spec.candidates = inner
        .iter()
        .map(|d| d.candidate(policies.clone()))
        .collect();
    let inner_report = run_station_study(&inner_spec, None, Some(&progress("inner radius")))?;
    let mut pe_spec = with_sample_grid(spec, grid);
    pe_spec.candidates = designs
        .iter()
        .map(|d| d.candidate(policies.clone()))
        .collect();
    let offsets = MaskPoseOffset::standard_set(0.002, 1.0);
    let pe_rows = mask_pose_error_study(&pe_spec, &offsets, None)?.unwrap_or_default();

    let mut md = String::from(
        "\n## Sensitivity: inner radius and mask pose error (severe / degraded %, nominal \
         targets, worst target and sensor)\n\n| design | policy | inner r 105 mm | mask pose \
         error (worst of ±2 mm / ±1°) |\n|---|---|---|---|\n",
    );
    for (d, d105) in designs.iter().zip(&inner) {
        for policy in ["all_on", "balanced"] {
            let pe = pe_rows
                .iter()
                .filter(|r| r.candidate_id == d.id && r.policy == policy)
                .fold(None, |acc: Option<(f64, f64)>, r| {
                    let (s, dd) = acc.unwrap_or((0.0, 0.0));
                    Some((
                        s.max(r.severity.severe_share),
                        dd.max(r.severity.degraded_share),
                    ))
                });
            let _ = writeln!(
                md,
                "| {} | {policy} | {} | {} |",
                d.label,
                cell(worst(&inner_report, &d105.id, policy, &|_, _| true)),
                pe.map_or("— (no mask)".to_string(), cell)
            );
        }
    }
    Ok((md, pe_rows))
}

/// Detector check: the [`check_designs`] (all-ON and `balanced`) and `P` (all-ON) rendered and
/// detected on the stratified views (same paired-seed protocol as the study's verification).
pub fn detector_check(
    spec: &StationStudySpec,
    search: &FlatTableSearchResult,
    grid: usize,
) -> Result<StudyDetectorReport> {
    let mut check = with_sample_grid(spec, grid);
    let extended = check.build_candidates(CandidateSet::Extended)?;
    let mut candidates: Vec<_> = check_designs(search)
        .iter()
        .map(|d| d.candidate(search_policies(&margins(), false)))
        .collect();
    if let Some(c) = extended.iter().find(|c| c.group == "P") {
        candidates.push(c.clone());
    }
    check.candidates = candidates;
    let selection = StudyDetectorSelection {
        candidates: check.candidates.iter().map(|c| c.id.clone()).collect(),
        policies: vec!["all_on".into(), "balanced".into()],
        ..StudyDetectorSelection::default()
    };
    Ok(verify_study_poses(&check, &selection)?)
}

/// Detector outcome per candidate, policy and height (informative views only).
pub fn detector_check_md(report: &StudyDetectorReport) -> String {
    let mut md = String::from(
        "\n## Detector check (rendered images, real detectors; informative views: reference matches ≥ 20)\n\n| candidate | policy | z mm | views | ok % | degraded % | severe % | median excess RMS px | mean completeness ratio |\n|---|---|---|---|---|---|---|---|---|\n",
    );
    let min_ref = report.selection.fit.min_reference_matches;
    let mut keys: Vec<(String, String, i64)> = report
        .observations
        .iter()
        .map(|o| {
            (
                o.candidate_id.clone(),
                o.policy.clone(),
                (o.z_level_m * 1e3).round() as i64,
            )
        })
        .collect();
    keys.sort();
    keys.dedup();
    let mut add_row = |label: (&str, &str, String),
                       obs: Vec<&calib_light_eval::DetectorObservation>| {
        if obs.is_empty() {
            return;
        }
        let n = obs.len() as f64;
        let count =
            |s: calib_light_core::Severity| obs.iter().filter(|o| o.outcome == s).count() as f64;
        let mut excess: Vec<f64> = obs.iter().map(|o| o.excess_rms_px).collect();
        excess.sort_by(f64::total_cmp);
        let ratio = obs
            .iter()
            .map(|o| o.completeness / o.reference_completeness.max(1e-9))
            .sum::<f64>()
            / n;
        let _ = writeln!(
            md,
            "| {} | {} | {} | {} | {:.1} | {:.1} | {:.1} | {:.3} | {:.3} |",
            label.0,
            label.1,
            label.2,
            obs.len(),
            100.0 * count(calib_light_core::Severity::Ok) / n,
            100.0 * count(calib_light_core::Severity::Degraded) / n,
            100.0 * count(calib_light_core::Severity::Severe) / n,
            excess[excess.len() / 2],
            ratio
        );
    };
    let informative = |o: &&calib_light_eval::DetectorObservation| o.informative(min_ref);
    for (c, p, z) in &keys {
        let obs: Vec<_> = report
            .observations
            .iter()
            .filter(informative)
            .filter(|o| {
                &o.candidate_id == c && &o.policy == p && (o.z_level_m * 1e3).round() as i64 == *z
            })
            .collect();
        add_row((c, p, z.to_string()), obs);
    }
    let mut pairs: Vec<(String, String)> = keys
        .iter()
        .map(|(c, p, _)| (c.clone(), p.clone()))
        .collect();
    pairs.dedup();
    for (c, p) in &pairs {
        let obs: Vec<_> = report
            .observations
            .iter()
            .filter(informative)
            .filter(|o| &o.candidate_id == c && &o.policy == p)
            .collect();
        add_row((c, p, "all".into()), obs);
    }
    md
}
