//! `table-sizing` command: budgeted sizing search of the flat sector table under the severity
//! objective ([`calib_light_core::optimize_flat_table`]), then the station check of the
//! recommended station against the search's top finalist and the single-channel tables
//! (`recommended_design.json`), optional sensitivity and detector checks
//! ([`crate::station_check`]).

use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;

use anyhow::{Context, Result};
use calib_light_core::{
    CandidateRanking, FlatTableEval, FlatTableParams, FlatTableSearchResult, FlatTableSearchSpec,
    RigPriority, SIMPLEST_DEGRADED_TOL, SIMPLEST_SEVERE_TOL, StationStudySpec, StudyProgress,
    StudyRig, optimize_flat_table_with_progress, severity_cmp, simplest_equivalent,
};
use clap::Args;
use serde::Serialize;

use crate::load_rig_input;
use crate::station_check::{detector_check, detector_check_md, sensitivity, station_check};
use crate::volume_study_tables::{detector_csv, severity_model_line};

/// Arguments of `calib-light table-sizing`.
#[derive(Debug, Clone, Args)]
pub struct TableSizingArgs {
    /// `StationStudySpec` JSON (default: the nominal study on the generic sensor); its
    /// candidates are ignored.
    #[arg(long)]
    pub spec: Option<PathBuf>,
    /// Real rigs to add (preset ids, SceneConfig JSONs or vision-calibration exports).
    #[arg(long, value_delimiter = ',')]
    pub rigs: Vec<String>,
    /// Outer radii (mm) of the grid.
    #[arg(long, value_delimiter = ',', default_values_t = [200.0, 250.0, 300.0, 350.0, 400.0])]
    pub radii_mm: Vec<f64>,
    /// Sector counts of the grid.
    #[arg(long, value_delimiter = ',', default_values_t = [1, 6, 8, 12, 16])]
    pub sectors: Vec<usize>,
    /// Ring counts of the grid.
    #[arg(long, value_delimiter = ',', default_values_t = [1, 2, 3])]
    pub rings: Vec<usize>,
    /// Table inner radius (mm).
    #[arg(long, default_value_t = 125.0)]
    pub inner_mm: f64,
    /// Grid points polished.
    #[arg(long, default_value_t = 3)]
    pub top_k: usize,
    /// Budget of grid and polish evaluations.
    #[arg(long, default_value_t = 160)]
    pub max_evals: usize,
    /// Sample-grid columns of the grid and polish stages.
    #[arg(long, default_value_t = 9)]
    pub search_grid: usize,
    /// Sample-grid columns of the finalists, the sensitivity and the detector check.
    #[arg(long, default_value_t = 17)]
    pub finalist_grid: usize,
    /// Finalists (plus the simplest design as good as the best).
    #[arg(long, default_value_t = 3)]
    pub finalists: usize,
    /// Reuse `search.json` of an earlier run with the same spec and rigs instead of searching.
    #[arg(long)]
    pub search: Option<PathBuf>,
    /// Sensitivity of the checked designs (recommended station, search top, single-channel
    /// table at 350 mm and at the smallest radius) to the table inner radius (105 mm) and the
    /// mask pose error (±2 mm / ±1°); the E-Ink σ_AG and ρ_w(405) variants are always part of
    /// the station check.
    #[arg(long)]
    pub sensitivity: bool,
    /// Render and detect the checked designs and `P` on the stratified views.
    #[arg(long)]
    pub verify_detectors: bool,
    #[arg(long)]
    pub out_dir: PathBuf,
}

/// Run the command.
pub fn run(args: TableSizingArgs) -> Result<()> {
    fs::create_dir_all(&args.out_dir)
        .with_context(|| format!("cannot create {}", args.out_dir.display()))?;
    let spec = build_spec(&args)?;
    let started = Instant::now();
    let progress = |p: &StudyProgress| {
        if p.completed_jobs.is_multiple_of(50) || p.completed_jobs == p.total_jobs {
            eprintln!("[{}/{}] {}", p.completed_jobs, p.total_jobs, p.label);
        }
    };
    let search = match &args.search {
        Some(path) => serde_json::from_str(&fs::read_to_string(path)?)
            .with_context(|| format!("invalid search result {}", path.display()))?,
        None => {
            let search_spec = FlatTableSearchSpec {
                n_sectors: args.sectors.clone(),
                n_rings: args.rings.clone(),
                outer_radii_m: args.radii_mm.iter().map(|r| r / 1000.0).collect(),
                inner_radius_m: args.inner_mm / 1000.0,
                top_k: args.top_k,
                max_evals: args.max_evals,
                search_sample_grid: args.search_grid,
                finalist_sample_grid: args.finalist_grid,
                n_finalists: args.finalists,
                ..FlatTableSearchSpec::default()
            };
            let result =
                optimize_flat_table_with_progress(&spec, &search_spec, None, Some(&progress))?;
            write_json(&args.out_dir.join("search.json"), &result)?;
            eprintln!(
                "search: {} evaluations + {} finalists in {:.1} s",
                result.log.len(),
                result.finalists.len(),
                started.elapsed().as_secs_f64()
            );
            result
        }
    };
    let pick = recommend(&search);
    let mut md = sizing_md(&spec, &search, pick.as_ref());
    let t0 = Instant::now();
    let (check_md, rec) =
        station_check(&spec, &search, pick.map(|(rec, _)| rec), args.finalist_grid)?;
    write_json(&args.out_dir.join("recommended_design.json"), &rec)?;
    md.push_str(&check_md);
    eprintln!("station check: {:.1} s", t0.elapsed().as_secs_f64());
    if args.sensitivity {
        let t0 = Instant::now();
        let (table, rows) = sensitivity(&spec, &search, args.finalist_grid)?;
        write_json(&args.out_dir.join("sensitivity_pose_error.json"), &rows)?;
        md.push_str(&table);
        eprintln!("sensitivity: {:.1} s", t0.elapsed().as_secs_f64());
    }
    if args.verify_detectors {
        let t0 = Instant::now();
        let report = detector_check(&spec, &search, args.finalist_grid)?;
        write_json(&args.out_dir.join("detector_report.json"), &report)?;
        fs::write(
            args.out_dir.join("detector_observations.csv"),
            detector_csv(&report),
        )?;
        md.push_str(&detector_check_md(&report));
        eprintln!(
            "detector check: {} views in {:.1} s",
            report.observations.len(),
            t0.elapsed().as_secs_f64()
        );
    }
    fs::write(args.out_dir.join("sizing.md"), &md)?;
    eprintln!(
        "table sizing: total {:.1} s -> {}",
        started.elapsed().as_secs_f64(),
        args.out_dir.display()
    );
    Ok(())
}

fn build_spec(args: &TableSizingArgs) -> Result<StationStudySpec> {
    let mut spec = match &args.spec {
        Some(path) => serde_json::from_str(&fs::read_to_string(path)?)
            .with_context(|| format!("invalid StationStudySpec {}", path.display()))?,
        None => StationStudySpec::default(),
    };
    for rig in &args.rigs {
        let input = load_rig_input(rig, RigPriority::PrimaryHard)?;
        spec.rigs.push(StudyRig::from_rig_station_input(&input));
    }
    spec.candidates.clear();
    Ok(spec)
}

fn write_json<T: Serialize>(path: &Path, value: &T) -> Result<()> {
    fs::write(path, serde_json::to_string_pretty(value)?)
        .with_context(|| format!("cannot write {}", path.display()))
}

/// The implementable finalist rows (all-ON and `balanced`) in severity order: the recommended
/// one (simplest as good as the top) and the top one.
fn recommend(search: &FlatTableSearchResult) -> Option<(CandidateRanking, CandidateRanking)> {
    let mut rows: Vec<CandidateRanking> = search
        .finalists
        .iter()
        .flat_map(|e| e.rows.iter())
        .filter(|r| r.policy == "all_on" || r.policy == "balanced")
        .cloned()
        .collect();
    rows.sort_by(severity_cmp);
    for (i, r) in rows.iter_mut().enumerate() {
        r.rank = i + 1;
    }
    let top = rows.first()?.clone();
    let rec = simplest_equivalent(&rows, SIMPLEST_SEVERE_TOL, SIMPLEST_DEGRADED_TOL)?.clone();
    Some((rec, top))
}

/// Worst severe and degraded share over the jobs of `eval` under `policy` that satisfy `keep`.
fn shares(eval: &FlatTableEval, policy: &str, keep: impl Fn(&str) -> bool) -> (f64, f64) {
    eval.jobs
        .iter()
        .filter(|j| j.policy == policy && keep(&j.rig_id))
        .fold((0.0_f64, 0.0_f64), |(s, d), j| {
            (
                s.max(j.severity.severe_share),
                d.max(j.severity.degraded_share),
            )
        })
}

/// Worst severe share at height `z_m` (pair-weighted over tilts) over the jobs of `eval` under
/// `policy` on sensor `rig`.
fn severe_at_z(eval: &FlatTableEval, policy: &str, rig: &str, z_m: f64) -> f64 {
    eval.jobs
        .iter()
        .filter(|j| j.policy == policy && j.rig_id == rig)
        .map(|j| {
            let (n, s) = j
                .severity
                .by_stratum
                .iter()
                .filter(|s| (s.z_level_m - z_m).abs() < 1e-6)
                .fold((0.0, 0.0), |(n, s), st| {
                    (
                        n + st.n_pairs as f64,
                        s + st.severe_share * st.n_pairs as f64,
                    )
                });
            if n > 0.0 { s / n } else { 0.0 }
        })
        .fold(0.0, f64::max)
}

fn pct(x: f64) -> String {
    format!("{:.1}", 100.0 * x)
}

fn grid_label(e: &FlatTableEval) -> String {
    format!("{}×{}", e.params.n_sectors, e.params.n_rings)
}

/// The sizing tables (a)–(d) and the recommendation.
fn sizing_md(
    spec: &StationStudySpec,
    search: &FlatTableSearchResult,
    pick: Option<&(CandidateRanking, CandidateRanking)>,
) -> String {
    let sensors = spec.sensor_ids();
    let generic = sensors.first().cloned().unwrap_or_default();
    let is_real = |id: &str| id != generic;
    let grid: Vec<&FlatTableEval> = search.log.iter().filter(|e| e.stage == "grid").collect();
    let mut radii: Vec<f64> = grid.iter().map(|e| e.params.outer_radius_m).collect();
    radii.sort_by(f64::total_cmp);
    radii.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    let mut combos: Vec<(usize, usize)> = grid
        .iter()
        .map(|e| (e.params.n_sectors, e.params.n_rings))
        .collect();
    combos.sort_by_key(|&(n, m)| (n * m, n, m));
    combos.dedup();
    let at = |n: usize, m: usize, r: f64| {
        grid.iter().find(|e| {
            e.params.n_sectors == n
                && e.params.n_rings == m
                && (e.params.outer_radius_m - r).abs() < 1e-9
        })
    };
    let search_grid = grid.first().map_or(0, |e| e.sample_grid);

    let mut md = String::from("# Flat-table sizing\n\n");
    let _ = writeln!(
        md,
        "Sensors: {}. Targets: {}. Severity model: {}. Grid and polish on {} sample columns, \
         finalists on {}. Policies: `all_on` and `balanced` (geometric mask ladder chosen per \
         pose by the severity objective: single shot, implementable); `balanced_oracle` \
         (greedy refinement on the response model) is a bound for the finalists only. Shares \
         are of `(pose, camera)` pairs, worst over targets (and over the sensors named).\n",
        sensors.join(", "),
        spec.targets
            .iter()
            .map(|t| t.id.as_str())
            .collect::<Vec<_>>()
            .join(", "),
        severity_model_line(&spec.thresholds.severity),
        search_grid,
        search.finalists.first().map_or(0, |e| e.sample_grid),
    );

    // (a) Smallest radius without severe cases, per sensor.
    md.push_str(
        "## (a) Severe share by outer radius (best N×M at each radius; `all_on` / `balanced`)\n\n| r_out mm |",
    );
    for s in &sensors {
        let _ = write!(md, " {s} |");
    }
    md.push_str(" real rigs |\n|---|");
    for _ in 0..=sensors.len() {
        md.push_str("---|");
    }
    md.push('\n');
    let best_at = |r: f64, policy: &str, keep: &dyn Fn(&str) -> bool| {
        grid.iter()
            .filter(|e| (e.params.outer_radius_m - r).abs() < 1e-9)
            .map(|e| shares(e, policy, keep).0)
            .fold(f64::INFINITY, f64::min)
    };
    for &r in &radii {
        let _ = write!(md, "| {:.0} |", r * 1e3);
        for s in &sensors {
            let keep = |id: &str| id == s;
            let _ = write!(
                md,
                " {} / {} |",
                pct(best_at(r, "all_on", &keep)),
                pct(best_at(r, "balanced", &keep))
            );
        }
        let _ = writeln!(
            md,
            " {} / {} |",
            pct(best_at(r, "all_on", &is_real)),
            pct(best_at(r, "balanced", &is_real))
        );
    }
    let smallest = |policy: &str, keep: &dyn Fn(&str) -> bool| {
        radii
            .iter()
            .find(|&&r| best_at(r, policy, keep) == 0.0)
            .map_or("none".to_string(), |r| format!("{:.0} mm", r * 1e3))
    };
    let only_generic = |id: &str| id == generic;
    let _ = writeln!(
        md,
        "\nSmallest outer radius with no severe pair: real rigs {} (`all_on`), {} (`balanced`); \
         generic sensor {} (`all_on`), {} (`balanced`).\n",
        smallest("all_on", &is_real),
        smallest("balanced", &is_real),
        smallest("all_on", &only_generic),
        smallest("balanced", &only_generic),
    );

    // (b) What N×M buys.
    let _ = writeln!(
        md,
        "## (b) What N×M buys at each radius\n\nGeneric sensor: severe % at z = 50 mm, \
         `all_on` / `balanced`; then severe / degraded % over the whole volume under `balanced`.\n"
    );
    md.push_str("| N×M | ch |");
    for &r in &radii {
        let _ = write!(
            md,
            " {:.0}: z50 sev. | {:.0}: sev. / deg. |",
            r * 1e3,
            r * 1e3
        );
    }
    md.push_str("\n|---|---|");
    for _ in &radii {
        md.push_str("---|---|");
    }
    md.push('\n');
    for &(n, m) in &combos {
        let _ = write!(md, "| {n}×{m} | {} |", n * m);
        for &r in &radii {
            match at(n, m, r) {
                Some(e) => {
                    let (s, d) = shares(e, "balanced", only_generic);
                    let _ = write!(
                        md,
                        " {} / {} | {} / {} |",
                        pct(severe_at_z(e, "all_on", &generic, 0.05)),
                        pct(severe_at_z(e, "balanced", &generic, 0.05)),
                        pct(s),
                        pct(d)
                    );
                }
                None => md.push_str(" — | — |"),
            }
        }
        md.push('\n');
    }
    md.push_str("\nSmallest N×M (fewest channels) removing the generic-sensor z = 50 mm severe pairs under `balanced`: ");
    let parts: Vec<String> = radii
        .iter()
        .map(|&r| {
            let found = combos.iter().find(|&&(n, m)| {
                at(n, m, r).is_some_and(|e| severe_at_z(e, "balanced", &generic, 0.05) == 0.0)
            });
            format!(
                "{:.0} mm: {}",
                r * 1e3,
                found.map_or("none".to_string(), |(n, m)| format!("{n}×{m}"))
            )
        })
        .collect();
    let _ = writeln!(md, "{}.\n", parts.join("; "));
    md.push_str(
        "Real rigs (worst of the real sensors), severe / degraded % under `all_on`:\n\n| N×M |",
    );
    for &r in &radii {
        let _ = write!(md, " {:.0} |", r * 1e3);
    }
    md.push_str("\n|---|");
    for _ in &radii {
        md.push_str("---|");
    }
    md.push('\n');
    for &(n, m) in &combos {
        let _ = write!(md, "| {n}×{m} |");
        for &r in &radii {
            match at(n, m, r) {
                Some(e) => {
                    let (s, d) = shares(e, "all_on", is_real);
                    let _ = write!(md, " {} / {} |", pct(s), pct(d));
                }
                None => md.push_str(" — |"),
            }
        }
        md.push('\n');
    }

    // Finalists.
    md.push_str(
        "\n## Finalists (finalist grid; worst target and sensor)\n\n| design | stage of origin | policy | severe % | worst sev. margin | degraded % | quality | r_out mm | ch | P_med W | coarse-grid severe / degraded % |\n|---|---|---|---|---|---|---|---|---|---|---|\n",
    );
    for f in &search.finalists {
        let origin = search.log.iter().find(|e| e.params == f.params);
        for r in &f.rows {
            let coarse = origin
                .and_then(|o| o.rows.iter().find(|x| x.policy == r.policy))
                .map_or("—".to_string(), |x| {
                    format!("{} / {}", pct(x.severe_share), pct(x.degraded_share))
                });
            let _ = writeln!(
                md,
                "| `{}` | {} | {} | {} | {} | {} | {:.2} | {:.0} | {} | {:.1} | {} |",
                f.params.id(),
                origin.map_or("—", |o| o.stage.as_str()),
                r.policy,
                pct(r.severe_share),
                if r.worst_severe_margin >= 1.0 {
                    "—".to_string()
                } else {
                    format!("{:.2}", r.worst_severe_margin)
                },
                pct(r.degraded_share),
                r.quality,
                r.outer_radius_m * 1e3,
                r.n_channels,
                r.max_median_electrical_w,
                coarse
            );
        }
    }

    // (c) Level range and power.
    md.push_str(
        "\n## (c) Drive-level range over z and electrical power (finalists, their best policy)\n\nLevel = global drive (unit: rated channel drive) that fills the well at the reference exposure (equivalently, the exposure range at fixed drive). Per z: median level over the poses, then the median over targets and sensors at that wavelength. `mean-level range` = max / min of these medians over z; `pose range` = the largest max / min of the level over the poses of one target and sensor (what one setup's controller must cover). Power at the reference level of the search (brightest camera at the well fill at the reference exposure, no rated-load cap), worst target and sensor; the station check below gives the capped operating power.\n\n| design | policy | λ nm |",
    );
    let zs: Vec<f64> = search
        .finalists
        .first()
        .and_then(|f| f.jobs.first())
        .map(|j| j.per_z.iter().map(|z| z.z_level_m).collect())
        .unwrap_or_default();
    for z in &zs {
        let _ = write!(md, " z{:.0} |", z * 1e3);
    }
    md.push_str(" mean-level range | pose range | cell max W | total median W | total max W |\n|---|---|---|");
    for _ in &zs {
        md.push_str("---|");
    }
    md.push_str("---|---|---|---|---|\n");
    for f in &search.finalists {
        let policy = &f.best.policy;
        for wl in [405.0, 525.0] {
            let jobs: Vec<_> = f
                .jobs
                .iter()
                .filter(|j| &j.policy == policy && (j.wavelength_nm - wl).abs() < 0.5)
                .collect();
            if jobs.is_empty() {
                continue;
            }
            let _ = write!(md, "| `{}` | {policy} | {wl:.0} |", grid_label(f));
            let mut medians = Vec::new();
            for z in &zs {
                let mut at_z: Vec<f64> = jobs
                    .iter()
                    .flat_map(|j| j.per_z.iter().filter(|p| (p.z_level_m - z).abs() < 1e-9))
                    .map(|p| p.level_median)
                    .collect();
                at_z.sort_by(f64::total_cmp);
                let m = at_z.get(at_z.len() / 2).copied().unwrap_or(0.0);
                medians.push(m);
                let _ = write!(md, " {m:.2} |");
            }
            let ratio = |lo: f64, hi: f64| if lo > 0.0 { hi / lo } else { f64::INFINITY };
            let mean_range = ratio(
                medians.iter().copied().fold(f64::INFINITY, f64::min),
                medians.iter().copied().fold(0.0, f64::max),
            );
            let pose_range = jobs
                .iter()
                .map(|j| {
                    ratio(
                        j.per_z
                            .iter()
                            .map(|p| p.level_min)
                            .fold(f64::INFINITY, f64::min),
                        j.per_z.iter().map(|p| p.level_max).fold(0.0, f64::max),
                    )
                })
                .fold(0.0, f64::max);
            let all = jobs.iter().flat_map(|j| j.per_z.iter());
            let cell = all
                .clone()
                .map(|p| p.max_channel_electrical_w)
                .fold(0.0, f64::max);
            let med = all
                .clone()
                .map(|p| p.median_total_electrical_w)
                .fold(0.0, f64::max);
            let max = all.map(|p| p.max_total_electrical_w).fold(0.0, f64::max);
            let _ = writeln!(
                md,
                " {mean_range:.1} | {pose_range:.1} | {cell:.2} | {med:.1} | {max:.1} |"
            );
        }
    }

    // (d) Trim and rotation.
    md.push_str(&polish_md(search));

    if let Some((rec, top)) = pick {
        let _ = writeln!(
            md,
            "\n## Search pick\n\n`{}` with `{}`: severe {} %, degraded {} %, quality {:.2}, {} ch, r_out {:.0} mm, P_med {:.1} W (finalist grid, worst target and sensor).",
            rec.candidate_id,
            rec.policy,
            pct(rec.severe_share),
            pct(rec.degraded_share),
            rec.quality,
            rec.n_channels,
            rec.outer_radius_m * 1e3,
            rec.max_median_electrical_w
        );
        if top.candidate_id != rec.candidate_id || top.policy != rec.policy {
            let _ = writeln!(
                md,
                "It is the simplest finalist within {} pp severe / {} pp degraded of the top one, `{}` with `{}` (severe {} %, degraded {} %, {} ch, r_out {:.0} mm).",
                100.0 * SIMPLEST_SEVERE_TOL,
                100.0 * SIMPLEST_DEGRADED_TOL,
                top.candidate_id,
                top.policy,
                pct(top.severe_share),
                pct(top.degraded_share),
                top.n_channels,
                top.outer_radius_m * 1e3
            );
        }
    }
    md
}

/// Which parameter group a polish move changed relative to `parent`.
fn move_kind(a: &FlatTableParams, parent: &FlatTableParams) -> Option<&'static str> {
    if a.n_sectors != parent.n_sectors || a.n_rings != parent.n_rings {
        return None;
    }
    let diffs = [
        (
            (a.outer_radius_m - parent.outer_radius_m).abs() > 1e-9,
            "outer radius",
        ),
        (
            (a.rotate_rz_deg - parent.rotate_rz_deg).abs() > 1e-9,
            "sector rotation",
        ),
        (
            a.ring_split_fractions != parent.ring_split_fractions,
            "ring split",
        ),
        (a.ring_trim != parent.ring_trim, "ring trim"),
    ];
    let changed: Vec<&str> = diffs.iter().filter(|d| d.0).map(|d| d.1).collect();
    (changed.len() == 1).then(|| changed[0])
}

/// (d): every polish evaluation against its parent (an earlier evaluation differing in one
/// parameter group), summarised per move kind.
fn polish_md(search: &FlatTableSearchResult) -> String {
    let mut md = String::from(
        "\n## (d) Does per-ring trim, ring split or sector rotation matter?\n\nEvery polish evaluation against its parent design (one parameter group changed), coarse grid, best implementable policy: number of moves, moves that change the severe or degraded share by more than 0.1 pp, and the largest gains (pp; quality as a difference).\n\n| move | evaluations | changed severe | changed degraded | best severe gain | best degraded gain | best quality gain |\n|---|---|---|---|---|---|---|\n",
    );
    let mut stats: Vec<(&str, usize, usize, usize, f64, f64, f64)> = Vec::new();
    for (i, e) in search
        .log
        .iter()
        .enumerate()
        .filter(|(_, e)| e.stage == "polish")
    {
        let Some((kind, parent)) = search.log[..i]
            .iter()
            .rev()
            .find_map(|p| move_kind(&e.params, &p.params).map(|k| (k, p)))
        else {
            continue;
        };
        let ds = parent.best.severe_share - e.best.severe_share;
        let dd = parent.best.degraded_share - e.best.degraded_share;
        let dq = e.best.quality - parent.best.quality;
        let entry = match stats.iter_mut().find(|s| s.0 == kind) {
            Some(s) => s,
            None => {
                stats.push((
                    kind,
                    0,
                    0,
                    0,
                    f64::NEG_INFINITY,
                    f64::NEG_INFINITY,
                    f64::NEG_INFINITY,
                ));
                stats.last_mut().expect("just pushed")
            }
        };
        entry.1 += 1;
        entry.2 += usize::from(ds.abs() > 1e-3);
        entry.3 += usize::from(dd.abs() > 1e-3);
        entry.4 = entry.4.max(ds);
        entry.5 = entry.5.max(dd);
        entry.6 = entry.6.max(dq);
    }
    for (kind, n, cs, cd, bs, bd, bq) in stats {
        let _ = writeln!(
            md,
            "| {kind} | {n} | {cs} | {cd} | {:+.2} | {:+.2} | {bq:+.3} |",
            100.0 * bs,
            100.0 * bd
        );
    }
    md
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::station_check::RecommendedDesign;
    use calib_light_core::{
        PoseSamplerSpec, QuadratureSpec, RECOMMENDED_CANDIDATE_ID, StudyTargetVariant,
        WorkVolumeShape,
    };

    /// One pose level, one target, two grid points: the search, the sensitivity tables and the
    /// recommended design are written.
    #[test]
    fn table_sizing_smoke() {
        let dir = std::env::temp_dir().join("calib_light_cli_table_sizing_smoke");
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let spec = StationStudySpec {
            volume: WorkVolumeShape::Cylinder {
                radius_m: 0.15,
                z_min_m: 0.05,
                z_max_m: 0.30,
            },
            sampler: PoseSamplerSpec {
                z_levels_m: vec![0.30],
                tilt_levels_deg: vec![24.0],
                tilt_azimuths_deg: vec![0.0],
                lateral_offset_fractions: vec![0.0],
                lateral_offset_directions_deg: vec![0.0],
                ..PoseSamplerSpec::default()
            },
            targets: vec![StudyTargetVariant::ringgrid(525.0)],
            quadrature: QuadratureSpec::coarse(),
            candidates: Vec::new(),
            ..StationStudySpec::default()
        };
        let spec_path = dir.join("spec.json");
        fs::write(&spec_path, serde_json::to_string(&spec).unwrap()).unwrap();
        let args = TableSizingArgs {
            spec: Some(spec_path),
            rigs: Vec::new(),
            radii_mm: vec![300.0],
            sectors: vec![1, 8],
            rings: vec![1],
            inner_mm: 125.0,
            top_k: 0,
            max_evals: 2,
            search_grid: 3,
            finalist_grid: 3,
            finalists: 1,
            search: None,
            sensitivity: true,
            verify_detectors: false,
            out_dir: dir.clone(),
        };
        run(args.clone()).unwrap();
        let md = fs::read_to_string(dir.join("sizing.md")).unwrap();
        for section in [
            "## (a)",
            "## (b)",
            "## (c)",
            "## (d)",
            "## Search pick",
            "## Station check",
            "## Sensitivity",
        ] {
            assert!(md.contains(section), "{section}\n{md}");
        }
        let read_rec = || -> RecommendedDesign {
            serde_json::from_str(&fs::read_to_string(dir.join("recommended_design.json")).unwrap())
                .unwrap()
        };
        let rec = read_rec();
        assert_eq!(rec.station.design.id, RECOMMENDED_CANDIDATE_ID);
        let labels: Vec<&str> = rec.evaluation.iter().map(|r| r.policy.as_str()).collect();
        for policy in ["all_on", "balanced", "balanced_oracle"] {
            assert!(labels.contains(&policy), "{labels:?}");
        }
        assert!(!rec.power.is_empty());
        assert!(rec.search_pick.is_some());
        // Reusing the search gives the same record.
        run(TableSizingArgs {
            search: Some(dir.join("search.json")),
            sensitivity: false,
            ..args
        })
        .unwrap();
        let again = read_rec();
        assert_eq!(again.evaluation, rec.evaluation);
        let _ = fs::remove_dir_all(&dir);
    }
}
