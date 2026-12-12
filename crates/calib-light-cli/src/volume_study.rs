//! `volume-study` command: per-pose illumination study of station designs over the working
//! volume ([`calib_light_core::run_station_study`]), optional detector verification
//! ([`calib_light_eval::verify_study_poses`]) and the report files.

use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;

use anyhow::{Context, Result};
use calib_light_core::{
    CandidateSet, ExposureMode, FlatTableSearchResult, FlatTableSearchSpec, MechanicalStatus,
    PoseRejectReason, PoseSamplerSpec, PoseSplit, RigPriority, StationStudyReport,
    StationStudySpec, StudyProgress, StudyRig, VolumeFieldSpec, evaluate_pose_maps,
    optimize_flat_table, render_pose_map_png, render_pose_map_svg, render_volume_illustration_png,
    render_volume_illustration_svg, run_station_study, sample_grid_for, sensitivity_targets,
    study_volume_field,
};
use calib_light_eval::{StudyDetectorReport, StudyDetectorSelection, verify_study_poses};
use clap::{Args, ValueEnum};

use crate::load_rig_input;
use crate::volume_study_tables::{
    detector_csv, detector_md, grid_convergence_md, per_z_md, pose_cameras_csv, ranking_md,
    severity_location_md, severity_model_line, simplest_md,
};

/// Candidate set selectable on the command line.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub enum CandidateSetArg {
    Nominal,
    Sweep,
    All,
    /// Nominal plus the cross-polarised (P) and low-z fill (F) candidates.
    Extended,
}

/// Exposure mode selectable on the command line.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub enum ExposureArg {
    PerCamera,
    Shared,
}

impl From<CandidateSetArg> for CandidateSet {
    fn from(arg: CandidateSetArg) -> Self {
        match arg {
            CandidateSetArg::Nominal => CandidateSet::Nominal,
            CandidateSetArg::Sweep => CandidateSet::Sweep,
            CandidateSetArg::All => CandidateSet::All,
            CandidateSetArg::Extended => CandidateSet::Extended,
        }
    }
}

/// Arguments of `calib-light volume-study`.
#[derive(Debug, Clone, Args)]
pub struct VolumeStudyArgs {
    /// `StationStudySpec` JSON (default: the nominal study on the generic sensor).
    #[arg(long)]
    pub spec: Option<PathBuf>,
    /// Write the default spec to `<out-dir>/default_spec.json` and exit.
    #[arg(long)]
    pub dump_default_spec: bool,
    /// Real rigs to add (preset ids, SceneConfig JSONs or vision-calibration exports).
    #[arg(long, value_delimiter = ',')]
    pub rigs: Vec<String>,
    /// Rebuild the candidates from a predefined set (default: the spec's own list).
    #[arg(long, value_enum)]
    pub candidates: Option<CandidateSetArg>,
    /// Add the E-Ink sensitivity targets (σ_AG 5°/25°, ρ_w(405) 0.15/0.25).
    #[arg(long)]
    pub sensitivity: bool,
    /// Also run the budgeted flat-table search (see also `table-sizing`).
    #[arg(long)]
    pub optimize: bool,
    /// Evaluation budget of `--optimize`.
    #[arg(long, default_value_t = 80)]
    pub max_evals: usize,
    /// Seed of the train / held-out split (overrides the spec's).
    #[arg(long)]
    pub seed: Option<u64>,
    /// Number of top ranking rows that get heatmaps and volume figures.
    #[arg(long, default_value_t = 3)]
    pub figures_top: usize,
    /// Exposure mode of the severity model's CNR.
    #[arg(long, value_enum)]
    pub exposure: Option<ExposureArg>,
    /// Target sample grid `nx` for every target (`ny` follows the active-area aspect).
    #[arg(long)]
    pub sample_grid: Option<usize>,
    /// Render images and run the real detectors on a stratified selection of study views, and
    /// fit the severity model from them.
    #[arg(long)]
    pub verify_detectors: bool,
    /// `StudyDetectorSelection` JSON for `--verify-detectors` (default: the calibration
    /// experiment).
    #[arg(long)]
    pub verify_selection: Option<PathBuf>,
    /// Run the sample-grid convergence check of the per-camera proxies (grids 5…21) instead of
    /// the study.
    #[arg(long)]
    pub grid_convergence: bool,
    #[arg(long)]
    pub out_dir: PathBuf,
}

/// Run the command.
pub fn run(args: VolumeStudyArgs) -> Result<()> {
    fs::create_dir_all(&args.out_dir)
        .with_context(|| format!("cannot create {}", args.out_dir.display()))?;
    if args.dump_default_spec {
        let path = args.out_dir.join("default_spec.json");
        write_json(&path, &StationStudySpec::default())?;
        println!("{}", path.display());
        return Ok(());
    }
    let spec = build_spec(&args)?;
    if args.grid_convergence {
        return run_grid_convergence(&spec, &args.out_dir);
    }
    let started = Instant::now();
    let progress = |p: &StudyProgress| {
        eprintln!("[{}/{}] {}", p.completed_jobs, p.total_jobs, p.label);
    };
    let report = run_station_study(&spec, None, Some(&progress))?;
    let study_s = started.elapsed().as_secs_f64();

    write_json(&args.out_dir.join("study_report.json"), &report)?;
    fs::write(args.out_dir.join("ranking.csv"), ranking_csv(&report))?;
    fs::write(args.out_dir.join("poses.csv"), poses_csv(&report))?;
    fs::write(
        args.out_dir.join("pose_cameras.csv"),
        pose_cameras_csv(&report),
    )?;
    let figures = write_figures(&report, args.figures_top, &args.out_dir)?;
    let detectors = if args.verify_detectors {
        let selection: StudyDetectorSelection = match &args.verify_selection {
            Some(path) => serde_json::from_str(&fs::read_to_string(path)?)
                .with_context(|| format!("invalid StudyDetectorSelection {}", path.display()))?,
            None => StudyDetectorSelection::default(),
        };
        let t0 = Instant::now();
        let detectors = verify_study_poses(&spec, &selection)?;
        eprintln!(
            "detector verification: {} views in {:.1} s",
            detectors.observations.len(),
            t0.elapsed().as_secs_f64()
        );
        write_json(&args.out_dir.join("detector_report.json"), &detectors)?;
        fs::write(
            args.out_dir.join("detector_observations.csv"),
            detector_csv(&detectors),
        )?;
        Some(detectors)
    } else {
        None
    };
    let search = if args.optimize {
        let search_spec = FlatTableSearchSpec {
            max_evals: args.max_evals,
            ..FlatTableSearchSpec::default()
        };
        let result = optimize_flat_table(&spec, &search_spec, None)?;
        write_json(&args.out_dir.join("flat_table_search.json"), &result)?;
        Some(result)
    } else {
        None
    };
    fs::write(
        args.out_dir.join("summary.md"),
        summary_md(&report, &figures, search.as_ref(), detectors.as_ref()),
    )?;
    eprintln!(
        "volume study: {} jobs in {study_s:.1} s, total {:.1} s -> {}",
        report.jobs.len(),
        started.elapsed().as_secs_f64(),
        args.out_dir.display()
    );
    Ok(())
}

/// Spec from `--spec` (or the default) with the command-line overrides applied; candidates are
/// rebuilt last because their re-fits depend on the targets and the volume.
fn build_spec(args: &VolumeStudyArgs) -> Result<StationStudySpec> {
    let mut spec = match &args.spec {
        Some(path) => {
            let text = fs::read_to_string(path)
                .with_context(|| format!("cannot read {}", path.display()))?;
            serde_json::from_str(&text)
                .with_context(|| format!("invalid StationStudySpec {}", path.display()))?
        }
        None => StationStudySpec::default(),
    };
    if let Some(seed) = args.seed {
        spec.seed = seed;
    }
    for rig in &args.rigs {
        let input = load_rig_input(rig, RigPriority::PrimaryHard)?;
        spec.rigs.push(StudyRig::from_rig_station_input(&input));
    }
    if args.sensitivity {
        spec.targets.extend(sensitivity_targets());
    }
    if let Some(exposure) = args.exposure {
        spec.thresholds.severity.exposure = match exposure {
            ExposureArg::PerCamera => ExposureMode::PerCamera,
            ExposureArg::Shared => ExposureMode::Shared,
        };
    }
    if let Some(n) = args.sample_grid {
        for t in &mut spec.targets {
            t.sample_grid = sample_grid_for(n, t.width_m, t.height_m);
        }
    }
    if let Some(set) = args.candidates {
        spec.candidates = spec.build_candidates(set.into())?;
    }
    Ok(spec)
}

/// Grid convergence of the per-camera proxies on the 16 × 3 table (all policies) and `R1b`
/// over z = 50/100/175/300 mm, tilt 0/24°, centred poses.
fn run_grid_convergence(spec: &StationStudySpec, out_dir: &Path) -> Result<()> {
    let ids: Vec<&str> = spec
        .candidates
        .iter()
        .filter(|c| c.id == "T1_table_n16_m3_o400" || c.group == "R1b")
        .map(|c| c.id.as_str())
        .collect();
    let sampler = PoseSamplerSpec {
        z_levels_m: vec![0.05, 0.10, 0.175, 0.30],
        tilt_levels_deg: vec![0.0, 24.0],
        tilt_azimuths_deg: vec![0.0],
        lateral_offset_fractions: vec![0.0],
        lateral_offset_directions_deg: vec![0.0],
        ..spec.sampler.clone()
    };
    let md = grid_convergence_md(spec, &ids, sampler, &[5, 9, 13, 17, 21])?;
    fs::write(out_dir.join("grid_convergence.md"), &md)?;
    println!("{md}");
    Ok(())
}

fn write_json<T: serde::Serialize>(path: &Path, value: &T) -> Result<()> {
    fs::write(path, serde_json::to_string_pretty(value)?)
        .with_context(|| format!("cannot write {}", path.display()))
}

fn status_label(status: MechanicalStatus) -> &'static str {
    match status {
        MechanicalStatus::Clear => "clear",
        MechanicalStatus::ReducedVolume => "reduced_volume",
    }
}

fn ranking_csv(report: &StationStudyReport) -> String {
    let mut csv = String::from(
        "rank,candidate_id,group,policy,severe_share,worst_severe_margin,degraded_share,quality,\
         limiting_target,limiting_rig,handoff_min_feasible_share,handoff_worst_uniformity,\
         outer_radius_m,n_channels,max_median_electrical_w,mechanical_status,\
         requires_per_camera_shots,extras\n",
    );
    for r in &report.ranking {
        let _ = writeln!(
            csv,
            "{},{},{},{},{:.5},{:.4},{:.5},{:.4},{},{},{:.4},{:.4},{:.3},{},{:.3},{},{},{}",
            r.rank,
            r.candidate_id,
            r.group,
            r.policy,
            r.severe_share,
            r.worst_severe_margin,
            r.degraded_share,
            r.quality,
            r.limiting_target_id,
            r.limiting_rig_id,
            r.min_feasible_share,
            r.worst_uniformity,
            r.outer_radius_m,
            r.n_channels,
            r.max_median_electrical_w,
            status_label(r.mechanical_status),
            r.requires_per_camera_shots,
            r.extras.join("+")
        );
    }
    csv
}

/// Long table: one line per `(candidate, policy, target, sensor, reachable pose)`.
fn poses_csv(report: &StationStudyReport) -> String {
    let mut csv = String::from(
        "candidate_id,policy,target_id,rig_id,pose_id,split,z_level_m,tilt_deg,tilt_azimuth_deg,\
         offset_fraction,offset_direction_deg,feasible,margin,uniformity,max_gdr,min_c_eff,\
         on_channel_fraction,total_electrical_w,exposure_at_rated_ms,severity,n_cameras,\
         n_severe,n_degraded,severe_margin,degraded_margin,limiting,worst_camera_uniformity,\
         min_cnr,max_glare_gradient,min_michelson\n",
    );
    for job in &report.jobs {
        let Some(poses) = report.poses.iter().find(|p| p.target_id == job.target_id) else {
            continue;
        };
        for policy in &job.policies {
            for k in &policy.poses {
                let Some(pose) = poses.poses.poses.iter().find(|p| p.id == k.pose_id) else {
                    continue;
                };
                let s = &pose.stratum;
                let split = match pose.split {
                    PoseSplit::Train => "train",
                    PoseSplit::Heldout => "heldout",
                };
                let _ = writeln!(
                    csv,
                    "{},{},{},{},{},{split},{:.3},{},{},{},{},{},{:.4},{:.4},{:.4},{:.3},{:.3},{:.3},{:.3},{},{},{},{},{:.4},{:.4},{},{:.4},{:.2},{:.4},{:.4}",
                    job.candidate_id,
                    policy.label,
                    job.target_id,
                    job.rig_id,
                    k.pose_id,
                    s.z_level_m,
                    s.tilt_deg,
                    s.tilt_azimuth_deg,
                    s.lateral_offset_fraction,
                    s.lateral_offset_direction_deg,
                    k.feasible,
                    k.margin,
                    k.uniformity,
                    k.max_gdr,
                    k.min_c_eff,
                    k.on_channel_fraction,
                    k.total_electrical_w,
                    k.exposure_at_rated_ms,
                    k.severity.worst().label(),
                    k.severity.n_cameras,
                    k.severity.n_severe,
                    k.severity.n_degraded,
                    k.severity.severe_margin,
                    k.severity.degraded_margin,
                    k.severity.limiting,
                    k.worst_camera_uniformity,
                    k.min_cnr,
                    k.max_glare_gradient,
                    k.min_michelson
                );
            }
        }
    }
    csv
}

/// Fixed figure poses: `z = 50 mm` and `z = 300 mm`, 24° tilt, centred.
const FIGURE_POSE_IDS: [&str; 2] = ["z050_t24_a0_o000_d0_y0", "z300_t24_a0_o000_d0_y0"];

/// Heatmaps (worst pose and the fixed poses) and all-ON volume fields of the top `top` ranking
/// rows, each on its limiting target and sensor. Returns the written file names.
fn write_figures(report: &StationStudyReport, top: usize, out_dir: &Path) -> Result<Vec<String>> {
    let dir = out_dir.join("figures");
    fs::create_dir_all(&dir)?;
    let mut written = Vec::new();
    let mut volume_done: Vec<(String, String)> = Vec::new();
    for row in report.ranking.iter().take(top) {
        let worst = report
            .jobs
            .iter()
            .find(|j| {
                j.candidate_id == row.candidate_id
                    && j.target_id == row.limiting_target_id
                    && j.rig_id == row.limiting_rig_id
            })
            .and_then(|j| j.policies.iter().find(|p| p.label == row.policy))
            .and_then(|p| p.aggregate.worst_pose.as_ref())
            .map(|w| w.pose_id.clone());
        let pose_ids: Vec<String> = worst
            .into_iter()
            .chain(FIGURE_POSE_IDS.iter().map(|s| s.to_string()))
            .collect();
        let maps = evaluate_pose_maps(
            &report.spec,
            &row.candidate_id,
            &row.policy,
            &row.limiting_target_id,
            &row.limiting_rig_id,
            &pose_ids,
        )?;
        for map in &maps {
            let stem = format!(
                "r{:02}_{}_{}_{}",
                row.rank, row.candidate_id, row.policy, map.pose_id
            );
            fs::write(dir.join(format!("{stem}.svg")), render_pose_map_svg(map))?;
            render_pose_map_png(map).save(dir.join(format!("{stem}.png")))?;
            written.push(format!("figures/{stem}.svg"));
        }
        let key = (row.candidate_id.clone(), row.limiting_target_id.clone());
        if volume_done.contains(&key) {
            continue;
        }
        let vf = study_volume_field(
            &report.spec,
            &row.candidate_id,
            &row.limiting_target_id,
            &row.limiting_rig_id,
            &VolumeFieldSpec::default(),
        )?;
        let stem = format!("volume_{}_{}", row.candidate_id, row.limiting_target_id);
        fs::write(
            dir.join(format!("{stem}.svg")),
            render_volume_illustration_svg(&vf.field, &vf.design, &vf.envelope),
        )?;
        render_volume_illustration_png(&vf.field, &vf.design, &vf.envelope)
            .save(dir.join(format!("{stem}.png")))?;
        written.push(format!("figures/{stem}.svg"));
        volume_done.push(key);
    }
    Ok(written)
}

fn summary_md(
    report: &StationStudyReport,
    figures: &[String],
    search: Option<&FlatTableSearchResult>,
    detectors: Option<&StudyDetectorReport>,
) -> String {
    let spec = &report.spec;
    let mut md = String::from("# Volume study summary\n\n");
    let _ = writeln!(
        md,
        "Sensors: {}. Targets: {}. Candidates: {}. Severity model per `(pose, camera)`: {}. \
         Reference only (not the acceptance criterion): `handoff_strict` (GDR < {}, U ≥ {}, \
         C_eff per target). Seed {}.{}\n",
        report.sensor_ids.join(", "),
        spec.targets
            .iter()
            .map(|t| t.id.as_str())
            .collect::<Vec<_>>()
            .join(", "),
        spec.candidates.len(),
        severity_model_line(&spec.thresholds.severity),
        spec.thresholds.max_gdr,
        spec.thresholds.min_uniformity,
        spec.seed,
        if report.cancelled {
            " **Cancelled.**"
        } else {
            ""
        }
    );
    md.push_str(
        "## Poses\n\n| target | poses | train | held-out | rejected |\n|---|---|---|---|---|\n",
    );
    for tp in &report.poses {
        let heldout = tp
            .poses
            .poses
            .iter()
            .filter(|p| p.split == PoseSplit::Heldout)
            .count();
        let _ = writeln!(
            md,
            "| {} | {} | {} | {} | {} |",
            tp.target_id,
            tp.poses.poses.len(),
            tp.poses.poses.len() - heldout,
            heldout,
            tp.poses.rejects.len()
        );
    }
    let rejects: Vec<String> = report
        .poses
        .iter()
        .flat_map(|tp| {
            tp.poses.rejects.iter().map(move |r| {
                let why = match &r.reason {
                    PoseRejectReason::TooTallForVolume {
                        span_m,
                        volume_height_m,
                    } => format!(
                        "vertical span {span_m:.3} m > volume height {volume_height_m:.3} m"
                    ),
                    PoseRejectReason::DoesNotFitLaterally => "does not fit laterally".to_string(),
                };
                format!("- {} {}: {why}", tp.target_id, r.id)
            })
        })
        .collect();
    if !rejects.is_empty() {
        let _ = writeln!(md, "\nRejected strata:\n\n{}", rejects.join("\n"));
    }

    md.push_str(
        "\n## Ranking\n\nLexicographic over the `(pose, camera)` pairs, worst target and sensor: \
         (1) lowest severe share (colliding poses count as severe), (2) when some pair is severe, \
         the largest worst severe margin (how bad the worst case is; `—` = no severe case), (3) \
         lowest degraded share, (4) highest quality (median margin to the degraded limits), then \
         outer radius, channels, median power. The handoff feasible share is a reference column, \
         not the acceptance criterion. `UB` rows need one shot per camera and are upper bounds \
         only.\n",
    );
    md.push_str(&ranking_md(&report.ranking));
    md.push_str(&simplest_md(&report.ranking));
    md.push_str(&severity_location_md(report, 12));
    md.push_str(&per_z_md(report));

    md.push_str(
        "\n## Per target (severe / degraded % of pairs; handoff feasible share (reference); worst \
         U; worst and median GDR; worst C_eff; worst-camera CNR and glare gradient)\n\n| candidate | policy | target | sensor | severe / degraded % | handoff | U worst | GDR worst / median | C_eff worst | CNR worst | grad worst | P_med W | reachable |\n\
         |---|---|---|---|---|---|---|---|---|---|---|---|---|\n",
    );
    for job in &report.jobs {
        for p in &job.policies {
            let a = &p.aggregate;
            let _ = writeln!(
                md,
                "| {} | {} | {} | {} | {:.1} / {:.1} | {:.3} | {:.3} | {:.3} / {:.3} | {:.2} | {:.1} | {:.3} | {:.1} | {}/{} |",
                job.candidate_id,
                p.label,
                job.target_id,
                job.rig_id,
                100.0 * a.severity.severe_share,
                100.0 * a.severity.degraded_share,
                a.feasible_share_all,
                a.uniformity.worst,
                a.max_gdr.worst,
                a.max_gdr.median,
                a.min_c_eff.worst,
                a.min_cnr.worst,
                a.max_glare_gradient.worst,
                a.total_electrical_w.median,
                a.n_poses_reachable,
                a.n_poses_total
            );
        }
    }

    if let Some(search) = search {
        let _ = writeln!(
            md,
            "\n## Flat-table search\n\n{} evaluations{}; Pareto set:\n",
            search.log.len(),
            if search.cancelled { " (cancelled)" } else { "" }
        );
        for &i in &search.pareto {
            let e = &search.log[i];
            let _ = writeln!(
                md,
                "- `{}` ({}, {}): severe {:.1} %, degraded {:.1} %, {} ch, {:.1} W",
                e.params.id(),
                e.stage,
                e.best.policy,
                100.0 * e.best.severe_share,
                100.0 * e.best.degraded_share,
                e.best.n_channels,
                e.best.max_median_electrical_w
            );
        }
    }

    if let Some(detectors) = detectors {
        md.push_str(&detector_md(detectors, &spec.thresholds.severity));
    }

    md.push_str(
        "\n## Files\n\n- `study_report.json`, `ranking.csv`, `poses.csv`, `pose_cameras.csv`\n",
    );
    if detectors.is_some() {
        md.push_str("- `detector_report.json`, `detector_observations.csv`\n");
    }
    for f in figures {
        let _ = writeln!(md, "- `{f}` (+ `.png`)");
    }
    md.push_str(
        "\nAll target, filter, LED and power-model values are `Assumed` unless the spec says \
         otherwise. Volume figures show the all-ON field.\n",
    );
    md
}

#[cfg(test)]
mod tests {
    use super::*;
    use calib_light_core::{PoseSamplerSpec, QuadratureSpec, StudyTargetVariant, WorkVolumeShape};

    /// One pose level, one target, two candidates: every output file is written.
    #[test]
    fn volume_study_smoke() {
        let dir = std::env::temp_dir().join("calib_light_cli_volume_study_smoke");
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let mut target = StudyTargetVariant::ringgrid(525.0);
        target.sample_grid = [3, 3];
        let mut spec = StationStudySpec {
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
            targets: vec![target],
            quadrature: QuadratureSpec::coarse(),
            ..StationStudySpec::default()
        };
        spec.generic_sensor.as_mut().unwrap().pupils_per_ring = 1;
        spec.candidates = spec.build_candidates(CandidateSet::Nominal).unwrap();
        spec.candidates
            .retain(|c| c.group == "T0" || c.id.contains("n8_m1"));
        let spec_path = dir.join("spec.json");
        fs::write(&spec_path, serde_json::to_string(&spec).unwrap()).unwrap();

        run(VolumeStudyArgs {
            spec: Some(spec_path),
            dump_default_spec: false,
            rigs: Vec::new(),
            candidates: None,
            sensitivity: false,
            optimize: false,
            max_evals: 1,
            seed: None,
            figures_top: 1,
            exposure: None,
            sample_grid: None,
            verify_detectors: false,
            verify_selection: None,
            grid_convergence: false,
            out_dir: dir.clone(),
        })
        .unwrap();
        for f in [
            "study_report.json",
            "ranking.csv",
            "poses.csv",
            "summary.md",
        ] {
            assert!(dir.join(f).exists(), "{f}");
        }
        let summary = fs::read_to_string(dir.join("summary.md")).unwrap();
        assert!(summary.contains("figures/r01_"), "{summary}");
        assert!(summary.contains("z300_t24_a0_o000_d0_y0"));
        let _ = fs::remove_dir_all(&dir);
    }
}
