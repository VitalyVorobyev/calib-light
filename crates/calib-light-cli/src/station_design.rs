//! `station-design` command: static light stations for the two real rigs and the display target,
//! judged by the ring-grid detector on rendered images (`docs/station_design_report.md`).

use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;

use anyhow::{Context, Result, bail};
use calib_light_core::station_design::{
    DesignPose, DesignRig, DisplayPanel, FrameExposure, LaserFrameSpec, RigKind, StationDesign,
    StationGates, candidate_stations, evaluate_gates, nominal_rig, panel_variants,
    prepare_imported_rig, real_envelope_rig3, real_envelope_rig6, station_document, volume_poses,
    wavelength_variants,
};
use calib_light_core::{SensorTemplate, import_vision_calibration_path};
use calib_light_eval::station_design_eval::{
    DesignEvalOptions, DesignStudyInputs, DetectionStats, StationEvaluation, evaluate_station,
    reference_detections,
};
use clap::{Args, ValueEnum};
use serde::{Deserialize, Serialize};

use crate::station_design_tables::{laser_rows, summary_md};

/// Pose set selectable on the command line.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub enum PoseSetArg {
    /// The required volume and the envelopes of the two real procedures.
    All,
    /// The envelopes of the two real procedures only.
    Real,
}

/// Arguments of `calib-light station-design`.
#[derive(Debug, Clone, Args)]
pub struct StationDesignArgs {
    /// Calibration export of the six-camera rig (default: the nominal rig).
    #[arg(long)]
    pub rig6: Option<PathBuf>,
    /// Calibration export of the three-camera rig (default: the nominal rig).
    #[arg(long)]
    pub rig3: Option<PathBuf>,
    /// Station ids to evaluate (default: every candidate).
    #[arg(long, value_delimiter = ',')]
    pub stations: Vec<String>,
    /// Also evaluate the wavelength and film variants.
    #[arg(long)]
    pub variants: bool,
    /// Panel variants to evaluate on (`clear`, `anti_glare`, `clear_air_gap`, `clear_white15`,
    /// `clear_white25`).
    #[arg(long, value_delimiter = ',', default_value = "clear")]
    pub panels: Vec<String>,
    #[arg(long, value_enum, default_value_t = PoseSetArg::All)]
    pub poses: PoseSetArg,
    /// Noise realisations per view.
    #[arg(long, default_value_t = 1)]
    pub trials: usize,
    /// Exposure (ms) of the six-camera rig's target frame; the station's drive follows from it.
    #[arg(long, default_value_t = 10.0)]
    pub target_exposure_ms: f64,
    /// Station ids to write as station documents (with the first panel of `--panels`).
    #[arg(long, value_delimiter = ',')]
    pub export: Vec<String>,
    /// Folder of the station documents (default: `<out-dir>/stations`).
    #[arg(long)]
    pub export_dir: Option<PathBuf>,
    /// Folder of the evaluations (re-used when present), the summary and the documents.
    #[arg(long)]
    pub out_dir: PathBuf,
}

/// One station on one panel, with its gates and its evaluation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StationResult {
    pub station: StationDesign,
    pub panel_label: String,
    pub gates: StationGates,
    pub evaluation: StationEvaluation,
}

impl StationResult {
    /// Exposure (ms) at unit drive of rig `rig_id`.
    pub fn unit_exposure_ms(&self, rig_id: &str) -> f64 {
        self.evaluation
            .exposure_ms_at_unit_drive
            .iter()
            .find(|(id, _)| id == rig_id)
            .map_or(0.0, |(_, e)| *e)
    }

    /// Drive at which the six-camera rig's target frame takes `target_exposure_ms`.
    pub fn drive(&self, target_exposure_ms: f64) -> f64 {
        self.unit_exposure_ms("rig6") / target_exposure_ms.max(1e-6)
    }

    /// The station at that drive.
    pub fn driven(&self, target_exposure_ms: f64) -> StationDesign {
        let mut station = self.station.clone();
        station.drive = self.drive(target_exposure_ms);
        station
    }
}

fn load_rig(path: Option<&PathBuf>, kind: RigKind) -> Result<DesignRig> {
    match path {
        None => Ok(nominal_rig(kind)),
        Some(path) => {
            let imported = import_vision_calibration_path(path, SensorTemplate::Imx287, false)
                .with_context(|| format!("cannot import {}", path.display()))?;
            let expected = match kind {
                RigKind::SixCamera => 6,
                RigKind::ThreeCamera => 3,
            };
            if imported.rig.cameras.len() != expected {
                bail!(
                    "{} holds {} cameras, expected {expected}",
                    path.display(),
                    imported.rig.cameras.len()
                );
            }
            Ok(prepare_imported_rig(&imported.rig, kind))
        }
    }
}

fn write_json<T: Serialize>(path: &Path, value: &T) -> Result<()> {
    fs::write(path, serde_json::to_string_pretty(value)?)
        .with_context(|| format!("cannot write {}", path.display()))
}

fn read_json<T: for<'de> Deserialize<'de>>(path: &Path) -> Result<T> {
    serde_json::from_str(&fs::read_to_string(path)?)
        .with_context(|| format!("invalid {}", path.display()))
}

/// Poses of the study for `panel`.
fn study_poses(panel: &DisplayPanel, set: PoseSetArg) -> Result<Vec<DesignPose>> {
    let mut poses = real_envelope_rig6();
    poses.extend(real_envelope_rig3());
    if set == PoseSetArg::All {
        poses.extend(volume_poses(panel.active_m)?);
    }
    Ok(poses)
}

/// The poses a station document lists levels for.
fn named_poses(poses: &[DesignPose]) -> Vec<DesignPose> {
    const IDS: [&str; 6] = [
        "rig6_z090_t0_a0",
        "rig6_z140_t0_a0",
        "rig6_z194_t0_a0",
        "rig6_z140_t20_a0",
        "rig3_z168_t12_a0",
        "rig3_z178_t24_a135",
    ];
    poses
        .iter()
        .filter(|p| IDS.contains(&p.id.as_str()))
        .cloned()
        .collect()
}

/// Run the command.
pub fn run(args: StationDesignArgs) -> Result<()> {
    let eval_dir = args.out_dir.join("evaluations");
    fs::create_dir_all(&eval_dir)
        .with_context(|| format!("cannot create {}", eval_dir.display()))?;
    let rigs = vec![
        load_rig(args.rig6.as_ref(), RigKind::SixCamera)?,
        load_rig(args.rig3.as_ref(), RigKind::ThreeCamera)?,
    ];
    let mut stations = candidate_stations();
    if args.variants {
        stations.extend(wavelength_variants());
    }
    if !args.stations.is_empty() {
        for id in &args.stations {
            if !stations.iter().any(|s| s.id == *id) {
                bail!("unknown station `{id}`");
            }
        }
        stations.retain(|s| args.stations.contains(&s.id));
    }
    let panels: Vec<(String, DisplayPanel)> = panel_variants()
        .into_iter()
        .filter(|(label, _)| args.panels.contains(label))
        .collect();
    if panels.len() != args.panels.len() {
        bail!("unknown panel variant in {:?}", args.panels);
    }
    let opts = DesignEvalOptions {
        noise_trials: args.trials.max(1),
        ..DesignEvalOptions::default()
    };
    let rig_refs: Vec<_> = rigs.iter().map(|r| &r.rig).collect();
    let mut results: Vec<StationResult> = Vec::new();
    for (label, panel) in &panels {
        let inputs = DesignStudyInputs {
            rigs: rigs.clone(),
            poses: study_poses(panel, args.poses)?,
        };
        let mut references: Vec<(f64, Vec<DetectionStats>)> = Vec::new();
        for station in &stations {
            let path = eval_dir.join(format!("{}__{label}.json", station.id));
            let gates = evaluate_gates(station, panel.housing_m, &inputs.poses, &rig_refs);
            let evaluation: StationEvaluation = if path.exists() {
                let mut evaluation: StationEvaluation = read_json(&path)?;
                evaluation.reclassify(&opts);
                evaluation
            } else {
                let wl = station.wavelength_nm;
                if !references.iter().any(|(w, _)| *w == wl) {
                    let t0 = Instant::now();
                    references.push((wl, reference_detections(&inputs, panel, wl, &opts)?));
                    eprintln!(
                        "[{label}] clean-light references at {wl:.0} nm: {:.0} s",
                        t0.elapsed().as_secs_f64()
                    );
                }
                let reference = &references.iter().find(|(w, _)| *w == wl).expect("pushed").1;
                let t0 = Instant::now();
                let evaluation = evaluate_station(station, panel, &inputs, reference, &opts)?;
                write_json(&path, &evaluation)?;
                eprintln!(
                    "[{label}] {}: {} views in {:.0} s",
                    station.id,
                    evaluation.views.len(),
                    t0.elapsed().as_secs_f64()
                );
                evaluation
            };
            results.push(StationResult {
                station: station.clone(),
                panel_label: label.clone(),
                gates,
                evaluation,
            });
        }
    }
    let laser = LaserFrameSpec::assumed_405nm_line();
    let md = summary_md(&results, &rigs, &laser, args.target_exposure_ms);
    fs::write(args.out_dir.join("summary.md"), &md)?;
    println!("{md}");

    if !args.export.is_empty() {
        let dir = args
            .export_dir
            .clone()
            .unwrap_or_else(|| args.out_dir.join("stations"));
        fs::create_dir_all(&dir)?;
        let (label, panel) = &panels[0];
        let poses = named_poses(&study_poses(panel, PoseSetArg::Real)?);
        for id in &args.export {
            let result = results
                .iter()
                .find(|r| r.station.id == *id && r.panel_label == *label)
                .with_context(|| format!("station `{id}` was not evaluated on `{label}`"))?;
            let drive = result.drive(args.target_exposure_ms);
            let mut exposures = vec![
                FrameExposure {
                    rig: "rig6".into(),
                    frame: "target".into(),
                    exposure_ms: args.target_exposure_ms,
                    gain: 1.0,
                },
                FrameExposure {
                    rig: "rig6".into(),
                    frame: "laser".into(),
                    exposure_ms: laser.exposure_ms,
                    gain: laser.gain,
                },
            ];
            if drive > 0.0 {
                exposures.push(FrameExposure {
                    rig: "rig3".into(),
                    frame: "target".into(),
                    exposure_ms: result.unit_exposure_ms("rig3") / drive,
                    gain: 1.0,
                });
            }
            let mut assumptions = vec![
                "Ink reflectances, the cover's finish and its bonding are assumed; the cover's \
                 thickness comes from calibration data."
                    .to_string(),
                "f/4 lenses, no bandpass filter, the IMX287 template's quantum efficiency and \
                 full well; diffuser throughput 0.5, LED wall-plug efficiency 0.35 at 405 nm."
                    .to_string(),
                format!(
                    "Exposure of a rig: its brightest view (90th percentile of white ink plus \
                     glare) at {:.0} % of full well.",
                    100.0 * opts.well_fill
                ),
                "white_e and black_e are the diffuse signal of white and black ink; specular_e \
                 is the mirror image of the station in the cover, added to both."
                    .to_string(),
            ];
            assumptions.extend(laser_rows(result, &rigs, &laser, args.target_exposure_ms).1);
            let doc = station_document(
                &result.driven(args.target_exposure_ms),
                panel,
                &rigs,
                &poses,
                exposures,
                assumptions,
            );
            let path = dir.join(format!("{id}.json"));
            write_json(&path, &doc)?;
            eprintln!("station document: {}", path.display());
        }
    }
    Ok(())
}
