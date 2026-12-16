//! `station-design` command: one static light station for several sensors, each judged by the
//! ring-grid detector on rendered images inside its own working range
//! (`docs/station_design_report.md`).

use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;

use anyhow::{Context, Result, bail};
use calib_light_core::station_design::{
    DesignPose, DesignRig, DisplayPanel, FrameExposure, LaserFrameSpec, PoseGroup, RigKind,
    SensorSpec, StationDesign, StationGates, StudySensors, candidate_stations, evaluate_gates,
    nominal_rig, panel_variants, prepare_imported_rig, range_poses, real_envelope_rig3,
    real_envelope_rig6, station_document, wavelength_variants,
};
use calib_light_core::{SensorTemplate, import_vision_calibration_path};
use calib_light_eval::station_design_eval::{
    DesignEvalOptions, DesignStudyInputs, DetectionStats, StationEvaluation, evaluate_station,
    reference_detections,
};
use calib_light_eval::station_design_summary::{SensorScore, joint_loss, sensor_scores};
use clap::{Args, ValueEnum};
use serde::{Deserialize, Serialize};

use crate::station_design_sectors::sector_study;
use crate::station_design_tables::{laser_rows, summary_md};

/// Pose set selectable on the command line.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub enum PoseSetArg {
    /// Each sensor's working range.
    Ranges,
    /// The envelopes of the two real procedures, cut to each sensor's working range.
    Real,
}

/// Arguments of `calib-light station-design`.
#[derive(Debug, Clone, Args)]
pub struct StationDesignArgs {
    /// Sensors and their working ranges (JSON `{"sensors": [...]}`; default: the six-camera ring
    /// at 75…175 mm, the three-camera rig at 155…200 mm, the nominal long-range ring at
    /// 175…275 mm).
    #[arg(long)]
    pub sensors: Option<PathBuf>,
    /// Override a working range: `<sensor>=<min_mm>:<max_mm>`, optionally `@<focus_mm>`.
    #[arg(long = "range")]
    pub ranges: Vec<String>,
    /// Calibration export of a sensor's rig: `<sensor>=<path>` (default: the nominal rig).
    #[arg(long = "rig")]
    pub rigs: Vec<String>,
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
    #[arg(long, value_enum, default_value_t = PoseSetArg::Ranges)]
    pub poses: PoseSetArg,
    /// Noise realisations per view.
    #[arg(long, default_value_t = 1)]
    pub trials: usize,
    /// Seed of the noise (the same for a station and its clean-light reference).
    #[arg(long, default_value_t = 11)]
    pub seed: u64,
    /// Exposure (ms) of the first sensor's target frame; the station's drive follows from it.
    #[arg(long, default_value_t = 10.0)]
    pub target_exposure_ms: f64,
    /// Also evaluate fixed per-sensor patterns of this many sectors on the best static table.
    #[arg(long)]
    pub sector_patterns: Option<usize>,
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

/// One station on one panel, with its gates and its evaluation over every sensor.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StationResult {
    pub station: StationDesign,
    pub panel_label: String,
    pub gates: StationGates,
    pub evaluation: StationEvaluation,
    /// Every sensor's aggregate, in the order of the study's sensors.
    pub scores: Vec<SensorScore>,
    /// The worst sensor's loss and its id.
    pub joint: Option<(f64, String)>,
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

    /// Drive at which `reference_rig`'s target frame takes `target_exposure_ms`.
    pub fn drive(&self, reference_rig: &str, target_exposure_ms: f64) -> f64 {
        self.unit_exposure_ms(reference_rig) / target_exposure_ms.max(1e-6)
    }

    /// The station at that drive.
    pub fn driven(&self, reference_rig: &str, target_exposure_ms: f64) -> StationDesign {
        let mut station = self.station.clone();
        station.drive = self.drive(reference_rig, target_exposure_ms);
        station
    }

    /// The joint loss, `∞` when a sensor cannot be judged (for sorting).
    pub fn joint_loss(&self) -> f64 {
        self.joint.as_ref().map_or(f64::INFINITY, |(l, _)| *l)
    }
}

/// Everything fixed for a study: sensors, their rigs and the evaluation options.
pub struct Study {
    pub sensors: StudySensors,
    pub rigs: Vec<DesignRig>,
    pub opts: DesignEvalOptions,
    pub poses: PoseSetArg,
    pub eval_dir: PathBuf,
}

/// `key=value` of a repeatable argument.
fn split_key(arg: &str) -> Result<(&str, &str)> {
    arg.split_once('=')
        .with_context(|| format!("`{arg}` is not `<sensor>=<value>`"))
}

/// Apply `--range` overrides (`<sensor>=<min_mm>:<max_mm>[@<focus_mm>]`).
fn apply_ranges(sensors: &mut StudySensors, overrides: &[String]) -> Result<()> {
    for arg in overrides {
        let (id, value) = split_key(arg)?;
        let (span, focus) = match value.split_once('@') {
            Some((span, focus)) => (span, Some(focus)),
            None => (value, None),
        };
        let (lo, hi) = span
            .split_once(':')
            .with_context(|| format!("`{value}` is not `<min_mm>:<max_mm>`"))?;
        let mm = |s: &str| -> Result<f64> {
            Ok(1e-3 * s.trim().parse::<f64>().with_context(|| format!("`{s}`"))?)
        };
        let Some(sensor) = sensors.sensors.iter_mut().find(|s| s.id == id) else {
            bail!("unknown sensor `{id}` in --range");
        };
        sensor.working_range.z_min_m = mm(lo)?;
        sensor.working_range.z_max_m = mm(hi)?;
        if let Some(focus) = focus {
            sensor.working_range.focus_m = mm(focus)?;
        }
    }
    sensors.validate()?;
    Ok(())
}

fn load_rig(sensor: &SensorSpec, path: Option<&Path>) -> Result<DesignRig> {
    let rig = match path {
        None => nominal_rig(sensor.kind),
        Some(path) => {
            let imported = import_vision_calibration_path(path, SensorTemplate::Imx287, false)
                .with_context(|| format!("cannot import the rig of `{}`", sensor.id))?;
            let expected = sensor.kind.camera_count();
            if imported.rig.cameras.len() != expected {
                bail!(
                    "the export of `{}` holds {} cameras, expected {expected}",
                    sensor.id,
                    imported.rig.cameras.len()
                );
            }
            prepare_imported_rig(&imported.rig, sensor.kind)
        }
    };
    Ok(sensor.apply_to(rig))
}

pub fn write_json<T: Serialize>(path: &Path, value: &T) -> Result<()> {
    fs::write(path, serde_json::to_string_pretty(value)?)
        .with_context(|| format!("cannot write {}", path.display()))
}

fn read_json<T: for<'de> Deserialize<'de>>(path: &Path) -> Result<T> {
    serde_json::from_str(&fs::read_to_string(path)?)
        .with_context(|| format!("invalid {}", path.display()))
}

impl Study {
    /// Poses of sensor `index` for `panel`.
    pub fn sensor_poses(&self, index: usize, panel: &DisplayPanel) -> Result<Vec<DesignPose>> {
        let sensor = &self.sensors.sensors[index];
        Ok(match self.poses {
            PoseSetArg::Ranges => range_poses(&sensor.id, &sensor.working_range, panel.active_m)?,
            PoseSetArg::Real => {
                let envelope = match sensor.kind.real_pose_group() {
                    Some(PoseGroup::RealRig6) => real_envelope_rig6(),
                    Some(PoseGroup::RealRig3) => real_envelope_rig3(),
                    _ => Vec::new(),
                };
                envelope
                    .into_iter()
                    .filter(|p| sensor.working_range.contains(p.z_m))
                    .collect()
            }
        })
    }

    /// Inputs of sensor `index` alone.
    pub fn sensor_inputs(&self, index: usize, panel: &DisplayPanel) -> Result<DesignStudyInputs> {
        Ok(DesignStudyInputs {
            rigs: vec![self.rigs[index].clone()],
            poses: self.sensor_poses(index, panel)?,
        })
    }

    /// Ids of the sensors.
    pub fn sensor_ids(&self) -> Vec<&str> {
        self.sensors.sensors.iter().map(|s| s.id.as_str()).collect()
    }

    /// The first sensor: its target frame sets the drive.
    pub fn reference_sensor(&self) -> &str {
        &self.sensors.sensors[0].id
    }

    /// Clean-light references of sensor `index` at `wavelength_nm` (cached).
    fn references(
        &self,
        index: usize,
        label: &str,
        panel: &DisplayPanel,
        inputs: &DesignStudyInputs,
        wavelength_nm: f64,
    ) -> Result<Vec<DetectionStats>> {
        let sensor = &self.sensors.sensors[index].id;
        let path = self.eval_dir.join(format!(
            "reference__{label}__{wavelength_nm:.0}__{sensor}.json"
        ));
        let n_views = inputs.views().len();
        if path.exists() {
            let cached: Vec<DetectionStats> = read_json(&path)?;
            if cached.len() == n_views {
                return Ok(cached);
            }
        }
        let t0 = Instant::now();
        let references = reference_detections(inputs, panel, wavelength_nm, &self.opts)?;
        write_json(&path, &references)?;
        eprintln!(
            "[{label}] {sensor}: clean-light references at {wavelength_nm:.0} nm, {n_views} views \
             in {:.0} s",
            t0.elapsed().as_secs_f64()
        );
        Ok(references)
    }

    /// `station` on `panel` over sensor `index` (cached; a cache of other poses is redone).
    pub fn evaluate_on_sensor(
        &self,
        station: &StationDesign,
        index: usize,
        label: &str,
        panel: &DisplayPanel,
    ) -> Result<StationEvaluation> {
        let inputs = self.sensor_inputs(index, panel)?;
        let sensor = &self.sensors.sensors[index].id;
        let path = self
            .eval_dir
            .join(format!("{}__{label}__{sensor}.json", station.id));
        let pose_ids: Vec<&str> = inputs.poses.iter().map(|p| p.id.as_str()).collect();
        if path.exists() {
            let mut evaluation: StationEvaluation = read_json(&path)?;
            let matches = evaluation.views.len() == inputs.views().len()
                && evaluation
                    .views
                    .iter()
                    .all(|v| pose_ids.get(v.view.pose) == Some(&v.pose_id.as_str()));
            if matches {
                evaluation.reclassify(&self.opts);
                return Ok(evaluation);
            }
        }
        let references = self.references(index, label, panel, &inputs, station.wavelength_nm)?;
        let t0 = Instant::now();
        let evaluation = evaluate_station(station, panel, &inputs, &references, &self.opts)?;
        write_json(&path, &evaluation)?;
        eprintln!(
            "[{label}] {} on {sensor}: {} views in {:.0} s",
            station.id,
            evaluation.views.len(),
            t0.elapsed().as_secs_f64()
        );
        Ok(evaluation)
    }

    /// Score `evaluation` (any subset of the sensors) as a station result.
    pub fn result(
        &self,
        station: &StationDesign,
        label: &str,
        panel: &DisplayPanel,
        evaluation: StationEvaluation,
    ) -> Result<StationResult> {
        let mut all_poses = Vec::new();
        let mut rig_refs = Vec::new();
        for (index, rig) in self.rigs.iter().enumerate() {
            if evaluation.views.iter().any(|v| v.rig_id == rig.id) {
                all_poses.extend(self.sensor_poses(index, panel)?);
                rig_refs.push(&rig.rig);
            }
        }
        let gates = evaluate_gates(station, panel.housing_m, &all_poses, &rig_refs);
        let scores = sensor_scores(&evaluation, &self.sensor_ids());
        let joint = joint_loss(&scores);
        Ok(StationResult {
            station: station.clone(),
            panel_label: label.to_string(),
            gates,
            evaluation,
            scores,
            joint,
        })
    }

    /// `station` on `panel` over every sensor, with its gates and scores.
    pub fn evaluate(
        &self,
        station: &StationDesign,
        label: &str,
        panel: &DisplayPanel,
    ) -> Result<StationResult> {
        let mut merged = StationEvaluation {
            station_id: station.id.clone(),
            panel_id: panel.id.clone(),
            exposure_ms_at_unit_drive: Vec::new(),
            views: Vec::new(),
        };
        for index in 0..self.rigs.len() {
            let evaluation = self.evaluate_on_sensor(station, index, label, panel)?;
            merged
                .exposure_ms_at_unit_drive
                .extend(evaluation.exposure_ms_at_unit_drive);
            merged.views.extend(evaluation.views);
        }
        self.result(station, label, panel, merged)
    }
}

/// The poses a station document lists levels for: per sensor, the level target on the axis at
/// the bottom, the focus height and the top of its range, and the most tilted one near the focus
/// height.
fn named_poses(study: &Study, panel: &DisplayPanel) -> Result<Vec<DesignPose>> {
    let mut out: Vec<DesignPose> = Vec::new();
    for (index, sensor) in study.sensors.sensors.iter().enumerate() {
        let poses = study.sensor_poses(index, panel)?;
        let range = &sensor.working_range;
        for (z, tilt) in [
            (range.z_min_m, 0.0),
            (range.focus_m, 0.0),
            (range.z_max_m, 0.0),
            (range.focus_m, range.max_tilt_deg),
        ] {
            let nearest = poses
                .iter()
                .filter(|p| p.lateral_m < 1e-6 && (p.tilt_deg - tilt).abs() < 1e-6)
                .min_by(|a, b| (a.z_m - z).abs().total_cmp(&(b.z_m - z).abs()));
            if let Some(pose) = nearest
                && !out.iter().any(|p| p.id == pose.id)
            {
                out.push(pose.clone());
            }
        }
    }
    Ok(out)
}

/// Run the command.
pub fn run(args: StationDesignArgs) -> Result<()> {
    let eval_dir = args.out_dir.join("evaluations");
    fs::create_dir_all(&eval_dir)
        .with_context(|| format!("cannot create {}", eval_dir.display()))?;
    let mut sensors = match &args.sensors {
        Some(path) => read_json::<StudySensors>(path)?,
        None => StudySensors::three_sensors(),
    };
    apply_ranges(&mut sensors, &args.ranges)?;
    let mut rig_paths: Vec<(String, PathBuf)> = Vec::new();
    for arg in &args.rigs {
        let (id, path) = split_key(arg)?;
        if sensors.get(id).is_none() {
            bail!("unknown sensor `{id}` in --rig");
        }
        rig_paths.push((id.to_string(), PathBuf::from(path)));
    }
    let rigs = sensors
        .sensors
        .iter()
        .map(|s| {
            let path = rig_paths
                .iter()
                .find(|(id, _)| *id == s.id)
                .map(|(_, p)| p.as_path());
            load_rig(s, path)
        })
        .collect::<Result<Vec<_>>>()?;
    write_json(&args.out_dir.join("sensors.json"), &sensors)?;
    let study = Study {
        sensors,
        rigs,
        opts: DesignEvalOptions {
            noise_trials: args.trials.max(1),
            seed: args.seed,
            ..DesignEvalOptions::default()
        },
        poses: args.poses,
        eval_dir,
    };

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
    let mut results: Vec<StationResult> = Vec::new();
    for (label, panel) in &panels {
        for station in &stations {
            results.push(study.evaluate(station, label, panel)?);
        }
    }
    let sectors = match args.sector_patterns {
        Some(n) => Some(sector_study(&study, &results, &panels[0], n)?),
        None => None,
    };
    let laser = LaserFrameSpec::assumed_405nm_line();
    let md = summary_md(
        &study,
        &panels[0].1,
        &results,
        sectors.as_ref(),
        &laser,
        args.target_exposure_ms,
    )?;
    fs::write(args.out_dir.join("summary.md"), &md)?;
    println!("{md}");

    if !args.export.is_empty() {
        export(&study, &args, &results, &panels[0], &laser)?;
    }
    Ok(())
}

fn export(
    study: &Study,
    args: &StationDesignArgs,
    results: &[StationResult],
    (label, panel): &(String, DisplayPanel),
    laser: &LaserFrameSpec,
) -> Result<()> {
    let dir = args
        .export_dir
        .clone()
        .unwrap_or_else(|| args.out_dir.join("stations"));
    fs::create_dir_all(&dir)?;
    let poses = named_poses(study, panel)?;
    let reference = study.reference_sensor();
    let t = args.target_exposure_ms;
    for id in &args.export {
        let result = results
            .iter()
            .find(|r| r.station.id == *id && r.panel_label == *label)
            .with_context(|| format!("station `{id}` was not evaluated on `{label}`"))?;
        let drive = result.drive(reference, t);
        let mut exposures = Vec::new();
        for rig in &study.rigs {
            let exposure_ms = if rig.id == reference {
                t
            } else if drive > 0.0 {
                result.unit_exposure_ms(&rig.id) / drive
            } else {
                continue;
            };
            exposures.push(FrameExposure {
                rig: rig.id.clone(),
                frame: "target".into(),
                exposure_ms,
                gain: 1.0,
            });
            if rig.kind == RigKind::SixCamera {
                exposures.push(FrameExposure {
                    rig: rig.id.clone(),
                    frame: "laser".into(),
                    exposure_ms: laser.exposure_ms,
                    gain: laser.gain,
                });
            }
        }
        let mut assumptions = vec![
            "Ink reflectances, the cover's finish and its bonding are assumed; the cover's \
             thickness comes from calibration data."
                .to_string(),
            "f/4 lenses on the six- and three-camera rigs and f/8 on the long-range ring (its \
             nominal design), no bandpass filter, the IMX287 template's quantum efficiency and \
             full well; diffuser throughput 0.5, LED wall-plug efficiency 0.35 at 405 nm."
                .to_string(),
            format!(
                "Exposure of a rig: its brightest view (90th percentile of white ink plus glare) \
                 at {:.0} % of full well.",
                100.0 * study.opts.well_fill
            ),
            "Heights are from the plane of the entrance pupils; the housing-to-pupil offset of \
             the real rigs is unknown."
                .to_string(),
            "white_e and black_e are the diffuse signal of white and black ink; specular_e is \
             the mirror image of the station in the cover, added to both."
                .to_string(),
        ];
        assumptions.extend(laser_rows(result, study, panel, laser, t)?.1);
        let doc = station_document(
            &result.driven(reference, t),
            panel,
            &study.rigs,
            &poses,
            exposures,
            assumptions,
        );
        let path = dir.join(format!("{id}.json"));
        write_json(&path, &doc)?;
        eprintln!("station document: {}", path.display());
    }
    Ok(())
}
