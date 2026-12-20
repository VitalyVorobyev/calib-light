use std::fs;
use std::path::{Path, PathBuf};

use anyhow::{Context, Result, bail};
use calib_light_core::{
    AnnularStationDesign, CalibrationSetupItem, CandidateFamilyKind, ControlConstraints,
    ControlPolicy, ObjectivePreset, OptimizationObjective, OptimizationTarget,
    OptimizationVariables, OptimizerAlgorithm, QuadratureSpec, RadiosityConfig, ReflectorMaterial,
    RenderOptions, RigPriority, RigStationInput, SceneConfig, SensorTemplate,
    StationOptimizationRequest, SuiteEvalRequest, SuiteThresholds, SystemOptimizationRequest,
    ToolEnvelopeSpec, TransportBuildConfig, VolumeFieldSpec, build_hardware_replay_table,
    build_station_transport, combine_station_envelopes, compare_layouts,
    compare_policies_on_design, evaluate_lighting_suite, evaluate_pose_sweep,
    evaluate_volume_illumination_field, get_preset, import_vision_calibration_json,
    import_vision_calibration_path, list_presets, optimize_annular_station,
    optimize_lighting_system, render_camera_image, render_volume_illustration_png,
    render_volume_illustration_svg, sweep_to_csv,
};
use calib_light_eval::{
    CalibrationSolveConfig, evaluate_sweep_detectors, evaluate_synthetic_image,
    run_calibration_roundtrip, verify_station_detectors,
};
use clap::{Parser, Subcommand, ValueEnum};

mod cell;
mod cell_optimize;
mod cell_pitch;
mod station_check;
mod station_design;
mod station_design_sectors;
mod station_design_tables;
mod table_sizing;
mod volume_study;
mod volume_study_tables;

#[derive(Parser, Debug)]
#[command(
    name = "calib-light",
    version,
    about = "Headless CLI for CalibLight simulation and evaluation"
)]
struct Cli {
    #[command(subcommand)]
    command: Commands,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum SensorArg {
    Imx287,
    Imx265,
}

impl From<SensorArg> for SensorTemplate {
    fn from(value: SensorArg) -> Self {
        match value {
            SensorArg::Imx287 => SensorTemplate::Imx287,
            SensorArg::Imx265 => SensorTemplate::Imx265,
        }
    }
}

#[derive(Subcommand, Debug)]
enum Commands {
    /// List built-in public hardware presets.
    Presets,
    /// Write a built-in preset to a SceneConfig JSON file.
    DumpPreset {
        id: String,
        #[arg(short, long)]
        out: PathBuf,
    },
    /// Render a synthetic camera image (and optionally run detector evaluation).
    Render {
        scene: PathBuf,
        #[arg(long)]
        camera: Option<String>,
        #[arg(long)]
        out_png: PathBuf,
        #[arg(long, default_value_t = 2)]
        supersample: u8,
        #[arg(long)]
        eval_detector: bool,
    },
    /// Run a multi-pose sweep and export JSON / CSV results.
    Sweep {
        scene: PathBuf,
        #[arg(long)]
        out_json: Option<PathBuf>,
        #[arg(long)]
        out_csv: Option<PathBuf>,
        #[arg(long)]
        eval_detector: bool,
    },
    /// Compare two SceneConfig layouts over identical poses.
    Compare {
        baseline: PathBuf,
        candidate: PathBuf,
        #[arg(long)]
        out_json: Option<PathBuf>,
    },
    /// Import a vision-calibration export JSON into a SceneConfig starter file.
    ImportRig {
        export_json: PathBuf,
        #[arg(long, value_enum, default_value_t = SensorArg::Imx287)]
        sensor: SensorArg,
        #[arg(short, long)]
        out: PathBuf,
    },
    /// Evaluate one shared lighting scene across a list of preset IDs or scene JSON files.
    Suite {
        light_scene: PathBuf,
        /// Preset IDs or JSON paths (comma-separated or repeated).
        #[arg(long, value_delimiter = ',')]
        setups: Vec<String>,
        #[arg(long, default_value_t = true)]
        auto_expose: bool,
        #[arg(long)]
        exact: bool,
        #[arg(long)]
        out_json: Option<PathBuf>,
    },
    /// Optimize LED geometry, orientation (Rx/Ry/Rz), and beam angle for a scene.
    Optimize {
        scene: PathBuf,
        #[arg(long, default_value_t = 120)]
        max_evals: usize,
        #[arg(long)]
        out_scene: Option<PathBuf>,
    },
    /// Derive multi-rig 3D work volumes & mechanical station envelope from presets or vision-calibration JSONs.
    DeriveVolume {
        /// Primary preset IDs, SceneConfig JSONs, or vision-calibration export.json paths.
        #[arg(long, value_delimiter = ',', required = true)]
        rigs: Vec<String>,
        /// Optional secondary/advisory rigs (e.g. stereo_highres_cmount).
        #[arg(long, value_delimiter = ',')]
        secondary: Vec<String>,
        #[arg(long, default_value_t = 6.0)]
        clearance_mm: f64,
        #[arg(long, default_value_t = 2.0)]
        fov_margin_deg: f64,
        #[arg(long)]
        out: PathBuf,
    },
    /// Run full reproducible annular station study: work-volume derivation, family & policy
    /// optimization, convergence/radiosity check, 3D volumetric illustrations, detector & calibration round-trip.
    AnnularStudy {
        /// Primary preset IDs, SceneConfig JSONs, or vision-calibration export.json paths.
        #[arg(long, value_delimiter = ',')]
        rigs: Vec<String>,
        /// Optional secondary/advisory rigs (e.g. stereo_highres_cmount).
        #[arg(long, value_delimiter = ',')]
        secondary: Vec<String>,
        /// Primary LED wavelength (`nm`).
        #[arg(long, default_value_t = 405.0)]
        wavelength_nm: f64,
        /// Optional dual-bank secondary wavelength (`nm`, e.g. `525`).
        #[arg(long)]
        secondary_wavelength_nm: Option<f64>,
        /// Control policy (`uniform`, `static`, `adaptive`, `multi-shot`).
        #[arg(long, default_value = "static")]
        policy: String,
        #[arg(long, default_value_t = 18)]
        max_evals_per_family: usize,
        #[arg(long, default_value_t = 42)]
        seed: u64,
        #[arg(long)]
        radiosity: bool,
        #[arg(long, default_value_t = true)]
        verify_detectors: bool,
        #[arg(long, default_value_t = true)]
        verify_calibration: bool,
        #[arg(long)]
        out_dir: PathBuf,
    },
    /// Per-pose illumination study of station designs over the working volume (generic sensor
    /// and real rigs, E-Ink and RingGrid targets, mask policies), with ranking and figures.
    VolumeStudy(volume_study::VolumeStudyArgs),
    /// Sizing search of the flat sector table under the severity objective (radius, sectors,
    /// rings, trims, rotation), finalist sensitivity, detector check, recommended design.
    TableSizing(table_sizing::TableSizingArgs),
    /// One static light station for several sensors, each judged by the ring-grid detector on
    /// rendered images inside its own working range; ranks by the worst sensor and writes
    /// station documents.
    StationDesign(station_design::StationDesignArgs),
    /// A station's light judged analytically on the light field: validate the predictor against
    /// rendered arms, search the lights.
    Cell(cell::CellArgs),
    /// Run standalone synthetic calibration round-trip on a SceneConfig file.
    VerifyCalibration {
        scene: PathBuf,
        #[arg(long)]
        out: PathBuf,
    },
}

fn load_scene(path: &Path) -> Result<SceneConfig> {
    let text = fs::read_to_string(path)
        .with_context(|| format!("failed to read scene {}", path.display()))?;
    serde_json::from_str(&text)
        .with_context(|| format!("failed to parse SceneConfig {}", path.display()))
}

fn load_rig_input(spec: &str, priority: RigPriority) -> Result<RigStationInput> {
    if let Some(scene) = get_preset(spec) {
        return Ok(RigStationInput::from_scene(spec, &scene, priority));
    }
    let path = PathBuf::from(spec);
    if !path.exists() {
        bail!("unknown preset or missing file: {spec}");
    }
    let text = fs::read_to_string(&path)?;
    if let Ok(scene) = serde_json::from_str::<SceneConfig>(&text) {
        let id = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("scene")
            .to_string();
        return Ok(RigStationInput::from_scene(id, &scene, priority));
    }
    let imported = import_vision_calibration_path(&path, SensorTemplate::Imx287, false)?;
    let fallback_scene = get_preset("tricam_compact_rig").context("default preset missing")?;
    let target = imported.inferred_target.unwrap_or(fallback_scene.target);
    let label = format!("rig_{}cam", imported.rig.cameras.len());
    Ok(RigStationInput {
        id: label.clone(),
        name: format!(
            "{} ({} cams)",
            imported.rig.name,
            imported.rig.cameras.len()
        ),
        priority,
        weight: 1.0,
        rig: imported.rig,
        target,
        poses: imported.poses,
        target_origin_offset_m: [0.0, 0.0, 0.0],
        station_se3_rig_override: None,
        canonicalize_rig: true,
        tool: ToolEnvelopeSpec::default(),
    })
}

fn run(cli: Cli) -> Result<()> {
    match cli.command {
        Commands::Presets => {
            for p in list_presets() {
                println!("{}\t({} cams)\t{}", p.id, p.camera_count, p.name);
            }
        }
        Commands::DumpPreset { id, out } => {
            let scene = get_preset(&id).with_context(|| format!("unknown preset '{id}'"))?;
            let json = serde_json::to_string_pretty(&scene)?;
            fs::write(&out, json)?;
            println!("Wrote preset '{id}' to {}", out.display());
        }
        Commands::Render {
            scene,
            camera,
            out_png,
            supersample,
            eval_detector,
        } => {
            let cfg = load_scene(&scene)?;
            let cam = match camera {
                Some(cid) => cfg
                    .rig
                    .cameras
                    .iter()
                    .find(|c| c.id == cid)
                    .with_context(|| format!("camera '{cid}' not found"))?,
                None => cfg.rig.cameras.first().context("rig has zero cameras")?,
            };
            let compiled = cfg.target.pattern.compile()?;
            let opts = RenderOptions {
                supersample,
                ..RenderOptions::default()
            };
            let synth = render_camera_image(&cfg, &compiled, cam, &cfg.active_pose, &opts)?;
            synth.to_gray_image().save(&out_png)?;
            println!(
                "Rendered {}x{} ({}) -> white={:.1} DN, black={:.1} DN, contrast={:.3}, glare_p95={:.3}, sat={:.3}",
                synth.width,
                synth.height,
                cam.id,
                synth.metrics.white_mean_dn,
                synth.metrics.black_mean_dn,
                synth.metrics.michelson_contrast,
                synth.metrics.p95_glare_fraction,
                synth.metrics.saturated_fraction
            );
            if eval_detector {
                let rep = evaluate_synthetic_image(&synth, &cfg.target.pattern)?;
                println!(
                    "Detector {}: {}/{} ({:.1}%), rms={:.3} px, p95={:.3} px, bias=({:.3}, {:.3}) px",
                    rep.detector_name,
                    rep.matched_count,
                    rep.expected_visible_count,
                    rep.detection_rate * 100.0,
                    rep.rms_error_px,
                    rep.p95_error_px,
                    rep.mean_bias_px[0],
                    rep.mean_bias_px[1]
                );
            }
        }
        Commands::Sweep {
            scene,
            out_json,
            out_csv,
            eval_detector,
        } => {
            let cfg = load_scene(&scene)?;
            let opts = RenderOptions {
                supersample: 1,
                ..RenderOptions::default()
            };
            let sweep = evaluate_pose_sweep(&cfg, 24, 24, &opts)?;
            let det = if eval_detector {
                Some(evaluate_sweep_detectors(&cfg, &sweep, &opts)?)
            } else {
                None
            };
            println!(
                "Sweep: {} poses x {} cams | power={:.2} W | worst_unif={:.3} | worst_contrast={:.3} | worst_glare_p95={:.3} | worst_sat={:.3}",
                sweep.summary.pose_count,
                sweep.summary.camera_count,
                sweep.summary.total_optical_power_w,
                sweep.summary.worst_uniformity_min_over_max,
                sweep.summary.worst_contrast,
                sweep.summary.worst_glare_p95,
                sweep.summary.worst_saturation
            );
            if let Some(d) = &det {
                println!(
                    "Detector sweep: worst_rate={:.1}%, worst_rms={:?} px",
                    d.worst_detection_rate * 100.0,
                    d.worst_rms_error_px
                );
            }
            if let Some(p) = out_json {
                let payload = serde_json::json!({ "sweep": sweep, "detector_summary": det });
                fs::write(&p, serde_json::to_string_pretty(&payload)?)?;
            }
            if let Some(p) = out_csv {
                fs::write(&p, sweep_to_csv(&sweep))?;
            }
        }
        Commands::Compare {
            baseline,
            candidate,
            out_json,
        } => {
            let base = load_scene(&baseline)?;
            let cand = load_scene(&candidate)?;
            let opts = RenderOptions {
                supersample: 1,
                ..RenderOptions::default()
            };
            let cmp = compare_layouts(&base, &cand, 24, 24, &opts)?;
            println!(
                "Compare A ({:.2} W) vs B ({:.2} W, matched={}): delta_worst_contrast={:+.4}, delta_worst_unif={:+.4}, delta_worst_glare={:+.4}",
                cmp.deltas.total_power_a_w,
                cmp.deltas.total_power_b_w,
                cmp.deltas.power_matched,
                cmp.deltas.delta_worst_contrast,
                cmp.deltas.delta_worst_uniformity,
                cmp.deltas.delta_worst_glare_p95
            );
            if let Some(p) = out_json {
                fs::write(&p, serde_json::to_string_pretty(&cmp)?)?;
            }
        }
        Commands::ImportRig {
            export_json,
            sensor,
            out,
        } => {
            let text = fs::read_to_string(&export_json)?;
            let imported = import_vision_calibration_json(&text, sensor.into())?;
            let mut scene = get_preset("upward_eink_mono").context("default preset missing")?;
            scene.name = imported.rig.name.clone();
            scene.rig = imported.rig;
            if let Some(first) = imported.poses.first() {
                scene.active_pose = first.pose;
                scene.pose_sweep = calib_light_core::PoseSweepConfig::Explicit {
                    poses: imported.poses,
                };
            }
            fs::write(&out, serde_json::to_string_pretty(&scene)?)?;
            for w in imported.warnings {
                eprintln!("warning: {w}");
            }
            println!("Imported rig into {}", out.display());
        }
        Commands::Suite {
            light_scene,
            setups,
            auto_expose,
            exact,
            out_json,
        } => {
            let light_cfg = load_scene(&light_scene)?;
            let ids = if setups.is_empty() {
                list_presets().into_iter().map(|p| p.id).collect()
            } else {
                setups
            };
            let mut items = Vec::with_capacity(ids.len());
            for id in ids {
                let sc = match get_preset(&id) {
                    Some(p) => p,
                    None => load_scene(&PathBuf::from(&id))?,
                };
                items.push(CalibrationSetupItem {
                    id: id.clone(),
                    name: sc.name.clone(),
                    weight: 1.0,
                    enabled: true,
                    scene: sc,
                });
            }
            let res = evaluate_lighting_suite(&SuiteEvalRequest {
                setups: items,
                shared_lighting: light_cfg.lighting,
                auto_expose_per_device: auto_expose,
                target_white_fraction: 0.70,
                use_exact_render: exact,
                thresholds: SuiteThresholds::default(),
            })?;
            println!(
                "Fleet Score: {:.1}/100 | Passing: {}/{} | Worst setup: {} | Worst contrast: {:.1}% | Worst glare: {:.1}%",
                res.fleet_score_0_100,
                res.passing_setups,
                res.total_setups,
                res.worst_setup_name,
                res.worst_contrast * 100.0,
                res.worst_glare_p95 * 100.0,
            );
            if let Some(p) = out_json {
                fs::write(&p, serde_json::to_string_pretty(&res)?)?;
            }
        }
        Commands::Optimize {
            scene,
            max_evals,
            out_scene,
        } => {
            let mut cfg = load_scene(&scene)?;
            let res = optimize_lighting_system(&SystemOptimizationRequest {
                target: OptimizationTarget::SingleScene {
                    scene: Box::new(cfg.clone()),
                    auto_expose: false,
                },
                objective: OptimizationObjective::from_preset(ObjectivePreset::Balanced),
                variables: OptimizationVariables {
                    radius_m: Some([0.05, 0.25]),
                    z_m: Some([-0.02, 0.12]),
                    fwhm_deg: Some([20.0, 120.0]),
                    tilt_ry_deg: Some([-45.0, 45.0]),
                    rotate_rz_deg: Some([-45.0, 45.0]),
                    ..OptimizationVariables::default()
                },
                algorithm: OptimizerAlgorithm::HybridGlobalLocal,
                max_evaluations: max_evals,
                seed: 42,
            })?;
            println!(
                "Optimized in {} evals ({} ms): score {:.1} -> {:.1} | contrast {:.1}% -> {:.1}% | glare {:.1}% -> {:.1}%",
                res.evaluations_run,
                res.elapsed_ms,
                res.before_metrics.score_0_100,
                res.after_metrics.score_0_100,
                res.before_metrics.worst_contrast * 100.0,
                res.after_metrics.worst_contrast * 100.0,
                res.before_metrics.worst_glare_p95 * 100.0,
                res.after_metrics.worst_glare_p95 * 100.0,
            );
            if let Some(p) = out_scene {
                cfg.lighting = res.optimized_lighting;
                fs::write(&p, serde_json::to_string_pretty(&cfg)?)?;
            }
        }
        Commands::DeriveVolume {
            rigs,
            secondary,
            clearance_mm,
            fov_margin_deg,
            out,
        } => {
            let mut inputs = Vec::new();
            for s in &rigs {
                inputs.push(load_rig_input(s, RigPriority::PrimaryHard)?);
            }
            for s in &secondary {
                inputs.push(load_rig_input(s, RigPriority::SecondarySoft)?);
            }
            let env = combine_station_envelopes(&inputs, clearance_mm * 1e-3, fov_margin_deg)?;
            for rv in &env.rigs {
                println!(
                    "Rig {} ({:?}): {} cams, ring_r={:.1} mm, conv={:.1}°, {} poses, Z=[{:.1}, {:.1}] mm, tilt=[{:.1}, {:.1}]°",
                    rv.rig_id,
                    rv.priority,
                    rv.canonical_rig.cameras.len(),
                    rv.ring_radius_mean_m * 1000.0,
                    rv.convergence_deg_mean,
                    rv.pose_stats.pose_count,
                    rv.pose_stats.z_min_m * 1000.0,
                    rv.pose_stats.z_max_m * 1000.0,
                    rv.pose_stats.tilt_min_deg,
                    rv.pose_stats.tilt_max_deg
                );
            }
            if let Some(parent) = out.parent() {
                fs::create_dir_all(parent)?;
            }
            fs::write(&out, serde_json::to_string_pretty(&env)?)?;
            println!("Saved derived work volume to {}", out.display());
        }
        Commands::AnnularStudy {
            rigs,
            secondary,
            wavelength_nm,
            secondary_wavelength_nm,
            policy,
            max_evals_per_family,
            seed,
            radiosity,
            verify_detectors,
            verify_calibration,
            out_dir,
        } => {
            fs::create_dir_all(&out_dir)?;
            let rig_specs = if rigs.is_empty() {
                vec![
                    "tricam_compact_rig".to_string(),
                    "scheimpflug_hex_rig".to_string(),
                ]
            } else {
                rigs
            };
            let mut inputs = Vec::new();
            for s in &rig_specs {
                inputs.push(load_rig_input(s, RigPriority::PrimaryHard)?);
            }
            for s in &secondary {
                inputs.push(load_rig_input(s, RigPriority::SecondarySoft)?);
            }
            let envelope = combine_station_envelopes(&inputs, 0.006, 2.0)?;
            fs::write(
                out_dir.join("derived_work_volume.json"),
                serde_json::to_string_pretty(&envelope)?,
            )?;

            let constraints = ControlConstraints {
                min_diffuse_well_fraction: 0.18,
                min_michelson_contrast: 0.35,
                max_glare_ratio_gamma: 0.25,
                max_well_fraction: 0.90,
                max_optical_power_w: 24.0,
                max_electrical_power_w: 75.0,
                exposure_bounds_ms: [0.2, 25.0],
                ..ControlConstraints::default()
            };
            let chosen_policy = match policy.to_ascii_lowercase().as_str() {
                "uniform" => ControlPolicy::Uniform,
                "static" => ControlPolicy::Static,
                "adaptive" => ControlPolicy::Adaptive,
                "multi-shot" | "multi_shot" | "multishot" => ControlPolicy::MultiShot {
                    max_shots: 2,
                    max_sequence_energy_j: 2.5,
                    max_sequence_time_ms: 50.0,
                    settle_time_ms: 1.5,
                },
                "sector-mask" | "sector_mask" => ControlPolicy::SectorMask {
                    margin_deg: 15.0,
                    min_on_fraction: 0.25,
                },
                other => {
                    bail!(
                        "unknown policy '{other}' \
                         (expected uniform|static|adaptive|multi-shot|sector-mask)"
                    )
                }
            };
            let rad_cfg = RadiosityConfig {
                enabled: radiosity,
                ..RadiosityConfig::default()
            };
            let opt_req = StationOptimizationRequest {
                envelope: envelope.clone(),
                rig_inputs: inputs.clone(),
                candidate_families: CandidateFamilyKind::all(),
                materials: ReflectorMaterial::all_presets(),
                policy: chosen_policy,
                constraints: constraints.clone(),
                wavelength_nm,
                secondary_wavelength_nm,
                n_sectors: 8,
                flat_table_n_rings: 2,
                max_evaluations_per_family: max_evals_per_family,
                seed,
                radiosity: rad_cfg,
                verify_finalists: 2,
                include_secondary_rigs_in_control: false,
                require_zero_direct_pupil_sight: true,
            };

            let opt_res = optimize_annular_station(&opt_req, None)?;
            println!(
                "Station study complete: {} evals ({} feasible) in {} ms",
                opt_res.evaluations_run, opt_res.feasible_candidates_found, opt_res.elapsed_ms
            );
            for f in &opt_res.finalists {
                let hv = &f.control_solution.heldout_validation;
                println!(
                    "  #{} {} ({}): feas={}, glare_ratio={:.3}, contrast={:.3}, P_elec={:.2}W, eta_opt={:.1}%, conv_diff={:.2}%",
                    f.rank,
                    f.design.family.family_label(),
                    f.design.material.id,
                    f.control_solution.quantized_feasible,
                    hv.worst_glare_ratio,
                    hv.min_contrast,
                    f.electrical_power_w,
                    f.optical_throughput * 100.0,
                    f.convergence.diffuse_rel_delta_2_to_3 * 100.0
                );
            }

            let mut policy_cmp = Vec::new();
            let mut detector_reports = Vec::new();
            let mut calib_reports = Vec::new();
            let mut replay_table = None;

            if let Some(best) = opt_res.finalists.first() {
                policy_cmp = compare_policies_on_design(
                    &best.design,
                    &envelope,
                    &inputs,
                    &constraints,
                    rad_cfg,
                )?;
                let mut primary_inp = inputs[0].clone();
                primary_inp.rig = envelope.rigs[0].canonical_rig.clone();
                primary_inp.poses = envelope.rigs[0].canonical_poses.clone();
                primary_inp.target_origin_offset_m = [0.0; 3];
                primary_inp.canonicalize_rig = false;

                let all_idx: Vec<usize> = (0..primary_inp.poses.len()).collect();
                let tr = build_station_transport(
                    &best.design,
                    Some(QuadratureSpec::medium()),
                    &[(&primary_inp, all_idx.as_slice())],
                    &TransportBuildConfig {
                        radiosity: rad_cfg,
                        ..TransportBuildConfig::default()
                    },
                );
                let drives = best
                    .control_solution
                    .per_pose_commands
                    .first()
                    .and_then(|p| p.shots.first())
                    .map(|s| s.quantized_drives.clone())
                    .unwrap_or_else(|| vec![0.5; tr.linear_model.n_channels()]);

                let vol_field = evaluate_volume_illumination_field(
                    &best.design,
                    &tr,
                    &drives,
                    &envelope,
                    &primary_inp.target.material,
                    &VolumeFieldSpec::default(),
                );
                let svg = render_volume_illustration_svg(&vol_field, &best.design, &envelope);
                let png = render_volume_illustration_png(&vol_field, &best.design, &envelope);
                fs::write(out_dir.join("volume_finalist.svg"), svg)?;
                png.save(out_dir.join("volume_finalist.png"))?;

                replay_table = Some(build_hardware_replay_table(
                    &best.design,
                    &best.control_solution,
                    &constraints,
                    0.5,
                    2.5,
                    false,
                ));

                if let Some(dir_ref) = opt_res
                    .finalists
                    .iter()
                    .find(|f| f.family == CandidateFamilyKind::DirectRingReference)
                {
                    let tr_d = build_station_transport(
                        &dir_ref.design,
                        Some(QuadratureSpec::coarse()),
                        &[(&primary_inp, all_idx.as_slice())],
                        &TransportBuildConfig::default(),
                    );
                    let d_drives = dir_ref
                        .control_solution
                        .per_pose_commands
                        .first()
                        .and_then(|p| p.shots.first())
                        .map(|s| s.quantized_drives.clone())
                        .unwrap_or_else(|| vec![0.5; tr_d.linear_model.n_channels()]);
                    let vf_d = evaluate_volume_illumination_field(
                        &dir_ref.design,
                        &tr_d,
                        &d_drives,
                        &envelope,
                        &primary_inp.target.material,
                        &VolumeFieldSpec::default(),
                    );
                    fs::write(
                        out_dir.join("volume_direct_ref.svg"),
                        render_volume_illustration_svg(&vf_d, &dir_ref.design, &envelope),
                    )?;
                    render_volume_illustration_png(&vf_d, &dir_ref.design, &envelope)
                        .save(out_dir.join("volume_direct_ref.png"))?;
                }

                if verify_detectors {
                    for (ri, rv) in envelope.rigs.iter().enumerate() {
                        if rv.priority != RigPriority::PrimaryHard {
                            continue;
                        }
                        let mut rig_in = inputs[ri].clone();
                        rig_in.rig = rv.canonical_rig.clone();
                        rig_in.poses = rv.canonical_poses.clone();
                        rig_in.target_origin_offset_m = [0.0; 3];
                        rig_in.canonicalize_rig = false;
                        let pose_sub: Vec<usize> = rv
                            .split
                            .coarse_opt_indices
                            .iter()
                            .copied()
                            .take(5)
                            .collect();
                        let tr_r = build_station_transport(
                            &best.design,
                            Some(QuadratureSpec::coarse()),
                            &[(&rig_in, pose_sub.as_slice())],
                            &TransportBuildConfig::default(),
                        );
                        let det_rep = verify_station_detectors(
                            &rig_in,
                            &best.design,
                            &tr_r,
                            &best.control_solution,
                            &pose_sub,
                            &RenderOptions {
                                supersample: 1,
                                add_noise: true,
                                seed,
                                apply_psf: true,
                                apply_cover_parallax: false,
                            },
                            1,
                        )?;
                        println!(
                            "  Detector [{}]: completeness={:.1}%, rms={:.3} px, p95={:.3} px, bias=({:.3},{:.3})",
                            rv.rig_id,
                            det_rep.overall_completeness * 100.0,
                            det_rep.overall_rms_error_px,
                            det_rep.overall_p95_error_px,
                            det_rep.mean_bias_px[0],
                            det_rep.mean_bias_px[1]
                        );
                        if verify_calibration && !det_rep.observation_bundle.observations.is_empty()
                        {
                            let n_sub = pose_sub.len();
                            let split_k = (n_sub * 3 / 4).max(1).min(n_sub);
                            let cal_rep = run_calibration_roundtrip(
                                &det_rep.observation_bundle,
                                &rig_in.rig,
                                &rig_in.poses,
                                &pose_sub[..split_k],
                                &pose_sub[split_k..],
                                &CalibrationSolveConfig {
                                    max_iters: 12,
                                    ..CalibrationSolveConfig::default()
                                },
                            )?;
                            println!(
                                "  Calibration [{}]: train_rms={:.3} px, heldout_rms={:.3} px, dfocal={:.2} px, drot={:.3}°",
                                rv.rig_id,
                                cal_rep.train_reproj_rms_px,
                                cal_rep.heldout_reproj_rms_px,
                                cal_rep.max_focal_err_px,
                                cal_rep.max_rel_rot_err_deg
                            );
                            calib_reports.push(cal_rep);
                        }
                        detector_reports.push(det_rep);
                    }
                }
            }

            let mut csv = String::from(
                "rank,family,material,feasible,worst_glare_ratio,min_contrast,electrical_w,optical_w,throughput,capture_ms,conv_diffuse_delta,conv_glare_delta\n",
            );
            for f in &opt_res.finalists {
                let hv = &f.control_solution.heldout_validation;
                csv.push_str(&format!(
                    "{},{},{},{},{:.5},{:.5},{:.3},{:.3},{:.5},{:.3},{:.5},{:.5}\n",
                    f.rank,
                    f.design.family.family_label(),
                    f.design.material.id,
                    f.control_solution.quantized_feasible,
                    hv.worst_glare_ratio,
                    hv.min_contrast,
                    f.electrical_power_w,
                    f.optical_power_w,
                    f.optical_throughput,
                    f.capture_time_ms,
                    f.convergence.diffuse_rel_delta_2_to_3,
                    f.convergence.glare_rel_delta_2_to_3,
                ));
            }
            fs::write(out_dir.join("comparison.csv"), csv)?;
            let mut p_csv = String::from(
                "policy,feasible,worst_glare_ratio,min_contrast,min_diffuse_wf,electrical_w,capture_ms\n",
            );
            for p in &policy_cmp {
                let p_name = p.policy.label();
                let hv = &p.heldout_validation;
                p_csv.push_str(&format!(
                    "{},{},{:.5},{:.5},{:.5},{:.3},{:.3}\n",
                    p_name,
                    p.quantized_feasible,
                    hv.worst_glare_ratio,
                    hv.min_contrast,
                    hv.min_diffuse_well_fraction,
                    hv.total_electrical_power_w,
                    hv.total_capture_time_ms
                ));
            }
            fs::write(out_dir.join("policy_comparison.csv"), p_csv)?;
            if let Some(rt) = &replay_table {
                fs::write(
                    out_dir.join("hardware_replay_dryrun.json"),
                    serde_json::to_string_pretty(rt)?,
                )?;
            }
            let study_payload = serde_json::json!({
                "seed": seed,
                "wavelength_nm": wavelength_nm,
                "secondary_wavelength_nm": secondary_wavelength_nm,
                "constraints": constraints,
                "optimization": opt_res,
                "policy_comparison": policy_cmp,
                "detector_reports": detector_reports,
                "calibration_reports": calib_reports,
            });
            fs::write(
                out_dir.join("study_report.json"),
                serde_json::to_string_pretty(&study_payload)?,
            )?;
            println!("Wrote annular study outputs to {}", out_dir.display());
        }
        Commands::VolumeStudy(args) => volume_study::run(args)?,
        Commands::TableSizing(args) => table_sizing::run(args)?,
        Commands::StationDesign(args) => station_design::run(args)?,
        Commands::Cell(args) => cell::run(args)?,
        Commands::VerifyCalibration { scene, out } => {
            let cfg = load_scene(&scene)?;
            let rig_in = RigStationInput::from_scene("scene", &cfg, RigPriority::PrimaryHard);
            let design = AnnularStationDesign::default();
            let all_idx: Vec<usize> = (0..rig_in.poses.len()).collect();
            let tr = build_station_transport(
                &design,
                Some(QuadratureSpec::coarse()),
                &[(&rig_in, all_idx.as_slice())],
                &TransportBuildConfig::default(),
            );
            let sol = calib_light_core::solve_station_control(
                &design,
                &tr.linear_model,
                &ControlPolicy::Static,
                &ControlConstraints::default(),
                &all_idx,
                &[],
                false,
            )?;
            let det = verify_station_detectors(
                &rig_in,
                &design,
                &tr,
                &sol,
                &all_idx,
                &RenderOptions {
                    supersample: 1,
                    add_noise: false,
                    seed: 42,
                    apply_psf: true,
                    apply_cover_parallax: false,
                },
                1,
            )?;
            let split_k = (all_idx.len() * 3 / 4).max(1);
            let cal = run_calibration_roundtrip(
                &det.observation_bundle,
                &rig_in.rig,
                &rig_in.poses,
                &all_idx[..split_k],
                &all_idx[split_k..],
                &CalibrationSolveConfig::default(),
            )?;
            fs::write(&out, serde_json::to_string_pretty(&cal)?)?;
            println!(
                "Calibration round-trip: train_rms={:.4} px, heldout_rms={:.4} px",
                cal.train_reproj_rms_px, cal.heldout_reproj_rms_px
            );
        }
    }
    if false {
        bail!("unreachable");
    }
    Ok(())
}

fn main() -> Result<()> {
    run(Cli::parse())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cli_dump_render_and_sweep_smoke() {
        let dir = std::env::temp_dir().join("calib_light_cli_smoke");
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        let scene_path = dir.join("scene.json");
        let png_path = dir.join("out.png");
        let csv_path = dir.join("sweep.csv");

        run(Cli {
            command: Commands::DumpPreset {
                id: "upward_eink_mono".into(),
                out: scene_path.clone(),
            },
        })
        .unwrap();

        run(Cli {
            command: Commands::Render {
                scene: scene_path.clone(),
                camera: None,
                out_png: png_path.clone(),
                supersample: 1,
                eval_detector: true,
            },
        })
        .unwrap();
        assert!(png_path.exists());

        // Shrink sweep in scene.json for fast CLI smoke test
        let mut cfg = load_scene(&scene_path).unwrap();
        cfg.rig.cameras[0].width_px = 120;
        cfg.rig.cameras[0].height_px = 90;
        cfg.rig.cameras[0].fx = 190.0;
        cfg.rig.cameras[0].fy = 190.0;
        cfg.rig.cameras[0].cx = 60.0;
        cfg.rig.cameras[0].cy = 45.0;
        cfg.pose_sweep = calib_light_core::PoseSweepConfig::Explicit {
            poses: vec![calib_light_core::NamedPose {
                name: "p0".into(),
                pose: cfg.active_pose,
            }],
        };
        fs::write(&scene_path, serde_json::to_string(&cfg).unwrap()).unwrap();

        run(Cli {
            command: Commands::Sweep {
                scene: scene_path,
                out_json: None,
                out_csv: Some(csv_path.clone()),
                eval_detector: false,
            },
        })
        .unwrap();
        assert!(csv_path.exists());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn cli_derive_volume_and_annular_study_smoke() {
        let dir = std::env::temp_dir().join("calib_light_cli_station_smoke");
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        let vol_json = dir.join("work_volume.json");
        run(Cli {
            command: Commands::DeriveVolume {
                rigs: vec!["tricam_compact_rig".into()],
                secondary: vec!["stereo_highres_cmount".into()],
                clearance_mm: 6.0,
                fov_margin_deg: 2.0,
                out: vol_json.clone(),
            },
        })
        .unwrap();
        assert!(vol_json.exists());

        let study_dir = dir.join("study");
        run(Cli {
            command: Commands::AnnularStudy {
                rigs: vec!["tricam_compact_rig".into()],
                secondary: vec![],
                wavelength_nm: 405.0,
                secondary_wavelength_nm: None,
                policy: "static".into(),
                max_evals_per_family: 2,
                seed: 42,
                radiosity: false,
                verify_detectors: false,
                verify_calibration: false,
                out_dir: study_dir.clone(),
            },
        })
        .unwrap();
        assert!(study_dir.join("study_report.json").exists());
        assert!(study_dir.join("comparison.csv").exists());
        assert!(study_dir.join("volume_finalist.svg").exists());
        assert!(study_dir.join("volume_finalist.png").exists());
        let _ = fs::remove_dir_all(&dir);
    }
}
