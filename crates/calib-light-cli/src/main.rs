use std::fs;
use std::path::PathBuf;

use anyhow::{Context, Result, bail};
use calib_light_core::{
    CalibrationSetupItem, ObjectivePreset, OptimizationObjective, OptimizationTarget,
    OptimizationVariables, OptimizerAlgorithm, RenderOptions, SceneConfig, SensorTemplate,
    SuiteEvalRequest, SuiteThresholds, SystemOptimizationRequest, compare_layouts,
    evaluate_lighting_suite, evaluate_pose_sweep, get_preset, import_vision_calibration_json,
    list_presets, optimize_lighting_system, render_camera_image, sweep_to_csv,
};
use calib_light_eval::{evaluate_sweep_detectors, evaluate_synthetic_image};
use clap::{Parser, Subcommand, ValueEnum};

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
}

fn load_scene(path: &PathBuf) -> Result<SceneConfig> {
    let text = fs::read_to_string(path)
        .with_context(|| format!("failed to read scene {}", path.display()))?;
    serde_json::from_str(&text)
        .with_context(|| format!("failed to parse SceneConfig {}", path.display()))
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
}
