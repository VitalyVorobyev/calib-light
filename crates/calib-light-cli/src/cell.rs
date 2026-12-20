//! `cell` command: a station's light judged on the light field (the book's *Cell objective*
//! chapter). `validate` checks the predictor against etendue's rendered arms; `optimize`
//! searches the lights; `pitch` tabulates the yield for other marker pitches; `markers` writes
//! every marker's figures.

use std::fs;
use std::path::PathBuf;
use std::time::Instant;

use anyhow::{Context, Result};
use calib_light_core::cell::validate::{ValidationManifest, fit_kappa, report, run_arm};
use clap::{Args, Subcommand};

/// Arguments of `calib-light cell`.
#[derive(Debug, Clone, Args)]
pub struct CellArgs {
    #[command(subcommand)]
    pub command: CellCommand,
}

#[derive(Debug, Clone, Subcommand)]
pub enum CellCommand {
    /// The predictor against etendue's rendered arms: levels, contrast, yield, centre precision
    /// and ranking per rig, one global detector efficiency κ.
    Validate {
        /// The manifest of arms (JSON `{"arms": [...]}`; a local file).
        #[arg(long)]
        manifest: PathBuf,
        /// Radiosity patches per side of the enclosure's longest edge.
        #[arg(long, default_value_t = 16)]
        divisions: usize,
        /// Detector efficiency κ against the Cramér–Rao bound (default: fitted, one global value).
        #[arg(long)]
        kappa: Option<f64>,
        /// Write the per-arm results (JSON) here.
        #[arg(long)]
        out: Option<PathBuf>,
    },
    /// The free light search on the validated objective (yield and centre noise; the structure
    /// term is a diagnostic only), ranked finalists written as station documents.
    Optimize(crate::cell_optimize::OptimizeArgs),
    /// The share and number of markers found per view and the centre noise for other marker
    /// pitches of the same display area, over each rig's full pose plan with its own light.
    Pitch(crate::cell_pitch::PitchArgs),
    /// Every marker of every view of an etendue station as the predictor sees it (levels, veil
    /// and its step, blur, foreshortening, mirror images, bound, decoding chance), as JSON: for
    /// fitting the yield against a rendered dataset of the same station.
    Markers {
        #[arg(long)]
        scene: PathBuf,
        #[arg(long)]
        scenario: PathBuf,
        #[arg(long)]
        photometric: PathBuf,
        #[arg(long)]
        robot_meshes: Option<PathBuf>,
        #[arg(long, default_value_t = 16)]
        divisions: usize,
        #[arg(long)]
        out: PathBuf,
    },
}

pub fn run(args: CellArgs) -> Result<()> {
    match args.command {
        CellCommand::Optimize(a) => crate::cell_optimize::run(a)?,
        CellCommand::Pitch(a) => crate::cell_pitch::run(a)?,
        CellCommand::Markers {
            scene,
            scenario,
            photometric,
            robot_meshes,
            divisions,
            out,
        } => {
            use calib_light_core::cell::plan::{height_m, tilt_deg};
            use calib_light_core::cell::{
                SolveOptions, SolvedCell, ViewOptions, import_station, predict_volume,
            };
            let st = import_station(&scene, &scenario, &photometric, robot_meshes.as_deref())?;
            let cell = SolvedCell::new(&st.cell, SolveOptions { divisions })?;
            let options = ViewOptions {
                structure: false,
                per_marker: true,
                ..ViewOptions::default()
            };
            let views = predict_volume(
                &cell,
                &st.cameras,
                &st.target,
                &st.poses,
                st.wavelength_nm,
                &options,
            );
            let rows: Vec<serde_json::Value> = views
                .iter()
                .map(|v| {
                    serde_json::json!({
                        "pose": v.pose,
                        "camera": v.prediction.camera,
                        "height_m": height_m(&st.poses[v.pose]),
                        "tilt_deg": tilt_deg(&st.poses[v.pose]),
                        "exposure_ms": v.prediction.exposure_ms,
                        "expected_found": v.prediction.expected_found,
                        "whole": v.prediction.whole,
                        "markers": v.prediction.markers,
                    })
                })
                .collect();
            fs::write(&out, serde_json::to_string(&rows)?)?;
            println!("{} views written", rows.len());
        }
        CellCommand::Validate {
            manifest,
            divisions,
            kappa,
            out,
        } => {
            let text = fs::read_to_string(&manifest)
                .with_context(|| format!("reading {}", manifest.display()))?;
            let manifest: ValidationManifest = serde_json::from_str(&text)?;
            let start = Instant::now();
            let results = manifest
                .arms
                .iter()
                .map(|a| run_arm(a, divisions, 1.0))
                .collect::<Result<Vec<_>, _>>()?;
            let kappa = kappa.unwrap_or_else(|| fit_kappa(&results));
            println!("{}", report(&results, kappa));
            for r in &results {
                for n in &r.notes {
                    println!("note ({} {}): {n}", r.rig, r.arm);
                }
            }
            println!(
                "{} arms in {:.1} s",
                results.len(),
                start.elapsed().as_secs_f64()
            );
            if let Some(out) = out {
                fs::write(&out, serde_json::to_string_pretty(&results)?)?;
            }
        }
    }
    Ok(())
}
