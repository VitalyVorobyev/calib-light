//! `cell` command: a station's light judged on the light field (the book's *Cell objective*
//! chapter). `validate` checks the predictor against etendue's rendered arms; `optimize`
//! searches the lights.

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
}

pub fn run(args: CellArgs) -> Result<()> {
    match args.command {
        CellCommand::Optimize(a) => crate::cell_optimize::run(a)?,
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
