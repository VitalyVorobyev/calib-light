//! `calib-light cell optimize`: the free light search on the validated objective, for one or
//! several rigs served by one station, against the known arms on the same predictor.

use std::fs;
use std::path::PathBuf;

use anyhow::{Context, Result, bail};
use calib_light_core::cell::export::cell_station_document;
use calib_light_core::cell::import_station;
use calib_light_core::cell::search::{
    Judged, SearchOptions, SearchResult, SearchRig, cells_for, judge, search,
};
use calib_light_core::cell::validate::ValidationManifest;
use clap::Args;

/// Arguments of `calib-light cell optimize`.
#[derive(Debug, Clone, Args)]
pub struct OptimizeArgs {
    /// The manifest of arms (as for `validate`): it gives each rig's cameras, target, poses and
    /// base cell, and the known arms to compare with.
    #[arg(long)]
    pub manifest: PathBuf,
    /// Rigs the one station serves (comma separated, as named in the manifest).
    #[arg(long, value_delimiter = ',', required = true)]
    pub rigs: Vec<String>,
    /// The arm whose enclosure, kit and robot are the base (kept as given).
    #[arg(long, default_value = "B90")]
    pub base_arm: String,
    #[arg(long, default_value_t = 1536)]
    pub samples: usize,
    #[arg(long, default_value_t = 8)]
    pub polishes: usize,
    #[arg(long, default_value_t = 400)]
    pub polish_evals: usize,
    #[arg(long, default_value_t = 29)]
    pub seed: u64,
    /// Electrical power cap (W).
    #[arg(long, default_value_t = 60.0)]
    pub power_cap_w: f64,
    /// Veil ceiling (DN, median over views; soft).
    #[arg(long, default_value_t = 25.0)]
    pub veil_max_dn: f64,
    #[arg(long, default_value_t = 5)]
    pub finalists: usize,
    /// Earlier results (`*_search.json`, comma separated) whose finalists the search also
    /// starts from: the single rigs' winners for a station serving them all.
    #[arg(long, value_delimiter = ',')]
    pub start_from: Vec<PathBuf>,
    /// Write the finalists' station documents and the result (JSON) here.
    #[arg(long)]
    pub out: PathBuf,
}

const OBJECTIVE_NOTE: &str = "Objective: expected yield of whole markers and the noise part of the centre \
error (kappa x Cramer-Rao), worst rig first; no glare (with a 10 mm margin), saturation limit (judged with a 10 % drive margin), \
veil ceiling (soft), power cap, keep-outs. The structure column is a diagnostic only: it is NOT in the objective (about twice too large \
on the white cells, wrong for the white kit). Kit and robot finishes are kept as given in the base cell: \
the predictor mis-ranks a white kit, so they are not searched.";

fn row(label: &str, j: &Judged) -> String {
    let rigs: Vec<String> = j
        .rigs
        .iter()
        .map(|(r, s)| {
            format!(
                "{r}: {:.1} % | {:.4} | {:.1} | {:.2} | {:.4} | {}",
                100.0 * s.expected_yield,
                s.noise_px,
                s.veil_dn,
                s.michelson,
                s.bias_px,
                s.glare_views
            )
        })
        .collect();
    let p = &j.penalties;
    format!(
        "| {label} | {} | {:.1} / {:.1} | {:.2} (glare {:.0}, sat {:.0}, veil {:.0}, power {:.0}, keep-out {:.0}) |",
        rigs.join(" ; "),
        j.radiant_power_w,
        j.electrical_power_w,
        j.loss,
        p.glare,
        p.saturation,
        p.veil,
        p.power,
        p.keep_out
    )
}

pub fn run(args: OptimizeArgs) -> Result<()> {
    let text = fs::read_to_string(&args.manifest)
        .with_context(|| format!("reading {}", args.manifest.display()))?;
    let manifest: ValidationManifest = serde_json::from_str(&text)?;
    let station_of = |rig: &str, arm: &str| -> Result<SearchRig> {
        let e = manifest
            .arms
            .iter()
            .find(|a| a.rig == rig && a.arm == arm)
            .with_context(|| format!("no arm {arm} of {rig} in the manifest"))?;
        let station = import_station(
            &e.scene,
            &e.scenario,
            &e.photometric,
            e.robot_meshes.as_deref(),
        )?;
        Ok(SearchRig {
            name: rig.to_string(),
            station,
        })
    };
    let rigs: Vec<SearchRig> = args
        .rigs
        .iter()
        .map(|r| station_of(r, &args.base_arm))
        .collect::<Result<_>>()?;
    if rigs.is_empty() {
        bail!("no rig");
    }
    let mut options = SearchOptions {
        samples: args.samples,
        polishes: args.polishes,
        polish_evals: args.polish_evals,
        seed: args.seed,
        finalists: args.finalists,
        ..SearchOptions::default()
    };
    for path in &args.start_from {
        let text =
            fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
        let earlier: SearchResult = serde_json::from_str(&text)?;
        options
            .starts
            .extend(earlier.finalists.into_iter().map(|f| f.u));
    }
    options.objective.power_cap_w = args.power_cap_w;
    options.objective.veil_max_dn = args.veil_max_dn;
    let label = args.rigs.join("+");
    println!(
        "# Cell light search: {label} (base cell: arm {})\n\n{OBJECTIVE_NOTE}\n",
        args.base_arm
    );
    let result = search(
        &rigs,
        &options,
        &|p| {
            eprintln!(
                "  {} / {} evaluations, best loss {:.3}",
                p.evaluations, p.planned, p.best_loss
            )
        },
        &|| false,
    );
    println!(
        "{} evaluations in {:.0} s (8 divisions in the loop, 16 for the finalists)\n",
        result.evaluations, result.elapsed_s
    );
    println!(
        "| set-up | per rig: yield | noise px | veil DN | Michelson | structure px (diagnostic) | glare views | radiant / electrical W | loss (penalties) |\n|---|---|---|---|"
    );
    fs::create_dir_all(&args.out)?;
    for (k, f) in result.finalists.iter().enumerate() {
        let id = format!("{label}_rank{}", k + 1);
        println!("{}", row(&id, &f.judged));
        let mut assumptions = vec![OBJECTIVE_NOTE.to_string()];
        assumptions.extend(
            f.outside_validated
                .iter()
                .map(|o| format!("outside the validated region: {o}")),
        );
        let doc = cell_station_document(&f.cell, &id, assumptions);
        fs::write(
            args.out.join(format!("{id}.station.json")),
            serde_json::to_string_pretty(&doc)?,
        )?;
    }
    // The known arms on the same predictor.
    for arm in ["A", "B90", "B90d", "C90"] {
        let arm_rigs: Vec<SearchRig> = match args
            .rigs
            .iter()
            .map(|r| station_of(r, arm))
            .collect::<Result<Vec<_>>>()
        {
            Ok(r) => r,
            Err(_) => continue,
        };
        let cells: Vec<_> = arm_rigs.iter().map(|r| r.station.cell.clone()).collect();
        let j = judge(
            &cells,
            &arm_rigs,
            0.0,
            &options.objective,
            options.fine_divisions,
            true,
        );
        println!("{}", row(&format!("known arm {arm}"), &j));
    }
    println!(
        "\n## Robustness (16 divisions; emitters ±10 mm, powers ±10 %, {} perturbations)\n",
        options.perturbations
    );
    for (k, f) in result.finalists.iter().enumerate() {
        let r = &f.robustness;
        let ranges: Vec<String> = r
            .yield_range
            .iter()
            .zip(&r.noise_range_px)
            .map(|((n, y), (_, z))| {
                format!(
                    "{n}: yield {:.1}–{:.1} %, noise {:.4}–{:.4} px",
                    100.0 * y[0],
                    100.0 * y[1],
                    z[0],
                    z[1]
                )
            })
            .collect();
        println!(
            "- rank {}: loss at 8 div {:.2}, at 16 div {:.2}; perturbed objective {:.2}–{:.2}; largest penalties glare {:.0}, saturation {:.0}, veil {:.0}, power {:.0}; {}",
            k + 1,
            r.coarse_loss,
            r.fine_loss,
            r.objective_range[0],
            r.objective_range[1],
            r.penalty_max.glare,
            r.penalty_max.saturation,
            r.penalty_max.veil,
            r.penalty_max.power,
            ranges.join("; ")
        );
    }
    println!("\n## Outside the validated region\n");
    for (k, f) in result.finalists.iter().enumerate() {
        println!(
            "- rank {}: {}",
            k + 1,
            if f.outside_validated.is_empty() {
                "inside".into()
            } else {
                f.outside_validated.join("; ")
            }
        );
        if !f.violations.is_empty() {
            println!("  constraints broken: {}", f.violations.join("; "));
        }
    }
    for (k, f) in result.finalists.iter().enumerate() {
        println!(
            "\nrank {} cell: {}",
            k + 1,
            serde_json::to_string(&cells_for(&f.cell, &rigs[..1])[0].lights)?
        );
    }
    fs::write(
        args.out.join(format!("{label}_search.json")),
        serde_json::to_string_pretty(&result)?,
    )?;
    Ok(())
}
