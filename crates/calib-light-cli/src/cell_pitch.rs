//! `calib-light cell pitch`: the share and number of markers found per view, and the
//! noise-limited centre error, for other marker pitches of the same display area, over each
//! rig's full pose plan with its own light at its present exposure. No search: one table.

use std::fs;
use std::path::PathBuf;

use anyhow::{Context, Result};
use calib_light_core::cell::layout::with_pitch;
use calib_light_core::cell::plan::{cut_to_heights, height_m, tilt_deg};
use calib_light_core::cell::search::VALIDATED_KAPPA;
use calib_light_core::cell::{
    SolveOptions, SolvedCell, ViewOptions, import_station, predict_volume,
};
use clap::Args;
use serde::Deserialize;

/// One rig's plan: its etendue scene (its light as given), the scenario holding its full pose
/// plan, its photometric document and the target heights it works at (m above the pupils).
#[derive(Debug, Clone, Deserialize)]
pub struct PlanRig {
    pub name: String,
    pub scene: PathBuf,
    pub scenario: PathBuf,
    pub photometric: PathBuf,
    #[serde(default)]
    pub robot_meshes: Option<PathBuf>,
    pub heights_m: [f64; 2],
}

#[derive(Debug, Clone, Deserialize)]
pub struct PlanManifest {
    pub rigs: Vec<PlanRig>,
}

/// Arguments of `calib-light cell pitch`.
#[derive(Debug, Clone, Args)]
pub struct PitchArgs {
    /// The plan manifest (JSON `{"rigs": [{name, scene, scenario, photometric, robot_meshes,
    /// heights_m}]}`; a local file).
    #[arg(long)]
    pub plans: PathBuf,
    #[arg(long, value_delimiter = ',', required = true)]
    pub rigs: Vec<String>,
    /// Marker pitches (mm); the target's own is added, and the list sorted.
    #[arg(long, value_delimiter = ',', default_value = "4,5,6,8")]
    pub pitches_mm: Vec<f64>,
}

/// Totals of a group of views.
#[derive(Default, Clone, Copy)]
struct Tally {
    views: usize,
    whole: usize,
    found: f64,
}

impl Tally {
    fn cell(&self) -> String {
        if self.whole == 0 {
            return "–".into();
        }
        format!(
            "{:.0} % ({:.0})",
            100.0 * self.found / self.whole as f64,
            self.found / self.views.max(1) as f64
        )
    }
}

/// The weighted median of `(value, weight)`.
fn weighted_median(v: &mut [(f64, f64)]) -> f64 {
    v.sort_by(|a, b| a.0.total_cmp(&b.0));
    let total: f64 = v.iter().map(|x| x.1).sum();
    let mut acc = 0.0;
    for (x, w) in v.iter() {
        acc += w;
        if acc >= 0.5 * total {
            return *x;
        }
    }
    f64::NAN
}

pub fn run(args: PitchArgs) -> Result<()> {
    let text = fs::read_to_string(&args.plans)
        .with_context(|| format!("reading {}", args.plans.display()))?;
    let manifest: PlanManifest = serde_json::from_str(&text)?;
    let options = ViewOptions {
        structure: false,
        per_marker: true,
        ..ViewOptions::default()
    };
    for name in &args.rigs {
        let e = manifest
            .rigs
            .iter()
            .find(|r| &r.name == name)
            .with_context(|| format!("no rig {name} in the plan manifest"))?;
        let mut st = import_station(
            &e.scene,
            &e.scenario,
            &e.photometric,
            e.robot_meshes.as_deref(),
        )?;
        cut_to_heights(&mut st, e.heights_m);
        let cell = SolvedCell::new(&st.cell, SolveOptions { divisions: 16 })?;
        let own = st.target.rings.pitch_m;
        let mut pitches = vec![own];
        pitches.extend(
            args.pitches_mm
                .iter()
                .map(|p| p * 1e-3)
                .filter(|p| (p - own).abs() > 2e-4),
        );
        pitches.sort_by(f64::total_cmp);
        // Groups: every 50 mm of height × tilt class.
        let group = |pose: usize| {
            let p = &st.poses[pose];
            let h = (height_m(p) / 0.05).round() * 50.0;
            let t = (tilt_deg(p) / 12.0).round() * 12.0;
            (h as i64, t as i64)
        };
        let mut keys: Vec<(i64, i64)> = (0..st.poses.len()).map(group).collect();
        keys.sort();
        keys.dedup();
        let mut overall: Vec<(Tally, f64, usize)> = Vec::new();
        let mut by: Vec<Vec<Tally>> = vec![Vec::new(); keys.len()];
        for &pitch in &pitches {
            // The target's own pitch as it is; the others laid out over the same area.
            let target = if pitch == own {
                st.target.clone()
            } else {
                with_pitch(&st.target, pitch)
            };
            let views = predict_volume(
                &cell,
                &st.cameras,
                &target,
                &st.poses,
                st.wavelength_nm,
                &options,
            );
            let mut all = Tally::default();
            let mut groups = vec![Tally::default(); keys.len()];
            let mut noise: Vec<(f64, f64)> = Vec::new();
            for v in &views {
                let p = &v.prediction;
                let k = keys.iter().position(|g| *g == group(v.pose)).unwrap_or(0);
                for t in [&mut all, &mut groups[k]] {
                    t.views += 1;
                    t.whole += p.whole;
                    t.found += p.expected_found;
                }
                noise.extend(
                    p.markers
                        .iter()
                        .filter(|m| m.whole && m.crb_px.is_finite() && m.p_detect > 0.0)
                        .map(|m| (VALIDATED_KAPPA * m.crb_px, m.p_detect)),
                );
            }
            overall.push((all, weighted_median(&mut noise), target.markers.len()));
            for (k, g) in groups.into_iter().enumerate() {
                by[k].push(g);
            }
        }
        let head: Vec<String> = pitches
            .iter()
            .map(|p| {
                let today = if *p == own { " (today)" } else { "" };
                format!("{:.1} mm{today}", 1e3 * p)
            })
            .collect();
        println!(
            "\n{name}: {} poses at {:.0}–{:.0} mm, {} cameras; share of whole markers found (found per view)",
            st.poses.len(),
            1e3 * e.heights_m[0],
            1e3 * e.heights_m[1],
            st.cameras.len()
        );
        println!("| | {} |", head.join(" | "));
        println!("|---|{}", "---|".repeat(pitches.len()));
        println!(
            "| markers on the target | {} |",
            overall
                .iter()
                .map(|o| o.2.to_string())
                .collect::<Vec<_>>()
                .join(" | ")
        );
        println!(
            "| all views | {} |",
            overall
                .iter()
                .map(|o| o.0.cell())
                .collect::<Vec<_>>()
                .join(" | ")
        );
        println!(
            "| centre noise per found marker, κ·CRB median (px) | {} |",
            overall
                .iter()
                .map(|o| format!("{:.4}", o.1))
                .collect::<Vec<_>>()
                .join(" | ")
        );
        for (k, (_, t)) in keys.iter().enumerate() {
            // The group's median height.
            let mut hs: Vec<f64> = (0..st.poses.len())
                .filter(|&i| group(i) == keys[k])
                .map(|i| height_m(&st.poses[i]))
                .collect();
            hs.sort_by(f64::total_cmp);
            println!(
                "| {:.0} mm, {t}° ({} views) | {} |",
                1e3 * hs[hs.len() / 2],
                by[k][0].views,
                by[k]
                    .iter()
                    .map(Tally::cell)
                    .collect::<Vec<_>>()
                    .join(" | ")
            );
        }
    }
    Ok(())
}
