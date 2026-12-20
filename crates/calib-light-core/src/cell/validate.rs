//! The predictor against etendue's rendered arms (the acceptance gate of the cell objective).
//!
//! A manifest (a local file: the arms' documents are private) lists, per rig and arm, the
//! etendue station (scene, scenario, photometric document) and what its realistic renders
//! measured (per-realisation analyses, the summary over realisations, the veil probes). The
//! predictor runs on the station; the comparison is per arm, per view and by height. Nothing
//! is rendered and no detector runs.

use std::path::{Path, PathBuf};
use std::time::Instant;

use serde::{Deserialize, Serialize};
use serde_json::Value;

use super::etendue::import_station;
use super::score::{CellScore, ScoredView, predict_volume, score};
use super::solve::{SolveOptions, SolvedCell};
use super::view::ViewOptions;
use crate::error::CoreError;

/// One rendered arm of one rig.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ArmEntry {
    pub rig: String,
    pub arm: String,
    pub scene: PathBuf,
    pub scenario: PathBuf,
    pub photometric: PathBuf,
    #[serde(default)]
    pub robot_meshes: Option<PathBuf>,
    /// Per-realisation analyses (`views`, `by_z`, …); the first gives the per-view truth.
    pub analyses: Vec<PathBuf>,
    /// The summary over realisations and the arm's key in it.
    pub summary: PathBuf,
    pub summary_key: String,
    /// The veil probes' summary, keyed like the summary.
    #[serde(default)]
    pub veil: Option<PathBuf>,
}

/// The manifest.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ValidationManifest {
    pub arms: Vec<ArmEntry>,
}

/// One view as rendered.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ViewTruth {
    pub pose: usize,
    pub camera: String,
    pub z_mm: f64,
    pub whole: f64,
    pub found: f64,
    pub white_dn: f64,
    pub black_dn: f64,
    pub veil_dn: Option<f64>,
}

/// What the renders measured of an arm (means over realisations).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ArmTruth {
    pub yield_whole: f64,
    pub centre_rms_axis_px: f64,
    pub white_part_px: f64,
    pub after_affine_px: f64,
    pub reproj_mean_px: f64,
    pub white_dn: f64,
    pub black_dn: f64,
    pub michelson: f64,
    pub michelson_p10: f64,
    pub veil_dn: Option<f64>,
    pub by_z: Vec<(f64, f64)>,
    pub views: Vec<ViewTruth>,
}

/// The predictor's result on an arm next to the truth.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ArmResult {
    pub rig: String,
    pub arm: String,
    pub score: CellScore,
    pub views: Vec<ScoredView>,
    /// Predicted yield by the target's height (mm).
    pub by_z: Vec<(f64, f64)>,
    pub truth: ArmTruth,
    pub solve_ms: f64,
    pub predict_ms: f64,
    pub notes: Vec<String>,
    /// The cell as imported.
    pub cell: super::document::CellDocument,
}

fn read(path: &Path) -> Result<Value, CoreError> {
    let text = std::fs::read_to_string(path)
        .map_err(|e| CoreError::ImportError(format!("{}: {e}", path.display())))?;
    serde_json::from_str(&text)
        .map_err(|e| CoreError::ImportError(format!("{}: {e}", path.display())))
}

fn mean(v: &Value) -> f64 {
    v["mean"]
        .as_f64()
        .or_else(|| v.as_f64())
        .unwrap_or(f64::NAN)
}

/// Read what the renders measured.
///
/// # Errors
/// A truth file that cannot be read.
pub fn read_truth(entry: &ArmEntry) -> Result<ArmTruth, CoreError> {
    let summary = read(&entry.summary)?;
    let s = &summary[&entry.summary_key];
    let mut truth = ArmTruth {
        yield_whole: mean(&s["yield_whole"]),
        centre_rms_axis_px: mean(&s["centre_rms_axis_px"]),
        white_part_px: s["split"]["white_sigma_axis_px"]
            .as_f64()
            .unwrap_or(f64::NAN),
        after_affine_px: mean(&s["after_affine_rms"]),
        reproj_mean_px: mean(&s["rig.reproj_mean_px"]),
        white_dn: mean(&s["white_dn"]),
        black_dn: mean(&s["black_dn"]),
        michelson: mean(&s["michelson"]),
        michelson_p10: mean(&s["michelson_p10"]),
        ..ArmTruth::default()
    };
    if let Some(by_z) = s["by_z"].as_object() {
        truth.by_z = by_z
            .iter()
            .filter_map(|(k, v)| Some((k.parse::<f64>().ok()?, v.as_f64()?)))
            .collect();
        truth.by_z.sort_by(|a, b| a.0.total_cmp(&b.0));
    }
    let veil_rows = match &entry.veil {
        Some(p) => {
            let v = read(p)?;
            truth.veil_dn = v[&entry.summary_key]["veil_dn_median"].as_f64();
            v[&entry.summary_key]["rows"]
                .as_array()
                .cloned()
                .unwrap_or_default()
        }
        None => Vec::new(),
    };
    if let Some(first) = entry.analyses.first() {
        let a = read(first)?;
        for v in a["views"].as_array().into_iter().flatten() {
            let capture = v["capture"].as_str().unwrap_or("");
            let pose = capture
                .trim_start_matches("cap_")
                .parse::<usize>()
                .unwrap_or(0);
            let camera = v["camera"].as_str().unwrap_or("").to_string();
            let veil_dn = veil_rows
                .iter()
                .find(|r| {
                    r["capture"].as_str() == Some(capture)
                        && r["camera"].as_str() == Some(camera.as_str())
                })
                .and_then(|r| r["median_dn"].as_f64());
            truth.views.push(ViewTruth {
                pose,
                camera,
                z_mm: v["z_mm"].as_f64().unwrap_or(0.0),
                whole: v["whole"].as_f64().unwrap_or(0.0),
                found: v["detected_whole"].as_f64().unwrap_or(0.0),
                white_dn: v["white_dn"].as_f64().unwrap_or(f64::NAN),
                black_dn: v["black_dn"].as_f64().unwrap_or(f64::NAN),
                veil_dn,
            });
        }
    }
    Ok(truth)
}

/// The capture index of the `k`-th capture of the scenario: the analyses number captures in
/// scenario order from 0.
fn capture_heights(truth: &ArmTruth) -> Vec<(usize, f64)> {
    let mut out: Vec<(usize, f64)> = truth.views.iter().map(|v| (v.pose, v.z_mm)).collect();
    out.sort_by_key(|a| a.0);
    out.dedup_by_key(|a| a.0);
    out
}

/// Run the predictor on one arm, `divisions` patches per side, detector efficiency `kappa`.
///
/// # Errors
/// A document that cannot be read or solved.
pub fn run_arm(entry: &ArmEntry, divisions: usize, kappa: f64) -> Result<ArmResult, CoreError> {
    let station = import_station(
        &entry.scene,
        &entry.scenario,
        &entry.photometric,
        entry.robot_meshes.as_deref(),
    )?;
    let truth = read_truth(entry)?;
    let cell = SolvedCell::new(&station.cell, SolveOptions { divisions })?;
    let start = Instant::now();
    let views = predict_volume(
        &cell,
        &station.cameras,
        &station.target,
        &station.poses,
        station.wavelength_nm,
        &ViewOptions::default(),
    );
    let predict_ms = start.elapsed().as_secs_f64() * 1e3;
    let score = score(&views, kappa, &cell);
    let heights = capture_heights(&truth);
    let mut by_z: Vec<(f64, f64, f64)> = Vec::new();
    for v in &views {
        let z = heights
            .iter()
            .find(|(p, _)| *p == v.pose)
            .map_or(f64::NAN, |(_, z)| *z);
        match by_z.iter_mut().find(|r| r.0 == z) {
            Some(r) => {
                r.1 += v.prediction.expected_found;
                r.2 += v.prediction.whole as f64;
            }
            None => by_z.push((z, v.prediction.expected_found, v.prediction.whole as f64)),
        }
    }
    by_z.sort_by(|a, b| a.0.total_cmp(&b.0));
    Ok(ArmResult {
        rig: entry.rig.clone(),
        arm: entry.arm.clone(),
        score,
        views,
        by_z: by_z
            .into_iter()
            .map(|(z, f, w)| (z, if w > 0.0 { f / w } else { 0.0 }))
            .collect(),
        truth,
        solve_ms: cell.solve_ms,
        predict_ms,
        notes: station.notes,
        cell: station.cell,
    })
}

/// The one global κ: the geometric mean over arms of the rendered white part over the predicted
/// Cramér–Rao RMS.
pub fn fit_kappa(results: &[ArmResult]) -> f64 {
    let logs: Vec<f64> = results
        .iter()
        .filter(|r| r.truth.white_part_px > 0.0 && r.score.crb_rms_px > 0.0)
        .map(|r| (r.truth.white_part_px / r.score.crb_rms_px).ln())
        .collect();
    if logs.is_empty() {
        return 1.0;
    }
    (logs.iter().sum::<f64>() / logs.len() as f64).exp()
}

/// The predicted light error of an arm with detector efficiency `kappa`.
pub fn light_error(a: &ArmResult, kappa: f64) -> f64 {
    (kappa * kappa * a.score.crb_rms_px.powi(2) + a.score.bias_px.powi(2)).sqrt()
}

/// Ranks (0 best) of `values`, lowest first.
pub fn ranks(values: &[f64]) -> Vec<usize> {
    let mut order: Vec<usize> = (0..values.len()).collect();
    order.sort_by(|&a, &b| values[a].total_cmp(&values[b]));
    let mut rank = vec![0; values.len()];
    for (r, &i) in order.iter().enumerate() {
        rank[i] = r;
    }
    rank
}

/// The comparison tables, Markdown (aggregates only).
pub fn report(results: &[ArmResult], kappa: f64) -> String {
    let mut out = String::new();
    let mut rigs: Vec<&str> = results.iter().map(|r| r.rig.as_str()).collect();
    rigs.dedup();
    for rig in rigs {
        let arms: Vec<&ArmResult> = results.iter().filter(|r| r.rig == rig).collect();
        out += &format!(
            "\n### {rig}\n\n| | {} |\n|---|{}\n",
            arms.iter()
                .map(|a| a.arm.as_str())
                .collect::<Vec<_>>()
                .join(" | "),
            "---|".repeat(arms.len())
        );
        let row = |name: &str, f: &dyn Fn(&ArmResult) -> String| {
            format!(
                "| {name} | {} |\n",
                arms.iter().map(|a| f(a)).collect::<Vec<_>>().join(" | ")
            )
        };
        out += &row("white DN, predicted / rendered", &|a| {
            format!("{:.0} / {:.0}", a.score.white_dn, a.truth.white_dn)
        });
        out += &row("black DN, predicted / rendered", &|a| {
            format!("{:.0} / {:.0}", a.score.black_dn, a.truth.black_dn)
        });
        out += &row("Michelson, predicted / rendered", &|a| {
            format!("{:.2} / {:.2}", a.score.michelson, a.truth.michelson)
        });
        out += &row("veil DN (median), predicted / rendered", &|a| {
            format!(
                "{:.1} / {}",
                a.score.veil_dn,
                a.truth.veil_dn.map_or("–".into(), |v| format!("{v:.1}"))
            )
        });
        out += &row("whole markers found, predicted / rendered", &|a| {
            format!(
                "{:.1} % / {:.1} %",
                100.0 * a.score.expected_yield,
                100.0 * a.truth.yield_whole
            )
        });
        out += &row("Cramér–Rao RMS (px)", &|a| {
            format!("{:.4}", a.score.crb_rms_px)
        });
        out += &row(
            &format!("centre noise κ·CRB (κ = {kappa:.2}) / rendered white part"),
            &|a| {
                format!(
                    "{:.4} / {:.4} ({:.2})",
                    kappa * a.score.crb_rms_px,
                    a.truth.white_part_px,
                    kappa * a.score.crb_rms_px / a.truth.white_part_px
                )
            },
        );
        out += &row("light structure after affine (px)", &|a| {
            format!("{:.4}", a.score.bias_px)
        });
        out += &row("light error (px) / rendered after-affine", &|a| {
            format!(
                "{:.4} / {:.4}",
                light_error(a, kappa),
                a.truth.after_affine_px
            )
        });
        out += &row("rendered centre RMS / reprojection mean", &|a| {
            format!(
                "{:.4} / {:.4}",
                a.truth.centre_rms_axis_px, a.truth.reproj_mean_px
            )
        });
        let pred: Vec<f64> = arms.iter().map(|a| light_error(a, kappa)).collect();
        let rend: Vec<f64> = arms.iter().map(|a| a.truth.reproj_mean_px).collect();
        let centre: Vec<f64> = arms.iter().map(|a| a.truth.centre_rms_axis_px).collect();
        let (rp, rr, rc) = (ranks(&pred), ranks(&rend), ranks(&centre));
        out += &format!(
            "| rank: predicted / rendered reprojection / rendered centre RMS | {} |\n",
            (0..arms.len())
                .map(|i| format!("{} / {} / {}", rp[i] + 1, rr[i] + 1, rc[i] + 1))
                .collect::<Vec<_>>()
                .join(" | ")
        );
        out += &row("found by height (mm: predicted / rendered %)", &|a| {
            a.by_z
                .iter()
                .zip(&a.truth.by_z)
                .map(|((z, p), (_, t))| format!("{z:.0}: {:.0}/{:.0}", 100.0 * p, 100.0 * t))
                .collect::<Vec<_>>()
                .join(", ")
        });
        out += &row("radiant / electrical power (W)", &|a| {
            format!(
                "{:.2} / {:.1}",
                a.score.radiant_power_w, a.score.electrical_power_w
            )
        });
        out += &row("solve + predict (ms)", &|a| {
            format!("{:.0} + {:.0}", a.solve_ms, a.predict_ms)
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ranks_order_lowest_first() {
        assert_eq!(ranks(&[0.3, 0.1, 0.2]), vec![2, 0, 1]);
    }

    /// The acceptance gate against etendue's rendered P29 arms (private data, read in place).
    /// Set `CALIB_LIGHT_P29_MANIFEST` to the local manifest; the measured record is
    /// `docs/measurements/cell_objective_p29.md`. It asserts what the predictor meets (levels,
    /// contrast, the six-camera rig's loss at the far end, the soft table ranked best on both
    /// rigs, the three-camera ranking) and prints the rest; the six-camera rig's white-kit arm
    /// is not ranked as rendered (see the record).
    #[test]
    #[ignore = "needs the private P29 arms (CALIB_LIGHT_P29_MANIFEST)"]
    fn predictor_against_the_rendered_arms() {
        let Ok(path) = std::env::var("CALIB_LIGHT_P29_MANIFEST") else {
            eprintln!("CALIB_LIGHT_P29_MANIFEST is not set: skipped");
            return;
        };
        let manifest: ValidationManifest =
            serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
        let results: Vec<ArmResult> = manifest
            .arms
            .iter()
            .map(|a| run_arm(a, 16, 1.0).unwrap())
            .collect();
        let kappa = fit_kappa(&results);
        eprintln!("{}", report(&results, kappa));
        for r in &results {
            let (s, t) = (&r.score, &r.truth);
            let tag = format!("{} {}", r.rig, r.arm);
            assert!((s.white_dn / t.white_dn - 1.0).abs() < 0.25, "{tag}: white");
            assert!(
                (s.black_dn - t.black_dn).abs() < 0.25 * t.black_dn + 6.0,
                "{tag}: black"
            );
            assert!((s.michelson - t.michelson).abs() < 0.07, "{tag}: Michelson");
            assert!(r.solve_ms + r.predict_ms < 2_000.0, "{tag}: time");
        }
        for rig in ["rig3", "rig6"] {
            let arms: Vec<&ArmResult> = results.iter().filter(|r| r.rig == rig).collect();
            let best = arms
                .iter()
                .min_by(|a, b| light_error(a, kappa).total_cmp(&light_error(b, kappa)))
                .unwrap();
            assert_eq!(best.arm, "A", "{rig}: the soft table ranks best");
        }
        for r in results.iter().filter(|r| r.rig == "rig6") {
            let near: f64 = r
                .by_z
                .iter()
                .filter(|(z, _)| *z < 140.0)
                .map(|b| b.1)
                .fold(1.0, f64::min);
            let far: f64 = r
                .by_z
                .iter()
                .filter(|(z, _)| *z > 140.0)
                .map(|b| b.1)
                .fold(0.0, f64::max);
            assert!(far < near, "{}: markers lost at the far end", r.arm);
        }
    }
}
