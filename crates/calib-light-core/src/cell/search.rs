//! The free light search on the validated objective.
//!
//! **What it optimises.** Only what the predictor was validated on (etendue's P29 arms,
//! `docs/measurements/cell_objective_p29.md`): the expected yield of whole markers and the noise
//! part of the centre error (κ × the Cramér–Rao bound), worst rig first, under
//!
//! - no veil step: an emitter mirrored over the pattern is judged by what it does to the image.
//!   Its radiance is part of the veil (and so of the levels, the contrast, the yield, the
//!   noise and the veil ceiling); its saturation is a hard limit; and where its mirror image
//!   ([`super::glare`]) changes the veil across one marker's footprint by more than
//!   [`super::view::VEIL_STEP_MAX_SHARE`] of the marker's white–black difference (a glint, a
//!   hard edge, a small bright source) the view is penalised hard. Arm A's soft table passes;
//! - a saturation limit (hard),
//! - a veil ceiling (soft),
//! - an electrical power cap,
//! - the keep-outs (the cameras' views of the target, the robot's column and wrist) and the
//!   enclosure.
//!
//! `loss = max_rig [w_y (1 − yield) + w_n · noise] + penalties`. The light's structure term is
//! computed for every finalist and reported, but it is **not** in the objective: it is about
//! twice too large on the white cells and wrong for the white kit. The kit's and robot's
//! finishes are not variables for the same reason (the predictor mis-ranks a white kit).
//!
//! **How.** The calib-light hybrid minimiser ([`super::minimise`]) on the unit-cube encoding of
//! [`super::space`], deterministic from its seed, the cell solved at 8 radiosity divisions in
//! the loop; the best distinct few are solved again at 16, with the structure diagnostic, and
//! perturbed (emitters ±10 mm, powers ±10 %) to see whether they are knife-edges.

use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Instant;

use nalgebra::{Point3, Vector3};
use rand::rngs::StdRng;
use rand::{RngExt, SeedableRng};
use serde::{Deserialize, Serialize};

use super::clearance::{Clearance, clearance};
use super::document::CellDocument;
use super::etendue::EtendueStation;
use super::minimise::{MinimiseOptions, minimise};
use super::score::{CellScore, predict_volume, score};
use super::solve::{SolveOptions, SolvedCell};
use super::space::{KeepOut, SearchSpace, outside_validated};
use super::view::VALIDATED_STEP_SHARE;
use super::view::ViewOptions;
use crate::geometry::Pose3;

/// A penalty that costs more than the whole objective's spread once it is above zero.
fn near_hard(share: f64) -> f64 {
    if share > 0.0 {
        50.0 + 1000.0 * share
    } else {
        0.0
    }
}

/// Evaluations between two progress reports.
const REPORT_EVERY: usize = 64;

/// The detector efficiency κ fitted in the validation record.
pub const VALIDATED_KAPPA: f64 = 1.18;

/// One rig the station serves: its cameras, target and poses, and its base cell (enclosure,
/// kit and robot as given).
#[derive(Debug, Clone)]
pub struct SearchRig {
    pub name: String,
    pub station: EtendueStation,
}

/// The objective's weights and limits.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SearchObjective {
    /// Loss per unit of lost yield (100: one point of yield weighs as 0.001 px of noise).
    pub w_yield: f64,
    /// Loss per px of centre noise.
    pub w_noise: f64,
    pub kappa: f64,
    /// Largest mean share of saturated markers, judged with `headroom` (a marker whose white
    /// times it reaches full scale counts).
    pub saturation_max: f64,
    pub headroom: f64,
    /// Emitter images are looked for this far (m) outside the pattern too, so that a set-up
    /// does not sit on the edge of a veil step.
    pub glare_margin_m: f64,
    /// The largest veil step across a marker's footprint that is not a glare, as a share of
    /// the marker's white–black difference.
    pub veil_step_max_share: f64,
    /// Veil ceiling (DN, the median over views): a soft penalty above it.
    pub veil_max_dn: f64,
    /// Electrical power cap (W).
    pub power_cap_w: f64,
}

impl Default for SearchObjective {
    fn default() -> Self {
        Self {
            w_yield: 100.0,
            w_noise: 1000.0,
            kappa: VALIDATED_KAPPA,
            saturation_max: 0.01,
            headroom: 1.1,
            glare_margin_m: 0.01,
            veil_step_max_share: super::view::VEIL_STEP_MAX_SHARE,
            veil_max_dn: 25.0,
            power_cap_w: 60.0,
        }
    }
}

/// How the search runs.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SearchOptions {
    pub space: SearchSpace,
    pub objective: SearchObjective,
    pub samples: usize,
    pub polishes: usize,
    pub polish_evals: usize,
    pub seed: u64,
    pub coarse_divisions: usize,
    pub fine_divisions: usize,
    /// Finalists solved again finely and perturbed.
    pub finalists: usize,
    pub perturbations: usize,
    /// Points of the unit cube evaluated with the samples: earlier finalists' `u` (another
    /// rig's winners, say).
    pub starts: Vec<Vec<f64>>,
}

impl Default for SearchOptions {
    fn default() -> Self {
        Self {
            space: SearchSpace::default(),
            objective: SearchObjective::default(),
            samples: 1536,
            polishes: 8,
            polish_evals: 400,
            seed: 29,
            coarse_divisions: 8,
            fine_divisions: 16,
            finalists: 5,
            perturbations: 8,
            starts: Vec::new(),
        }
    }
}

/// The penalties of a set-up.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Penalties {
    /// Veil steps (the glare that harms): near-hard.
    #[serde(alias = "glare")]
    pub veil_step: f64,
    /// Saturation above the limit: near-hard.
    pub saturation: f64,
    pub veil: f64,
    pub power: f64,
    pub keep_out: f64,
}

impl Penalties {
    pub fn total(&self) -> f64 {
        self.veil_step + self.saturation + self.veil + self.power + self.keep_out
    }
}

/// A set-up judged on every rig.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Judged {
    pub loss: f64,
    pub penalties: Penalties,
    pub rigs: Vec<(String, CellScore)>,
    pub electrical_power_w: f64,
    pub radiant_power_w: f64,
}

/// How much a finalist's score moves under small changes.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Robustness {
    /// The loss at 16 divisions against the loss in the loop (8).
    pub coarse_loss: f64,
    pub fine_loss: f64,
    /// Over the perturbations (emitters ±10 mm, powers ±10 %): the objective's range (the loss
    /// without penalties), each light penalty's largest value (veil steps and saturation judged
    /// without their margins, which the perturbations stand for; the keep-outs are geometry and
    /// left out), and per rig the yield and noise ranges.
    pub objective_range: [f64; 2],
    pub penalty_max: Penalties,
    pub yield_range: Vec<(String, [f64; 2])>,
    pub noise_range_px: Vec<(String, [f64; 2])>,
}

/// A finalist.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Finalist {
    /// Its point of the unit cube (to start a later search from).
    pub u: Vec<f64>,
    /// Its cell, as decoded on the first rig's base (the faces, disc and lights it sets are the
    /// same on every rig).
    pub cell: CellDocument,
    pub judged: Judged,
    pub robustness: Robustness,
    /// Where it leaves the validated region.
    pub outside_validated: Vec<String>,
    /// The geometric constraints it breaks (empty: feasible).
    pub violations: Vec<String>,
    /// Per rig, how close its lights come to the target plate and the robot flange.
    #[serde(default)]
    pub clearances: Vec<(String, Clearance)>,
}

/// The search's result.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SearchResult {
    pub finalists: Vec<Finalist>,
    pub evaluations: usize,
    pub elapsed_s: f64,
    pub cancelled: bool,
}

/// The best so far, for a progress report.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SearchProgress {
    pub evaluations: usize,
    pub planned: usize,
    pub best_loss: f64,
    pub best: Option<CellDocument>,
}

/// The target plate's corners over every pose (station frame).
fn target_corners(station: &EtendueStation) -> Vec<Point3<f64>> {
    let m = &station.target.markers;
    let (lo, hi) = m
        .iter()
        .fold(([f64::MAX; 2], [f64::MIN; 2]), |(lo, hi), p| {
            (
                [lo[0].min(p[0]), lo[1].min(p[1])],
                [hi[0].max(p[0]), hi[1].max(p[1])],
            )
        });
    let pad = station.target.rings.pitch_m;
    station
        .poses
        .iter()
        .flat_map(|pose| {
            let (x0, y0, x1, y1) = (lo[0] - pad, lo[1] - pad, hi[0] + pad, hi[1] + pad);
            [(x0, y0), (x1, y0), (x1, y1), (x0, y1)].map(|(x, y)| pose * Point3::new(x, y, 0.0))
        })
        .collect()
}

/// The keep-outs of a rig.
pub fn keep_out(rig: &SearchRig) -> KeepOut {
    // The rig's radius: its cameras' farthest pupil from the axis, plus the housing's margin.
    let r = rig
        .station
        .cameras
        .iter()
        .map(|c| c.station_se3_cam.translation.vector.xy().norm())
        .fold(0.0, f64::max)
        + 0.015;
    KeepOut::new(
        &target_corners(&rig.station),
        r,
        rig.station.robot_base_m,
        &rig.station.flanges,
        0.03,
    )
}

/// Judge `cells[i]` (one per rig, the same lights on each rig's base) at `divisions`.
pub fn judge(
    cells: &[CellDocument],
    rigs: &[SearchRig],
    violation: f64,
    objective: &SearchObjective,
    divisions: usize,
    structure: bool,
) -> Judged {
    let mut out = Judged {
        loss: 0.0,
        penalties: Penalties::default(),
        rigs: Vec::new(),
        electrical_power_w: cells[0].electrical_power_w(),
        radiant_power_w: cells[0].radiant_power_w(),
    };
    let options = ViewOptions {
        structure,
        headroom: objective.headroom,
        glare_margin_m: objective.glare_margin_m,
        veil_step_max_share: objective.veil_step_max_share,
        ..ViewOptions::default()
    };
    let mut worst: f64 = 0.0;
    for (cell, rig) in cells.iter().zip(rigs) {
        let Ok(solved) = SolvedCell::new(cell, SolveOptions { divisions }) else {
            out.loss = f64::INFINITY;
            return out;
        };
        let s = &rig.station;
        let views = predict_volume(
            &solved,
            &s.cameras,
            &s.target,
            &s.poses,
            s.wavelength_nm,
            &options,
        );
        let sc = score(&views, objective.kappa, &solved);
        worst = worst
            .max(objective.w_yield * (1.0 - sc.expected_yield) + objective.w_noise * sc.noise_px);
        let p = &mut out.penalties;
        let steps = sc.veil_step_views as f64 / sc.views.max(1) as f64;
        p.veil_step = p.veil_step.max(near_hard(steps));
        p.saturation = p.saturation.max(near_hard(
            (sc.saturated - objective.saturation_max).max(0.0),
        ));
        p.veil = p
            .veil
            .max(20.0 * (sc.veil_dn / objective.veil_max_dn - 1.0).max(0.0));
        out.rigs.push((rig.name.clone(), sc));
    }
    out.penalties.power = 200.0 * (out.electrical_power_w / objective.power_cap_w - 1.0).max(0.0);
    out.penalties.keep_out = if violation > 0.0 {
        near_hard(violation)
    } else {
        0.0
    };
    out.loss = worst + out.penalties.total();
    out
}

/// Decode `u` on every rig's base; the largest violation.
fn decode_all(
    space: &SearchSpace,
    u: &[f64],
    rigs: &[SearchRig],
    keeps: &[KeepOut],
) -> (Vec<CellDocument>, f64, Vec<String>) {
    let mut cells = Vec::new();
    let mut violation: f64 = 0.0;
    let mut notes = Vec::new();
    for (rig, keep) in rigs.iter().zip(keeps) {
        let d = space.decode(u, &rig.station.cell, keep);
        violation = violation.max(d.violation);
        notes.extend(
            d.violations
                .into_iter()
                .map(|v| format!("{}: {v}", rig.name)),
        );
        cells.push(d.cell);
    }
    (cells, violation, notes)
}

/// The same lights, faces and disc on every rig's base.
pub fn cells_for(cell: &CellDocument, rigs: &[SearchRig]) -> Vec<CellDocument> {
    rigs.iter()
        .map(|rig| {
            let mut c = rig.station.cell.clone();
            c.lights = cell.lights.clone();
            c.discs.retain(|d| d.id != "search_disc");
            c.discs
                .extend(cell.discs.iter().filter(|d| d.id == "search_disc").cloned());
            if let (Some(enc), Some(src)) = (c.enclosure.as_mut(), cell.enclosure.as_ref()) {
                enc.faces = src.faces;
            }
            c
        })
        .collect()
}

/// Perturbed copies of `cell`: every emitter moved by up to ±`shift_m` per axis and its power
/// scaled by up to ±`power_share`, deterministic from `seed`.
pub fn perturbed(
    cell: &CellDocument,
    n: usize,
    shift_m: f64,
    power_share: f64,
    seed: u64,
) -> Vec<CellDocument> {
    let mut rng = StdRng::seed_from_u64(seed);
    (0..n)
        .map(|_| {
            let mut c = cell.clone();
            for l in &mut c.lights {
                let mut pose = l.station_se3_light.to_isometry();
                let mut d = || shift_m * (2.0 * rng.random::<f64>() - 1.0);
                pose.translation.vector += Vector3::new(d(), d(), d());
                l.station_se3_light = Pose3::from_isometry(&pose);
                l.power_w *= 1.0 + power_share * (2.0 * rng.random::<f64>() - 1.0);
            }
            c
        })
        .collect()
}

/// Run the search for `rigs` (one station serving them all).
pub fn search(
    rigs: &[SearchRig],
    options: &SearchOptions,
    progress: &(dyn Fn(&SearchProgress) + Sync),
    stop: &(dyn Fn() -> bool + Sync),
) -> SearchResult {
    let start = Instant::now();
    let keeps: Vec<KeepOut> = rigs.iter().map(keep_out).collect();
    let space = &options.space;
    let count = AtomicUsize::new(0);
    let planned = options.samples + options.polishes * options.polish_evals;
    // The best so far, reported every `REPORT_EVERY` evaluations (and after each stage).
    let best: Mutex<(f64, Vec<f64>)> = Mutex::new((f64::INFINITY, Vec::new()));
    let report = || {
        let (loss, u) = best
            .lock()
            .map(|b| b.clone())
            .unwrap_or_else(|e| e.into_inner().clone());
        progress(&SearchProgress {
            evaluations: count.load(Ordering::Relaxed),
            planned,
            best_loss: loss,
            best: (!u.is_empty()).then(|| space.decode(&u, &rigs[0].station.cell, &keeps[0]).cell),
        });
    };
    let f = |u: &[f64]| {
        let n = count.fetch_add(1, Ordering::Relaxed) + 1;
        let (cells, violation, _) = decode_all(space, u, rigs, &keeps);
        let loss = judge(
            &cells,
            rigs,
            violation,
            &options.objective,
            options.coarse_divisions,
            false,
        )
        .loss;
        if let Ok(mut b) = best.lock()
            && loss < b.0
        {
            *b = (loss, u.to_vec());
        }
        if n.is_multiple_of(REPORT_EVERY) {
            report();
        }
        loss
    };
    let m = MinimiseOptions {
        samples: options.samples,
        polishes: options.polishes,
        polish_evals: options.polish_evals,
        seed: options.seed,
        starts: options.starts.clone(),
    };
    let all = minimise(&f, space.dim(), &m, &|_| report(), stop);
    // The best distinct few, solved finely with the diagnostic and perturbed.
    let mut picked: Vec<&super::minimise::Evaluated> = Vec::new();
    // Distinct set-ups within reach of the best (twice its loss and ten points), not the
    // search's leftovers.
    let reach = all.first().map_or(f64::INFINITY, |b| 2.0 * b.loss + 10.0);
    for e in &all {
        if picked.len() >= options.finalists || !e.loss.is_finite() || e.loss > reach {
            break;
        }
        // Distinct set-ups, not the same one polished twice.
        let far = picked
            .iter()
            .all(|p| super::minimise::distance(&p.u, &e.u) > 0.25);
        if far {
            picked.push(e);
        }
    }
    let mut finalists: Vec<Finalist> = picked
        .iter()
        .map(|e| {
            let (cells, violation, violations) = decode_all(space, &e.u, rigs, &keeps);
            let judged = judge(
                &cells,
                rigs,
                violation,
                &options.objective,
                options.fine_divisions,
                true,
            );
            let robustness = robustness(&cells[0], rigs, violation, e.loss, judged.loss, options);
            let mut outside = outside_validated(&cells[0]);
            for (rig, sc) in &judged.rigs {
                if sc.veil_step_max_share > VALIDATED_STEP_SHARE {
                    outside.push(format!(
                        "{rig}: veil step {:.2} of a marker's white-black difference (validated: up to {VALIDATED_STEP_SHARE})",
                        sc.veil_step_max_share
                    ));
                }
            }
            Finalist {
                u: e.u.clone(),
                outside_validated: outside,
                violations,
                clearances: cells
                    .iter()
                    .zip(rigs)
                    .map(|(c, r)| (r.name.clone(), clearance(c, &r.station)))
                    .collect(),
                cell: cells[0].clone(),
                judged,
                robustness,
            }
        })
        .collect();
    finalists.sort_by(|a, b| a.judged.loss.total_cmp(&b.judged.loss));
    SearchResult {
        finalists,
        evaluations: count.load(Ordering::Relaxed),
        elapsed_s: start.elapsed().as_secs_f64(),
        cancelled: stop(),
    }
}

fn robustness(
    cell: &CellDocument,
    rigs: &[SearchRig],
    violation: f64,
    coarse_loss: f64,
    fine_loss: f64,
    options: &SearchOptions,
) -> Robustness {
    let mut r = Robustness {
        coarse_loss,
        fine_loss,
        objective_range: [f64::INFINITY, f64::NEG_INFINITY],
        ..Robustness::default()
    };
    let plain = SearchObjective {
        headroom: 1.0,
        glare_margin_m: 0.0,
        ..options.objective.clone()
    };
    let empty = [f64::INFINITY, f64::NEG_INFINITY];
    let mut ranges: Vec<([f64; 2], [f64; 2])> = vec![(empty, empty); rigs.len()];
    for p in perturbed(
        cell,
        options.perturbations,
        0.010,
        0.10,
        options.seed ^ 0x5eed,
    ) {
        let j = judge(
            &cells_for(&p, rigs),
            rigs,
            violation,
            &plain,
            options.fine_divisions,
            false,
        );
        let pen = &j.penalties;
        let objective = j.loss - pen.total();
        r.objective_range = [
            r.objective_range[0].min(objective),
            r.objective_range[1].max(objective),
        ];
        let m = &mut r.penalty_max;
        m.veil_step = m.veil_step.max(pen.veil_step);
        m.saturation = m.saturation.max(pen.saturation);
        m.veil = m.veil.max(pen.veil);
        m.power = m.power.max(pen.power);
        for (k, (_, s)) in j.rigs.iter().enumerate() {
            let (y, n) = &mut ranges[k];
            *y = [y[0].min(s.expected_yield), y[1].max(s.expected_yield)];
            *n = [n[0].min(s.noise_px), n[1].max(s.noise_px)];
        }
    }
    for (rig, (y, n)) in rigs.iter().zip(ranges) {
        r.yield_range.push((rig.name.clone(), y));
        r.noise_range_px.push((rig.name.clone(), n));
    }
    r
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cell::document::{CellLight, LightShape};

    #[test]
    fn perturbations_are_small_and_repeat() {
        let mut cell = CellDocument::empty("probe");
        cell.lights.push(CellLight {
            id: "panel".into(),
            station_se3_light: Pose3::identity(),
            power_w: 10.0,
            optical_efficiency: 1.0,
            shape: LightShape::Area { size_m: [0.1, 0.1] },
        });
        let a = perturbed(&cell, 8, 0.010, 0.10, 7);
        assert_eq!(a, perturbed(&cell, 8, 0.010, 0.10, 7));
        for c in &a {
            let l = &c.lights[0];
            let t = l.station_se3_light.to_isometry().translation.vector;
            assert!(t.amax() <= 0.010 + 1e-12);
            assert!((l.power_w - 10.0).abs() <= 1.0 + 1e-12);
        }
        assert!(a.windows(2).any(|w| w[0] != w[1]));
    }
}
