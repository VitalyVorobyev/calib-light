//! A deterministic minimiser on the unit cube: calib-light's hybrid global/local search
//! (`optimize::optimize_lighting_system`'s `HybridGlobalLocal`), extracted so any objective can
//! use it: a Latin hypercube (evaluated in parallel), then a bounded Nelder–Mead simplex from
//! the best few points (reflection 1, expansion 2, contraction ½, shrink ½, the 0.12 initial
//! step). `optimize.rs` keeps its inlined copy.

use rand::rngs::StdRng;
use rand::{RngExt, SeedableRng};
use rayon::prelude::*;

/// A point and its loss.
#[derive(Debug, Clone, PartialEq)]
pub struct Evaluated {
    pub u: Vec<f64>,
    pub loss: f64,
}

/// What the minimiser was asked to do.
#[derive(Debug, Clone, PartialEq)]
pub struct MinimiseOptions {
    /// Latin-hypercube samples.
    pub samples: usize,
    /// Simplex polishes, each from one of the best distinct samples.
    pub polishes: usize,
    /// Evaluations per polish.
    pub polish_evals: usize,
    pub seed: u64,
    /// Points evaluated with the samples (earlier winners, say); those not of `dim` values are
    /// skipped.
    pub starts: Vec<Vec<f64>>,
}

/// Latin-hypercube samples of `[0, 1]^dim`.
pub fn latin_hypercube(rng: &mut StdRng, n: usize, dim: usize) -> Vec<Vec<f64>> {
    let mut out = vec![vec![0.0; dim]; n];
    // Column by column: the draw order is what a seed's samples are.
    #[allow(clippy::needless_range_loop)]
    for d in 0..dim {
        let mut perm: Vec<usize> = (0..n).collect();
        for i in (1..n).rev() {
            let j = rng.random_range(0..=i);
            perm.swap(i, j);
        }
        for (s, &bin) in perm.iter().enumerate() {
            let jitter: f64 = rng.random();
            out[s][d] = (bin as f64 + jitter) / n as f64;
        }
    }
    out
}

/// Bounded Nelder–Mead from `start` for `budget` evaluations; returns every point evaluated.
pub fn nelder_mead<F>(
    f: &F,
    start: &Evaluated,
    budget: usize,
    stop: &dyn Fn() -> bool,
) -> Vec<Evaluated>
where
    F: Fn(&[f64]) -> f64 + Sync,
{
    let dim = start.u.len();
    let mut seen = Vec::new();
    let eval = |u: Vec<f64>, seen: &mut Vec<Evaluated>| {
        let loss = f(&u);
        seen.push(Evaluated { u: u.clone(), loss });
        (u, loss)
    };
    let mut simplex: Vec<(Vec<f64>, f64)> = vec![(start.u.clone(), start.loss)];
    for d in 0..dim {
        let mut v = start.u.clone();
        v[d] = if v[d] + 0.12 <= 1.0 {
            v[d] + 0.12
        } else {
            v[d] - 0.12
        };
        simplex.push(eval(v, &mut seen));
    }
    let clamp = |v: f64| v.clamp(0.0, 1.0);
    while seen.len() < budget && !stop() {
        simplex.sort_by(|a, b| a.1.total_cmp(&b.1));
        let (f_best, f_second, f_worst) = (simplex[0].1, simplex[dim - 1].1, simplex[dim].1);
        let centroid: Vec<f64> = (0..dim)
            .map(|j| simplex.iter().take(dim).map(|p| p.0[j]).sum::<f64>() / dim as f64)
            .collect();
        let worst = simplex[dim].0.clone();
        let at = |t: f64, from: &[f64]| -> Vec<f64> {
            (0..dim)
                .map(|j| clamp(centroid[j] + t * (from[j] - centroid[j])))
                .collect()
        };
        let (x_r, f_r) = eval(at(-1.0, &worst), &mut seen);
        if f_r < f_best {
            let (x_e, f_e) = eval(at(2.0, &x_r), &mut seen);
            simplex[dim] = if f_e < f_r { (x_e, f_e) } else { (x_r, f_r) };
        } else if f_r < f_second {
            simplex[dim] = (x_r, f_r);
        } else {
            let (x_c, f_c) = eval(at(0.5, &worst), &mut seen);
            if f_c < f_worst {
                simplex[dim] = (x_c, f_c);
            } else {
                let best = simplex[0].0.clone();
                for p in simplex.iter_mut().skip(1) {
                    let v: Vec<f64> = (0..dim)
                        .map(|j| clamp(best[j] + 0.5 * (p.0[j] - best[j])))
                        .collect();
                    *p = eval(v, &mut seen);
                }
            }
        }
    }
    seen
}

/// Euclidean distance in the unit cube.
pub fn distance(a: &[f64], b: &[f64]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f64>()
        .sqrt()
}

/// Least distance between two polish starts.
const START_SPACING: f64 = 0.3;

/// Minimise `f` on `[0, 1]^dim`: every point evaluated, best first. `progress` is called after
/// the samples and after the polishes with the points so far; `stop` ends the search early.
pub fn minimise<F>(
    f: &F,
    dim: usize,
    options: &MinimiseOptions,
    progress: &dyn Fn(&[Evaluated]),
    stop: &(dyn Fn() -> bool + Sync),
) -> Vec<Evaluated>
where
    F: Fn(&[f64]) -> f64 + Sync,
{
    let mut rng = StdRng::seed_from_u64(options.seed);
    let mut samples = latin_hypercube(&mut rng, options.samples.max(1), dim);
    samples.extend(
        options
            .starts
            .iter()
            .filter(|u| u.len() == dim)
            .map(|u| u.iter().map(|v| v.clamp(0.0, 1.0)).collect()),
    );
    let mut all: Vec<Evaluated> = samples
        .into_par_iter()
        .map(|u| {
            let loss = if stop() { f64::INFINITY } else { f(&u) };
            Evaluated { u, loss }
        })
        .collect();
    all.sort_by(|a, b| a.loss.total_cmp(&b.loss));
    progress(&all);
    // Polish from the best samples that lie apart (different set-ups, not one basin twice),
    // in parallel; each polish is deterministic, so the result is too.
    let mut starts: Vec<&Evaluated> = Vec::new();
    for e in &all {
        if starts.len() >= options.polishes || !e.loss.is_finite() {
            break;
        }
        if starts.iter().all(|s| distance(&s.u, &e.u) > START_SPACING) {
            starts.push(e);
        }
    }
    let polished: Vec<Vec<Evaluated>> = starts
        .par_iter()
        .map(|start| nelder_mead(f, start, options.polish_evals, stop))
        .collect();
    all.extend(polished.into_iter().flatten());
    all.sort_by(|a, b| a.loss.total_cmp(&b.loss));
    progress(&all);
    all
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_the_bottom_of_a_bowl_and_repeats_itself() {
        let f = |u: &[f64]| {
            u.iter()
                .enumerate()
                .map(|(i, v)| (v - 0.1 * (i + 1) as f64).powi(2))
                .sum::<f64>()
        };
        let opts = MinimiseOptions {
            samples: 64,
            polishes: 2,
            polish_evals: 400,
            seed: 7,
            starts: Vec::new(),
        };
        let a = minimise(&f, 4, &opts, &|_| {}, &|| false);
        let b = minimise(&f, 4, &opts, &|_| {}, &|| false);
        assert!(a[0].loss < 1e-6, "{}", a[0].loss);
        assert_eq!(a[0], b[0]);
    }
}
