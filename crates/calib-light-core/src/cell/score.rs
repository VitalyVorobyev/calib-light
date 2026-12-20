//! A cell's score over a working volume: every camera at every target pose, aggregated into
//! quantities with a physical meaning (the book's *Cell objective* chapter).
//!
//! - **Expected yield**: the share of the markers wholly in view that are expected to be decoded.
//! - **Centre noise** (px, per axis): the RMS over the decoded markers of `κ ×` the
//!   Cramér–Rao bound over the whole markers, what the sensor's noise does to a ring centre; κ
//!   is the detector's
//!   efficiency against the bound, one number for every set-up.
//! - **Light structure** (px, per axis): the RMS of the centre shift the light's structure at
//!   the marker scale causes ([`super::structure`]), after each view's affine part, which a
//!   calibration absorbs, is removed.
//! - **Light error** = `√(noise² + bias²)`: what the light adds to a ring centre's error that a
//!   calibration cannot take out. The detector's own distortion bias, the same under any light,
//!   is not part of it.
//! - **Worst view**, the views lost (at least 20 whole markers, under 80 % expected found),
//!   glare (an emitter mirrored into a camera, a diagnostic) and the veil steps it puts across
//!   markers, saturation, and the electrical power.

use nalgebra::Isometry3;
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use super::solve::SolvedCell;
use super::view::{CellCamera, CellTarget, ViewOptions, ViewPrediction, predict_view};

/// The detector's efficiency against the Cramér–Rao bound, `κ` (one global number; its
/// calibration is in `docs/measurements/cell_objective_p29.md`).
pub const DEFAULT_KAPPA: f64 = 1.0;

/// A view in the volume, with its pose and camera.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ScoredView {
    pub pose: usize,
    pub prediction: ViewPrediction,
    /// The lights on for this view when they are switched per pose or camera (empty: all).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub lights: Vec<String>,
}

/// The aggregate score.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct CellScore {
    pub views: usize,
    pub whole: usize,
    pub expected_yield: f64,
    pub views_lost: usize,
    pub crb_rms_px: f64,
    pub noise_px: f64,
    pub bias_px: f64,
    pub light_error_px: f64,
    /// The view with the largest light error, and its value.
    pub worst_view: Option<(usize, String)>,
    pub worst_light_error_px: f64,
    pub white_dn: f64,
    pub black_dn: f64,
    pub michelson: f64,
    pub michelson_p10: f64,
    pub veil_dn: f64,
    pub saturated: f64,
    pub glare_views: usize,
    /// Views with a veil step above the limit across a marker ([`ViewPrediction::veil_step`]).
    #[serde(default)]
    pub veil_step_views: usize,
    /// The largest veil step found (DN) and as a share of the marker's white–black difference.
    #[serde(default)]
    pub veil_step_max_dn: f64,
    #[serde(default)]
    pub veil_step_max_share: f64,
    /// The veil's largest spread over one marker's footprint at an emitter image (DN).
    #[serde(default)]
    pub veil_spread_max_dn: f64,
    pub blur_sigma_px: f64,
    pub electrical_power_w: f64,
    pub radiant_power_w: f64,
}

fn percentile(v: &mut [f64], q: f64) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    v.sort_by(f64::total_cmp);
    v[((v.len() - 1) as f64 * q).round() as usize]
}

/// Every camera of `cameras` at every pose of `poses` in `cell`, in parallel.
pub fn predict_volume(
    cell: &SolvedCell,
    cameras: &[CellCamera],
    target: &CellTarget,
    poses: &[Isometry3<f64>],
    wavelength_nm: f64,
    options: &ViewOptions,
) -> Vec<ScoredView> {
    let jobs: Vec<(usize, &CellCamera)> = poses
        .iter()
        .enumerate()
        .flat_map(|(i, _)| cameras.iter().map(move |c| (i, c)))
        .collect();
    jobs.par_iter()
        .filter_map(|(i, cam)| {
            predict_view(cell, cam, target, &poses[*i], wavelength_nm, options).map(|prediction| {
                ScoredView {
                    pose: *i,
                    prediction,
                    lights: Vec::new(),
                }
            })
        })
        .collect()
}

/// The score of `views` with detector efficiency `kappa`.
pub fn score(views: &[ScoredView], kappa: f64, cell: &SolvedCell) -> CellScore {
    let mut s = CellScore {
        views: views.len(),
        electrical_power_w: cell.electrical_power_w,
        radiant_power_w: cell.radiant_power_w,
        ..CellScore::default()
    };
    let (mut found, mut crb2, mut bias2) = (0.0, 0.0, 0.0);
    let (mut whites, mut blacks, mut mich, mut veils, mut sat, mut blur) = (
        Vec::new(),
        Vec::new(),
        Vec::new(),
        Vec::new(),
        Vec::new(),
        Vec::new(),
    );
    for v in views {
        let p = &v.prediction;
        s.whole += p.whole;
        found += p.expected_found;
        let w = p.whole as f64;
        crb2 += w * p.crb_rms_px.powi(2);
        bias2 += w * p.bias_after_affine_px.powi(2);
        if p.whole >= 20 && p.expected_found < 0.8 * p.whole as f64 {
            s.views_lost += 1;
        }
        if p.veil_step {
            s.veil_step_views += 1;
        }
        s.veil_step_max_dn = s.veil_step_max_dn.max(p.veil_step_dn);
        s.veil_step_max_share = s.veil_step_max_share.max(p.veil_step_share);
        s.veil_spread_max_dn = s.veil_spread_max_dn.max(p.veil_spread_dn);
        if p.glare {
            s.glare_views += 1;
        }
        let err = (kappa * kappa * p.crb_rms_px.powi(2) + p.bias_after_affine_px.powi(2)).sqrt();
        if err > s.worst_light_error_px {
            s.worst_light_error_px = err;
            s.worst_view = Some((v.pose, p.camera.clone()));
        }
        whites.push(p.white_dn);
        blacks.push(p.black_dn);
        mich.push(p.michelson);
        veils.push(p.veil_dn);
        sat.push(p.saturated);
        blur.push(p.blur_sigma_px);
    }
    let wsum: f64 = views.iter().map(|v| v.prediction.whole as f64).sum();
    if s.whole > 0 {
        s.expected_yield = found / s.whole as f64;
    }
    if wsum > 0.0 {
        s.crb_rms_px = (crb2 / wsum).sqrt();
        s.noise_px = kappa * s.crb_rms_px;
        s.bias_px = (bias2 / wsum).sqrt();
        s.light_error_px = (s.noise_px.powi(2) + s.bias_px.powi(2)).sqrt();
    }
    s.white_dn = percentile(&mut whites, 0.5);
    s.black_dn = percentile(&mut blacks, 0.5);
    s.michelson = percentile(&mut mich.clone(), 0.5);
    s.michelson_p10 = percentile(&mut mich, 0.1);
    s.veil_dn = percentile(&mut veils, 0.5);
    s.saturated = if sat.is_empty() {
        0.0
    } else {
        sat.iter().sum::<f64>() / sat.len() as f64
    };
    s.blur_sigma_px = percentile(&mut blur, 0.5);
    s
}
