//! One ring marker's image as a radial profile, and what it allows: the centre's precision
//! (Cramér–Rao), its decodability, and the white and black levels a detector reads around it.
//!
//! # The model
//!
//! A coded ring-grid marker (ringgrid's) is two black rings of width `w` centred at the radii
//! `r_i` and `r_o`, with the code band between them (sectors white or black) on white paper.
//! Scaled to the image by `k` px/m and blurred by a Gaussian of σ (the blur budget's, the pixel
//! included), a radial cut across a white sector and one across a black sector are
//!
//! ```text
//! T_w(r) = [Φ((r−e₁)/σ) − Φ((r−e₂)/σ)] + [Φ((r−e₃)/σ) − Φ((r−e₄)/σ)],
//! T_b(r) =  Φ((r−e₁)/σ) − Φ((r−e₄)/σ),        I(r) = W − ΔI · T(r),
//! ```
//!
//! with `e₁…e₄ = k (r_i ∓ w/2), k (r_o ∓ w/2)` the ink edges, `W` the white level and `ΔI` the
//! white-minus-black difference in DN (the veil adds to both). The one-dimensional edge blur is
//! exact for σ ≪ r; the inner ring's inner edge is the shortest radius (≈ 8 px at the far end of
//! the six-camera range against σ ≈ 2 px).
//!
//! **Precision.** A fit of the marker's image for its centre `(x₀, y₀)` is at best as precise as
//! the Cramér–Rao bound of white Gaussian pixel noise of variance `v(I)` (the EMVA linear model,
//! shot, read and quantisation noise, at the pixel's own level). With `∂I/∂x₀ = −I′(r) cos φ`,
//!
//! ```text
//! J_xx = Σ_pixels (∂I/∂x₀)² / v = π ∫ I′(r)² / v(I(r)) r dr,       σ_x₀ ≥ 1/√J_xx,
//! ```
//!
//! half the marker's angle taken on each cut. A detector is less efficient than the bound by a
//! factor κ ≥ 1, one number for every marker (calibrated once, `docs/measurements`).
//!
//! **Bias.** The light's effect on the centre's position is in [`super::structure`].
//!
//! **Decodability.** ringgrid reads the code band on three circles at 0.9, 1 and 1.1 of its
//! centre radius, averages each sector, and rejects a marker whose sector contrast
//! (`max − min`) is under 3 % of full scale (`DecodeConfig::min_decode_contrast`), then needs an
//! exact codeword. The band is `r_o − r_i − w` wide (0.056 pitch on the station's targets), so
//! blur takes its contrast first: `C = ΔI · mean_k [T_b(r_k) − T_w(r_k)]`. A marker decodes
//! with probability `Φ((C − C_min)/(√2 σ_s)) · (1 − Φ(−C/(2σ_s)))¹⁶`, `σ_s` the noise of a
//! sector mean. **This is no longer the predictor's yield**: it made yield grow with the level,
//! which a render at 2.5 × the exposure refuted. The predictor's chance that a marker is found is
//! [`super::yield_model`]'s, refitted on renders; `p_detect` here is kept as a diagnostic.

use std::f64::consts::{PI, SQRT_2};

/// Gaussian cumulative distribution.
pub fn phi(x: f64) -> f64 {
    0.5 * (1.0 + libm::erf(x / SQRT_2))
}

fn gauss(x: f64, sigma: f64) -> f64 {
    (-0.5 * (x / sigma).powi(2)).exp() / (sigma * (2.0 * PI).sqrt())
}

/// ringgrid's minimum sector contrast, a share of full scale (`DecodeConfig`'s default).
pub const MIN_DECODE_CONTRAST: f64 = 0.03;

/// The ring geometry of a coded ring-grid target (m).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RingGeometry {
    pub pitch_m: f64,
    pub inner_radius_m: f64,
    pub outer_radius_m: f64,
    pub ring_width_m: f64,
}

impl RingGeometry {
    /// The outermost inked radius (m).
    pub fn outer_ink_m(&self) -> f64 {
        self.outer_radius_m + 0.5 * self.ring_width_m
    }

    /// The code band's width (m).
    pub fn code_band_m(&self) -> f64 {
        self.outer_radius_m - self.inner_radius_m - self.ring_width_m
    }
}

/// What the light and the lens make of one marker.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MarkerImage {
    /// Image scale (px per m of target), the geometric mean of the projection's two.
    pub scale_px_per_m: f64,
    /// Blur σ (px), the pixel included.
    pub sigma_px: f64,
    /// White level with the veil (DN), black level with the veil.
    pub white_dn: f64,
    pub black_dn: f64,
}

/// What a marker allows.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MarkerResult {
    /// The Cramér–Rao bound of the centre, per axis (px).
    pub crb_px: f64,
    /// The code band's sector contrast (DN).
    pub decode_contrast_dn: f64,
    /// Probability that the marker is decoded under the code-band contrast model (a diagnostic:
    /// the predictor's yield is [`super::yield_model`]'s).
    pub p_detect: f64,
    /// The 90th and 10th percentiles of the pixels within 0.6 pitch of the centre (DN).
    pub p90_dn: f64,
    pub p10_dn: f64,
}

/// Radial samples of the profile.
const SAMPLES: usize = 240;

/// Analyse `marker` of `rings` with pixel variance `variance(level_dn)` (DN²) on a sensor of
/// `max_dn` full scale.
pub fn analyse(
    rings: &RingGeometry,
    marker: &MarkerImage,
    variance: &dyn Fn(f64) -> f64,
    max_dn: f64,
) -> MarkerResult {
    let k = marker.scale_px_per_m;
    let s = marker.sigma_px.max(0.3);
    let half = 0.5 * rings.ring_width_m;
    let e = [
        k * (rings.inner_radius_m - half),
        k * (rings.inner_radius_m + half),
        k * (rings.outer_radius_m - half),
        k * (rings.outer_radius_m + half),
    ];
    let step = |r: f64, edge: f64| phi((r - edge) / s);
    let t_white = |r: f64| step(r, e[0]) - step(r, e[1]) + step(r, e[2]) - step(r, e[3]);
    let t_black = |r: f64| step(r, e[0]) - step(r, e[3]);
    let dt_white =
        |r: f64| gauss(r - e[0], s) - gauss(r - e[1], s) + gauss(r - e[2], s) - gauss(r - e[3], s);
    let dt_black = |r: f64| gauss(r - e[0], s) - gauss(r - e[3], s);
    let white = marker.white_dn.min(max_dn);
    let delta = (marker.white_dn.min(max_dn) - marker.black_dn.min(max_dn)).max(0.0);
    let level = |t: f64| (white - delta * t).clamp(0.0, max_dn);

    // Fisher information over both cuts (half the angle each).
    let r_max = e[3] + 5.0 * s;
    let dr = r_max / SAMPLES as f64;
    let mut info = 0.0;
    for i in 0..SAMPLES {
        let r = (i as f64 + 0.5) * dr;
        for (t, dt) in [(t_white(r), dt_white(r)), (t_black(r), dt_black(r))] {
            let w = 0.5 / variance(level(t)).max(1e-9);
            let d_i = -delta * dt;
            info += w * d_i * d_i * r * dr;
        }
    }
    let crb_px = if info > 0.0 {
        1.0 / (PI * info).sqrt()
    } else {
        f64::INFINITY
    };

    // The code band, sampled as ringgrid samples it.
    let r_c = 0.5 * (e[1] + e[2]);
    let contrast = [0.9, 1.0, 1.1]
        .iter()
        .map(|f| t_black(f * r_c) - t_white(f * r_c))
        .sum::<f64>()
        / 3.0
        * delta;
    let arc_px = 2.0 * PI * r_c / 16.0;
    let n_eff = (0.5 * arc_px * 3.0).clamp(1.0, 12.0);
    let sigma_s = (variance(level(0.5)) / n_eff).sqrt();
    let threshold = MIN_DECODE_CONTRAST * max_dn;
    let p_contrast = phi((contrast - threshold) / (SQRT_2 * sigma_s));
    let p_bits = (1.0 - phi(-contrast / (2.0 * sigma_s))).powi(16);
    let p_detect = if delta > 0.0 {
        p_contrast * p_bits
    } else {
        0.0
    };

    // Area-weighted percentiles within 0.6 pitch.
    let r_win = 0.6 * k * rings.pitch_m;
    let mut px: Vec<(f64, f64)> = Vec::with_capacity(2 * SAMPLES);
    let dw = r_win / SAMPLES as f64;
    for i in 0..SAMPLES {
        let r = (i as f64 + 0.5) * dw;
        px.push((level(t_white(r)), r));
        px.push((level(t_black(r)), r));
    }
    px.sort_by(|a, b| a.0.total_cmp(&b.0));
    let total: f64 = px.iter().map(|p| p.1).sum();
    let quantile = |q: f64| {
        let mut acc = 0.0;
        for (v, w) in &px {
            acc += w;
            if acc >= q * total {
                return *v;
            }
        }
        px.last().map_or(0.0, |p| p.0)
    };
    MarkerResult {
        crb_px,
        decode_contrast_dn: contrast,
        p_detect,
        p90_dn: quantile(0.9),
        p10_dn: quantile(0.1),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rings() -> RingGeometry {
        let p = 0.004;
        RingGeometry {
            pitch_m: p,
            inner_radius_m: 0.4 * p,
            outer_radius_m: 0.6 * p,
            ring_width_m: 0.144 * p,
        }
    }

    fn image(scale: f64, sigma: f64) -> MarkerImage {
        MarkerImage {
            scale_px_per_m: scale,
            sigma_px: sigma,
            white_dn: 100.0,
            black_dn: 20.0,
        }
    }

    #[test]
    fn a_single_sharp_edge_matches_the_closed_form() {
        // One circular edge of radius R, step ΔI, blur σ, uniform noise v:
        // J = π R ΔI² / (2 √π σ v)  ⇒  σ_x = √(2 √π σ v / (π R ΔI²)).
        // Two well separated rings give four such edges; their information adds.
        let r = rings();
        let m = image(10_000.0, 0.8);
        let v = 4.0;
        let res = analyse(&r, &m, &|_| v, 255.0);
        let radii = [0.328, 0.472, 0.528, 0.672].map(|f| f * 0.004 * 10_000.0);
        let j: f64 = radii
            .iter()
            .map(|rr| PI * rr * 80.0_f64.powi(2) / (2.0 * PI.sqrt() * 0.8 * v))
            .sum();
        let expected = 1.0 / j.sqrt();
        // The code band's half-black average removes part of the two middle edges' information.
        assert!(
            res.crb_px > expected && res.crb_px < 1.6 * expected,
            "{} vs {expected}",
            res.crb_px
        );
    }

    #[test]
    fn blur_costs_precision_and_the_code_band_first() {
        let r = rings();
        let sharp = analyse(&r, &image(6000.0, 1.0), &|l| 0.03 * l + 1.0, 255.0);
        let blurred = analyse(&r, &image(6000.0, 6.0), &|l| 0.03 * l + 1.0, 255.0);
        assert!(blurred.crb_px > sharp.crb_px);
        assert!(sharp.p_detect > 0.99, "{}", sharp.p_detect);
        assert!(
            blurred.p_detect < 0.5,
            "{} {}",
            blurred.p_detect,
            blurred.decode_contrast_dn
        );
        assert!(
            sharp.p90_dn > 95.0 && sharp.p10_dn < 30.0,
            "{} {}",
            sharp.p90_dn,
            sharp.p10_dn
        );
    }
}
