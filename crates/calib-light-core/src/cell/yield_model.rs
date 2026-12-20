//! The chance that a marker is found, refitted on etendue's rendered arms
//! (`docs/measurements/cell_yield_refit.md`). It replaces the decode model of [`super::marker`]
//! (a code band keeping 3 % of full scale after blur), which made yield grow with exposure: a
//! render of the soft-table arm at 2.5 × its exposure found the same share of markers wherever
//! nothing clipped.
//!
//! A marker is found with probability `1 / (1 + e^(−z))`, with
//!
//! ```text
//! z = c₀ + c₁ r + c₂ (r − 0.16)₊ + c₃ (r − 0.25)₊ + c_clip · clipped + c_step · step + c_obl · θ / 45°
//! ```
//!
//! - `r`, the **relative blur**: the blur σ (px) over the marker's outer radius in px along its
//!   most foreshortened axis (the projection's least singular value), capped at 0.5;
//! - `clipped`: the marker's paper level reaches full scale;
//! - `step`: the veil's steepest step across the footprint as a share of the marker's
//!   white–black difference (capped at 1), the mark a mirrored edge leaves;
//! - `θ`: the angle between the line of sight and the target's normal.
//!
//! The level matters only through clipping and a floor: a marker whose white–black difference is
//! under [`MIN_CONTRAST_SHARE`] of full scale is lost (never the case in the renders, whose least
//! was 14 % of full scale).

/// The fitted coefficients `[c₀, c₁, c₂, c₃, c_clip, c_step, c_obl]` (both rig-6 renders of the
/// soft-table arm, at its exposure and at 2.5 ×, 9974 markers).
pub const COEFFICIENTS: [f64; 7] = [
    4.95207, -8.69179, -6.39649, -87.2026, -2.5508, -5.06853, -1.41654,
];

/// The hinges of the relative blur.
pub const KNOTS: [f64; 2] = [0.16, 0.25];

/// The relative blur beyond which nothing changes (every marker is lost well before).
const REL_CAP: f64 = 0.5;

/// The least white–black difference, as a share of full scale, at which a marker can be found
/// (ringgrid's code-band threshold, applied to the unblurred marker).
pub const MIN_CONTRAST_SHARE: f64 = 0.03;

/// What the model reads of one marker.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MarkerFeatures {
    /// σ / (outer radius in px along the most foreshortened axis).
    pub relative_blur: f64,
    pub clipped: bool,
    /// The veil step's share of the white–black difference.
    pub veil_step_share: f64,
    pub obliquity_deg: f64,
    /// The white–black difference as a share of full scale.
    pub contrast_share: f64,
}

/// The chance the marker is found.
pub fn found_probability(f: &MarkerFeatures) -> f64 {
    if f.contrast_share.is_nan()
        || f.contrast_share < MIN_CONTRAST_SHARE
        || !f.relative_blur.is_finite()
    {
        return 0.0;
    }
    let r = f.relative_blur.clamp(0.0, REL_CAP);
    let [c0, c1, c2, c3, c_clip, c_step, c_obl] = COEFFICIENTS;
    let z = c0
        + c1 * r
        + c2 * (r - KNOTS[0]).max(0.0)
        + c3 * (r - KNOTS[1]).max(0.0)
        + if f.clipped { c_clip } else { 0.0 }
        + c_step * f.veil_step_share.clamp(0.0, 1.0)
        + c_obl * f.obliquity_deg / 45.0;
    1.0 / (1.0 + (-z).exp())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn marker(r: f64) -> MarkerFeatures {
        MarkerFeatures {
            relative_blur: r,
            clipped: false,
            veil_step_share: 0.0,
            obliquity_deg: 20.0,
            contrast_share: 0.2,
        }
    }

    #[test]
    fn yield_falls_off_a_cliff_in_relative_blur_and_not_with_the_level() {
        // Sharp: found; at 0.27 of the radius: about a coin toss; at a third: lost.
        assert!(found_probability(&marker(0.05)) > 0.97);
        let edge = found_probability(&marker(0.27));
        assert!(edge > 0.2 && edge < 0.8, "{edge}");
        assert!(found_probability(&marker(0.35)) < 0.01);
        // Monotone in r.
        let mut last = 1.0;
        for k in 0..50 {
            let p = found_probability(&marker(0.01 * f64::from(k)));
            assert!(p <= last + 1e-12);
            last = p;
        }
        // Twice the contrast changes nothing; clipping, a veil step and obliquity cost.
        let base = found_probability(&marker(0.15));
        let bright = MarkerFeatures {
            contrast_share: 0.4,
            ..marker(0.15)
        };
        assert_eq!(found_probability(&bright), base);
        for worse in [
            MarkerFeatures {
                clipped: true,
                ..marker(0.15)
            },
            MarkerFeatures {
                veil_step_share: 0.3,
                ..marker(0.15)
            },
            MarkerFeatures {
                obliquity_deg: 45.0,
                ..marker(0.15)
            },
        ] {
            assert!(found_probability(&worse) < base);
        }
        // Under the contrast floor: lost.
        let faint = MarkerFeatures {
            contrast_share: 0.01,
            ..marker(0.05)
        };
        assert_eq!(found_probability(&faint), 0.0);
    }
}
