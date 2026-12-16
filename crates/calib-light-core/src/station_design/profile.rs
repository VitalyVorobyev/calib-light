//! Luminance profiles of a surface of revolution beyond its meridian taper: a window in radius
//! shared by the segments of a curved reflector, and a fixed pattern of azimuthal sectors.

use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

/// Raised-cosine ramp: `0` at `dist = 0`, `1` from `dist = width` on (`1` for a hard edge).
pub(crate) fn ramp(dist: f64, width: f64) -> f64 {
    if width <= 0.0 || dist >= width {
        1.0
    } else {
        0.5 * (1.0 - (PI * (dist / width).clamp(0.0, 1.0)).cos())
    }
}

/// Window in horizontal radius: `1` inside `r_m`, rising from `0` over `taper_m` at each end, `0`
/// outside. Several segments of one curved surface share it, so its edges stay smooth across
/// segment joints.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RadialWindow {
    pub r_m: [f64; 2],
    pub taper_m: [f64; 2],
}

impl RadialWindow {
    /// Relative radiance at radius `r`.
    pub fn factor(&self, r: f64) -> f64 {
        let [a, b] = self.r_m;
        if r < a || r > b {
            return 0.0;
        }
        ramp(r - a, self.taper_m[0]) * ramp(b - r, self.taper_m[1])
    }
}

/// A fixed on/off pattern of `on.len()` equal azimuthal sectors, sector `k` spanning
/// `[phase + kΔ, phase + (k+1)Δ)` from `+X` toward `+Y`. An on/off boundary is a raised cosine
/// of full width `edge_taper_deg` centred on it (`0`: a hard edge).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AzimuthSectors {
    pub on: Vec<bool>,
    #[serde(default)]
    pub phase_deg: f64,
    #[serde(default)]
    pub edge_taper_deg: f64,
}

impl AzimuthSectors {
    fn pitch_deg(&self) -> f64 {
        360.0 / self.on.len().max(1) as f64
    }

    /// Relative radiance at azimuth `phi_rad`.
    pub fn factor(&self, phi_rad: f64) -> f64 {
        let n = self.on.len();
        if n == 0 {
            return 1.0;
        }
        let pitch = self.pitch_deg();
        let a = (phi_rad.to_degrees() - self.phase_deg).rem_euclid(360.0);
        let k = ((a / pitch) as usize).min(n - 1);
        let u = a - pitch * k as f64;
        let half = 0.5 * self.edge_taper_deg.clamp(0.0, pitch);
        let this = self.on[k];
        // Across a boundary at distance d inside this sector: 1/2 on it, the sector's own value
        // from d = half on.
        let blend = |d: f64, other: bool| {
            if this == other || half <= 0.0 || d >= half {
                None
            } else {
                let s = 0.5 * (1.0 + (0.5 * PI * d / half).sin());
                Some(if this { s } else { 1.0 - s })
            }
        };
        blend(u, self.on[(k + n - 1) % n])
            .or_else(|| blend(pitch - u, self.on[(k + 1) % n]))
            .unwrap_or(if this { 1.0 } else { 0.0 })
    }

    /// Mean of [`Self::factor`] over the full turn.
    pub fn mean_factor(&self) -> f64 {
        const N: usize = 2880;
        (0..N)
            .map(|i| self.factor(std::f64::consts::TAU * (i as f64 + 0.5) / N as f64))
            .sum::<f64>()
            / N as f64
    }

    /// Short label: the off sectors as indices, e.g. `off_0_7_8`.
    pub fn label(&self) -> String {
        let off: Vec<String> = self
            .on
            .iter()
            .enumerate()
            .filter(|(_, on)| !**on)
            .map(|(k, _)| k.to_string())
            .collect();
        if off.is_empty() {
            "all_on".into()
        } else {
            format!("off_{}", off.join("_"))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_radial_window_is_zero_outside_and_one_in_its_flat_part() {
        let w = RadialWindow {
            r_m: [0.1, 0.4],
            taper_m: [0.1, 0.05],
        };
        assert_eq!(w.factor(0.05), 0.0);
        assert_eq!(w.factor(0.45), 0.0);
        assert!((w.factor(0.15) - 0.5).abs() < 1e-12);
        assert_eq!(w.factor(0.3), 1.0);
        assert!((w.factor(0.375) - 0.5).abs() < 1e-12);
    }

    #[test]
    fn sectors_switch_and_blend_across_their_boundaries() {
        let mut on = vec![true; 16];
        on[0] = false;
        let hard = AzimuthSectors {
            on: on.clone(),
            phase_deg: 0.0,
            edge_taper_deg: 0.0,
        };
        assert_eq!(hard.factor(10f64.to_radians()), 0.0);
        assert_eq!(hard.factor(30f64.to_radians()), 1.0);
        assert_eq!(hard.factor((-5f64).to_radians()), 1.0);
        assert!((hard.mean_factor() - 15.0 / 16.0).abs() < 1e-9);
        let soft = AzimuthSectors {
            edge_taper_deg: 10.0,
            ..hard.clone()
        };
        // Half way on the boundary, the sector's own value 5° inside it.
        assert!((soft.factor(1e-9) - 0.5).abs() < 1e-6);
        assert!((soft.factor((22.5f64 - 1e-9).to_radians()) - 0.5).abs() < 1e-6);
        assert!(soft.factor(5.5f64.to_radians()).abs() < 1e-12);
        assert!((soft.factor(28.0f64.to_radians()) - 1.0).abs() < 1e-12);
        let mid = soft.factor(2.5f64.to_radians());
        assert!(mid > 0.0 && mid < 0.5);
        // A soft edge moves light from one side to the other without changing the mean.
        assert!((soft.mean_factor() - 15.0 / 16.0).abs() < 1e-3);
        assert_eq!(hard.label(), "off_0");
    }
}
