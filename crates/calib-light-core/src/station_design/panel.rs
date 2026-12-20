//! The display target of the station-design study: the panel, its cover and the ring grids shown
//! on it.
//!
//! Dimensions are datasheet values; the cover was estimated from calibration data (thickness
//! with a given refractive index); every reflectance, the cover's finish and its optical coupling
//! to the ink are `Assumed`.

use etendue_radiometry::{PrintTransfer, fresnel_reflectance};
use serde::{Deserialize, Serialize};

use crate::pattern::{RingGridCoding, RingGridLattice, TargetPattern};
use crate::units::{SpectralCurve, Tagged};

/// Surface finish of the cover's outer face.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum CoverFinish {
    /// Polished: a mirror image, blurred only by the camera's pupil.
    Clear,
    /// Anti-glare: the mirror image is spread into a lobe of this full width at half maximum.
    AntiGlare { lobe_fwhm_deg: f64 },
}

/// How the cover meets the ink layer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CoverCoupling {
    /// Laminated: the ink scatters inside the cover material, so part of its light is trapped
    /// by internal reflection; the ink's own front meets the cover (relative index
    /// `n_front / n_cover`, a few 1e-4 of reflection for close indices).
    Bonded,
    /// A plate over an air gap: two more Fresnel faces, and the ink's own glossy front remains.
    AirGap,
}

/// Transparent layer over the ink.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PanelCover {
    pub thickness_m: Tagged<f64>,
    pub refractive_index: Tagged<f64>,
    pub finish: Tagged<CoverFinish>,
    pub coupling: Tagged<CoverCoupling>,
}

/// E-ink display used as a calibration target.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DisplayPanel {
    pub id: String,
    pub name: String,
    /// Active area `[width, height]` (m): target `x` spans the width, `y` the height.
    pub active_m: [f64; 2],
    /// Outline `[width, height]` (m) of the housing, concentric with the active area.
    pub housing_m: [f64; 2],
    pub resolution_px: [u32; 2],
    pub pixel_pitch_m: f64,
    /// Diffuse reflectance of the bare white and black ink versus wavelength (nm).
    pub ink_white: Tagged<SpectralCurve>,
    pub ink_black: Tagged<SpectralCurve>,
    /// Refractive index and lobe (FWHM, deg) of the ink film's own glossy front.
    pub ink_front_ior: Tagged<f64>,
    pub ink_front_lobe_fwhm_deg: Tagged<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cover: Option<PanelCover>,
}

/// One reflecting interface of the panel as the camera sees it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpecularLayer {
    /// Refractive index of the reflecting face (air on the other side).
    pub ior: f64,
    /// Gaussian σ (rad) of the reflected lobe about the mirror direction.
    pub lobe_sigma_rad: f64,
    /// Multiplier on the Fresnel reflectance (transmission of layers above, second faces).
    pub scale: f64,
}

/// σ (rad) of a Gaussian lobe of full width `fwhm_deg` at half maximum.
pub fn lobe_sigma_rad(fwhm_deg: f64) -> f64 {
    fwhm_deg.max(0.0).to_radians() / (8.0 * 2.0_f64.ln()).sqrt()
}

impl DisplayPanel {
    /// PocketBook InkPad Lite 9.7": 825 × 1200 px at 0.169 mm under a clear cover of about
    /// 1.5 mm. `white_405` is the bare white ink's reflectance at 405 nm (nominal 0.20).
    pub fn inkpad_lite(finish: CoverFinish, coupling: CoverCoupling, white_405: f64) -> Self {
        let note = |s: &str| Some(format!("Unmeasured: {s}"));
        Self {
            id: "inkpad_lite_97".into(),
            name: "PocketBook InkPad Lite 9.7\"".into(),
            active_m: [0.139425, 0.2028],
            housing_m: [0.173, 0.2362],
            resolution_px: [825, 1200],
            pixel_pitch_m: 0.000169,
            ink_white: Tagged::assumed(
                SpectralCurve::from_points(vec![[405.0, white_405], [525.0, 0.42]]),
                note("white ink, the prior of the earlier studies"),
            ),
            ink_black: Tagged::assumed(
                SpectralCurve::from_points(vec![[405.0, 0.025], [525.0, 0.028]]),
                note("black ink"),
            ),
            ink_front_ior: Tagged::assumed(1.57, note("PET front film of the ink layer")),
            ink_front_lobe_fwhm_deg: Tagged::assumed(15.0, note("gloss lobe of the ink's front")),
            cover: Some(PanelCover {
                thickness_m: Tagged::measured(
                    0.0015,
                    Some("Estimated by rig calibrations with n = 1.5 given (1.5–1.6 mm)".into()),
                ),
                refractive_index: Tagged::assumed(1.5, note("not separable from the thickness")),
                finish: Tagged::assumed(finish, note("cover finish")),
                coupling: Tagged::assumed(coupling, note("cover lamination")),
            }),
        }
    }

    /// The nominal panel: clear, bonded cover, white ink 0.20 at 405 nm.
    pub fn inkpad_lite_nominal() -> Self {
        Self::inkpad_lite(CoverFinish::Clear, CoverCoupling::Bonded, 0.20)
    }

    /// What the way to the ink and back costs its diffuse light: `etendue-radiometry`'s print
    /// transfer, bare or under a plate over an air gap with the ink's glossy front
    /// (`ink_front_ior`) facing air, or under a bonded cover (Saunderson). Built once for many
    /// points; its `factor` is the ink's radiance over `ρ E / π`.
    ///
    /// Under a bonded cover the ink's front faces the cover, not air, and the panel takes no
    /// front there, as before: the leaf's `with_front` would charge that 1.57/1.5 interface its
    /// hemispherical reflectance from the low side (1.3 % a pass, 2.8 % darker ink at ρ = 0.2),
    /// which is not what a film index-matched to the cover by its adhesive does; awaiting the
    /// leaf's decision on it.
    pub fn diffuse_optics(&self) -> PrintTransfer {
        let front = self.ink_front_ior.value;
        match &self.cover {
            None => PrintTransfer::bare().with_front(front),
            Some(cover) => {
                let n = cover.refractive_index.value;
                match cover.coupling.value {
                    CoverCoupling::Bonded => PrintTransfer::covered(n),
                    CoverCoupling::AirGap => PrintTransfer::air_gap(n).with_front(front),
                }
            }
        }
    }

    /// Reflectance factor `π L / E` of ink of bare reflectance `rho` under diffuse light, seen
    /// at `cos_view` from the normal: `rho` times [`Self::diffuse_optics`]' factor.
    pub fn diffuse_factor(&self, rho: f64, cos_view: f64) -> f64 {
        rho * self.diffuse_optics().factor(rho, cos_view)
    }

    /// The reflecting faces between the camera and the ink.
    pub fn specular_layers(&self) -> Vec<SpecularLayer> {
        let ink_front = SpecularLayer {
            ior: self.ink_front_ior.value,
            lobe_sigma_rad: lobe_sigma_rad(self.ink_front_lobe_fwhm_deg.value),
            scale: 1.0,
        };
        let Some(cover) = &self.cover else {
            return vec![ink_front];
        };
        let n = cover.refractive_index.value;
        let sigma = match cover.finish.value {
            CoverFinish::Clear => 0.0,
            CoverFinish::AntiGlare { lobe_fwhm_deg } => lobe_sigma_rad(lobe_fwhm_deg),
        };
        let r0 = fresnel_reflectance(1.0, n);
        match cover.coupling.value {
            CoverCoupling::Bonded => vec![SpecularLayer {
                ior: n,
                lobe_sigma_rad: sigma,
                scale: 1.0,
            }],
            // Both faces of the plate reflect (2R / (1 + R)); the ink's front is seen through it.
            // The plate's own reflectance and transmittance at normal incidence stay here until
            // `etendue-radiometry` exports the per-direction plate behind `PrintTransfer::air_gap`.
            CoverCoupling::AirGap => vec![
                SpecularLayer {
                    ior: n,
                    lobe_sigma_rad: sigma,
                    scale: 2.0 / (1.0 + r0),
                },
                SpecularLayer {
                    scale: ((1.0 - r0) / (1.0 + r0)).powi(2),
                    lobe_sigma_rad: ink_front.lobe_sigma_rad.hypot(sigma),
                    ..ink_front
                },
            ],
        }
    }
}

/// Coded hex ring grid as shown on the display.
fn coded_hex(rows: u32, long_row_cols: u32, pitch_m: f64) -> TargetPattern {
    TargetPattern::RingGrid {
        lattice: RingGridLattice::Hex,
        coding: RingGridCoding::Coded,
        rows,
        long_row_cols,
        pitch_m,
        outer_radius_m: 0.6 * pitch_m,
        inner_radius_m: 0.4 * pitch_m,
        ring_width_m: Some(0.144 * pitch_m),
    }
}

/// The 33 × 19 grid at 3.992 mm pitch shown to the six-camera rig (outer radius 2.395 mm, inner
/// 1.597 mm, ring width 0.575 mm).
pub fn ring_grid_33x19() -> TargetPattern {
    coded_hex(33, 19, 0.003992)
}

/// The 25 × 15 grid at 5.323 mm pitch shown to the three-camera rig.
pub fn ring_grid_25x15() -> TargetPattern {
    coded_hex(25, 15, 0.005323)
}

/// The 16 × 10 grid at 7.984 mm pitch shown to the three-camera rig.
pub fn ring_grid_16x10() -> TargetPattern {
    coded_hex(16, 10, 0.007984)
}

/// Outer ring radius (m) of a ring-grid pattern (the cell half-size of a PuzzleBoard).
pub fn feature_radius_m(pattern: &TargetPattern) -> f64 {
    match pattern {
        TargetPattern::RingGrid { outer_radius_m, .. } => *outer_radius_m,
        TargetPattern::PuzzleBoard { cell_size_m, .. } => 0.5 * cell_size_m,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bonded_cover_traps_about_half_of_the_ink_light() {
        let panel = DisplayPanel::inkpad_lite_nominal();
        // A perfect white under the cover returns everything that entered: with ρ = 1 the
        // normal-view factor is 1 − R₀ (Saunderson).
        assert!((panel.diffuse_factor(1.0, 1.0) - 0.96).abs() < 1e-12);
        // The bonded cover is etendue-radiometry's: 0.088 at ρ = 0.2 (etendue ADR 0013).
        let leaf = PrintTransfer::covered(1.5).factor(0.2, 1.0) * 0.2;
        let white = panel.diffuse_factor(0.20, 1.0);
        assert_eq!(white, leaf);
        assert!(white > 0.085 && white < 0.092, "{white}");
        // The contrast ratio falls a little (inter-reflection favours white).
        let black = panel.diffuse_factor(0.025, 1.0);
        assert!(white / black > 8.0 && white / black < 9.2);
    }

    /// The ink's glossy front (n = 1.57) loses its reflection on the way in and out when no
    /// cover is bonded to it: the bare panel is 0.854 ρ at normal view, not ρ (etendue ADR 0013,
    /// the 15 % the old model left out).
    #[test]
    fn bare_and_air_gap_panels_lose_the_ink_front() {
        let mut bare = DisplayPanel::inkpad_lite_nominal();
        bare.cover = None;
        let f = bare.diffuse_factor(0.2, 1.0) / 0.2;
        assert!((f - 0.854).abs() < 1e-3, "{f}");
        let gap = DisplayPanel::inkpad_lite(CoverFinish::Clear, CoverCoupling::AirGap, 0.2);
        let g = gap.diffuse_factor(0.2, 1.0) / 0.2;
        let expected = PrintTransfer::air_gap(1.5)
            .with_front(1.57)
            .factor(0.2, 1.0);
        assert!((g / expected - 1.0).abs() < 1e-12, "{g} {expected}");
        assert!(g < f, "{g} {f}");
    }

    #[test]
    fn layers_follow_the_cover() {
        let clear = DisplayPanel::inkpad_lite_nominal().specular_layers();
        assert_eq!(clear.len(), 1);
        assert_eq!(clear[0].lobe_sigma_rad, 0.0);
        let ag = DisplayPanel::inkpad_lite(
            CoverFinish::AntiGlare {
                lobe_fwhm_deg: 15.0,
            },
            CoverCoupling::Bonded,
            0.2,
        )
        .specular_layers();
        assert!((ag[0].lobe_sigma_rad.to_degrees() - 6.37).abs() < 0.01);
        let gap = DisplayPanel::inkpad_lite(CoverFinish::Clear, CoverCoupling::AirGap, 0.2)
            .specular_layers();
        assert_eq!(gap.len(), 2);
        assert!((gap[0].scale - 2.0 / 1.04).abs() < 1e-12 && gap[1].ior == 1.57);
        let mut bare = DisplayPanel::inkpad_lite_nominal();
        bare.cover = None;
        assert_eq!(bare.specular_layers().len(), 1);
    }

    #[test]
    fn displayed_grids_fit_the_active_area() {
        let panel = DisplayPanel::inkpad_lite_nominal();
        for (pattern, markers) in [
            (ring_grid_33x19(), 611),
            (ring_grid_25x15(), 363),
            (ring_grid_16x10(), 152),
        ] {
            let compiled = pattern.compile().expect("valid layout");
            let gt = compiled.ground_truth_features();
            assert_eq!(gt.len(), markers);
            let r = feature_radius_m(&pattern);
            for f in gt {
                assert!(f.position_target_m[0].abs() + r <= 0.5 * panel.active_m[0]);
                assert!(f.position_target_m[1].abs() + r <= 0.5 * panel.active_m[1]);
            }
        }
    }
}
