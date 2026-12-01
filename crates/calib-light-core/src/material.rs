use std::f64::consts::PI;

use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

use crate::source::PolarizationState;
use crate::units::{SpectralCurve, Tagged};

/// Empirical reflective BRDF model for planar calibration targets (E Ink, ceramic, glossy/matte).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TargetMaterial {
    pub name: String,
    /// Diffuse hemispherical reflectance of the white/light state (`0..1`).
    pub white_diffuse: Tagged<SpectralCurve>,
    /// Diffuse hemispherical reflectance of the black/dark state (`0..1`).
    pub black_diffuse: Tagged<SpectralCurve>,
    /// Normal-incidence specular reflectance (`F0`) of the outer cover layer (`0..1`).
    pub specular_f0: Tagged<SpectralCurve>,
    /// Cook-Torrance GGX surface roughness (`0.02..1.0`).
    pub ggx_roughness: Tagged<f64>,
    /// Empirical scalar weight on the specular lobe (`0.0` disables specular glare).
    pub specular_scale: Tagged<f64>,
    /// Empirical diffuse throughput multiplier under cross-polarized illumination/analysis.
    pub cross_pol_diffuse_factor: Tagged<f64>,
    /// Empirical specular suppression multiplier under cross-polarization.
    pub cross_pol_specular_factor: Tagged<f64>,
    /// Empirical specular multiplier under parallel polarization.
    pub parallel_pol_specular_factor: Tagged<f64>,
}

/// Evaluated BRDF components in `sr^-1`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BrdfComponents {
    pub diffuse_sr_inv: f64,
    pub specular_sr_inv: f64,
}

impl TargetMaterial {
    /// Evaluate diffuse and specular BRDF components (`sr^-1`) for a white fraction `w in [0, 1]`.
    ///
    /// `n` (surface normal), `wi` (toward light), and `wo` (toward camera) must be unit vectors.
    #[allow(clippy::too_many_arguments)]
    pub fn evaluate_brdf(
        &self,
        white_fraction: f64,
        n: Vector3<f64>,
        wi: Vector3<f64>,
        wo: Vector3<f64>,
        wavelength_nm: f64,
        source_pol: PolarizationState,
        camera_pol: PolarizationState,
    ) -> BrdfComponents {
        let ndotl = n.dot(&wi);
        let ndotv = n.dot(&wo);
        if ndotl <= 0.0 || ndotv <= 0.0 {
            return BrdfComponents {
                diffuse_sr_inv: 0.0,
                specular_sr_inv: 0.0,
            };
        }

        let w = white_fraction.clamp(0.0, 1.0);
        let rho_w = self
            .white_diffuse
            .value
            .sample(wavelength_nm)
            .clamp(0.0, 1.0);
        let rho_b = self
            .black_diffuse
            .value
            .sample(wavelength_nm)
            .clamp(0.0, 1.0);
        let rho_d = w * rho_w + (1.0 - w) * rho_b;

        let (pol_diff, pol_spec) = match (source_pol, camera_pol) {
            (PolarizationState::LinearVertical, PolarizationState::LinearHorizontal)
            | (PolarizationState::LinearHorizontal, PolarizationState::LinearVertical) => (
                self.cross_pol_diffuse_factor.value.clamp(0.0, 1.0),
                self.cross_pol_specular_factor.value.clamp(0.0, 1.0),
            ),
            (PolarizationState::LinearVertical, PolarizationState::LinearVertical)
            | (PolarizationState::LinearHorizontal, PolarizationState::LinearHorizontal) => {
                (0.5, self.parallel_pol_specular_factor.value.clamp(0.0, 2.0))
            }
            (PolarizationState::Unpolarized, PolarizationState::LinearVertical)
            | (PolarizationState::Unpolarized, PolarizationState::LinearHorizontal)
            | (PolarizationState::LinearVertical, PolarizationState::Unpolarized)
            | (PolarizationState::LinearHorizontal, PolarizationState::Unpolarized) => (0.5, 0.5),
            (PolarizationState::Unpolarized, PolarizationState::Unpolarized) => (1.0, 1.0),
        };

        let diffuse_sr_inv = pol_diff * (rho_d / PI);

        let spec_scale = self.specular_scale.value.max(0.0);
        let specular_sr_inv = if spec_scale <= 0.0 {
            0.0
        } else {
            let h_vec = wi + wo;
            if h_vec.norm_squared() < 1e-18 {
                0.0
            } else {
                let h = h_vec.normalize();
                let ndoth = n.dot(&h).clamp(0.0, 1.0);
                let vdoth = wo.dot(&h).clamp(0.0, 1.0);
                let rough = self.ggx_roughness.value.clamp(0.02, 1.0);
                let alpha = rough * rough;
                let a2 = alpha * alpha;
                let denom = ndoth * ndoth * (a2 - 1.0) + 1.0;
                let d_ggx = a2 / (PI * denom * denom).max(1e-18);

                let f0 = self.specular_f0.value.sample(wavelength_nm).clamp(0.0, 1.0);
                let fresnel = f0 + (1.0 - f0) * (1.0 - vdoth).powi(5);

                let k = ((alpha + 1.0) * (alpha + 1.0)) / 8.0;
                let g1_l = ndotl / (ndotl * (1.0 - k) + k).max(1e-9);
                let g1_v = ndotv / (ndotv * (1.0 - k) + k).max(1e-9);
                let g = g1_l * g1_v;

                pol_spec * spec_scale * (d_ggx * fresnel * g) / (4.0 * ndotl * ndotv).max(1e-6)
            }
        };

        BrdfComponents {
            diffuse_sr_inv,
            specular_sr_inv,
        }
    }

    /// Reflective E Ink display baseline prior (frontlight off, matte/satin cover glass).
    /// All reflectance parameters are tagged `Assumed` until measured on hardware.
    pub fn e_ink_reflective_default() -> Self {
        Self {
            name: "Reflective E Ink (Nominal Assumed)".into(),
            white_diffuse: Tagged::assumed(
                SpectralCurve::from_points(vec![
                    [400.0, 0.36],
                    [450.0, 0.42],
                    [525.0, 0.46],
                    [630.0, 0.48],
                    [850.0, 0.52],
                ]),
                Some("Unmeasured E Ink white-state prior; measure with spectrometer/reference target".into()),
            ),
            black_diffuse: Tagged::assumed(
                SpectralCurve::from_points(vec![
                    [400.0, 0.055],
                    [450.0, 0.050],
                    [525.0, 0.048],
                    [630.0, 0.052],
                    [850.0, 0.140],
                ]),
                Some("Unmeasured E Ink black-state prior (note potential NIR contrast drop)".into()),
            ),
            specular_f0: Tagged::assumed(
                SpectralCurve::constant(0.04),
                Some("Uncoated glass/PMMA cover Fresnel F0 ~ 4%".into()),
            ),
            ggx_roughness: Tagged::assumed(0.18, Some("Satin/anti-glare cover roughness prior".into())),
            specular_scale: Tagged::assumed(1.0, None),
            cross_pol_diffuse_factor: Tagged::assumed(
                0.45,
                Some("Nominal depolarization retention for microcapsule layer".into()),
            ),
            cross_pol_specular_factor: Tagged::assumed(
                0.04,
                Some("Nominal polarizer extinction on specular cover glare".into()),
            ),
            parallel_pol_specular_factor: Tagged::assumed(0.95, None),
        }
    }

    /// Diffuse ceramic calibration plate prior.
    pub fn ceramic_matte_default() -> Self {
        Self {
            name: "Ceramic Matte Target (Nominal Assumed)".into(),
            white_diffuse: Tagged::assumed(
                SpectralCurve::from_points(vec![[400.0, 0.80], [550.0, 0.86], [850.0, 0.84]]),
                Some("Nominal matte ceramic white reflectance".into()),
            ),
            black_diffuse: Tagged::assumed(
                SpectralCurve::from_points(vec![[400.0, 0.035], [550.0, 0.030], [850.0, 0.045]]),
                Some("Nominal chrome-oxide matte pattern ink".into()),
            ),
            specular_f0: Tagged::assumed(SpectralCurve::constant(0.03), None),
            ggx_roughness: Tagged::assumed(0.45, None),
            specular_scale: Tagged::assumed(0.35, None),
            cross_pol_diffuse_factor: Tagged::assumed(0.48, None),
            cross_pol_specular_factor: Tagged::assumed(0.05, None),
            parallel_pol_specular_factor: Tagged::assumed(0.95, None),
        }
    }

    /// Glossy uncoated glass cover display prior (strong directional glare).
    pub fn glossy_glass_display_default() -> Self {
        let mut mat = Self::e_ink_reflective_default();
        mat.name = "Glossy Glass Display (Nominal Assumed)".into();
        mat.ggx_roughness = Tagged::assumed(0.06, Some("Glossy glass cover".into()));
        mat.specular_scale = Tagged::assumed(1.2, None);
        mat
    }

    /// Low-glare matte paper calibration print prior.
    pub fn matte_paper_default() -> Self {
        Self {
            name: "Matte Paper Print (Nominal Assumed)".into(),
            white_diffuse: Tagged::assumed(SpectralCurve::constant(0.78), None),
            black_diffuse: Tagged::assumed(SpectralCurve::constant(0.045), None),
            specular_f0: Tagged::assumed(SpectralCurve::constant(0.02), None),
            ggx_roughness: Tagged::assumed(0.55, None),
            specular_scale: Tagged::assumed(0.15, None),
            cross_pol_diffuse_factor: Tagged::assumed(0.47, None),
            cross_pol_specular_factor: Tagged::assumed(0.05, None),
            parallel_pol_specular_factor: Tagged::assumed(0.95, None),
        }
    }
}
