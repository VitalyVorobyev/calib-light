use std::f64::consts::PI;

use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

use crate::source::PolarizationState;
use crate::units::{SpectralCurve, Tagged};

/// Explicit physical surface stack model for BRDF evaluation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
#[derive(Default)]
pub enum SurfaceModel {
    /// Empirical Lambertian diffuse + Schlick GGX microfacet specular lobe.
    #[default]
    EmpiricalDielectric,
    /// Three-layer optical stack: air/cover dielectric Fresnel interface + optical spacer/gap + depolarizing diffuse substrate.
    LayeredDielectric {
        /// Cover layer index of refraction (e.g., 1.50 for glass/PMMA).
        cover_ior: Tagged<f64>,
        /// Cover layer thickness in millimeters (`mm`).
        cover_thickness_mm: Tagged<f64>,
        /// Beer-Lambert optical absorption coefficient in `mm^-1`.
        cover_absorption_per_mm: Tagged<f64>,
        /// Anti-reflection coating scale on cover Fresnel (`1.0` = uncoated, `0.15` = AR-coated).
        ar_reflectance_scale: Tagged<f64>,
        /// Substrate depolarization factor in `[0, 1]` (1.0 = fully depolarizing microcapsules).
        substrate_depolarization: Tagged<f64>,
    },
    /// Metallic / conductive surface with complex refractive index `(n, k)`.
    Conductor {
        /// Real refractive index curve `n(lambda)`.
        refractive_index_n: Tagged<SpectralCurve>,
        /// Extinction coefficient curve `k(lambda)`.
        extinction_k: Tagged<SpectralCurve>,
    },
}

/// How the diffuse lobe of a [`TargetMaterial`] shares the incident light with its specular
/// lobe.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DiffuseCoupling {
    /// Legacy behaviour: the Lambertian lobe `rho_d / pi` is added to the specular lobe
    /// independently of it. Energy is conserved only if the material's parameters keep
    /// `rho_d` plus the specular albedo below one (check with
    /// [`TargetMaterial::directional_albedo`]); a conductor with a sizeable `rho_d` beside its
    /// Fresnel reflectance reflects more light than it receives.
    #[default]
    Independent,
    /// The diffuse lobe receives only the light the specular interface does not reflect, on
    /// the way in and on the way out:
    ///
    /// ```text
    /// f_d = rho_d / pi * T(theta_i) * T(theta_o),   T(theta) = clamp(1 - s * F(theta), 0, 1)
    /// ```
    ///
    /// with `s` the material's `specular_scale` and `F(theta)` the model's unpolarized Fresnel
    /// reflectance against the macro normal: Schlick with `specular_f0` for
    /// [`SurfaceModel::EmpiricalDielectric`], exact `(Rs + Rp) / 2` of
    /// [`fresnel_conductor_sp`] for [`SurfaceModel::Conductor`]. It is reciprocal, and since
    /// the specular lobe reflects at most about `s * F` of what arrives, `rho_d <= 1` keeps the
    /// directional albedo at or below one for `s <= 1` (the tests check every preset and a
    /// parameter sweep numerically; with `s > 1` the specular lobe alone can exceed one). It only removes energy, it never redistributes the lost specular energy
    /// into the diffuse lobe (no multiple-scattering compensation). For a conductor `1 - F` is
    /// the fraction refracted into the metal and absorbed within its skin depth, so the coupled
    /// diffuse lobe is small (about `rho_d * (1 - s * R0)^2`): a metal has no subsurface diffuse.
    /// [`SurfaceModel::LayeredDielectric`] already weights its diffuse substrate by the cover's
    /// double-pass Fresnel transmittance ([`TargetMaterial::cover_double_pass_transmittance`]),
    /// so this coupling leaves it unchanged.
    FresnelComplement,
}

impl DiffuseCoupling {
    fn is_independent(&self) -> bool {
        *self == Self::Independent
    }
}

/// Empirical or multi-layer reflective BRDF model for planar calibration targets.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TargetMaterial {
    pub name: String,
    /// Physical surface model (`EmpiricalDielectric`, `LayeredDielectric`, or `Conductor`).
    #[serde(default)]
    pub surface_model: SurfaceModel,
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
    /// How the diffuse lobe shares light with the specular lobe; [`DiffuseCoupling::Independent`]
    /// (the legacy additive model) when absent from JSON.
    #[serde(default, skip_serializing_if = "DiffuseCoupling::is_independent")]
    pub diffuse_coupling: DiffuseCoupling,
}

/// Built-in material preset descriptor exposed to UI and CLI.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MaterialPreset {
    pub id: String,
    pub label: String,
    pub short_label: String,
    pub description: String,
    pub material: TargetMaterial,
}

/// Evaluated BRDF components in `sr^-1`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BrdfComponents {
    pub diffuse_sr_inv: f64,
    pub specular_sr_inv: f64,
}

/// Directional-hemispherical reflectance (albedo) of a surface for one view direction, split
/// into its diffuse and specular lobes (dimensionless; see
/// [`TargetMaterial::directional_albedo`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DirectionalAlbedo {
    pub diffuse: f64,
    pub specular: f64,
}

impl DirectionalAlbedo {
    /// Diffuse plus specular albedo: the reflected fraction of the incident light.
    pub fn total(&self) -> f64 {
        self.diffuse + self.specular
    }
}

/// Quadrature grid of [`TargetMaterial::directional_albedo`]: `[n_u, n_xi, n_phi]`.
const ALBEDO_GRID: [usize; 3] = [128, 256, 128];

/// Request payload for virtual goniometer BRDF evaluation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BrdfEvalRequest {
    pub material: TargetMaterial,
    pub incident_deg: f64,
    pub view_deg: f64,
    pub wavelength_nm: f64,
    #[serde(default)]
    pub source_pol: PolarizationState,
    #[serde(default)]
    pub camera_pol: PolarizationState,
}

/// One angular sample in the plane of incidence.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BrdfAngleSample {
    pub theta_o_deg: f64,
    pub diffuse_white: f64,
    pub diffuse_black: f64,
    pub specular: f64,
    pub total_white: f64,
    pub total_black: f64,
    pub michelson_contrast: f64,
    pub glare_fraction_white: f64,
    pub glare_fraction_black: f64,
    pub parallax_shift_um: f64,
}

/// Upper-hemisphere BRDF grid for 3D lobe mesh visualization.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BrdfPolarGrid {
    pub n_theta: usize,
    pub n_phi: usize,
    pub theta_deg: Vec<f64>,
    pub phi_deg: Vec<f64>,
    pub diffuse_values: Vec<f64>,
    pub specular_values: Vec<f64>,
}

/// Spectral reflectance and contrast sample across wavelength.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BrdfSpectralSample {
    pub wavelength_nm: f64,
    pub white_diffuse: f64,
    pub black_diffuse: f64,
    pub diffuse_contrast: f64,
    pub cover_transmittance: f64,
}

/// Comparison row across polarization configurations at the active `(incident_deg, view_deg)`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PolarizationComparisonRow {
    pub mode: String,
    pub diffuse_white: f64,
    pub specular: f64,
    pub total_white: f64,
    pub total_black: f64,
    pub glare_fraction_white: f64,
    pub michelson_contrast: f64,
}

/// Full virtual goniometer BRDF report.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BrdfEvalReport {
    pub model_kind: String,
    pub incident_deg: f64,
    pub view_deg: f64,
    pub wavelength_nm: f64,
    pub angular_slice: Vec<BrdfAngleSample>,
    pub polar_grid: BrdfPolarGrid,
    pub spectral_curve: Vec<BrdfSpectralSample>,
    pub polarization_comparison: Vec<PolarizationComparisonRow>,
    pub current_point: BrdfAngleSample,
}

/// Exact dielectric Fresnel power reflectances `(Rs, Rp)` for air (`n1=1.0`) to dielectric `n2`.
pub fn fresnel_dielectric_sp(cos_theta_i: f64, n2: f64) -> (f64, f64) {
    let cos_i = cos_theta_i.clamp(0.0, 1.0);
    let n = n2.max(1.0);
    let sin2_t = (1.0 - cos_i * cos_i) / (n * n);
    if sin2_t >= 1.0 {
        return (1.0, 1.0);
    }
    let cos_t = (1.0 - sin2_t).sqrt();
    let rs_num = cos_i - n * cos_t;
    let rs_den = cos_i + n * cos_t;
    let rp_num = n * cos_i - cos_t;
    let rp_den = n * cos_i + cos_t;
    let rs = (rs_num / rs_den.max(1e-12)).powi(2);
    let rp = (rp_num / rp_den.max(1e-12)).powi(2);
    (rs.clamp(0.0, 1.0), rp.clamp(0.0, 1.0))
}

/// Exact conductor Fresnel power reflectances `(Rs, Rp)` for air (`n1=1.0`) to complex `(n, k)`.
pub fn fresnel_conductor_sp(cos_theta_i: f64, n: f64, k: f64) -> (f64, f64) {
    let cos_i = cos_theta_i.clamp(1e-6, 1.0);
    let cos2 = cos_i * cos_i;
    let sin2 = (1.0 - cos2).max(0.0);
    let n2_k2 = n * n - k * k;
    let t0 = n2_k2 - sin2;
    let a2_b2 = (t0 * t0 + 4.0 * n * n * k * k).sqrt();
    let a = (0.5 * (a2_b2 + t0)).max(0.0).sqrt();

    let rs_num = a2_b2 + cos2 - 2.0 * a * cos_i;
    let rs_den = a2_b2 + cos2 + 2.0 * a * cos_i;
    let rs = (rs_num / rs_den.max(1e-12)).clamp(0.0, 1.0);

    let rp_num = rs * (a2_b2 * cos2 + sin2 * sin2 - 2.0 * a * cos_i * sin2);
    let rp_den = a2_b2 * cos2 + sin2 * sin2 + 2.0 * a * cos_i * sin2;
    let rp = (rp_num / rp_den.max(1e-12)).clamp(0.0, 1.0);
    (rs, rp)
}

/// GGX (Trowbridge-Reitz) normal distribution `D(h) = a^2 / (pi ((n.h)^2 (a^2 - 1) + 1)^2)`
/// (`sr^-1`), normalized so that `integral D(h) (n.h) d(omega_h) = 1` over the hemisphere.
#[inline]
fn ggx_ndf(ndoth: f64, alpha: f64) -> f64 {
    let a2 = alpha * alpha;
    let denom = ndoth * ndoth * (a2 - 1.0) + 1.0;
    a2 / (PI * denom * denom).max(1e-18)
}

/// Smallest view cosine used by [`TargetMaterial::specular_lobe_width_rad`]; keeps the lobe width
/// (and the refinement it drives) bounded at grazing view.
const MIN_LOBE_VIEW_COS: f64 = 0.2;

/// Crate GGX roughness (`ggx_roughness`, with `alpha = roughness²`) whose specular lobe has full
/// width at half maximum `fwhm_deg` (deg) in reflected-direction space at normal incidence.
///
/// Definition of the width: at normal view the reflected direction deviates from the mirror
/// direction by `2 θ_h` when the half vector is tilted by `θ_h`; the GGX distribution falls to
/// half its peak at `sin θ_h = α √((√2 − 1)/(1 − α²))`. The lobe FWHM is therefore
/// `4 θ_h,½`, i.e. `sin(fwhm/4)² = α² (√2 − 1)/(1 − α²)`, which inverts to
/// `α² = s² / (√2 − 1 + s²)` with `s = sin(fwhm/4)` and `roughness = √α`. Only the `D` term
/// defines the width (Fresnel and shadowing vary slowly across the lobe).
///
/// `fwhm_deg` is clamped to `[0, 179]` (a non-finite input yields `0`).
pub fn ggx_roughness_for_lobe_fwhm_deg(fwhm_deg: f64) -> f64 {
    let fwhm = if fwhm_deg.is_finite() {
        fwhm_deg.clamp(0.0, 179.0)
    } else {
        0.0
    };
    let s2 = (0.25 * fwhm.to_radians()).sin().powi(2);
    let alpha2 = s2 / (std::f64::consts::SQRT_2 - 1.0 + s2);
    alpha2.powf(0.25)
}

/// Normal-incidence Fresnel reflectance `F0 = ((n − 1)/(n + 1))²` of an air/dielectric interface.
fn normal_incidence_fresnel(ior: f64) -> f64 {
    ((ior - 1.0) / (ior + 1.0)).powi(2)
}

/// Refractive index of the ED103TC2 PET anti-glare front film (handoff §3.1).
const ED103TC2_PET_IOR: f64 = 1.57;

fn dir_from_zenith_azimuth_deg(zenith_deg: f64, azimuth_deg: f64) -> Vector3<f64> {
    let th = zenith_deg.to_radians();
    let ph = azimuth_deg.to_radians();
    Vector3::new(th.sin() * ph.cos(), th.sin() * ph.sin(), th.cos()).normalize()
}

fn dir_in_plane_deg(signed_theta_deg: f64) -> Vector3<f64> {
    let th = signed_theta_deg.to_radians();
    Vector3::new(th.sin(), 0.0, th.cos()).normalize()
}

impl TargetMaterial {
    /// Characteristic angular half-width (rad) of the specular lobe in incident-direction space
    /// for a viewer at cosine `cos_view = n·wo`.
    ///
    /// A half-vector tilt `δ` moves the mirrored incident direction by `2δ` in the plane of
    /// incidence and by `2δ·cos θ_v` across it, so the narrow axis of the lobe is
    /// `2 α cos θ_v`. `cos θ_v` is floored at [`MIN_LOBE_VIEW_COS`] so the width (and the
    /// quadrature refinement it drives) stays bounded at grazing view. Returns `0` when the
    /// specular lobe is disabled (`specular_scale <= 0`).
    pub fn specular_lobe_width_rad(&self, cos_view: f64) -> f64 {
        if self.specular_scale.value <= 0.0 {
            return 0.0;
        }
        2.0 * self.ggx_alpha(0.0) * cos_view.clamp(MIN_LOBE_VIEW_COS, 1.0)
    }

    /// Short identifier of the underlying surface model.
    pub fn model_kind_str(&self) -> &'static str {
        match self.surface_model {
            SurfaceModel::EmpiricalDielectric => "empirical_dielectric",
            SurfaceModel::LayeredDielectric { .. } => "layered_dielectric",
            SurfaceModel::Conductor { .. } => "conductor",
        }
    }

    /// GGX width `alpha` of the specular lobe: `roughness^2` (roughness clamped to
    /// `0.02..=1`), widened in quadrature by half the emitter's angular radius
    /// `source_half_angle_rad` (itself capped at `0.75` rad after halving), at most `1`.
    #[inline]
    fn ggx_alpha(&self, source_half_angle_rad: f64) -> f64 {
        let rough = self.ggx_roughness.value.clamp(0.02, 1.0);
        let alpha_base = rough * rough;
        let half_ang = (0.5 * source_half_angle_rad.max(0.0)).min(0.75);
        (alpha_base * alpha_base + half_ang * half_ang)
            .sqrt()
            .min(1.0)
    }

    /// Apparent lateral feature parallax shift in micrometers (`um`) caused by refraction in a cover layer.
    pub fn cover_parallax_shift_um(&self, view_angle_rad: f64) -> f64 {
        match &self.surface_model {
            SurfaceModel::LayeredDielectric {
                cover_ior,
                cover_thickness_mm,
                ..
            } => {
                let d_um = cover_thickness_mm.value.max(0.0) * 1000.0;
                if d_um <= 0.0 {
                    return 0.0;
                }
                let n = cover_ior.value.max(1.0);
                let th = view_angle_rad.abs().clamp(0.0, 89.0_f64.to_radians());
                let sin_t = (th.sin() / n).clamp(-0.9999, 0.9999);
                let th_t = sin_t.asin();
                d_um * (th.tan() - th_t.tan())
            }
            _ => 0.0,
        }
    }

    /// Cover transmission factor (`0..1`) for normal-incidence or angled double-pass traversal.
    pub fn cover_double_pass_transmittance(&self, cos_i: f64, cos_o: f64) -> f64 {
        match &self.surface_model {
            SurfaceModel::LayeredDielectric {
                cover_ior,
                cover_thickness_mm,
                cover_absorption_per_mm,
                ar_reflectance_scale,
                ..
            } => {
                let n = cover_ior.value.max(1.0);
                let ar = ar_reflectance_scale.value.clamp(0.0, 1.5);
                let (rsi, rpi) = fresnel_dielectric_sp(cos_i, n);
                let (rso, rpo) = fresnel_dielectric_sp(cos_o, n);
                let r_i = (0.5 * (rsi + rpi) * ar).clamp(0.0, 0.98);
                let r_o = (0.5 * (rso + rpo) * ar).clamp(0.0, 0.98);

                let sin2_ti = ((1.0 - cos_i * cos_i) / (n * n)).clamp(0.0, 0.999);
                let sin2_to = ((1.0 - cos_o * cos_o) / (n * n)).clamp(0.0, 0.999);
                let cos_ti = (1.0 - sin2_ti).sqrt().max(0.05);
                let cos_to = (1.0 - sin2_to).sqrt().max(0.05);

                let alpha = cover_absorption_per_mm.value.max(0.0);
                let d = cover_thickness_mm.value.max(0.0);
                let path = d * (1.0 / cos_ti + 1.0 / cos_to);
                let beer = (-alpha * path).exp();

                (1.0 - r_i) * (1.0 - r_o) * beer
            }
            _ => 1.0,
        }
    }

    /// Diffuse coupling factor `T(theta_i) * T(theta_o)` of [`DiffuseCoupling::FresnelComplement`]
    /// for the incidence and view cosines `cos_i`, `cos_o` (against the macro normal, clamped
    /// to `[0, 1]`) at `wavelength_nm`; exactly `1` for [`DiffuseCoupling::Independent`] and for
    /// [`SurfaceModel::LayeredDielectric`]. Dimensionless, in `[0, 1]`.
    pub fn diffuse_coupling_factor(&self, cos_i: f64, cos_o: f64, wavelength_nm: f64) -> f64 {
        if self.diffuse_coupling == DiffuseCoupling::Independent {
            return 1.0;
        }
        let s = self.specular_scale.value.max(0.0);
        let fresnel = |cos_t: f64| -> f64 {
            let cos_t = cos_t.clamp(0.0, 1.0);
            match &self.surface_model {
                SurfaceModel::EmpiricalDielectric => {
                    let f0 = self.specular_f0.value.sample(wavelength_nm).clamp(0.0, 1.0);
                    f0 + (1.0 - f0) * (1.0 - cos_t).powi(5)
                }
                SurfaceModel::Conductor {
                    refractive_index_n,
                    extinction_k,
                } => {
                    let n_m = refractive_index_n.value.sample(wavelength_nm).max(0.05);
                    let k_m = extinction_k.value.sample(wavelength_nm).max(0.01);
                    let (rs, rp) = fresnel_conductor_sp(cos_t, n_m, k_m);
                    0.5 * (rs + rp)
                }
                SurfaceModel::LayeredDielectric { .. } => 0.0,
            }
        };
        let t = |cos_t: f64| (1.0 - s * fresnel(cos_t)).clamp(0.0, 1.0);
        t(cos_i) * t(cos_o)
    }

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
        self.evaluate_brdf_with_source_angle(
            white_fraction,
            n,
            wi,
            wo,
            wavelength_nm,
            source_pol,
            camera_pol,
            0.0,
        )
    }

    /// Evaluate diffuse and specular BRDF components (`sr^-1`) with finite-emitter solid-angle
    /// GGX slope broadening (`source_half_angle_rad` subtended by LED emitter at the surface point).
    #[allow(clippy::too_many_arguments)]
    pub fn evaluate_brdf_with_source_angle(
        &self,
        white_fraction: f64,
        n: Vector3<f64>,
        wi: Vector3<f64>,
        wo: Vector3<f64>,
        wavelength_nm: f64,
        source_pol: PolarizationState,
        camera_pol: PolarizationState,
        source_half_angle_rad: f64,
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

        let cross_diff = match &self.surface_model {
            SurfaceModel::LayeredDielectric {
                substrate_depolarization,
                ..
            } => (0.5 * substrate_depolarization.value).clamp(0.0, 1.0),
            _ => self.cross_pol_diffuse_factor.value.clamp(0.0, 1.0),
        };

        let (pol_diff, pol_spec) = match (source_pol, camera_pol) {
            (PolarizationState::LinearVertical, PolarizationState::LinearHorizontal)
            | (PolarizationState::LinearHorizontal, PolarizationState::LinearVertical) => (
                cross_diff,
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

        let cover_trans = self.cover_double_pass_transmittance(ndotl, ndotv);
        let diffuse_sr_inv = match self.diffuse_coupling {
            DiffuseCoupling::Independent => pol_diff * cover_trans * (rho_d / PI),
            DiffuseCoupling::FresnelComplement => {
                let coupling = self.diffuse_coupling_factor(ndotl, ndotv, wavelength_nm);
                pol_diff * cover_trans * coupling * (rho_d / PI)
            }
        };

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
                let alpha = self.ggx_alpha(source_half_angle_rad);
                let d_ggx = ggx_ndf(ndoth, alpha);

                let fresnel = match &self.surface_model {
                    SurfaceModel::EmpiricalDielectric => {
                        let f0 = self.specular_f0.value.sample(wavelength_nm).clamp(0.0, 1.0);
                        f0 + (1.0 - f0) * (1.0 - vdoth).powi(5)
                    }
                    SurfaceModel::LayeredDielectric {
                        cover_ior,
                        ar_reflectance_scale,
                        ..
                    } => {
                        let (rs, rp) = fresnel_dielectric_sp(vdoth, cover_ior.value.max(1.0));
                        let f_avg = match (source_pol, camera_pol) {
                            (
                                PolarizationState::LinearVertical,
                                PolarizationState::LinearVertical,
                            ) => rs,
                            (
                                PolarizationState::LinearHorizontal,
                                PolarizationState::LinearHorizontal,
                            ) => rp,
                            _ => 0.5 * (rs + rp),
                        };
                        (f_avg * ar_reflectance_scale.value.clamp(0.0, 1.5)).clamp(0.0, 1.0)
                    }
                    SurfaceModel::Conductor {
                        refractive_index_n,
                        extinction_k,
                    } => {
                        let n_m = refractive_index_n.value.sample(wavelength_nm).max(0.05);
                        let k_m = extinction_k.value.sample(wavelength_nm).max(0.01);
                        let (rs, rp) = fresnel_conductor_sp(vdoth, n_m, k_m);
                        match (source_pol, camera_pol) {
                            (
                                PolarizationState::LinearVertical,
                                PolarizationState::LinearVertical,
                            ) => rs,
                            (
                                PolarizationState::LinearHorizontal,
                                PolarizationState::LinearHorizontal,
                            ) => rp,
                            _ => 0.5 * (rs + rp),
                        }
                    }
                };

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

    /// Directional-hemispherical reflectance (albedo, dimensionless) for unpolarized light seen
    /// from `view_angle_rad` off the normal:
    ///
    /// ```text
    /// A(wo) = integral over the incident hemisphere of (f_d + f_s)(wi, wo) cos(theta_i) d(omega_i)
    /// ```
    ///
    /// with `f_d`, `f_s` exactly as [`Self::evaluate_brdf_with_source_angle`] gives them
    /// (white fraction `white_fraction`, `wavelength_nm`, emitter half-angle
    /// `source_half_angle_rad`, unpolarized source and camera). By Helmholtz reciprocity this is
    /// also the fraction of a collimated beam incident from `wo` that the surface reflects, so a
    /// passive surface needs `A <= 1` (and `1 - A` is what it absorbs).
    ///
    /// Deterministic midpoint quadrature, no allocation: the diffuse part on a cosine-weighted
    /// `128 x 128` grid (`u = sin^2 theta_i`, `phi`), the specular part on a `256 x 128` grid
    /// in half-vector space distributed as the lobe's own GGX `D(h) (n.h)`, so that even the
    /// sharpest lobe (`alpha = 4e-4`) is resolved and the integrand left on the grid is the
    /// smooth `F G (wo.h) / ((n.wo)(n.h))`. The quadrature error is below `1e-3` absolute for
    /// the built-in presets (checked against a 4x finer grid in the tests). `view_angle_rad` is
    /// clamped to `[0, 89 deg]`.
    pub fn directional_albedo(
        &self,
        white_fraction: f64,
        view_angle_rad: f64,
        wavelength_nm: f64,
        source_half_angle_rad: f64,
    ) -> DirectionalAlbedo {
        self.directional_albedo_with_grid(
            white_fraction,
            view_angle_rad,
            wavelength_nm,
            source_half_angle_rad,
            ALBEDO_GRID,
        )
    }

    fn directional_albedo_with_grid(
        &self,
        white_fraction: f64,
        view_angle_rad: f64,
        wavelength_nm: f64,
        source_half_angle_rad: f64,
        [n_u, n_xi, n_phi]: [usize; 3],
    ) -> DirectionalAlbedo {
        let unpol = PolarizationState::Unpolarized;
        let n = Vector3::new(0.0, 0.0, 1.0);
        let th_o = view_angle_rad.clamp(0.0, 89.0_f64.to_radians());
        let wo = Vector3::new(th_o.sin(), 0.0, th_o.cos());
        let eval = |wi: Vector3<f64>| {
            self.evaluate_brdf_with_source_angle(
                white_fraction,
                n,
                wi,
                wo,
                wavelength_nm,
                unpol,
                unpol,
                source_half_angle_rad,
            )
        };
        let d_phi = 2.0 * PI / n_phi as f64;

        // Diffuse: cos(theta) d(omega) = du d(phi) / 2 with u = sin^2(theta).
        let mut diffuse = 0.0;
        for iu in 0..n_u {
            let u = (iu as f64 + 0.5) / n_u as f64;
            let (sin_t, cos_t) = (u.sqrt(), (1.0 - u).sqrt());
            for ip in 0..n_phi {
                let ph = (ip as f64 + 0.5) * d_phi;
                let wi = Vector3::new(sin_t * ph.cos(), sin_t * ph.sin(), cos_t);
                diffuse += eval(wi).diffuse_sr_inv;
            }
        }
        diffuse *= 0.5 * d_phi / n_u as f64;

        // Specular: h distributed as D(h) (n.h) (inverse GGX CDF in xi), wi the mirror of wo
        // about h, d(omega_i) = 4 (wo.h) d(omega_h).
        let mut specular = 0.0;
        if self.specular_scale.value > 0.0 {
            let alpha = self.ggx_alpha(source_half_angle_rad);
            let a2 = alpha * alpha;
            for ix in 0..n_xi {
                let xi = (ix as f64 + 0.5) / n_xi as f64;
                let cos2_h = ((1.0 - xi) / (1.0 + (a2 - 1.0) * xi)).clamp(0.0, 1.0);
                let (cos_h, sin_h) = (cos2_h.sqrt(), (1.0 - cos2_h).sqrt());
                let pdf_per_d = ggx_ndf(cos_h, alpha) * cos_h;
                if pdf_per_d <= 0.0 {
                    continue;
                }
                for ip in 0..n_phi {
                    let ph = (ip as f64 + 0.5) * d_phi;
                    let h = Vector3::new(sin_h * ph.cos(), sin_h * ph.sin(), cos_h);
                    let odoth = wo.dot(&h);
                    if odoth <= 0.0 {
                        continue;
                    }
                    let wi = 2.0 * odoth * h - wo;
                    if wi.z <= 0.0 {
                        continue;
                    }
                    specular += eval(wi).specular_sr_inv * wi.z * 4.0 * odoth / pdf_per_d;
                }
            }
            specular /= (n_xi * n_phi) as f64;
        }

        DirectionalAlbedo { diffuse, specular }
    }

    fn eval_angle_sample(
        &self,
        wi: Vector3<f64>,
        theta_o_deg: f64,
        wavelength_nm: f64,
        source_pol: PolarizationState,
        camera_pol: PolarizationState,
    ) -> BrdfAngleSample {
        let n = Vector3::new(0.0, 0.0, 1.0);
        let wo = dir_in_plane_deg(theta_o_deg);
        let brdf_w = self.evaluate_brdf(1.0, n, wi, wo, wavelength_nm, source_pol, camera_pol);
        let brdf_b = self.evaluate_brdf(0.0, n, wi, wo, wavelength_nm, source_pol, camera_pol);
        let total_white = brdf_w.diffuse_sr_inv + brdf_w.specular_sr_inv;
        let total_black = brdf_b.diffuse_sr_inv + brdf_b.specular_sr_inv;
        let denom = total_white + total_black;
        let michelson_contrast = if denom > 1e-12 {
            ((total_white - total_black) / denom).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let glare_fraction_white = if total_white > 1e-12 {
            (brdf_w.specular_sr_inv / total_white).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let glare_fraction_black = if total_black > 1e-12 {
            (brdf_b.specular_sr_inv / total_black).clamp(0.0, 1.0)
        } else {
            0.0
        };
        BrdfAngleSample {
            theta_o_deg,
            diffuse_white: brdf_w.diffuse_sr_inv,
            diffuse_black: brdf_b.diffuse_sr_inv,
            specular: brdf_w.specular_sr_inv,
            total_white,
            total_black,
            michelson_contrast,
            glare_fraction_white,
            glare_fraction_black,
            parallax_shift_um: self.cover_parallax_shift_um(theta_o_deg.to_radians()),
        }
    }

    /// Evaluate angular BRDF slice, 3D polar lobe, spectral curves, and polarization comparison.
    pub fn evaluate_goniometer(&self, req: &BrdfEvalRequest) -> BrdfEvalReport {
        let incident_deg = req.incident_deg.clamp(0.0, 84.0);
        let view_deg = req.view_deg.clamp(-84.0, 84.0);
        let wavelength_nm = req.wavelength_nm.clamp(350.0, 1000.0);
        let n = Vector3::new(0.0, 0.0, 1.0);
        let wi = dir_in_plane_deg(incident_deg);

        // 1. Plane-of-incidence slice (-84..=84 deg, 2 deg steps -> 85 samples)
        let angular_slice: Vec<BrdfAngleSample> = (-42..=42)
            .map(|k| {
                let th = (k * 2) as f64;
                self.eval_angle_sample(wi, th, wavelength_nm, req.source_pol, req.camera_pol)
            })
            .collect();

        let current_point =
            self.eval_angle_sample(wi, view_deg, wavelength_nm, req.source_pol, req.camera_pol);

        // 2. Upper-hemisphere polar grid for 3D BRDF lobe visualization (16 x 32)
        let n_theta = 16;
        let n_phi = 32;
        let theta_deg: Vec<f64> = (0..n_theta)
            .map(|it| (it as f64 / (n_theta - 1) as f64) * 82.0)
            .collect();
        let phi_deg: Vec<f64> = (0..n_phi)
            .map(|ip| (ip as f64 / n_phi as f64) * 360.0)
            .collect();
        let mut diffuse_values = Vec::with_capacity(n_theta * n_phi);
        let mut specular_values = Vec::with_capacity(n_theta * n_phi);
        for &th in &theta_deg {
            for &ph in &phi_deg {
                let wo = dir_from_zenith_azimuth_deg(th, ph);
                let comp = self.evaluate_brdf(
                    1.0,
                    n,
                    wi,
                    wo,
                    wavelength_nm,
                    req.source_pol,
                    req.camera_pol,
                );
                diffuse_values.push(comp.diffuse_sr_inv);
                specular_values.push(comp.specular_sr_inv);
            }
        }

        // 3. Spectral curves (380..=940 nm, 20 nm steps)
        let cos_i = incident_deg.to_radians().cos().max(0.05);
        let cos_o = view_deg.to_radians().cos().max(0.05);
        let cover_transmittance = self.cover_double_pass_transmittance(cos_i, cos_o);
        let spectral_curve: Vec<BrdfSpectralSample> = (0..=28)
            .map(|idx| {
                let wl = 380.0 + (idx as f64) * 20.0;
                let wd = self.white_diffuse.value.sample(wl).clamp(0.0, 1.0);
                let bd = self.black_diffuse.value.sample(wl).clamp(0.0, 1.0);
                let contrast = if wd + bd > 1e-12 {
                    ((wd - bd) / (wd + bd)).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                BrdfSpectralSample {
                    wavelength_nm: wl,
                    white_diffuse: wd,
                    black_diffuse: bd,
                    diffuse_contrast: contrast,
                    cover_transmittance,
                }
            })
            .collect();

        // 4. Polarization comparison at the active geometry
        let pol_modes = [
            (
                "Unpolarized",
                PolarizationState::Unpolarized,
                PolarizationState::Unpolarized,
            ),
            (
                "Parallel (V/V)",
                PolarizationState::LinearVertical,
                PolarizationState::LinearVertical,
            ),
            (
                "Cross-Pol (V/H)",
                PolarizationState::LinearVertical,
                PolarizationState::LinearHorizontal,
            ),
        ];
        let polarization_comparison = pol_modes
            .into_iter()
            .map(|(mode, sp, cp)| {
                let s = self.eval_angle_sample(wi, view_deg, wavelength_nm, sp, cp);
                PolarizationComparisonRow {
                    mode: mode.to_string(),
                    diffuse_white: s.diffuse_white,
                    specular: s.specular,
                    total_white: s.total_white,
                    total_black: s.total_black,
                    glare_fraction_white: s.glare_fraction_white,
                    michelson_contrast: s.michelson_contrast,
                }
            })
            .collect();

        BrdfEvalReport {
            model_kind: self.model_kind_str().to_string(),
            incident_deg,
            view_deg,
            wavelength_nm,
            angular_slice,
            polar_grid: BrdfPolarGrid {
                n_theta,
                n_phi,
                theta_deg,
                phi_deg,
                diffuse_values,
                specular_values,
            },
            spectral_curve,
            polarization_comparison,
            current_point,
        }
    }

    /// Reflective E Ink display multi-layer stack baseline prior (satin/anti-glare cover glass).
    /// All reflectance parameters are tagged `Assumed` until measured on hardware.
    pub fn e_ink_reflective_default() -> Self {
        Self {
            name: "Reflective E Ink (Layered AG)".into(),
            surface_model: SurfaceModel::LayeredDielectric {
                cover_ior: Tagged::assumed(1.50, Some("Nominal PMMA/glass cover index".into())),
                cover_thickness_mm: Tagged::assumed(
                    0.70,
                    Some("Nominal cover + frontlight optical gap thickness".into()),
                ),
                cover_absorption_per_mm: Tagged::assumed(
                    0.025,
                    Some("Nominal double-pass cover absorption".into()),
                ),
                ar_reflectance_scale: Tagged::assumed(
                    1.0,
                    Some("1.0 = uncoated glass, <0.2 = AR-coated".into()),
                ),
                substrate_depolarization: Tagged::assumed(
                    0.90,
                    Some("Microcapsule multiple-scattering depolarization".into()),
                ),
            },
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
            diffuse_coupling: DiffuseCoupling::Independent,
        }
    }

    /// Glossy uncoated glass cover E Ink display prior (strong directional glare).
    pub fn glossy_glass_display_default() -> Self {
        let mut mat = Self::e_ink_reflective_default();
        mat.name = "E Ink Glossy Glass Stack".into();
        mat.surface_model = SurfaceModel::LayeredDielectric {
            cover_ior: Tagged::assumed(1.52, Some("Uncoated soda-lime cover glass".into())),
            cover_thickness_mm: Tagged::assumed(0.70, None),
            cover_absorption_per_mm: Tagged::assumed(0.02, None),
            ar_reflectance_scale: Tagged::assumed(1.0, None),
            substrate_depolarization: Tagged::assumed(0.90, None),
        };
        mat.ggx_roughness = Tagged::assumed(0.055, Some("Glossy glass cover".into()));
        mat.specular_scale = Tagged::assumed(1.2, None);
        mat
    }

    /// E Ink ED103TC2 panel prior following handoff §3.1: `f = ρ_d/π + F(θ_h; n = 1.57) ·
    /// f_spec(σ_AG)` with an anti-glare PET front film.
    ///
    /// * `sigma_ag_deg` — full width at half maximum (deg) of the anti-glare specular lobe at
    ///   normal incidence, mapped to GGX roughness by [`ggx_roughness_for_lobe_fwhm_deg`]
    ///   (5° → 0.184, 15° → 0.318, 25° → 0.408). Clamped to `[1, 60]`.
    /// * `rho_white_405` — white-state diffuse reflectance at 405 nm (handoff range 0.15–0.25).
    ///   Clamped to `[0, 1]`.
    ///
    /// White state 0.42 at 525 nm, black state 0.025 (405 nm) / 0.028 (525 nm), Schlick Fresnel
    /// with `F0 = ((1.57 − 1)/(1.57 + 1))² ≈ 0.049`. The diffuse term is exactly `ρ/π`
    /// (`EmpiricalDielectric`, no cover double-pass), matching the handoff BRDF. Every value is
    /// tagged `Assumed`.
    pub fn eink_ed103tc2(sigma_ag_deg: f64, rho_white_405: f64) -> Self {
        let sigma = if sigma_ag_deg.is_finite() {
            sigma_ag_deg.clamp(1.0, 60.0)
        } else {
            15.0
        };
        let rho_w_405 = if rho_white_405.is_finite() {
            rho_white_405.clamp(0.0, 1.0)
        } else {
            0.20
        };
        let note = |s: &str| Some(format!("ED103TC2 handoff §3.1 prior: {s}"));
        Self {
            name: format!("E Ink ED103TC2 (σ_AG {sigma:.0}°, ρw405 {rho_w_405:.2})"),
            surface_model: SurfaceModel::EmpiricalDielectric,
            white_diffuse: Tagged::assumed(
                SpectralCurve::from_points(vec![[405.0, rho_w_405], [525.0, 0.42]]),
                note("white-state diffuse reflectance"),
            ),
            black_diffuse: Tagged::assumed(
                SpectralCurve::from_points(vec![[405.0, 0.025], [525.0, 0.028]]),
                note("black-state diffuse reflectance"),
            ),
            specular_f0: Tagged::assumed(
                SpectralCurve::constant(normal_incidence_fresnel(ED103TC2_PET_IOR)),
                note("PET front film n = 1.57"),
            ),
            ggx_roughness: Tagged::assumed(
                ggx_roughness_for_lobe_fwhm_deg(sigma),
                note(&format!("anti-glare lobe FWHM σ_AG = {sigma}°")),
            ),
            specular_scale: Tagged::assumed(1.0, None),
            cross_pol_diffuse_factor: Tagged::assumed(0.45, None),
            cross_pol_specular_factor: Tagged::assumed(0.04, None),
            parallel_pol_specular_factor: Tagged::assumed(0.95, None),
            diffuse_coupling: DiffuseCoupling::Independent,
        }
    }

    /// Printed RingGrid board prior: matte-laminated paper print.
    ///
    /// No printed-paper material was used by earlier studies (the importer and the tricam preset
    /// assign the E Ink prior to RingGrid boards), so this is a dedicated, wholly `Assumed`
    /// prior: white 0.72 (405 nm) / 0.80 (525 nm), black ink 0.05, matte laminate with
    /// `n = 1.50` (`F0 ≈ 0.04`) and a 30° FWHM lobe through
    /// [`ggx_roughness_for_lobe_fwhm_deg`].
    pub fn ringgrid_matte_laminated_print() -> Self {
        const LAMINATE_IOR: f64 = 1.50;
        const LOBE_FWHM_DEG: f64 = 30.0;
        let note = |s: &str| Some(format!("Matte-laminated print prior (unmeasured): {s}"));
        Self {
            name: "RingGrid matte-laminated print".into(),
            surface_model: SurfaceModel::EmpiricalDielectric,
            white_diffuse: Tagged::assumed(
                SpectralCurve::from_points(vec![[405.0, 0.72], [525.0, 0.80]]),
                note("paper white under laminate"),
            ),
            black_diffuse: Tagged::assumed(SpectralCurve::constant(0.05), note("black ink")),
            specular_f0: Tagged::assumed(
                SpectralCurve::constant(normal_incidence_fresnel(LAMINATE_IOR)),
                note("laminate n = 1.50"),
            ),
            ggx_roughness: Tagged::assumed(
                ggx_roughness_for_lobe_fwhm_deg(LOBE_FWHM_DEG),
                note("matte laminate lobe FWHM 30°"),
            ),
            specular_scale: Tagged::assumed(1.0, None),
            cross_pol_diffuse_factor: Tagged::assumed(0.47, None),
            cross_pol_specular_factor: Tagged::assumed(0.05, None),
            parallel_pol_specular_factor: Tagged::assumed(0.95, None),
            diffuse_coupling: DiffuseCoupling::Independent,
        }
    }

    /// Diffuse ceramic calibration plate prior.
    pub fn ceramic_matte_default() -> Self {
        Self {
            name: "Ceramic Matte Target".into(),
            surface_model: SurfaceModel::EmpiricalDielectric,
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
            diffuse_coupling: DiffuseCoupling::Independent,
        }
    }

    /// Low-glare matte paper calibration print prior.
    pub fn matte_paper_default() -> Self {
        Self {
            name: "Matte Paper Print".into(),
            surface_model: SurfaceModel::EmpiricalDielectric,
            white_diffuse: Tagged::assumed(SpectralCurve::constant(0.78), None),
            black_diffuse: Tagged::assumed(SpectralCurve::constant(0.045), None),
            specular_f0: Tagged::assumed(SpectralCurve::constant(0.02), None),
            ggx_roughness: Tagged::assumed(0.55, None),
            specular_scale: Tagged::assumed(0.15, None),
            cross_pol_diffuse_factor: Tagged::assumed(0.47, None),
            cross_pol_specular_factor: Tagged::assumed(0.05, None),
            parallel_pol_specular_factor: Tagged::assumed(0.95, None),
            diffuse_coupling: DiffuseCoupling::Independent,
        }
    }

    /// Brushed / anodized metallic target prior with complex conductor Fresnel.
    pub fn brushed_metal_default() -> Self {
        Self {
            name: "Brushed / Anodized Metal".into(),
            surface_model: SurfaceModel::Conductor {
                refractive_index_n: Tagged::assumed(
                    SpectralCurve::from_points(vec![
                        [400.0, 0.50],
                        [525.0, 0.86],
                        [630.0, 1.35],
                        [850.0, 2.55],
                    ]),
                    Some("Nominal aluminum conductor real index n(lambda)".into()),
                ),
                extinction_k: Tagged::assumed(
                    SpectralCurve::from_points(vec![
                        [400.0, 4.85],
                        [525.0, 6.20],
                        [630.0, 7.45],
                        [850.0, 8.20],
                    ]),
                    Some("Nominal aluminum extinction coefficient k(lambda)".into()),
                ),
            },
            white_diffuse: Tagged::assumed(
                SpectralCurve::constant(0.16),
                Some("Weak diffuse base on brushed metal".into()),
            ),
            black_diffuse: Tagged::assumed(
                SpectralCurve::constant(0.025),
                Some("Dark anodized/etched pattern ink".into()),
            ),
            specular_f0: Tagged::assumed(SpectralCurve::constant(0.75), None),
            ggx_roughness: Tagged::assumed(0.22, Some("Brushed metal microfacet roughness".into())),
            specular_scale: Tagged::assumed(0.85, None),
            cross_pol_diffuse_factor: Tagged::assumed(0.40, None),
            cross_pol_specular_factor: Tagged::assumed(0.08, None),
            parallel_pol_specular_factor: Tagged::assumed(0.98, None),
            diffuse_coupling: DiffuseCoupling::Independent,
        }
    }

    /// Brushed (stainless) steel prior with complex conductor Fresnel and an energy-consistent
    /// diffuse sheen.
    ///
    /// Optical constants: iron, Johnson & Christy, Phys. Rev. B 9, 5056 (1974), linearly
    /// interpolated from the tabulated values (refractiveindex.info `main/Fe/nk/Johnson`) at
    /// 400 / 450 / 525 / 630 / 850 nm; normal-incidence reflectance `R0 = 0.48 / 0.50 / 0.51 /
    /// 0.53 / 0.57`. Iron stands in for the steel alloy (composition, passivation layer and
    /// finish shift these values), hence `Assumed`.
    ///
    /// A metal has no subsurface diffuse: its broad sheen is Fresnel-reflected light that the
    /// brushing marks scatter out of the GGX lobe. With the lobe weighted by `specular_scale =
    /// 0.85`, the sheen gets at most the remaining `(1 - 0.85) * R0`, `0.072..0.086` over
    /// 400-850 nm, so the white diffuse is `0.07` and the total directional albedo stays at or
    /// below the Fresnel reflectance of iron (about `0.50` at normal view, 525 nm). Roughness and polarization
    /// factors are those of [`Self::brushed_metal_default`].
    pub fn brushed_steel_default() -> Self {
        Self {
            name: "Brushed Steel".into(),
            surface_model: SurfaceModel::Conductor {
                refractive_index_n: Tagged::assumed(
                    SpectralCurve::from_points(vec![
                        [400.0, 2.26],
                        [450.0, 2.58],
                        [525.0, 2.87],
                        [630.0, 2.89],
                        [850.0, 2.95],
                    ]),
                    Some("Iron n(lambda), Johnson & Christy, Phys. Rev. B 9, 5056 (1974)".into()),
                ),
                extinction_k: Tagged::assumed(
                    SpectralCurve::from_points(vec![
                        [400.0, 2.59],
                        [450.0, 2.77],
                        [525.0, 2.91],
                        [630.0, 3.07],
                        [850.0, 3.46],
                    ]),
                    Some("Iron k(lambda), Johnson & Christy, Phys. Rev. B 9, 5056 (1974)".into()),
                ),
            },
            white_diffuse: Tagged::assumed(
                SpectralCurve::constant(0.07),
                Some("Brushing-mark sheen: (1 - specular_scale) * R0 of iron".into()),
            ),
            black_diffuse: Tagged::assumed(
                SpectralCurve::constant(0.025),
                Some("Dark etched/laser-marked pattern".into()),
            ),
            specular_f0: Tagged::assumed(
                SpectralCurve::constant(0.51),
                Some("Unused by the conductor model; iron R0 at 525 nm for reference".into()),
            ),
            ggx_roughness: Tagged::assumed(0.22, Some("Brushed metal microfacet roughness".into())),
            specular_scale: Tagged::assumed(0.85, None),
            cross_pol_diffuse_factor: Tagged::assumed(0.40, None),
            cross_pol_specular_factor: Tagged::assumed(0.08, None),
            parallel_pol_specular_factor: Tagged::assumed(0.98, None),
            diffuse_coupling: DiffuseCoupling::Independent,
        }
    }
}

/// Return all 6 built-in calibration surface material presets.
pub fn list_material_presets() -> Vec<MaterialPreset> {
    vec![
        MaterialPreset {
            id: "eink_satin".into(),
            label: "E Ink Satin / AG".into(),
            short_label: "E Ink AG".into(),
            description: "Multi-layer reflective E Ink stack with satin anti-glare cover".into(),
            material: TargetMaterial::e_ink_reflective_default(),
        },
        MaterialPreset {
            id: "eink_glossy".into(),
            label: "E Ink Glossy Glass".into(),
            short_label: "E Ink Gloss".into(),
            description: "Multi-layer reflective display with uncoated glossy cover glass".into(),
            material: TargetMaterial::glossy_glass_display_default(),
        },
        MaterialPreset {
            id: "ceramic_matte".into(),
            label: "Ceramic Matte Plate".into(),
            short_label: "Ceramic".into(),
            description: "High-contrast diffuse ceramic calibration plate".into(),
            material: TargetMaterial::ceramic_matte_default(),
        },
        MaterialPreset {
            id: "matte_paper".into(),
            label: "Matte Paper Print".into(),
            short_label: "Paper".into(),
            description: "Near-Lambertian low-glare matte paper calibration target".into(),
            material: TargetMaterial::matte_paper_default(),
        },
        MaterialPreset {
            id: "brushed_metal".into(),
            label: "Brushed / Anodized Metal".into(),
            short_label: "Metal".into(),
            description: "Conductor Fresnel metallic substrate with strong directional reflection"
                .into(),
            material: TargetMaterial::brushed_metal_default(),
        },
        MaterialPreset {
            id: "brushed_steel".into(),
            label: "Brushed Steel".into(),
            short_label: "Steel".into(),
            description: "Iron-constant conductor with a brushing sheen bounded by its Fresnel \
                          reflectance"
                .into(),
            material: TargetMaterial::brushed_steel_default(),
        },
    ]
}

/// Load a built-in material preset by ID.
pub fn get_material_preset(id: &str) -> Option<TargetMaterial> {
    list_material_presets()
        .into_iter()
        .find(|p| p.id == id)
        .map(|p| p.material)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Reflected-direction angle (deg) at which the normal-view specular lobe falls to half its
    /// peak, found by bisection on the evaluated BRDF.
    fn numerical_half_width_deg(mat: &TargetMaterial) -> f64 {
        let n = Vector3::z();
        let wo = n;
        let spec = |deg: f64| {
            mat.evaluate_brdf(
                1.0,
                n,
                dir_in_plane_deg(deg),
                wo,
                525.0,
                PolarizationState::Unpolarized,
                PolarizationState::Unpolarized,
            )
            .specular_sr_inv
        };
        let half = 0.5 * spec(0.0);
        let (mut lo, mut hi) = (0.0, 80.0);
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if spec(mid) > half { lo = mid } else { hi = mid }
        }
        0.5 * (lo + hi)
    }

    #[test]
    fn lobe_fwhm_mapping_matches_documented_values_and_numerical_width() {
        for (sigma, rough) in [(5.0, 0.18405), (15.0, 0.31797), (25.0, 0.40839)] {
            let r = ggx_roughness_for_lobe_fwhm_deg(sigma);
            assert!((r - rough).abs() < 1e-3, "σ {sigma}: roughness {r}");
            let mat = TargetMaterial::eink_ed103tc2(sigma, 0.20);
            // D-only definition: F and G vary by < 2 % across the lobe at normal view.
            let fwhm = 2.0 * numerical_half_width_deg(&mat);
            assert!(
                (fwhm - sigma).abs() < 0.05 * sigma,
                "σ {sigma}: numerical FWHM {fwhm}"
            );
        }
        assert_eq!(ggx_roughness_for_lobe_fwhm_deg(f64::NAN), 0.0);
    }

    #[test]
    fn eink_prior_is_assumed_and_follows_handoff_values() {
        let mat = TargetMaterial::eink_ed103tc2(15.0, 0.20);
        assert_eq!(
            mat.white_diffuse.provenance,
            crate::units::Provenance::Assumed
        );
        assert_eq!(
            mat.ggx_roughness.provenance,
            crate::units::Provenance::Assumed
        );
        assert!((mat.white_diffuse.value.sample(525.0) - 0.42).abs() < 1e-12);
        assert!((mat.white_diffuse.value.sample(405.0) - 0.20).abs() < 1e-12);
        assert!((mat.black_diffuse.value.sample(525.0) - 0.028).abs() < 1e-12);
        assert!((mat.specular_f0.value.sample(525.0) - 0.0492).abs() < 1e-4);
    }

    #[test]
    fn specular_albedo_is_fresnel_bounded() {
        for mat in [
            TargetMaterial::eink_ed103tc2(15.0, 0.20),
            TargetMaterial::glossy_glass_display_default(),
        ] {
            let b = mat.directional_albedo(1.0, 0.3, 525.0, 0.0).specular;
            // Small-roughness microfacet albedo stays close to (and below) the mirror Fresnel
            // reflectance scaled by `specular_scale`.
            assert!(
                b > 0.0 && b < 0.08 * mat.specular_scale.value,
                "{}: {b}",
                mat.name
            );
        }
    }

    /// Numerical tolerance on `A <= 1`: the quadrature error of `directional_albedo` (below
    /// `1e-3` for the sharpest lobes at 85 deg, see `albedo_quadrature_converges`) with margin.
    const ALBEDO_TOL: f64 = 2e-3;
    /// The view angles of the energy checks: 0 to 85 deg in 5 deg steps.
    fn views_deg() -> impl Iterator<Item = f64> {
        (0..=17).map(|i| 5.0 * i as f64)
    }

    fn coupled(mut m: TargetMaterial) -> TargetMaterial {
        m.diffuse_coupling = DiffuseCoupling::FresnelComplement;
        m
    }

    fn constant(v: f64) -> Tagged<SpectralCurve> {
        Tagged::assumed(SpectralCurve::constant(v), None)
    }

    fn conductor(n: f64, k: f64) -> SurfaceModel {
        SurfaceModel::Conductor {
            refractive_index_n: constant(n),
            extinction_k: constant(k),
        }
    }

    /// Every built-in preset, as shipped and with the Fresnel-complement coupling, reflects at
    /// most what it receives (diffuse plus specular directional albedo <= 1 + `ALBEDO_TOL`)
    /// from 0 to 85 deg, across the visible and NIR, for point and finite (0.25 rad) emitters.
    /// The white state is the worst case: no preset's black diffuse exceeds its white diffuse.
    #[test]
    fn every_preset_conserves_energy() {
        for p in list_material_presets() {
            for m in [p.material.clone(), coupled(p.material.clone())] {
                for wl in [400.0, 525.0, 630.0, 850.0] {
                    let (w, b) = (
                        m.white_diffuse.value.sample(wl),
                        m.black_diffuse.value.sample(wl),
                    );
                    assert!(b <= w, "{}: black {b} > white {w}", p.id);
                    for deg in views_deg() {
                        for half_angle in [0.0, 0.25] {
                            let a = m.directional_albedo(1.0, deg.to_radians(), wl, half_angle);
                            assert!(
                                a.total() <= 1.0 + ALBEDO_TOL,
                                "{} ({:?}) {wl} nm, {deg} deg, half-angle {half_angle}: {a:?}",
                                p.id,
                                m.diffuse_coupling
                            );
                        }
                    }
                }
            }
        }
    }

    /// The Fresnel-complement coupling keeps a white (`rho_d = 1`) diffuse lobe energy
    /// conserving whatever the specular lobe, for dielectrics and conductors (from aluminium to
    /// a low-k, dielectric-like one), `specular_scale <= 1`, smooth to fully rough lobes and
    /// point to very wide emitters.
    #[test]
    fn fresnel_complement_conserves_energy_across_parameters() {
        let mut models: Vec<(SurfaceModel, f64)> = [0.0, 0.08, 0.5]
            .map(|f0| (SurfaceModel::EmpiricalDielectric, f0))
            .to_vec();
        for (n, k) in [(0.91, 6.34), (2.87, 2.91), (1.5, 0.5)] {
            models.push((conductor(n, k), 0.04));
        }
        let mut m = coupled(TargetMaterial::ceramic_matte_default());
        m.white_diffuse = constant(1.0);
        for (model, f0) in models {
            m.surface_model = model;
            m.specular_f0 = constant(f0);
            for s in [0.5, 1.0] {
                m.specular_scale = Tagged::assumed(s, None);
                for rough in [0.02, 0.2, 1.0] {
                    m.ggx_roughness = Tagged::assumed(rough, None);
                    for half_angle in [0.0, 0.5] {
                        for deg in [0.0_f64, 15.0, 30.0, 45.0, 60.0, 75.0, 85.0] {
                            let a = m.directional_albedo(1.0, deg.to_radians(), 525.0, half_angle);
                            assert!(
                                a.total() <= 1.0 + ALBEDO_TOL,
                                "{:?} f0 {f0} s {s} rough {rough} half-angle {half_angle} \
                                 {deg} deg: {a:?}",
                                m.surface_model
                            );
                        }
                    }
                }
            }
        }
    }

    /// The failure mode the coupling fixes: aluminium constants (as in `brushed_metal`) with a
    /// paint-like diffuse 0.28 reflect more than they receive when the lobes are independent,
    /// and not when the diffuse lobe takes only what the specular one leaves.
    #[test]
    fn independent_conductor_diffuse_can_violate_energy_and_the_coupling_fixes_it() {
        let mut m = TargetMaterial::brushed_metal_default();
        m.white_diffuse = constant(0.28);
        let independent = m.directional_albedo(1.0, 0.0, 525.0, 0.0);
        assert!(independent.total() > 1.04, "{independent:?}");
        let fixed = coupled(m).directional_albedo(1.0, 0.0, 525.0, 0.0);
        assert!(fixed.total() < 0.8, "{fixed:?}");
        // The specular lobe is untouched by the coupling.
        assert_eq!(fixed.specular.to_bits(), independent.specular.to_bits());
    }

    /// The brushed-steel preset reflects at most the Fresnel reflectance of iron: its sheen is
    /// reflected light, not extra light.
    #[test]
    fn brushed_steel_reflects_at_most_the_fresnel_reflectance_of_iron() {
        let m = TargetMaterial::brushed_steel_default();
        let SurfaceModel::Conductor {
            refractive_index_n,
            extinction_k,
        } = &m.surface_model
        else {
            panic!("conductor");
        };
        for wl in [400.0, 450.0, 525.0, 630.0, 850.0] {
            let (rs, rp) = fresnel_conductor_sp(
                1.0,
                refractive_index_n.value.sample(wl),
                extinction_k.value.sample(wl),
            );
            let r0 = 0.5 * (rs + rp);
            assert!((0.47..0.58).contains(&r0), "{wl} nm: R0 {r0}");
            let a = m.directional_albedo(1.0, 0.0, wl, 0.0);
            assert!(a.total() <= r0, "{wl} nm: {a:?} vs R0 {r0}");
            assert!(a.total() > 0.9 * r0, "{wl} nm: {a:?} vs R0 {r0}");
        }
    }

    /// The default coupling is the legacy additive model bit for bit, the Layered model ignores
    /// the coupling, and JSON without the field reads as `Independent` (and writes without it).
    #[test]
    fn default_coupling_is_the_legacy_model() {
        let n = Vector3::new(0.0, 0.0, 1.0);
        let wi = Vector3::new(0.3, 0.1, 0.95).normalize();
        let wo = Vector3::new(-0.5, 0.2, 0.84).normalize();
        let unpol = PolarizationState::Unpolarized;
        for p in list_material_presets() {
            let m = &p.material;
            assert_eq!(m.diffuse_coupling, DiffuseCoupling::Independent, "{}", p.id);
            assert_eq!(m.diffuse_coupling_factor(0.3, 0.7, 525.0), 1.0);
            let json = serde_json::to_value(m).expect("serialize");
            assert!(json.get("diffuse_coupling").is_none(), "{}", p.id);
            let back: TargetMaterial = serde_json::from_value(json).expect("deserialize");
            assert_eq!(&back, m);
            let c = coupled(m.clone());
            let json = serde_json::to_value(&c).expect("serialize");
            assert_eq!(json["diffuse_coupling"], "fresnel_complement");
            let a = m.evaluate_brdf_with_source_angle(0.7, n, wi, wo, 525.0, unpol, unpol, 0.01);
            let b = c.evaluate_brdf_with_source_angle(0.7, n, wi, wo, 525.0, unpol, unpol, 0.01);
            assert_eq!(a.specular_sr_inv.to_bits(), b.specular_sr_inv.to_bits());
            if matches!(m.surface_model, SurfaceModel::LayeredDielectric { .. }) {
                assert_eq!(
                    a.diffuse_sr_inv.to_bits(),
                    b.diffuse_sr_inv.to_bits(),
                    "{}",
                    p.id
                );
            } else {
                assert!(b.diffuse_sr_inv < a.diffuse_sr_inv, "{}", p.id);
            }
        }
    }

    /// A Lambertian lobe alone integrates to its reflectance exactly, independent of the view.
    #[test]
    fn lambertian_albedo_is_its_reflectance() {
        let mut m = TargetMaterial::matte_paper_default();
        m.specular_scale = Tagged::assumed(0.0, None);
        for deg in [0.0, 40.0, 85.0] {
            let a = m.directional_albedo(1.0, f64::to_radians(deg), 525.0, 0.0);
            assert!((a.diffuse - 0.78).abs() < 1e-12, "{a:?}");
            assert_eq!(a.specular, 0.0);
        }
    }

    /// The default quadrature agrees with a 4x finer one to `1e-3` for every preset, including
    /// the sharpest lobes at grazing view.
    #[test]
    fn albedo_quadrature_converges() {
        for p in list_material_presets() {
            for deg in [0.0, 60.0, 85.0] {
                let th = f64::to_radians(deg);
                let a = p.material.directional_albedo(1.0, th, 525.0, 0.0);
                let fine =
                    p.material
                        .directional_albedo_with_grid(1.0, th, 525.0, 0.0, [512, 1024, 512]);
                assert!(
                    (a.total() - fine.total()).abs() < 1e-3,
                    "{} {deg} deg: {a:?} vs {fine:?}",
                    p.id
                );
            }
        }
    }
}
