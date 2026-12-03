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
    /// Short identifier of the underlying surface model.
    pub fn model_kind_str(&self) -> &'static str {
        match self.surface_model {
            SurfaceModel::EmpiricalDielectric => "empirical_dielectric",
            SurfaceModel::LayeredDielectric { .. } => "layered_dielectric",
            SurfaceModel::Conductor { .. } => "conductor",
        }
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
        let diffuse_sr_inv = pol_diff * cover_trans * (rho_d / PI);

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
                let alpha_base = rough * rough;
                let half_ang = (0.5 * source_half_angle_rad.max(0.0)).min(0.75);
                let alpha = (alpha_base * alpha_base + half_ang * half_ang)
                    .sqrt()
                    .min(1.0);
                let a2 = alpha * alpha;
                let denom = ndoth * ndoth * (a2 - 1.0) + 1.0;
                let d_ggx = a2 / (PI * denom * denom).max(1e-18);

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
        }
    }
}

/// Return all 5 built-in calibration surface material presets.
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
    ]
}

/// Load a built-in material preset by ID.
pub fn get_material_preset(id: &str) -> Option<TargetMaterial> {
    list_material_presets()
        .into_iter()
        .find(|p| p.id == id)
        .map(|p| p.material)
}
