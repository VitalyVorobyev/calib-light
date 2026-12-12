use std::collections::BTreeMap;
use std::f64::consts::PI;

use nalgebra::{Isometry3, Point3, Rotation3, Unit, Vector3};
use serde::{Deserialize, Serialize};

use crate::camera::CameraSpec;
use crate::geometry::Pose3;
use crate::serde_compat::legacy_tag_serde;
use crate::units::{Provenance, Tagged};

/// Angular radiant intensity distribution of an LED source.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum BeamProfile {
    /// Analytical cosine-power emission `I(theta) = ((m + 1) / (2*pi)) * Phi * cos(theta)^m`.
    CosinePower {
        /// Full width at half maximum in degrees `(0, 180]`.
        fwhm_deg: f64,
    },
    /// Measured or datasheet polar curve `(angle_deg, relative_intensity)` normalized over the forward hemisphere.
    TabulatedPolar {
        angles_deg: Vec<f64>,
        relative_intensity: Vec<f64>,
    },
}

impl BeamProfile {
    /// Cosine-power exponent `m` for `CosinePower`.
    pub fn cosine_exponent(fwhm_deg: f64) -> f64 {
        let half_rad = (fwhm_deg.clamp(1.0, 179.9) * 0.5).to_radians();
        let c = half_rad.cos().clamp(1e-6, 0.999_999_9);
        (-2.0_f64.ln() / c.ln()).max(0.0)
    }

    /// Approximate FWHM angle in radians for 3D gizmo visualization.
    pub fn approx_cone_angle_rad(&self) -> f64 {
        match self {
            BeamProfile::CosinePower { fwhm_deg } => fwhm_deg.clamp(5.0, 160.0).to_radians(),
            BeamProfile::TabulatedPolar {
                angles_deg,
                relative_intensity,
            } => {
                let peak = relative_intensity.iter().copied().fold(0.0_f64, f64::max);
                if peak <= 0.0 || angles_deg.len() != relative_intensity.len() {
                    return 60.0_f64.to_radians();
                }
                let half = 0.5 * peak;
                for i in 0..angles_deg.len() {
                    if relative_intensity[i] <= half {
                        return (2.0 * angles_deg[i]).clamp(5.0, 160.0).to_radians();
                    }
                }
                90.0_f64.to_radians()
            }
        }
    }

    /// Approximate FWHM in degrees.
    pub fn approx_fwhm_deg(&self) -> f64 {
        match self {
            BeamProfile::CosinePower { fwhm_deg } => *fwhm_deg,
            BeamProfile::TabulatedPolar { .. } => self.approx_cone_angle_rad().to_degrees(),
        }
    }

    /// Evaluate normalized radiant intensity `I(theta) / Phi` in `sr^-1` such that
    /// `integral_{0..pi/2} 2*pi * normalized_intensity(theta) * sin(theta) dtheta == 1`.
    pub fn normalized_intensity(&self, cos_theta: f64) -> f64 {
        if cos_theta <= 0.0 {
            return 0.0;
        }
        match self {
            BeamProfile::CosinePower { fwhm_deg } => {
                let m = Self::cosine_exponent(*fwhm_deg);
                ((m + 1.0) / (2.0 * PI)) * cos_theta.min(1.0).powf(m)
            }
            BeamProfile::TabulatedPolar {
                angles_deg,
                relative_intensity,
            } => {
                if angles_deg.len() < 2 || angles_deg.len() != relative_intensity.len() {
                    return 0.0;
                }
                let sample_raw = |deg: f64| -> f64 {
                    if deg <= angles_deg[0] {
                        return relative_intensity[0].max(0.0);
                    }
                    let last = angles_deg.len() - 1;
                    if deg >= angles_deg[last] {
                        return 0.0;
                    }
                    for win in 0..last {
                        let a0 = angles_deg[win];
                        let a1 = angles_deg[win + 1];
                        if deg <= a1 {
                            let da = a1 - a0;
                            if da <= 0.0 {
                                return relative_intensity[win].max(0.0);
                            }
                            let t = (deg - a0) / da;
                            return (relative_intensity[win]
                                + t * (relative_intensity[win + 1] - relative_intensity[win]))
                                .max(0.0);
                        }
                    }
                    0.0
                };

                // Hemispherical integral normalization over [0, 90 deg].
                let steps = 180;
                let dtheta = (0.5 * PI) / (steps as f64);
                let mut integral = 0.0;
                for i in 0..=steps {
                    let theta = (i as f64) * dtheta;
                    let w = if i == 0 || i == steps { 0.5 } else { 1.0 };
                    let val = sample_raw(theta.to_degrees());
                    integral += w * 2.0 * PI * val * theta.sin() * dtheta;
                }
                if integral <= 1e-18 {
                    return 0.0;
                }
                let theta_deg = cos_theta.clamp(-1.0, 1.0).acos().to_degrees();
                sample_raw(theta_deg) / integral
            }
        }
    }
}

/// Mechanical mounting frame of a light source or optical modifier.
///
/// Tagged on `kind` like every document enum. Documents written before the change carry the tag
/// as `frame`, which is still read.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(remote = "Self", tag = "kind", rename_all = "snake_case")]
pub enum MountFrame {
    /// Fixed in World coordinates (`world` frame).
    #[default]
    World,
    /// Fixed relative to the camera rig (`rig` frame).
    Rig,
    /// Fixed relative to a specific camera (`cam` frame).
    Camera { camera_id: String },
    /// Rigidly attached to the calibration target fixture (`target` frame).
    Target,
}

legacy_tag_serde!(MountFrame, "kind", ["frame"]);

impl MountFrame {
    /// Resolve this mount frame to a World isometry `T_world_from_mount`.
    pub fn to_world_isometry(
        &self,
        rig_iso: &Isometry3<f64>,
        cameras: &[CameraSpec],
        target_iso: &Isometry3<f64>,
    ) -> Option<Isometry3<f64>> {
        match self {
            MountFrame::World => Some(Isometry3::identity()),
            MountFrame::Rig => Some(*rig_iso),
            MountFrame::Camera { camera_id } => {
                let cam = cameras.iter().find(|c| &c.id == camera_id)?;
                Some(*rig_iso * cam.cam_se3_rig.to_isometry().inverse())
            }
            MountFrame::Target => Some(*target_iso),
        }
    }
}

/// Linear polarization state of an emitter or analyzer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum PolarizationState {
    #[default]
    Unpolarized,
    LinearVertical,
    LinearHorizontal,
}

/// Baseline optical aiming convention before symmetrical `Rx/Ry` tilts are applied.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum AimMode {
    /// Aim directly toward `aim_point_m` when `(tilt_rx_deg, tilt_ry_deg) == (0, 0)`.
    #[default]
    TargetPoint,
    /// Point straight along bench `+Z` (or `-Z` toward target for target-mounted rings) at `(0, 0)`.
    Axial,
}

/// Diffuser geometry shape.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum DiffuserKind {
    #[default]
    RingPlate,
    FlatSheet,
    HemisphereDome,
}

/// Indirect reflector geometry shape.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum ReflectorShape {
    #[default]
    DomeCanopy,
    FlatCanopy,
    SideTunnel,
}

/// Secondary optical modifier placed in front of or around LEDs to suppress direct glare.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum OpticalModifier {
    /// Translucent opal/ground-glass diffuser broadening beam angle and glowing emitter area.
    Diffuser {
        id: String,
        #[serde(default = "default_true")]
        enabled: bool,
        #[serde(default)]
        mount: MountFrame,
        #[serde(default)]
        shape: DiffuserKind,
        /// Overall optical power transmission (`0..1`).
        #[serde(default = "default_diffuser_transmission")]
        transmission: f64,
        /// Fraction of transmitted power scattered into the wide/softened lobe (`0..1`).
        #[serde(default = "default_diffuser_haze")]
        haze_fraction: f64,
        /// Angular scatter FWHM (degrees) added in quadrature to the LED beam.
        #[serde(default = "default_diffuser_scatter_fwhm")]
        scatter_fwhm_deg: f64,
        /// Effective glowing aperture radius (mm) of each diffused patch for GGX softening.
        #[serde(default = "default_diffuser_radius_mm")]
        effective_radius_mm: f64,
        /// Forward optical standoff (m) along LED aim from emitter to diffuser surface.
        #[serde(default = "default_diffuser_standoff_m")]
        standoff_m: f64,
        /// Outer visual radius in meters for 3D viewport rendering.
        #[serde(default = "default_modifier_radius_m")]
        radius_m: f64,
        /// Axial Z coordinate in mount frame (m) for 3D viewport rendering.
        #[serde(default = "default_diffuser_z_m")]
        z_m: f64,
    },
    /// Matte diffuse reflector surface evaluated via 1-bounce radiosity patches.
    Reflector {
        id: String,
        #[serde(default = "default_true")]
        enabled: bool,
        #[serde(default)]
        mount: MountFrame,
        #[serde(default)]
        shape: ReflectorShape,
        /// Outer radius in mount frame (m).
        #[serde(default = "default_reflector_radius_m")]
        radius_m: f64,
        /// Rim Z coordinate in mount frame (m).
        #[serde(default)]
        z_m: f64,
        /// Depth / axial height of the dome or tunnel in meters (m).
        #[serde(default = "default_reflector_height_m")]
        height_m: f64,
        /// Diffuse hemispherical reflectance (`0..1`).
        #[serde(default = "default_reflector_reflectance")]
        reflectance: f64,
        /// Secondary patch emission FWHM (degrees, ~115 deg for matte white coating).
        #[serde(default = "default_reflector_fwhm_deg")]
        fwhm_deg: f64,
        /// When true, direct LED-to-target rays are blocked (indirect "cloudy-day dome" mode).
        #[serde(default = "default_true")]
        block_direct_light: bool,
        /// Number of radiosity patches discretized over the reflector inner wall.
        #[serde(default = "default_reflector_patches")]
        patch_count: usize,
    },
    /// Opaque cylindrical/annular glare baffle blocking direct grazing or mirror-angle LED rays.
    Baffle {
        id: String,
        #[serde(default = "default_true")]
        enabled: bool,
        #[serde(default)]
        mount: MountFrame,
        #[serde(default = "default_baffle_z_min_m")]
        z_min_m: f64,
        #[serde(default = "default_baffle_z_max_m")]
        z_max_m: f64,
        #[serde(default = "default_baffle_inner_r_m")]
        inner_radius_m: f64,
        #[serde(default = "default_baffle_outer_r_m")]
        outer_radius_m: f64,
    },
}

fn default_true() -> bool {
    true
}

fn default_emitter_radius_mm() -> f64 {
    1.5
}

fn default_diffuser_transmission() -> f64 {
    0.78
}

fn default_diffuser_haze() -> f64 {
    0.85
}

fn default_diffuser_scatter_fwhm() -> f64 {
    90.0
}

fn default_diffuser_radius_mm() -> f64 {
    18.0
}

fn default_diffuser_standoff_m() -> f64 {
    0.012
}

fn default_modifier_radius_m() -> f64 {
    0.13
}

fn default_diffuser_z_m() -> f64 {
    0.035
}

fn default_reflector_radius_m() -> f64 {
    0.165
}

fn default_reflector_height_m() -> f64 {
    0.085
}

fn default_reflector_reflectance() -> f64 {
    0.88
}

fn default_reflector_fwhm_deg() -> f64 {
    115.0
}

fn default_reflector_patches() -> usize {
    32
}

fn default_baffle_z_min_m() -> f64 {
    0.005
}

fn default_baffle_z_max_m() -> f64 {
    0.065
}

fn default_baffle_inner_r_m() -> f64 {
    0.068
}

fn default_baffle_outer_r_m() -> f64 {
    0.085
}

/// Single external LED or illumination emitter.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LightSource {
    pub id: String,
    pub name: String,
    pub group_id: String,
    #[serde(default = "default_true")]
    pub enabled: bool,
    #[serde(default)]
    pub mount: MountFrame,
    /// Emitter position in its `mount` frame (meters).
    pub position_m: [f64; 3],
    /// Unit optical emission direction in its `mount` frame.
    pub aim_direction: [f64; 3],
    /// Total radiant optical power in Watts (`W`).
    pub optical_power_w: Tagged<f64>,
    /// Peak wavelength in nanometers (`nm`).
    pub wavelength_nm: f64,
    pub beam: BeamProfile,
    #[serde(default)]
    pub polarization: PolarizationState,
    /// Physical emitter half-width / radius in millimeters (`mm`) for specular highlight softening.
    #[serde(default = "default_emitter_radius_mm")]
    pub emitter_radius_mm: f64,
}

/// Ambient background illumination on the target plane.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AmbientConfig {
    /// Uniform ambient irradiance on the target front face in `W/m^2`.
    pub irradiance_w_m2: Tagged<f64>,
    /// Representative effective wavelength in `nm` for simplified spectral filtering.
    pub wavelength_nm: f64,
}

impl Default for AmbientConfig {
    fn default() -> Self {
        Self {
            irradiance_w_m2: Tagged::assumed(0.5, Some("Nominal indoor ambient light".into())),
            wavelength_nm: 550.0,
        }
    }
}

/// Complete illumination layout, symmetrical generator settings, modifiers, and per-group dimmers.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct LightingLayout {
    pub sources: Vec<LightSource>,
    /// Multiplicative scale per `group_id` (defaults to 1.0 when absent).
    #[serde(default)]
    pub group_scales: BTreeMap<String, f64>,
    #[serde(default)]
    pub ambient: AmbientConfig,
    /// Optional parametric recipe tracking symmetrical orientation (`Rx/Ry/Rz`) and array geometry.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub layout_params: Option<LayoutGeneratorParams>,
    /// Optional optical modifiers (diffusers, indirect reflectors, glare baffles).
    #[serde(default)]
    pub modifiers: Vec<OpticalModifier>,
}

impl LightingLayout {
    /// Effective scale factor for `source` combining `enabled` and `group_scales`.
    pub fn effective_power_w(&self, source: &LightSource) -> f64 {
        if !source.enabled {
            return 0.0;
        }
        let scale = self
            .group_scales
            .get(&source.group_id)
            .copied()
            .unwrap_or(1.0)
            .max(0.0);
        (source.optical_power_w.value * scale).max(0.0)
    }

    /// Sum of effective optical radiant power across all active primary LED sources (`W`).
    pub fn total_optical_power_w(&self) -> f64 {
        self.sources.iter().map(|s| self.effective_power_w(s)).sum()
    }

    /// True only if all active sources and ambient irradiance have non-Assumed provenance.
    pub fn is_radiometrically_calibrated(&self) -> bool {
        let ambient_ok = self.ambient.irradiance_w_m2.provenance != Provenance::Assumed;
        let sources_ok = self
            .sources
            .iter()
            .filter(|s| s.enabled)
            .all(|s| s.optical_power_w.provenance != Provenance::Assumed);
        ambient_ok && sources_ok
    }
}

/// Resolved light source in World coordinates ready for evaluation at a given target pose.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ResolvedSource {
    pub id: String,
    pub group_id: String,
    pub mount: MountFrame,
    pub position_world_m: [f64; 3],
    pub aim_world: [f64; 3],
    pub effective_power_w: f64,
    pub wavelength_nm: f64,
    pub beam: BeamProfile,
    pub polarization: PolarizationState,
    #[serde(default)]
    pub emitter_radius_mm: f64,
    /// True for secondary sources generated by reflector bounce patches (excluded from primary LED gizmos).
    #[serde(default)]
    pub is_secondary: bool,
}

/// Resolved opaque glare baffle in World coordinates for fast ray-cylinder occlusion checks.
#[derive(Debug, Clone, PartialEq)]
pub struct ResolvedBaffle {
    pub id: String,
    pub local_se3_world: Isometry3<f64>,
    pub z_min_m: f64,
    pub z_max_m: f64,
    pub inner_radius_m: f64,
    pub outer_radius_m: f64,
}

/// Resolved optical modifier geometry in World coordinates for 3D viewport rendering.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ResolvedModifier3d {
    Diffuser {
        id: String,
        shape: DiffuserKind,
        world_pose: Pose3,
        radius_m: f64,
        z_m: f64,
        transmission: f64,
        haze_fraction: f64,
    },
    Reflector {
        id: String,
        shape: ReflectorShape,
        world_pose: Pose3,
        radius_m: f64,
        z_m: f64,
        height_m: f64,
        reflectance: f64,
        block_direct_light: bool,
        total_bounced_power_w: f64,
    },
    Baffle {
        id: String,
        world_pose: Pose3,
        z_min_m: f64,
        z_max_m: f64,
        inner_radius_m: f64,
        outer_radius_m: f64,
    },
}

/// Complete resolved world illumination including modified/secondary sources, baffles, and 3D descriptors.
#[derive(Debug, Clone, PartialEq)]
pub struct ResolvedLighting {
    pub sources: Vec<ResolvedSource>,
    pub baffles: Vec<ResolvedBaffle>,
    pub modifiers_3d: Vec<ResolvedModifier3d>,
}

fn resolve_primary_sources(
    layout: &LightingLayout,
    rig_iso: &Isometry3<f64>,
    cameras: &[CameraSpec],
    target_iso: &Isometry3<f64>,
) -> Vec<ResolvedSource> {
    layout
        .sources
        .iter()
        .filter_map(|src| {
            let eff_power = layout.effective_power_w(src);
            if eff_power <= 0.0 {
                return None;
            }
            let frame_iso = src.mount.to_world_isometry(rig_iso, cameras, target_iso)?;
            let pos = frame_iso.transform_point(&Point3::from(src.position_m));
            let aim_local = Vector3::from(src.aim_direction);
            let aim_norm = if aim_local.norm_squared() > 1e-18 {
                aim_local.normalize()
            } else {
                Vector3::z()
            };
            let aim = frame_iso.transform_vector(&aim_norm).normalize();
            Some(ResolvedSource {
                id: src.id.clone(),
                group_id: src.group_id.clone(),
                mount: src.mount.clone(),
                position_world_m: [pos.x, pos.y, pos.z],
                aim_world: [aim.x, aim.y, aim.z],
                effective_power_w: eff_power,
                wavelength_nm: src.wavelength_nm,
                beam: src.beam.clone(),
                polarization: src.polarization,
                emitter_radius_mm: src.emitter_radius_mm.max(0.0),
                is_secondary: false,
            })
        })
        .collect()
}

fn apply_diffuser_to_sources(
    sources: Vec<ResolvedSource>,
    transmission: f64,
    haze_fraction: f64,
    scatter_fwhm_deg: f64,
    effective_radius_mm: f64,
    standoff_m: f64,
) -> Vec<ResolvedSource> {
    let t = transmission.clamp(0.05, 1.0);
    let haze = haze_fraction.clamp(0.0, 1.0);
    let direct_frac = 1.0 - haze;
    let scatter_fwhm = scatter_fwhm_deg.clamp(10.0, 165.0);
    let standoff = standoff_m.max(0.0);
    let eff_r_mm = effective_radius_mm.max(0.0);

    let mut out = Vec::with_capacity(sources.len() * 2);
    for src in sources {
        if src.is_secondary {
            out.push(src);
            continue;
        }
        if direct_frac > 1e-4 {
            let mut s_dir = src.clone();
            s_dir.id = format!("{}_direct", src.id);
            s_dir.effective_power_w = src.effective_power_w * t * direct_frac;
            out.push(s_dir);
        }
        if haze > 1e-4 {
            let mut s_scat = src.clone();
            s_scat.id = format!("{}_diffused", src.id);
            s_scat.effective_power_w = src.effective_power_w * t * haze;
            let aim = Vector3::from(src.aim_world).normalize();
            let pos = Point3::from(src.position_world_m) + aim * standoff;
            s_scat.position_world_m = [pos.x, pos.y, pos.z];
            let orig_fwhm = src.beam.approx_fwhm_deg();
            let broad_fwhm = orig_fwhm.hypot(scatter_fwhm).min(165.0);
            s_scat.beam = BeamProfile::CosinePower {
                fwhm_deg: broad_fwhm,
            };
            s_scat.emitter_radius_mm = src.emitter_radius_mm.max(eff_r_mm);
            out.push(s_scat);
        }
    }
    out
}

struct ReflectorPatch {
    pos_local: Point3<f64>,
    normal_local: Vector3<f64>,
    area_m2: f64,
}

fn build_reflector_patches(
    shape: ReflectorShape,
    radius_m: f64,
    z_m: f64,
    height_m: f64,
    patch_count: usize,
) -> Vec<ReflectorPatch> {
    let r_outer = radius_m.max(0.02);
    let h = height_m.max(0.01);
    let target_n = patch_count.clamp(8, 96);

    match shape {
        ReflectorShape::SideTunnel => {
            let n_z = ((target_n as f64).sqrt().round() as usize).clamp(2, 6);
            let n_phi = (target_n / n_z).max(6);
            let dz = h / (n_z as f64);
            let dphi = (2.0 * PI) / (n_phi as f64);
            let area = r_outer * dphi * dz;
            let mut out = Vec::with_capacity(n_z * n_phi);
            for iz in 0..n_z {
                let z = z_m + ((iz as f64) + 0.5) * dz;
                for ip in 0..n_phi {
                    let phi = (ip as f64) * dphi;
                    let (sp, cp) = phi.sin_cos();
                    out.push(ReflectorPatch {
                        pos_local: Point3::new(r_outer * cp, r_outer * sp, z),
                        normal_local: Vector3::new(-cp, -sp, 0.0),
                        area_m2: area,
                    });
                }
            }
            out
        }
        ReflectorShape::FlatCanopy => {
            let r_inner = r_outer * 0.25;
            let n_r = ((target_n as f64).sqrt().round() as usize).clamp(2, 5);
            let n_phi = (target_n / n_r).max(8);
            let dr = (r_outer - r_inner) / (n_r as f64);
            let dphi = (2.0 * PI) / (n_phi as f64);
            let mut out = Vec::with_capacity(n_r * n_phi);
            for ir in 0..n_r {
                let r0 = r_inner + (ir as f64) * dr;
                let r1 = r0 + dr;
                let rm = 0.5 * (r0 + r1);
                let area = 0.5 * (r1 * r1 - r0 * r0) * dphi;
                for ip in 0..n_phi {
                    let phi = (ip as f64) * dphi;
                    let (sp, cp) = phi.sin_cos();
                    out.push(ReflectorPatch {
                        pos_local: Point3::new(rm * cp, rm * sp, z_m),
                        normal_local: Vector3::z(),
                        area_m2: area,
                    });
                }
            }
            out
        }
        ReflectorShape::DomeCanopy => {
            // Concave parabolic reflector bowl behind/around the camera ring opening toward +Z.
            // z(r) = z_m - h * (1 - (r / r_outer)^2)
            let r_inner = r_outer * 0.22;
            let n_r = ((target_n as f64).sqrt().round() as usize).clamp(2, 6);
            let n_phi = (target_n / n_r).max(8);
            let dr = (r_outer - r_inner) / (n_r as f64);
            let dphi = (2.0 * PI) / (n_phi as f64);
            let mut out = Vec::with_capacity(n_r * n_phi);
            for ir in 0..n_r {
                let r0 = r_inner + (ir as f64) * dr;
                let r1 = r0 + dr;
                let rm = 0.5 * (r0 + r1);
                let slope = (2.0 * h * rm) / (r_outer * r_outer);
                let arc_ds = dr * (1.0 + slope * slope).sqrt();
                let area = rm * dphi * arc_ds;
                let z = z_m - h * (1.0 - (rm / r_outer).powi(2));
                for ip in 0..n_phi {
                    let phi = (ip as f64) * dphi;
                    let (sp, cp) = phi.sin_cos();
                    let n_loc = Vector3::new(-slope * cp, -slope * sp, 1.0).normalize();
                    out.push(ReflectorPatch {
                        pos_local: Point3::new(rm * cp, rm * sp, z),
                        normal_local: n_loc,
                        area_m2: area,
                    });
                }
            }
            out
        }
    }
}

/// Evaluate single-source direct irradiance onto a surface point (helper used by reflector radiosity).
fn raw_source_irradiance(src: &ResolvedSource, p_world: Point3<f64>, n_world: Vector3<f64>) -> f64 {
    let to_surf = p_world - Point3::from(src.position_world_m);
    let r2 = to_surf.norm_squared();
    if r2 <= 1e-12 {
        return 0.0;
    }
    let dir_out = to_surf / r2.sqrt();
    let aim = Vector3::from(src.aim_world);
    let cos_emit = dir_out.dot(&aim);
    if cos_emit <= 0.0 {
        return 0.0;
    }
    let cos_inc = n_world.dot(&(-dir_out));
    if cos_inc <= 0.0 {
        return 0.0;
    }
    src.effective_power_w * src.beam.normalized_intensity(cos_emit) * cos_inc / r2
}

/// Resolve all enabled sources, optical modifiers (diffusers & 1-bounce reflectors), and opaque baffles
/// into World coordinates for a given target pose.
pub fn resolve_world_lighting(
    layout: &LightingLayout,
    world_se3_rig: &Pose3,
    cameras: &[CameraSpec],
    target_pose: &Pose3,
) -> ResolvedLighting {
    let rig_iso = world_se3_rig.to_isometry();
    let target_iso = target_pose.to_isometry();

    let mut active_sources = resolve_primary_sources(layout, &rig_iso, cameras, &target_iso);
    let mut baffles = Vec::new();
    let mut modifiers_3d = Vec::new();
    let mut block_direct = false;

    // 1. Collect opaque baffles first and apply diffusers to primary sources.
    for modifier in &layout.modifiers {
        match modifier {
            OpticalModifier::Diffuser {
                id,
                enabled,
                mount,
                shape,
                transmission,
                haze_fraction,
                scatter_fwhm_deg,
                effective_radius_mm,
                standoff_m,
                radius_m,
                z_m,
            } => {
                if !*enabled {
                    continue;
                }
                if let Some(iso) = mount.to_world_isometry(&rig_iso, cameras, &target_iso) {
                    modifiers_3d.push(ResolvedModifier3d::Diffuser {
                        id: id.clone(),
                        shape: *shape,
                        world_pose: Pose3::from_isometry(&iso),
                        radius_m: *radius_m,
                        z_m: *z_m,
                        transmission: *transmission,
                        haze_fraction: *haze_fraction,
                    });
                }
                active_sources = apply_diffuser_to_sources(
                    active_sources,
                    *transmission,
                    *haze_fraction,
                    *scatter_fwhm_deg,
                    *effective_radius_mm,
                    *standoff_m,
                );
            }
            OpticalModifier::Baffle {
                id,
                enabled,
                mount,
                z_min_m,
                z_max_m,
                inner_radius_m,
                outer_radius_m,
            } => {
                if !*enabled {
                    continue;
                }
                if let Some(iso) = mount.to_world_isometry(&rig_iso, cameras, &target_iso) {
                    baffles.push(ResolvedBaffle {
                        id: id.clone(),
                        local_se3_world: iso.inverse(),
                        z_min_m: z_min_m.min(*z_max_m),
                        z_max_m: z_min_m.max(*z_max_m),
                        inner_radius_m: inner_radius_m.max(0.005).min(*outer_radius_m),
                        outer_radius_m: outer_radius_m.max(inner_radius_m + 0.001),
                    });
                    modifiers_3d.push(ResolvedModifier3d::Baffle {
                        id: id.clone(),
                        world_pose: Pose3::from_isometry(&iso),
                        z_min_m: z_min_m.min(*z_max_m),
                        z_max_m: z_min_m.max(*z_max_m),
                        inner_radius_m: inner_radius_m.max(0.005).min(*outer_radius_m),
                        outer_radius_m: outer_radius_m.max(inner_radius_m + 0.001),
                    });
                }
            }
            OpticalModifier::Reflector { .. } => {}
        }
    }

    // 2. Evaluate 1-bounce radiosity on enabled Reflector modifiers using current primary sources.
    let mut secondary_sources = Vec::new();
    for modifier in &layout.modifiers {
        if let OpticalModifier::Reflector {
            id,
            enabled,
            mount,
            shape,
            radius_m,
            z_m,
            height_m,
            reflectance,
            fwhm_deg,
            block_direct_light,
            patch_count,
        } = modifier
        {
            if !*enabled {
                continue;
            }
            let Some(iso) = mount.to_world_isometry(&rig_iso, cameras, &target_iso) else {
                continue;
            };
            let rho = reflectance.clamp(0.0, 0.99);
            let patches = build_reflector_patches(*shape, *radius_m, *z_m, *height_m, *patch_count);
            if *block_direct_light {
                block_direct = true;
            }

            // Group primary sources by rounded wavelength (nm) for clean spectral bounce.
            let mut by_wl: BTreeMap<i32, Vec<&ResolvedSource>> = BTreeMap::new();
            for s in &active_sources {
                if !s.is_secondary {
                    by_wl
                        .entry(s.wavelength_nm.round() as i32)
                        .or_default()
                        .push(s);
                }
            }

            let mut total_bounced_w = 0.0;
            for (p_idx, patch) in patches.iter().enumerate() {
                let p_world = iso.transform_point(&patch.pos_local);
                let n_world = (iso.rotation * patch.normal_local).normalize();
                let patch_r_mm = (patch.area_m2 / PI).sqrt() * 1000.0;
                for (&wl_key, wl_sources) in &by_wl {
                    let mut irr = 0.0;
                    for s in wl_sources {
                        irr += raw_source_irradiance(s, p_world, n_world);
                    }
                    let power_j = rho * irr * patch.area_m2;
                    if power_j > 1e-7 {
                        total_bounced_w += power_j;
                        secondary_sources.push(ResolvedSource {
                            id: format!("{id}_p{p_idx}_{wl_key}"),
                            group_id: format!("reflector_{id}"),
                            mount: mount.clone(),
                            position_world_m: [p_world.x, p_world.y, p_world.z],
                            aim_world: [n_world.x, n_world.y, n_world.z],
                            effective_power_w: power_j,
                            wavelength_nm: f64::from(wl_key),
                            beam: BeamProfile::CosinePower {
                                fwhm_deg: fwhm_deg.clamp(30.0, 170.0),
                            },
                            polarization: PolarizationState::Unpolarized,
                            emitter_radius_mm: patch_r_mm,
                            is_secondary: true,
                        });
                    }
                }
            }

            modifiers_3d.push(ResolvedModifier3d::Reflector {
                id: id.clone(),
                shape: *shape,
                world_pose: Pose3::from_isometry(&iso),
                radius_m: *radius_m,
                z_m: *z_m,
                height_m: *height_m,
                reflectance: rho,
                block_direct_light: *block_direct_light,
                total_bounced_power_w: total_bounced_w,
            });
        }
    }

    let mut final_sources = if block_direct {
        Vec::new()
    } else {
        active_sources
    };
    final_sources.extend(secondary_sources);

    ResolvedLighting {
        sources: final_sources,
        baffles,
        modifiers_3d,
    }
}

/// Resolve every enabled source into World coordinates (including modifiers & reflector patches).
///
/// Sources mounted in `World`, `Rig`, or `Camera` remain strictly stationary when `target_pose` moves;
/// only `MountFrame::Target` sources transform with `target_pose`.
pub fn resolve_world_sources(
    layout: &LightingLayout,
    world_se3_rig: &Pose3,
    cameras: &[CameraSpec],
    target_pose: &Pose3,
) -> Vec<ResolvedSource> {
    resolve_world_lighting(layout, world_se3_rig, cameras, target_pose).sources
}

/// Parameters for generating standard symmetric lighting layouts with 3-axis symmetrical orientation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LayoutGeneratorParams {
    pub kind: LayoutKind,
    pub count: usize,
    pub radius_or_spacing_m: f64,
    #[serde(default = "default_bar_length")]
    pub bar_length_m: f64,
    pub z_m: f64,
    pub aim_point_m: [f64; 3],
    pub total_optical_power_w: f64,
    pub wavelength_nm: f64,
    pub fwhm_deg: f64,
    #[serde(default)]
    pub mount: MountFrame,
    #[serde(default)]
    pub polarization: PolarizationState,
    #[serde(default)]
    pub aim_mode: AimMode,
    /// Symmetrical tangential tilt around each LED's local radial X axis (degrees).
    #[serde(default)]
    pub tilt_rx_deg: f64,
    /// Symmetrical radial tilt around each LED's local tangent Y axis (degrees; + = outward, - = inward).
    #[serde(default)]
    pub tilt_ry_deg: f64,
    /// Array azimuth rotation around the mount Z axis (degrees).
    #[serde(default)]
    pub rotate_rz_deg: f64,
    /// Physical emitter die / optic radius in millimeters (`mm`) for specular highlight softening.
    #[serde(default = "default_emitter_radius_mm")]
    pub emitter_radius_mm: f64,
    /// Optional alternating secondary LED bank wavelength (`nm`) for multi-bandpass fleets.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub secondary_wavelength_nm: Option<f64>,
    /// Fraction of total optical power assigned to the secondary wavelength bank (`0.1..0.9`).
    #[serde(default = "default_secondary_power_fraction")]
    pub secondary_power_fraction: f64,
}

fn default_secondary_power_fraction() -> f64 {
    0.5
}

impl Default for LayoutGeneratorParams {
    fn default() -> Self {
        Self {
            kind: LayoutKind::Ring,
            count: 8,
            radius_or_spacing_m: 0.10,
            bar_length_m: 0.16,
            z_m: 0.02,
            aim_point_m: [0.0, 0.0, 0.30],
            total_optical_power_w: 3.2,
            wavelength_nm: 525.0,
            fwhm_deg: 55.0,
            mount: MountFrame::Rig,
            polarization: PolarizationState::Unpolarized,
            aim_mode: AimMode::TargetPoint,
            tilt_rx_deg: 0.0,
            tilt_ry_deg: 0.0,
            rotate_rz_deg: 0.0,
            emitter_radius_mm: 1.5,
            secondary_wavelength_nm: None,
            secondary_power_fraction: 0.5,
        }
    }
}

fn default_bar_length() -> f64 {
    0.16
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LayoutKind {
    Ring,
    DualBars,
    FourQuadrant,
    TargetMountedRing,
}

fn aim_dir(pos: [f64; 3], target: [f64; 3]) -> Vector3<f64> {
    let v = Vector3::from(target) - Vector3::from(pos);
    if v.norm_squared() > 1e-18 {
        v.normalize()
    } else {
        Vector3::z()
    }
}

/// Apply symmetrical local-frame `(Rx, Ry)` rotations to a baseline aim direction.
///
/// `(e_radial, e_tangent, e_axial)` must be an orthonormal right-handed frame where `+Ry` tilts
/// `+e_axial` outward toward `+e_radial`, and `+Rx` tilts tangentially around `e_radial`.
fn apply_symmetric_tilt(
    base_aim: Vector3<f64>,
    e_radial: Vector3<f64>,
    e_tangent: Vector3<f64>,
    tilt_rx_deg: f64,
    tilt_ry_deg: f64,
) -> [f64; 3] {
    let mut dir = base_aim.normalize();
    if tilt_ry_deg.abs() > 1e-9 {
        let rot_y =
            Rotation3::from_axis_angle(&Unit::new_normalize(e_tangent), tilt_ry_deg.to_radians());
        dir = rot_y * dir;
    }
    if tilt_rx_deg.abs() > 1e-9 {
        let rot_x =
            Rotation3::from_axis_angle(&Unit::new_normalize(e_radial), tilt_rx_deg.to_radians());
        dir = rot_x * dir;
    }
    let n = dir.normalize();
    [n.x, n.y, n.z]
}

/// Generate a layout of LED sources from parametric options with symmetrical 3-axis orientation.
pub fn generate_layout(params: &LayoutGeneratorParams) -> Vec<LightSource> {
    let count = params.count.max(1);
    let total_power = params.total_optical_power_w.max(0.0);
    let sec_wl = params
        .secondary_wavelength_nm
        .filter(|w| w.is_finite() && *w > 200.0 && (*w - params.wavelength_nm).abs() > 1.0);
    let sec_frac = params.secondary_power_fraction.clamp(0.1, 0.9);
    let beam = BeamProfile::CosinePower {
        fwhm_deg: params.fwhm_deg.clamp(5.0, 170.0),
    };
    let emitter_r = params.emitter_radius_mm.clamp(0.0, 80.0);
    let rz_rad = params.rotate_rz_deg.to_radians();
    let rot_z = Rotation3::from_axis_angle(&Vector3::z_axis(), rz_rad);

    let bank_power_and_wl = |is_sec: bool, n_pri: usize, n_sec: usize| -> (f64, f64) {
        match sec_wl {
            Some(wl2) if n_sec > 0 && n_pri > 0 => {
                if is_sec {
                    (total_power * sec_frac / (n_sec as f64), wl2)
                } else {
                    (
                        total_power * (1.0 - sec_frac) / (n_pri as f64),
                        params.wavelength_nm,
                    )
                }
            }
            _ => (
                total_power / ((n_pri + n_sec).max(1) as f64),
                params.wavelength_nm,
            ),
        }
    };

    match params.kind {
        LayoutKind::Ring | LayoutKind::TargetMountedRing => {
            let mount = if params.kind == LayoutKind::TargetMountedRing {
                MountFrame::Target
            } else {
                params.mount.clone()
            };
            let z = if params.kind == LayoutKind::TargetMountedRing {
                -params.z_m.abs()
            } else {
                params.z_m
            };
            let aim_target = if params.kind == LayoutKind::TargetMountedRing {
                [0.0, 0.0, 0.0]
            } else {
                params.aim_point_m
            };
            let n_sec = if sec_wl.is_some() && count >= 2 {
                count / 2
            } else {
                0
            };
            let n_pri = count - n_sec;
            (0..count)
                .map(|i| {
                    let is_sec = n_sec > 0 && (i % 2 == 1);
                    let (pwr, wl) = bank_power_and_wl(is_sec, n_pri, n_sec);
                    let angle = 2.0 * PI * (i as f64) / (count as f64) + rz_rad;
                    let (sa, ca) = angle.sin_cos();
                    let pos = [
                        params.radius_or_spacing_m * ca,
                        params.radius_or_spacing_m * sa,
                        z,
                    ];
                    let e_radial = Vector3::new(ca, sa, 0.0);
                    let e_tangent = Vector3::new(-sa, ca, 0.0);
                    let base_aim = match params.aim_mode {
                        AimMode::TargetPoint => aim_dir(pos, aim_target),
                        AimMode::Axial => Vector3::z(),
                    };
                    LightSource {
                        id: format!("led_{i:02}"),
                        name: format!("Ring LED {} ({:.0} nm)", i + 1, wl),
                        group_id: if is_sec {
                            "ring_b".to_string()
                        } else {
                            "ring".to_string()
                        },
                        enabled: true,
                        mount: mount.clone(),
                        position_m: pos,
                        aim_direction: apply_symmetric_tilt(
                            base_aim,
                            e_radial,
                            e_tangent,
                            params.tilt_rx_deg,
                            params.tilt_ry_deg,
                        ),
                        optical_power_w: Tagged::assumed(
                            pwr,
                            Some("Generated layout optical flux".into()),
                        ),
                        wavelength_nm: wl,
                        beam: beam.clone(),
                        polarization: params.polarization,
                        emitter_radius_mm: emitter_r,
                    }
                })
                .collect()
        }
        LayoutKind::DualBars => {
            let half = (count / 2).max(1);
            let total_n = half * 2;
            let n_sec_half = if sec_wl.is_some() && half >= 2 {
                half / 2
            } else {
                0
            };
            let n_sec = n_sec_half * 2;
            let n_pri = total_n - n_sec;
            let mut out = Vec::with_capacity(total_n);
            for (bar_idx, (x_sign, group_name)) in [(-1.0_f64, "bar_left"), (1.0_f64, "bar_right")]
                .iter()
                .enumerate()
            {
                let x_local = x_sign * params.radius_or_spacing_m;
                let e_radial = rot_z * Vector3::new(*x_sign, 0.0, 0.0);
                let e_tangent = rot_z * Vector3::new(0.0, *x_sign, 0.0);
                for j in 0..half {
                    let is_sec = n_sec > 0 && (j % 2 == 1);
                    let (pwr, wl) = bank_power_and_wl(is_sec, n_pri, n_sec);
                    let frac = if half == 1 {
                        0.0
                    } else {
                        (j as f64) / ((half - 1) as f64) - 0.5
                    };
                    let y_local = frac * params.bar_length_m;
                    let p_rot = rot_z * Vector3::new(x_local, y_local, params.z_m);
                    let pos = [p_rot.x, p_rot.y, p_rot.z];
                    let base_aim = match params.aim_mode {
                        AimMode::TargetPoint => aim_dir(pos, params.aim_point_m),
                        AimMode::Axial => Vector3::z(),
                    };
                    out.push(LightSource {
                        id: format!("bar_{bar_idx}_{j:02}"),
                        name: format!("Bar {} LED {} ({:.0} nm)", bar_idx + 1, j + 1, wl),
                        group_id: if is_sec {
                            format!("{group_name}_b")
                        } else {
                            (*group_name).to_string()
                        },
                        enabled: true,
                        mount: params.mount.clone(),
                        position_m: pos,
                        aim_direction: apply_symmetric_tilt(
                            base_aim,
                            e_radial,
                            e_tangent,
                            params.tilt_rx_deg,
                            params.tilt_ry_deg,
                        ),
                        optical_power_w: Tagged::assumed(
                            pwr,
                            Some("Generated dual-bar optical flux".into()),
                        ),
                        wavelength_nm: wl,
                        beam: beam.clone(),
                        polarization: params.polarization,
                        emitter_radius_mm: emitter_r,
                    });
                }
            }
            out
        }
        LayoutKind::FourQuadrant => {
            let n_sec = if sec_wl.is_some() && count >= 2 {
                count / 2
            } else {
                0
            };
            let n_pri = count - n_sec;
            (0..count)
                .map(|i| {
                    let is_sec = n_sec > 0 && (i % 2 == 1);
                    let (pwr, wl) = bank_power_and_wl(is_sec, n_pri, n_sec);
                    let base_angle = 2.0 * PI * ((i as f64) + 0.5) / (count as f64);
                    let angle = base_angle + rz_rad;
                    let (sa, ca) = angle.sin_cos();
                    let pos = [
                        params.radius_or_spacing_m * ca,
                        params.radius_or_spacing_m * sa,
                        params.z_m,
                    ];
                    let quad_pos_x = params.radius_or_spacing_m * base_angle.cos();
                    let quad_pos_y = params.radius_or_spacing_m * base_angle.sin();
                    let quad = match (quad_pos_x >= 0.0, quad_pos_y >= 0.0) {
                        (true, true) => "q1_pp",
                        (false, true) => "q2_np",
                        (false, false) => "q3_nn",
                        (true, false) => "q4_pn",
                    };
                    let e_radial = Vector3::new(ca, sa, 0.0);
                    let e_tangent = Vector3::new(-sa, ca, 0.0);
                    let base_aim = match params.aim_mode {
                        AimMode::TargetPoint => aim_dir(pos, params.aim_point_m),
                        AimMode::Axial => Vector3::z(),
                    };
                    LightSource {
                        id: format!("quad_{i:02}"),
                        name: format!("Quad LED {} ({:.0} nm)", i + 1, wl),
                        group_id: if is_sec {
                            format!("{quad}_b")
                        } else {
                            quad.to_string()
                        },
                        enabled: true,
                        mount: params.mount.clone(),
                        position_m: pos,
                        aim_direction: apply_symmetric_tilt(
                            base_aim,
                            e_radial,
                            e_tangent,
                            params.tilt_rx_deg,
                            params.tilt_ry_deg,
                        ),
                        optical_power_w: Tagged::assumed(
                            pwr,
                            Some("Generated 4-quadrant optical flux".into()),
                        ),
                        wavelength_nm: wl,
                        beam: beam.clone(),
                        polarization: params.polarization,
                        emitter_radius_mm: emitter_r,
                    }
                })
                .collect()
        }
    }
}
