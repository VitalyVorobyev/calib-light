use std::collections::BTreeMap;
use std::f64::consts::PI;

use nalgebra::{Point3, Vector3};
use serde::{Deserialize, Serialize};

use crate::camera::CameraSpec;
use crate::geometry::Pose3;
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

/// Mechanical mounting frame of a light source.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(tag = "frame", rename_all = "snake_case")]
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

/// Linear polarization state of an emitter or analyzer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum PolarizationState {
    #[default]
    Unpolarized,
    LinearVertical,
    LinearHorizontal,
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

fn default_true() -> bool {
    true
}

fn default_emitter_radius_mm() -> f64 {
    1.5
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

/// Complete illumination layout and per-group dimmer settings.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct LightingLayout {
    pub sources: Vec<LightSource>,
    /// Multiplicative scale per `group_id` (defaults to 1.0 when absent).
    #[serde(default)]
    pub group_scales: BTreeMap<String, f64>,
    #[serde(default)]
    pub ambient: AmbientConfig,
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

    /// Sum of effective optical radiant power across all active sources (`W`).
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
}

/// Resolve every enabled source into World coordinates.
///
/// Sources mounted in `World`, `Rig`, or `Camera` remain strictly stationary when `target_pose` moves;
/// only `MountFrame::Target` sources transform with `target_pose`.
pub fn resolve_world_sources(
    layout: &LightingLayout,
    rig_se3_world: &Pose3,
    cameras: &[CameraSpec],
    target_pose: &Pose3,
) -> Vec<ResolvedSource> {
    let rig_iso = rig_se3_world.to_isometry();
    let target_iso = target_pose.to_isometry();

    layout
        .sources
        .iter()
        .filter_map(|src| {
            let eff_power = layout.effective_power_w(src);
            if eff_power <= 0.0 {
                return None;
            }
            let frame_iso = match &src.mount {
                MountFrame::World => nalgebra::Isometry3::identity(),
                MountFrame::Rig => rig_iso,
                MountFrame::Camera { camera_id } => {
                    let cam = cameras.iter().find(|c| &c.id == camera_id)?;
                    // cam_se3_rig maps Rig -> Cam, so Cam -> Rig is its inverse.
                    rig_iso * cam.cam_se3_rig.to_isometry().inverse()
                }
                MountFrame::Target => target_iso,
            };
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
            })
        })
        .collect()
}

/// Parameters for generating standard symmetric lighting layouts.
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

fn aim_dir(pos: [f64; 3], target: [f64; 3]) -> [f64; 3] {
    let v = Vector3::from(target) - Vector3::from(pos);
    let n = if v.norm_squared() > 1e-18 {
        v.normalize()
    } else {
        Vector3::z()
    };
    [n.x, n.y, n.z]
}

/// Generate a layout of LED sources from parametric options.
pub fn generate_layout(params: &LayoutGeneratorParams) -> Vec<LightSource> {
    let count = params.count.max(1);
    let per_power = params.total_optical_power_w.max(0.0) / (count as f64);
    let beam = BeamProfile::CosinePower {
        fwhm_deg: params.fwhm_deg.clamp(5.0, 170.0),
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
            (0..count)
                .map(|i| {
                    let angle = 2.0 * PI * (i as f64) / (count as f64);
                    let pos = [
                        params.radius_or_spacing_m * angle.cos(),
                        params.radius_or_spacing_m * angle.sin(),
                        z,
                    ];
                    LightSource {
                        id: format!("led_{i:02}"),
                        name: format!("Ring LED {}", i + 1),
                        group_id: "ring".to_string(),
                        enabled: true,
                        mount: mount.clone(),
                        position_m: pos,
                        aim_direction: aim_dir(pos, aim_target),
                        optical_power_w: Tagged::assumed(
                            per_power,
                            Some("Generated layout optical flux".into()),
                        ),
                        wavelength_nm: params.wavelength_nm,
                        beam: beam.clone(),
                        polarization: params.polarization,
                        emitter_radius_mm: 1.5,
                    }
                })
                .collect()
        }
        LayoutKind::DualBars => {
            let half = (count / 2).max(1);
            let total_n = half * 2;
            let power_each = params.total_optical_power_w.max(0.0) / (total_n as f64);
            let mut out = Vec::with_capacity(total_n);
            for (bar_idx, x_sign) in [(-1.0_f64, "bar_left"), (1.0_f64, "bar_right")]
                .iter()
                .enumerate()
            {
                let x = x_sign.0 * params.radius_or_spacing_m;
                for j in 0..half {
                    let frac = if half == 1 {
                        0.0
                    } else {
                        (j as f64) / ((half - 1) as f64) - 0.5
                    };
                    let y = frac * params.bar_length_m;
                    let pos = [x, y, params.z_m];
                    out.push(LightSource {
                        id: format!("bar_{bar_idx}_{j:02}"),
                        name: format!("Bar {} LED {}", bar_idx + 1, j + 1),
                        group_id: x_sign.1.to_string(),
                        enabled: true,
                        mount: params.mount.clone(),
                        position_m: pos,
                        aim_direction: aim_dir(pos, params.aim_point_m),
                        optical_power_w: Tagged::assumed(
                            power_each,
                            Some("Generated dual-bar optical flux".into()),
                        ),
                        wavelength_nm: params.wavelength_nm,
                        beam: beam.clone(),
                        polarization: params.polarization,
                        emitter_radius_mm: 1.5,
                    });
                }
            }
            out
        }
        LayoutKind::FourQuadrant => (0..count)
            .map(|i| {
                let angle = 2.0 * PI * ((i as f64) + 0.5) / (count as f64);
                let pos = [
                    params.radius_or_spacing_m * angle.cos(),
                    params.radius_or_spacing_m * angle.sin(),
                    params.z_m,
                ];
                let quad = match (pos[0] >= 0.0, pos[1] >= 0.0) {
                    (true, true) => "q1_pp",
                    (false, true) => "q2_np",
                    (false, false) => "q3_nn",
                    (true, false) => "q4_pn",
                };
                LightSource {
                    id: format!("quad_{i:02}"),
                    name: format!("Quad LED {}", i + 1),
                    group_id: quad.to_string(),
                    enabled: true,
                    mount: params.mount.clone(),
                    position_m: pos,
                    aim_direction: aim_dir(pos, params.aim_point_m),
                    optical_power_w: Tagged::assumed(
                        per_power,
                        Some("Generated 4-quadrant optical flux".into()),
                    ),
                    wavelength_nm: params.wavelength_nm,
                    beam: beam.clone(),
                    polarization: params.polarization,
                    emitter_radius_mm: 1.5,
                }
            })
            .collect(),
    }
}
