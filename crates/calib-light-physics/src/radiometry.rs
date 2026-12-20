use std::collections::BTreeMap;

use etendue_radiometry::point_irradiance;
use nalgebra::{Point3, Vector3};
use serde::{Deserialize, Serialize};

use crate::material::{BrdfComponents, TargetMaterial};
use crate::source::{PolarizationState, ResolvedBaffle, ResolvedSource};

/// Direct irradiance map sampled over the front reflective face of the planar target (`z_target = 0`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct IrradianceGrid {
    pub nx: usize,
    pub ny: usize,
    pub target_width_m: f64,
    pub target_height_m: f64,
    /// Total direct active irradiance per sample in `W/m^2` (row-major `y * nx + x`).
    pub values_w_m2: Vec<f64>,
    /// Per-group irradiance contributions in `W/m^2` (exact linear superposition).
    pub per_group_w_m2: BTreeMap<String, Vec<f64>>,
    /// Ambient irradiance added uniformly across the target (`W/m^2`).
    pub ambient_w_m2: f64,
    /// `true` only if active sources and ambient provenance are `Measured` or `Datasheet`.
    pub is_calibrated_absolute: bool,
    pub total_optical_power_w: f64,
    pub summary: IrradianceSummary,
}

/// Summary statistics of an [`IrradianceGrid`] in `W/m^2`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct IrradianceSummary {
    pub min_w_m2: f64,
    pub max_w_m2: f64,
    pub mean_w_m2: f64,
    pub std_dev_w_m2: f64,
    /// Coefficient of variation (`std_dev / mean`).
    pub cv: f64,
    /// `min / max` in `[0, 1]`.
    pub uniformity_min_over_max: f64,
    /// `min / mean` in `[0, 1]`.
    pub uniformity_min_over_mean: f64,
}

impl IrradianceSummary {
    pub fn from_slice(values: &[f64]) -> Self {
        if values.is_empty() {
            return Self {
                min_w_m2: 0.0,
                max_w_m2: 0.0,
                mean_w_m2: 0.0,
                std_dev_w_m2: 0.0,
                cv: 0.0,
                uniformity_min_over_max: 0.0,
                uniformity_min_over_mean: 0.0,
            };
        }
        let mut min_v = f64::INFINITY;
        let mut max_v = f64::NEG_INFINITY;
        let mut sum = 0.0;
        for &v in values {
            min_v = min_v.min(v);
            max_v = max_v.max(v);
            sum += v;
        }
        let n = values.len() as f64;
        let mean = sum / n;
        let var = values.iter().map(|&v| (v - mean) * (v - mean)).sum::<f64>() / n;
        let std_dev = var.sqrt();
        Self {
            min_w_m2: min_v,
            max_w_m2: max_v,
            mean_w_m2: mean,
            std_dev_w_m2: std_dev,
            cv: if mean > 1e-18 { std_dev / mean } else { 0.0 },
            uniformity_min_over_max: if max_v > 1e-18 { min_v / max_v } else { 0.0 },
            uniformity_min_over_mean: if mean > 1e-18 { min_v / mean } else { 0.0 },
        }
    }
}

/// Analytic segment occlusion test against an opaque cylindrical/annular glare baffle.
#[inline]
pub fn ray_hits_baffle(
    p0_world: Point3<f64>,
    p1_world: Point3<f64>,
    baffle: &ResolvedBaffle,
) -> bool {
    ray_hits_baffle_with_eps(p0_world, p1_world, baffle, 1e-4)
}

/// Analytic segment occlusion test against an annular cylinder with configurable endpoint `t_eps`.
#[inline]
pub fn ray_hits_baffle_with_eps(
    p0_world: Point3<f64>,
    p1_world: Point3<f64>,
    baffle: &ResolvedBaffle,
    t_eps: f64,
) -> bool {
    let a = baffle.local_se3_world.transform_point(&p0_world);
    let b = baffle.local_se3_world.transform_point(&p1_world);
    let d = b - a;
    let z0 = baffle.z_min_m;
    let z1 = baffle.z_max_m;
    let r_in = baffle.inner_radius_m;
    let r_out = baffle.outer_radius_m;

    let hit_cyl = |r: f64| -> bool {
        let qa = d.x * d.x + d.y * d.y;
        if qa <= 1e-18 {
            return false;
        }
        let qb = 2.0 * (a.x * d.x + a.y * d.y);
        let qc = a.x * a.x + a.y * a.y - r * r;
        let disc = qb * qb - 4.0 * qa * qc;
        if disc < 0.0 {
            return false;
        }
        let sq = disc.sqrt();
        let inv2a = 0.5 / qa;
        for t in [(-qb - sq) * inv2a, (-qb + sq) * inv2a] {
            if t > t_eps && t < 1.0 - t_eps {
                let z = a.z + t * d.z;
                if z >= z0 && z <= z1 {
                    return true;
                }
            }
        }
        false
    };

    if hit_cyl(r_in) || hit_cyl(r_out) {
        return true;
    }

    if d.z.abs() > 1e-12 {
        let r_in2 = r_in * r_in;
        let r_out2 = r_out * r_out;
        for z_cap in [z0, z1] {
            let t = (z_cap - a.z) / d.z;
            if t > t_eps && t < 1.0 - t_eps {
                let x = a.x + t * d.x;
                let y = a.y + t * d.y;
                let r2 = x * x + y * y;
                if r2 >= r_in2 && r2 <= r_out2 {
                    return true;
                }
            }
        }
    }

    false
}

/// Check whether the ray from `p0_world` to `p1_world` is occluded by any baffle.
#[inline]
pub fn is_occluded_by_baffles(
    p0_world: Point3<f64>,
    p1_world: Point3<f64>,
    baffles: &[ResolvedBaffle],
) -> bool {
    baffles
        .iter()
        .any(|b| ray_hits_baffle(p0_world, p1_world, b))
}

/// Evaluate direct irradiance (`W/m^2`) from one resolved LED source onto surface point `p_world` with unit normal `n_world`.
#[inline]
pub fn source_irradiance_at(
    src: &ResolvedSource,
    p_world: Point3<f64>,
    n_world: Vector3<f64>,
) -> f64 {
    source_irradiance_at_with_occluder_fn(src, p_world, n_world, |_, _, _| false)
}

/// Evaluate direct irradiance (`W/m^2`) from one resolved source onto `p_world`, respecting a custom segment occlusion predicate `is_occluded(src, p_src, p_world)`.
#[inline]
pub fn source_irradiance_at_with_occluder_fn(
    src: &ResolvedSource,
    p_world: Point3<f64>,
    n_world: Vector3<f64>,
    is_occluded: impl Fn(&ResolvedSource, Point3<f64>, Point3<f64>) -> bool,
) -> f64 {
    let p_src = Point3::from(src.position_world_m);
    let to_surf = p_world - p_src;
    let r2 = to_surf.norm_squared();
    if r2 <= 1e-12 {
        return 0.0;
    }
    let r = r2.sqrt();
    let dir_out = to_surf / r;
    let aim = Vector3::from(src.aim_world);
    let cos_emit = dir_out.dot(&aim);
    if cos_emit <= 0.0 {
        return 0.0;
    }
    let wi = -dir_out;
    let cos_inc = n_world.dot(&wi);
    if cos_inc <= 0.0 {
        return 0.0;
    }
    if is_occluded(src, p_src, p_world) {
        return 0.0;
    }
    let intensity = src.effective_power_w * src.beam.normalized_intensity(cos_emit);
    point_irradiance(intensity, &p_src, &p_world, &n_world)
}

/// Evaluate direct irradiance (`W/m^2`) from one resolved source onto `p_world`, respecting opaque baffles.
#[inline]
pub fn source_irradiance_at_with_baffles(
    src: &ResolvedSource,
    p_world: Point3<f64>,
    n_world: Vector3<f64>,
    baffles: &[ResolvedBaffle],
) -> f64 {
    source_irradiance_at_with_occluder_fn(src, p_world, n_world, |_, p0, p1| {
        !baffles.is_empty() && is_occluded_by_baffles(p0, p1, baffles)
    })
}

/// Spectral radiance contributions at one surface hit point toward a camera.
#[derive(Debug, Clone, Copy, Default)]
pub struct SurfaceRadianceSample {
    /// Total active diffuse radiance converted to photo-electrons.
    pub active_diffuse_e: f64,
    /// Total active specular radiance converted to photo-electrons.
    pub active_specular_e: f64,
    /// Ambient diffuse contribution converted to photo-electrons.
    pub ambient_e: f64,
}

/// Evaluate active diffuse/specular and ambient photo-electron signal at one target surface ray hit.
#[allow(clippy::too_many_arguments)]
pub fn evaluate_surface_electrons(
    p_world: Point3<f64>,
    n_world: Vector3<f64>,
    wo_world: Vector3<f64>,
    cos_theta_cam: f64,
    z_cam_m: f64,
    white_fraction: f64,
    sources: &[ResolvedSource],
    ambient_w_m2: f64,
    ambient_wavelength_nm: f64,
    material: &TargetMaterial,
    camera_pol: PolarizationState,
    electrons_fn: impl Fn(f64, f64, f64) -> f64,
) -> SurfaceRadianceSample {
    evaluate_surface_electrons_with_occluder_fn(
        p_world,
        n_world,
        wo_world,
        cos_theta_cam,
        z_cam_m,
        white_fraction,
        sources,
        |_, _, _| false,
        ambient_w_m2,
        ambient_wavelength_nm,
        material,
        camera_pol,
        electrons_fn,
    )
}

/// Evaluate active diffuse/specular and ambient photo-electron signal at one target surface ray hit,
/// applying opaque baffle occlusion.
#[allow(clippy::too_many_arguments)]
pub fn evaluate_surface_electrons_with_baffles(
    p_world: Point3<f64>,
    n_world: Vector3<f64>,
    wo_world: Vector3<f64>,
    cos_theta_cam: f64,
    z_cam_m: f64,
    white_fraction: f64,
    sources: &[ResolvedSource],
    baffles: &[ResolvedBaffle],
    ambient_w_m2: f64,
    ambient_wavelength_nm: f64,
    material: &TargetMaterial,
    camera_pol: PolarizationState,
    electrons_fn: impl Fn(f64, f64, f64) -> f64,
) -> SurfaceRadianceSample {
    evaluate_surface_electrons_with_occluder_fn(
        p_world,
        n_world,
        wo_world,
        cos_theta_cam,
        z_cam_m,
        white_fraction,
        sources,
        |_, p0, p1| !baffles.is_empty() && is_occluded_by_baffles(p0, p1, baffles),
        ambient_w_m2,
        ambient_wavelength_nm,
        material,
        camera_pol,
        electrons_fn,
    )
}

/// Evaluate active diffuse/specular and ambient photo-electron signal at one target surface ray hit,
/// applying a custom segment occlusion predicate `is_occluded(src, p_src, p_world)`.
#[allow(clippy::too_many_arguments)]
pub fn evaluate_surface_electrons_with_occluder_fn(
    p_world: Point3<f64>,
    n_world: Vector3<f64>,
    wo_world: Vector3<f64>,
    cos_theta_cam: f64,
    z_cam_m: f64,
    white_fraction: f64,
    sources: &[ResolvedSource],
    is_occluded: impl Fn(&ResolvedSource, Point3<f64>, Point3<f64>) -> bool,
    ambient_w_m2: f64,
    ambient_wavelength_nm: f64,
    material: &TargetMaterial,
    camera_pol: PolarizationState,
    electrons_fn: impl Fn(f64, f64, f64) -> f64,
) -> SurfaceRadianceSample {
    let mut out = SurfaceRadianceSample::default();

    for src in sources {
        let e_inc = source_irradiance_at_with_occluder_fn(src, p_world, n_world, &is_occluded);
        if e_inc <= 0.0 {
            continue;
        }
        let to_src = Point3::from(src.position_world_m) - p_world;
        let dist = to_src.norm().max(1.0e-6);
        let wi = to_src / dist;
        let half_ang = ((src.emitter_radius_mm.max(0.0) * 1.0e-3) / dist).atan();
        let BrdfComponents {
            diffuse_sr_inv,
            specular_sr_inv,
        } = material.evaluate_brdf_with_source_angle(
            white_fraction,
            n_world,
            wi,
            wo_world,
            src.wavelength_nm,
            src.polarization,
            camera_pol,
            half_ang,
        );
        let scale = electrons_fn(cos_theta_cam, z_cam_m, src.wavelength_nm) * e_inc;
        out.active_diffuse_e += scale * diffuse_sr_inv;
        out.active_specular_e += scale * specular_sr_inv;
    }

    if ambient_w_m2 > 0.0 {
        let w = white_fraction.clamp(0.0, 1.0);
        let rho_w = material
            .white_diffuse
            .value
            .sample(ambient_wavelength_nm)
            .clamp(0.0, 1.0);
        let rho_b = material
            .black_diffuse
            .value
            .sample(ambient_wavelength_nm)
            .clamp(0.0, 1.0);
        let rho_d = w * rho_w + (1.0 - w) * rho_b;
        let pol_diff = match camera_pol {
            PolarizationState::Unpolarized => 1.0,
            PolarizationState::LinearVertical | PolarizationState::LinearHorizontal => 0.5,
        };
        // Ambient light is diffuse: the cover's diffuse transfer applies as it is.
        let cover_trans = material.cover_diffuse_factor(rho_d, cos_theta_cam.max(0.1));
        // Exactly `1` for the default `DiffuseCoupling::Independent`, so the legacy value is kept
        // bit for bit; incidence cosine `0.75` stands in for the hemisphere.
        let coupling =
            material.diffuse_coupling_factor(0.75, cos_theta_cam.max(0.1), ambient_wavelength_nm);
        let l_amb =
            pol_diff * (cover_trans * coupling) * ambient_w_m2 * (rho_d / std::f64::consts::PI);
        out.ambient_e = l_amb * electrons_fn(cos_theta_cam, z_cam_m, ambient_wavelength_nm);
    }

    out
}
