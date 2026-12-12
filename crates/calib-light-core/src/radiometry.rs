use std::collections::BTreeMap;

use nalgebra::{Point3, Vector3};
use serde::{Deserialize, Serialize};

use crate::geometry::Pose3;
use crate::material::{BrdfComponents, TargetMaterial};
use crate::scene::SceneConfig;
use crate::source::{PolarizationState, ResolvedBaffle, ResolvedSource, resolve_world_lighting};
use crate::visibility::{PreparedOccluder, SegmentClass, query_segment_visibility};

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
    let a = baffle.world_to_local.transform_point(&p0_world);
    let b = baffle.world_to_local.transform_point(&p1_world);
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
    source_irradiance_at_with_baffles(src, p_world, n_world, &[])
}

/// Evaluate direct irradiance (`W/m^2`) from one resolved source onto `p_world`, respecting opaque baffles.
#[inline]
pub fn source_irradiance_at_with_baffles(
    src: &ResolvedSource,
    p_world: Point3<f64>,
    n_world: Vector3<f64>,
    baffles: &[ResolvedBaffle],
) -> f64 {
    source_irradiance_at_with_occluders(src, p_world, n_world, baffles, &[])
}

/// Evaluate direct irradiance (`W/m^2`) from one resolved source onto `p_world`, respecting baffles and general occluders.
#[inline]
pub fn source_irradiance_at_with_occluders(
    src: &ResolvedSource,
    p_world: Point3<f64>,
    n_world: Vector3<f64>,
    baffles: &[ResolvedBaffle],
    occluders: &[PreparedOccluder],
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
    if !baffles.is_empty() && is_occluded_by_baffles(p_src, p_world, baffles) {
        return 0.0;
    }
    if !occluders.is_empty() {
        let class = if src.is_secondary {
            SegmentClass::PatchToTarget
        } else {
            SegmentClass::DirectLedToTarget
        };
        if !query_segment_visibility(class, p_src, p_world, occluders).visible {
            return 0.0;
        }
    }
    let i_norm = src.beam.normalized_intensity(cos_emit);
    src.effective_power_w * i_norm * cos_inc / r2
}

/// Compute target-plane direct active irradiance grid over `[-W/2, W/2] x [-H/2, H/2]` at `target_pose`.
pub fn compute_target_irradiance(
    scene: &SceneConfig,
    target_pose: &Pose3,
    nx: usize,
    ny: usize,
) -> IrradianceGrid {
    let nx = nx.max(2);
    let ny = ny.max(2);
    let (w_m, h_m) = scene.target_dimensions_m();
    let target_iso = target_pose.to_isometry();
    // Front reflective normal of the target plane is (0, 0, -1) in Target frame.
    let n_world = (target_iso.rotation * Vector3::new(0.0, 0.0, -1.0)).normalize();

    let resolved = resolve_world_lighting(
        &scene.lighting,
        &scene.rig.rig_se3_world,
        &scene.rig.cameras,
        target_pose,
    );

    let total_cells = nx * ny;
    let mut values_w_m2 = vec![0.0_f64; total_cells];
    let mut per_group_w_m2: BTreeMap<String, Vec<f64>> = BTreeMap::new();
    for src in &resolved.sources {
        per_group_w_m2
            .entry(src.group_id.clone())
            .or_insert_with(|| vec![0.0_f64; total_cells]);
    }

    for iy in 0..ny {
        let fy = ((iy as f64) + 0.5) / (ny as f64) - 0.5;
        let y_t = fy * h_m;
        for ix in 0..nx {
            let fx = ((ix as f64) + 0.5) / (nx as f64) - 0.5;
            let x_t = fx * w_m;
            let p_world = target_iso.transform_point(&Point3::new(x_t, y_t, 0.0));
            let idx = iy * nx + ix;
            let mut sum = 0.0;
            for src in &resolved.sources {
                let e = source_irradiance_at_with_baffles(src, p_world, n_world, &resolved.baffles);
                sum += e;
                if let Some(group_buf) = per_group_w_m2.get_mut(&src.group_id) {
                    group_buf[idx] += e;
                }
            }
            values_w_m2[idx] = sum;
        }
    }

    let summary = IrradianceSummary::from_slice(&values_w_m2);
    IrradianceGrid {
        nx,
        ny,
        target_width_m: w_m,
        target_height_m: h_m,
        values_w_m2,
        per_group_w_m2,
        ambient_w_m2: scene.lighting.ambient.irradiance_w_m2.value.max(0.0),
        is_calibrated_absolute: scene.lighting.is_radiometrically_calibrated(),
        total_optical_power_w: scene.lighting.total_optical_power_w(),
        summary,
    }
}

/// Irradiance (`W/m^2`) at `receiver` with unit normal `receiver_normal` from a planar polygon of
/// uniform Lambertian radiance `radiance_w_m2_sr` (`W/(m^2 sr)`), all in one common frame (m).
///
/// Uses Lambert's contour integral `E = L/2 * |sum_i gamma_i * n . (r_i x r_j) / |r_i x r_j||`
/// over the edges `(r_i, r_j)` of the polygon as seen from the receiver, where `gamma_i` is the
/// angle subtended by the edge. The emitting face is the side the right-hand-rule normal of
/// `vertices` points to (counter-clockwise when viewed from the front); a receiver behind or in
/// the polygon plane gets `0`. Before integration the polygon is clipped to the receiver's upper
/// half-space `n . (x - receiver) >= 0`, so parts below the receiver's horizon do not contribute.
/// `vertices` must describe a simple planar polygon.
pub fn lambertian_polygon_irradiance(
    radiance_w_m2_sr: f64,
    vertices: &[Point3<f64>],
    receiver: Point3<f64>,
    receiver_normal: Vector3<f64>,
) -> f64 {
    let Some(&v0) = vertices.first() else {
        return 0.0;
    };
    // Newell normal of the polygon (orientation of the emitting face).
    let face_normal: Vector3<f64> = vertices
        .iter()
        .zip(vertices.iter().cycle().skip(1))
        .map(|(a, b)| (a - v0).cross(&(b - v0)))
        .sum();
    if vertices.len() < 3 || face_normal.dot(&(receiver - v0)) <= 0.0 {
        return 0.0;
    }
    let relative: Vec<Vector3<f64>> = vertices.iter().map(|v| v - receiver).collect();
    let clipped = clip_to_half_space(&relative, &receiver_normal);
    let contour_sum: f64 = clipped
        .iter()
        .zip(clipped.iter().cycle().skip(1))
        .map(|(a, b)| {
            let cross = a.cross(b);
            let cross_norm = cross.norm();
            if cross_norm <= f64::EPSILON * a.norm() * b.norm() {
                return 0.0;
            }
            let gamma = cross_norm.atan2(a.dot(b));
            gamma * receiver_normal.dot(&cross) / cross_norm
        })
        .sum();
    0.5 * radiance_w_m2_sr * contour_sum.abs()
}

/// Sutherland–Hodgman clip of polygon `points` to the half-space `normal . x >= 0`.
fn clip_to_half_space(points: &[Vector3<f64>], normal: &Vector3<f64>) -> Vec<Vector3<f64>> {
    let mut out = Vec::with_capacity(points.len() + 2);
    for (cur, next) in points.iter().zip(points.iter().cycle().skip(1)) {
        let (d_cur, d_next) = (normal.dot(cur), normal.dot(next));
        if d_cur >= 0.0 {
            out.push(*cur);
        }
        if (d_cur >= 0.0) != (d_next >= 0.0) {
            out.push(cur + (next - cur) * (d_cur / (d_cur - d_next)));
        }
    }
    out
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
    evaluate_surface_electrons_with_baffles(
        p_world,
        n_world,
        wo_world,
        cos_theta_cam,
        z_cam_m,
        white_fraction,
        sources,
        &[],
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
    evaluate_surface_electrons_with_occluders(
        p_world,
        n_world,
        wo_world,
        cos_theta_cam,
        z_cam_m,
        white_fraction,
        sources,
        baffles,
        &[],
        ambient_w_m2,
        ambient_wavelength_nm,
        material,
        camera_pol,
        electrons_fn,
    )
}

/// Evaluate active diffuse/specular and ambient photo-electron signal at one target surface ray hit,
/// applying opaque baffle and general station occluder checks.
#[allow(clippy::too_many_arguments)]
pub fn evaluate_surface_electrons_with_occluders(
    p_world: Point3<f64>,
    n_world: Vector3<f64>,
    wo_world: Vector3<f64>,
    cos_theta_cam: f64,
    z_cam_m: f64,
    white_fraction: f64,
    sources: &[ResolvedSource],
    baffles: &[ResolvedBaffle],
    occluders: &[PreparedOccluder],
    ambient_w_m2: f64,
    ambient_wavelength_nm: f64,
    material: &TargetMaterial,
    camera_pol: PolarizationState,
    electrons_fn: impl Fn(f64, f64, f64) -> f64,
) -> SurfaceRadianceSample {
    let mut out = SurfaceRadianceSample::default();

    for src in sources {
        let e_inc = source_irradiance_at_with_occluders(src, p_world, n_world, baffles, occluders);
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
        let cover_trans = material.cover_double_pass_transmittance(0.75, cos_theta_cam.max(0.1));
        let l_amb = pol_diff * cover_trans * ambient_w_m2 * (rho_d / std::f64::consts::PI);
        out.ambient_e = l_amb * electrons_fn(cos_theta_cam, z_cam_m, ambient_wavelength_nm);
    }

    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Closed form for a receiver facing a centred square of half-side `a` at distance `h`:
    /// `E = 4 L [a/sqrt(a^2+h^2) * atan(a/sqrt(a^2+h^2))]`.
    #[test]
    fn polygon_irradiance_matches_closed_form_square_on_axis() {
        let (a, h, radiance): (f64, f64, f64) = (0.03, 0.05, 12.5);
        // Emitting face points toward -Z (counter-clockwise seen from below).
        let square = [
            Point3::new(-a, -a, h),
            Point3::new(-a, a, h),
            Point3::new(a, a, h),
            Point3::new(a, -a, h),
        ];
        let s = a / (a * a + h * h).sqrt();
        let expected = 4.0 * radiance * s * s.atan();
        let got = lambertian_polygon_irradiance(radiance, &square, Point3::origin(), Vector3::z());
        assert!(
            (got - expected).abs() < 1e-12 * expected,
            "{got} vs {expected}"
        );
    }

    #[test]
    fn polygon_irradiance_is_zero_behind_or_in_plane_or_degenerate() {
        let tri = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(0.1, 0.0, 0.0),
            Point3::new(0.0, 0.1, 0.0),
        ];
        // Front face is +Z; a receiver below the triangle sees its back.
        let below = Point3::new(0.02, 0.02, -0.05);
        assert_eq!(
            lambertian_polygon_irradiance(1.0, &tri, below, Vector3::z()),
            0.0
        );
        let in_plane = Point3::new(0.5, 0.5, 0.0);
        assert_eq!(
            lambertian_polygon_irradiance(1.0, &tri, in_plane, -Vector3::x()),
            0.0
        );
        let above = Point3::new(0.02, 0.02, 0.05);
        assert_eq!(
            lambertian_polygon_irradiance(1.0, &tri[..2], above, -Vector3::z()),
            0.0
        );
        // Receiver facing away from the emitter (all of it below the horizon).
        assert_eq!(
            lambertian_polygon_irradiance(1.0, &tri, above, Vector3::z()),
            0.0
        );
        assert!(lambertian_polygon_irradiance(1.0, &tri, above, -Vector3::z()) > 0.0);
    }
}
