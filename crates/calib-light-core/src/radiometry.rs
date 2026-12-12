use std::collections::BTreeMap;

use nalgebra::{Point3, Vector3};

pub use calib_light_physics::radiometry::*;

use crate::geometry::Pose3;
use crate::material::TargetMaterial;
use crate::scene::SceneConfig;
use crate::source::{PolarizationState, ResolvedBaffle, ResolvedSource, resolve_world_lighting};
use crate::visibility::{PreparedOccluder, SegmentClass, query_segment_visibility};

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
        &scene.rig.world_se3_rig,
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

/// Segment occlusion predicate combining opaque glare `baffles` with general station
/// `occluders`; LED-to-target and patch-to-target segments use their own visibility class.
fn station_occluder_fn<'a>(
    baffles: &'a [ResolvedBaffle],
    occluders: &'a [PreparedOccluder],
) -> impl Fn(&ResolvedSource, Point3<f64>, Point3<f64>) -> bool + 'a {
    move |src, p_src, p_world| {
        if !baffles.is_empty() && is_occluded_by_baffles(p_src, p_world, baffles) {
            return true;
        }
        if occluders.is_empty() {
            return false;
        }
        let class = if src.is_secondary {
            SegmentClass::PatchToTarget
        } else {
            SegmentClass::DirectLedToTarget
        };
        !query_segment_visibility(class, p_src, p_world, occluders).visible
    }
}

/// Evaluate direct irradiance (`W/m^2`) from one resolved source onto `p_world`, respecting
/// baffles and general station occluders.
#[inline]
pub fn source_irradiance_at_with_occluders(
    src: &ResolvedSource,
    p_world: Point3<f64>,
    n_world: Vector3<f64>,
    baffles: &[ResolvedBaffle],
    occluders: &[PreparedOccluder],
) -> f64 {
    source_irradiance_at_with_occluder_fn(
        src,
        p_world,
        n_world,
        station_occluder_fn(baffles, occluders),
    )
}

/// Evaluate active diffuse/specular and ambient photo-electron signal at one target surface ray
/// hit, applying opaque baffle and general station occluder checks.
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
    evaluate_surface_electrons_with_occluder_fn(
        p_world,
        n_world,
        wo_world,
        cos_theta_cam,
        z_cam_m,
        white_fraction,
        sources,
        station_occluder_fn(baffles, occluders),
        ambient_w_m2,
        ambient_wavelength_nm,
        material,
        camera_pol,
        electrons_fn,
    )
}
