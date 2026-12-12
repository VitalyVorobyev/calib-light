use nalgebra::{Isometry3, Point3, Vector3};
use serde::{Deserialize, Serialize};

use crate::annular_geom::{
    AnnularStationDesign, LedChannel, OccluderTriangle, ResolvedStationGeometry, StationOccluder,
    SurfacePatch, camera_housing_occluders, target_and_tool_occluders,
};
use crate::camera::CameraRig;
use crate::geometry::Pose3;
use crate::source::{BeamProfile, ResolvedBaffle};
use crate::work_volume::ToolEnvelopeSpec;

/// Path class for visibility queries so endpoint tolerances and applicable occluders are explicit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SegmentClass {
    LedToPatch,
    PatchToTarget,
    DirectLedToTarget,
    DirectLedToPupil,
    TargetToPupil,
    PatchToPupilStray,
}

/// Result of a bounded visibility query between two endpoints.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VisibilityQueryResult {
    pub visible: bool,
    /// Unoccluded fraction in `[0, 1]` (equals 0.0 or 1.0 for single-ray queries).
    pub transmission: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub blocking_occluder_id: Option<String>,
}

/// Pre-transformed occluder ready for fast repeated ray/segment intersection.
#[derive(Debug, Clone)]
pub enum PreparedOccluder {
    AnnularCylinder(ResolvedBaffle),
    SolidCylinder {
        id: String,
        local_se3_world: Isometry3<f64>,
        z_min_m: f64,
        z_max_m: f64,
        radius_m: f64,
    },
    TriangleMesh {
        id: String,
        local_se3_world: Isometry3<f64>,
        aabb_min: [f64; 3],
        aabb_max: [f64; 3],
        triangles: Vec<OccluderTriangle>,
    },
}

impl PreparedOccluder {
    pub fn id(&self) -> &str {
        match self {
            PreparedOccluder::AnnularCylinder(b) => &b.id,
            PreparedOccluder::SolidCylinder { id, .. } => id,
            PreparedOccluder::TriangleMesh { id, .. } => id,
        }
    }

    pub fn from_occluder(occ: &StationOccluder) -> Self {
        match occ {
            StationOccluder::AnnularCylinder {
                id,
                world_pose,
                z_min_m,
                z_max_m,
                inner_radius_m,
                outer_radius_m,
            } => PreparedOccluder::AnnularCylinder(ResolvedBaffle {
                id: id.clone(),
                local_se3_world: world_pose.to_isometry().inverse(),
                z_min_m: z_min_m.min(*z_max_m),
                z_max_m: z_min_m.max(*z_max_m),
                inner_radius_m: inner_radius_m.min(*outer_radius_m).max(0.001),
                outer_radius_m: inner_radius_m.max(*outer_radius_m),
            }),
            StationOccluder::SolidCylinder {
                id,
                world_pose,
                z_min_m,
                z_max_m,
                radius_m,
            } => PreparedOccluder::SolidCylinder {
                id: id.clone(),
                local_se3_world: world_pose.to_isometry().inverse(),
                z_min_m: z_min_m.min(*z_max_m),
                z_max_m: z_min_m.max(*z_max_m),
                radius_m: radius_m.max(0.001),
            },
            StationOccluder::TriangleMesh {
                id,
                world_pose,
                triangles,
            } => {
                let mut aabb_min = [f64::INFINITY; 3];
                let mut aabb_max = [f64::NEG_INFINITY; 3];
                for tri in triangles {
                    for v in &tri.vertices {
                        for k in 0..3 {
                            aabb_min[k] = aabb_min[k].min(v[k]);
                            aabb_max[k] = aabb_max[k].max(v[k]);
                        }
                    }
                }
                if !aabb_min[0].is_finite() {
                    aabb_min = [0.0; 3];
                    aabb_max = [0.0; 3];
                }
                PreparedOccluder::TriangleMesh {
                    id: id.clone(),
                    local_se3_world: world_pose.to_isometry().inverse(),
                    aabb_min,
                    aabb_max,
                    triangles: triangles.clone(),
                }
            }
        }
    }

    /// Transform a local-frame occluder into World coordinates via `mount_iso`.
    pub fn from_local_occluder(occ: &StationOccluder, mount_iso: &Isometry3<f64>) -> Self {
        let mut world_occ = occ.clone();
        match &mut world_occ {
            StationOccluder::AnnularCylinder { world_pose, .. }
            | StationOccluder::SolidCylinder { world_pose, .. }
            | StationOccluder::TriangleMesh { world_pose, .. } => {
                let combined = *mount_iso * world_pose.to_isometry();
                *world_pose = Pose3::from_isometry(&combined);
            }
        }
        Self::from_occluder(&world_occ)
    }
}

/// Möller–Trumbore bounded segment-triangle intersection for `t in (t_eps, 1.0 - t_eps)`.
#[inline]
fn segment_hits_triangle(
    a: Point3<f64>,
    d: Vector3<f64>,
    tri: &OccluderTriangle,
    t_eps: f64,
) -> bool {
    let v0 = Point3::from(tri.vertices[0]);
    let v1 = Point3::from(tri.vertices[1]);
    let v2 = Point3::from(tri.vertices[2]);
    let e1 = v1 - v0;
    let e2 = v2 - v0;
    let pvec = d.cross(&e2);
    let det = e1.dot(&pvec);
    if tri.one_sided {
        if det <= 1e-12 {
            return false;
        }
    } else if det.abs() <= 1e-12 {
        return false;
    }
    let inv_det = 1.0 / det;
    let tvec = a - v0;
    let u = tvec.dot(&pvec) * inv_det;
    if !(-1e-7..=1.0 + 1e-7).contains(&u) {
        return false;
    }
    let qvec = tvec.cross(&e1);
    let v = d.dot(&qvec) * inv_det;
    if v < -1e-7 || u + v > 1.0 + 1e-7 {
        return false;
    }
    let t = e2.dot(&qvec) * inv_det;
    t > t_eps && t < 1.0 - t_eps
}

#[inline]
fn segment_hits_aabb(
    a: Point3<f64>,
    d: Vector3<f64>,
    bmin: [f64; 3],
    bmax: [f64; 3],
    t_eps: f64,
) -> bool {
    let mut tmin = t_eps;
    let mut tmax = 1.0 - t_eps;
    let pad = 1e-5;
    for k in 0..3 {
        let orig = a[k];
        let dir = d[k];
        let lo = bmin[k] - pad;
        let hi = bmax[k] + pad;
        if dir.abs() <= 1e-15 {
            if orig < lo || orig > hi {
                return false;
            }
        } else {
            let inv = 1.0 / dir;
            let mut t0 = (lo - orig) * inv;
            let mut t1 = (hi - orig) * inv;
            if t0 > t1 {
                std::mem::swap(&mut t0, &mut t1);
            }
            tmin = tmin.max(t0);
            tmax = tmax.min(t1);
            if tmin > tmax {
                return false;
            }
        }
    }
    true
}

#[inline]
fn segment_hits_solid_cylinder(
    p0_world: Point3<f64>,
    p1_world: Point3<f64>,
    local_se3_world: &Isometry3<f64>,
    z_min_m: f64,
    z_max_m: f64,
    radius_m: f64,
    t_eps: f64,
) -> bool {
    let a = local_se3_world.transform_point(&p0_world);
    let b = local_se3_world.transform_point(&p1_world);
    let d = b - a;

    // Lateral cylinder surface x^2 + y^2 = r^2
    let qa = d.x * d.x + d.y * d.y;
    if qa > 1e-18 {
        let qb = 2.0 * (a.x * d.x + a.y * d.y);
        let qc = a.x * a.x + a.y * a.y - radius_m * radius_m;
        let disc = qb * qb - 4.0 * qa * qc;
        if disc >= 0.0 {
            let sq = disc.sqrt();
            let inv2a = 0.5 / qa;
            for t in [(-qb - sq) * inv2a, (-qb + sq) * inv2a] {
                if t > t_eps && t < 1.0 - t_eps {
                    let z = a.z + t * d.z;
                    if z >= z_min_m && z <= z_max_m {
                        return true;
                    }
                }
            }
        }
    }

    // End caps
    if d.z.abs() > 1e-12 {
        let r2_max = radius_m * radius_m;
        for z_cap in [z_min_m, z_max_m] {
            let t = (z_cap - a.z) / d.z;
            if t > t_eps && t < 1.0 - t_eps {
                let x = a.x + t * d.x;
                let y = a.y + t * d.y;
                if x * x + y * y <= r2_max {
                    return true;
                }
            }
        }
    }
    false
}

/// Test whether a bounded segment `[p0_world, p1_world]` hits `occ` strictly inside `(t_eps, 1 - t_eps)`.
#[inline]
pub fn segment_hits_prepared_occluder(
    p0_world: Point3<f64>,
    p1_world: Point3<f64>,
    occ: &PreparedOccluder,
    t_eps: f64,
) -> bool {
    match occ {
        PreparedOccluder::AnnularCylinder(b) => {
            crate::radiometry::ray_hits_baffle_with_eps(p0_world, p1_world, b, t_eps)
        }
        PreparedOccluder::SolidCylinder {
            local_se3_world,
            z_min_m,
            z_max_m,
            radius_m,
            ..
        } => segment_hits_solid_cylinder(
            p0_world,
            p1_world,
            local_se3_world,
            *z_min_m,
            *z_max_m,
            *radius_m,
            t_eps,
        ),
        PreparedOccluder::TriangleMesh {
            local_se3_world,
            aabb_min,
            aabb_max,
            triangles,
            ..
        } => {
            let a = local_se3_world.transform_point(&p0_world);
            let b = local_se3_world.transform_point(&p1_world);
            let d = b - a;
            if !segment_hits_aabb(a, d, *aabb_min, *aabb_max, t_eps) {
                return false;
            }
            triangles
                .iter()
                .any(|tri| segment_hits_triangle(a, d, tri, t_eps))
        }
    }
}

/// Check bounded segment visibility across all `occluders` for the given [`SegmentClass`].
pub fn query_segment_visibility(
    class: SegmentClass,
    p0_world: Point3<f64>,
    p1_world: Point3<f64>,
    occluders: &[PreparedOccluder],
) -> VisibilityQueryResult {
    // Endpoint offset along segment prevents self-shadowing when endpoints sit directly on surfaces.
    let seg_len = (p1_world - p0_world).norm();
    if seg_len <= 1e-7 {
        return VisibilityQueryResult {
            visible: true,
            transmission: 1.0,
            blocking_occluder_id: None,
        };
    }
    let t_eps = match class {
        SegmentClass::LedToPatch
        | SegmentClass::PatchToTarget
        | SegmentClass::PatchToPupilStray => (2.0e-3 / seg_len).clamp(5.0e-4, 0.04),
        SegmentClass::DirectLedToTarget
        | SegmentClass::DirectLedToPupil
        | SegmentClass::TargetToPupil => (1.0e-3 / seg_len).clamp(2.0e-4, 0.02),
    };

    for occ in occluders {
        if segment_hits_prepared_occluder(p0_world, p1_world, occ, t_eps) {
            return VisibilityQueryResult {
                visible: false,
                transmission: 0.0,
                blocking_occluder_id: Some(occ.id().to_string()),
            };
        }
    }
    VisibilityQueryResult {
        visible: true,
        transmission: 1.0,
        blocking_occluder_id: None,
    }
}

/// Multi-point disk-sampled visibility between two circular apertures/points (e.g. emitter & entrance pupil).
#[allow(clippy::too_many_arguments)]
pub fn query_disk_sampled_visibility(
    class: SegmentClass,
    p0_world: Point3<f64>,
    n0_world: Vector3<f64>,
    r0_m: f64,
    p1_world: Point3<f64>,
    n1_world: Vector3<f64>,
    r1_m: f64,
    occluders: &[PreparedOccluder],
    n_samples: usize,
) -> VisibilityQueryResult {
    if n_samples <= 1 || (r0_m <= 1e-5 && r1_m <= 1e-5) {
        return query_segment_visibility(class, p0_world, p1_world, occluders);
    }
    let ortho_basis = |n: Vector3<f64>| -> (Vector3<f64>, Vector3<f64>) {
        let nu = if n.norm_squared() > 1e-12 {
            n.normalize()
        } else {
            Vector3::z()
        };
        let ref_v = if nu.z.abs() < 0.9 {
            Vector3::z()
        } else {
            Vector3::x()
        };
        let u = nu.cross(&ref_v).normalize();
        let v = nu.cross(&u).normalize();
        (u, v)
    };
    let (u0, v0) = ortho_basis(n0_world);
    let (u1, v1) = ortho_basis(n1_world);

    let k = n_samples.clamp(2, 9);
    let mut visible_hits = 0_usize;
    let mut first_blocker = None;
    for i in 0..k {
        let (dx0, dy0, dx1, dy1) = if i == 0 {
            (0.0, 0.0, 0.0, 0.0)
        } else {
            let ang = std::f64::consts::TAU * ((i - 1) as f64) / ((k - 1) as f64);
            (
                r0_m * ang.cos(),
                r0_m * ang.sin(),
                r1_m * ang.cos(),
                r1_m * ang.sin(),
            )
        };
        let q0 = p0_world + u0 * dx0 + v0 * dy0;
        let q1 = p1_world + u1 * dx1 + v1 * dy1;
        let res = query_segment_visibility(class, q0, q1, occluders);
        if res.visible {
            visible_hits += 1;
        } else if first_blocker.is_none() {
            first_blocker = res.blocking_occluder_id;
        }
    }
    let trans = (visible_hits as f64) / (k as f64);
    VisibilityQueryResult {
        visible: visible_hits > 0,
        transmission: trans,
        blocking_occluder_id: if trans < 1.0 { first_blocker } else { None },
    }
}

/// Per-camera direct leakage, FOV obstruction, and out-of-FOV stray-light diagnostic.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraVisibilityDiagnostic {
    pub camera_id: String,
    /// Number of LED channels with unobstructed direct sight to the camera entrance pupil.
    pub direct_led_to_pupil_hits: usize,
    pub leaking_pupil_channel_ids: Vec<String>,
    /// Worst-case direct LED power density reaching the entrance pupil (`W/m^2` at full drive).
    pub max_direct_pupil_irradiance_w_m2: f64,
    /// Fraction of visible target samples occluded before reaching the pupil (`0..1`).
    pub fov_occluded_fraction: f64,
    /// Out-of-FOV reflector irradiance reaching entrance pupil (`W/m^2` at unit drive, proxy for lens veiling flare).
    pub out_of_fov_reflector_stray_w_m2: f64,
}

/// Station-wide path-specific visibility diagnostic report across cameras and target pose(s).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StationVisibilityDiagnostics {
    pub direct_led_to_pupil_total_hits: usize,
    pub direct_led_to_target_leaking_channels: Vec<String>,
    /// Peak direct LED irradiance hitting the target face at full unit drive (`W/m^2`).
    pub max_direct_target_irradiance_w_m2: f64,
    pub worst_camera_fov_occluded_fraction: f64,
    pub max_out_of_fov_stray_w_m2: f64,
    pub per_camera: Vec<CameraVisibilityDiagnostic>,
}

/// Assemble all occluders (station local + camera housings + target/tool) in World coordinates for one pose.
pub fn build_pose_occluders(
    design: &AnnularStationDesign,
    resolved: &ResolvedStationGeometry,
    rig: &CameraRig,
    target_pose: &Pose3,
    target_w_m: f64,
    target_h_m: f64,
    tool: &ToolEnvelopeSpec,
) -> Vec<PreparedOccluder> {
    let rig_iso = rig.world_se3_rig.to_isometry();
    let target_iso = target_pose.to_isometry();
    let mount_iso = design
        .mount
        .to_world_isometry(&rig_iso, &rig.cameras, &target_iso)
        .unwrap_or(rig_iso);

    let mut out = Vec::with_capacity(resolved.local_occluders.len() + rig.cameras.len() + 2);
    for occ in &resolved.local_occluders {
        out.push(PreparedOccluder::from_local_occluder(occ, &mount_iso));
    }
    for occ in camera_housing_occluders(rig, &rig.world_se3_rig) {
        out.push(PreparedOccluder::from_occluder(&occ));
    }
    for occ in target_and_tool_occluders(target_pose, target_w_m, target_h_m, tool) {
        out.push(PreparedOccluder::from_occluder(&occ));
    }
    out
}

/// Unit-drive reflected flux (W) of a reflector `patch` at world position `p_w` / normal `n_w`:
/// unoccluded irradiance from all LED `channels` times its 405 nm reflectance and area (proxy).
fn reflected_patch_flux_proxy(
    channels: &[LedChannel],
    mount_iso: &Isometry3<f64>,
    patch: &SurfacePatch,
    p_w: Point3<f64>,
    n_w: Vector3<f64>,
) -> f64 {
    let mut e_patch = 0.0_f64;
    for ch in channels {
        let p_led = mount_iso.transform_point(&Point3::from(ch.position_local));
        let aim = (mount_iso.rotation * Vector3::from(ch.aim_local)).normalize();
        let to_p = p_w - p_led;
        let lr2 = to_p.norm_squared();
        if lr2 <= 1e-10 {
            continue;
        }
        let ld = to_p / lr2.sqrt();
        let ce = ld.dot(&aim);
        let ci = n_w.dot(&(-ld));
        if ce > 0.0 && ci > 0.0 {
            e_patch += ch.optical_w_per_unit_drive * ch.beam.normalized_intensity(ce) * ci / lr2;
        }
    }
    let rho = patch.material.reflectance_at(405.0);
    rho * e_patch * patch.area_m2
}

/// Evaluate all 5 visibility classes + out-of-FOV pupil stray light at `target_pose`.
pub fn evaluate_station_visibility_diagnostics(
    design: &AnnularStationDesign,
    resolved: &ResolvedStationGeometry,
    rig: &CameraRig,
    target_pose: &Pose3,
    target_w_m: f64,
    target_h_m: f64,
    tool: &ToolEnvelopeSpec,
) -> StationVisibilityDiagnostics {
    let rig_iso = rig.world_se3_rig.to_isometry();
    let target_iso = target_pose.to_isometry();
    let mount_iso = design
        .mount
        .to_world_isometry(&rig_iso, &rig.cameras, &target_iso)
        .unwrap_or(rig_iso);
    let n_target = (target_iso.rotation * Vector3::new(0.0, 0.0, -1.0)).normalize();

    let occluders = build_pose_occluders(
        design,
        resolved,
        rig,
        target_pose,
        target_w_m,
        target_h_m,
        tool,
    );

    // FlatSectorTable channels are emitting cells, not LEDs in the open: the table surface enters
    // the pupil stray term below as an extended low-radiance diffuser, so the direct-LED counters
    // (`direct_led_to_pupil_total_hits`, `direct_led_to_target_leaking_channels`) stay 0.
    let table_layout = design.family.flat_table_layout();
    let point_leds: &[LedChannel] = if table_layout.is_some() {
        &[]
    } else {
        &resolved.channels
    };
    // Unit-drive emitted flux (W) of each table patch, summed over all channels.
    let table_patch_flux: Option<Vec<f64>> = table_layout.map(|layout| {
        resolved
            .surface_emitter_exitance(layout.transmission)
            .iter()
            .zip(&resolved.patches)
            .map(|(row, patch)| row.iter().sum::<f64>() * patch.area_m2)
            .collect()
    });

    // 1. Direct LED -> target leakage
    let mut direct_target_leaks = std::collections::BTreeSet::new();
    let mut max_direct_target_irr = 0.0_f64;
    for ch in point_leds {
        let p_led = mount_iso.transform_point(&Point3::from(ch.position_local));
        let aim = (mount_iso.rotation * Vector3::from(ch.aim_local)).normalize();
        for iy in 0..3 {
            let fy = (iy as f64) * 0.4 - 0.4;
            for ix in 0..3 {
                let fx = (ix as f64) * 0.4 - 0.4;
                let p_t =
                    target_iso.transform_point(&Point3::new(fx * target_w_m, fy * target_h_m, 0.0));
                let to_t = p_t - p_led;
                let r2 = to_t.norm_squared();
                if r2 <= 1e-10 {
                    continue;
                }
                let r = r2.sqrt();
                let d_out = to_t / r;
                let cos_emit = d_out.dot(&aim);
                let cos_inc = n_target.dot(&(-d_out));
                if cos_emit <= 0.0 || cos_inc <= 0.0 {
                    continue;
                }
                let vis = query_segment_visibility(
                    SegmentClass::DirectLedToTarget,
                    p_led,
                    p_t,
                    &occluders,
                );
                if vis.visible {
                    let irr = ch.optical_w_per_unit_drive
                        * ch.beam.normalized_intensity(cos_emit)
                        * cos_inc
                        / r2;
                    if irr > 1e-6 {
                        direct_target_leaks.insert(ch.channel_id.clone());
                        max_direct_target_irr = max_direct_target_irr.max(irr);
                    }
                }
            }
        }
    }

    // 2. Per-camera: DirectLedToPupil, TargetToPupil FOV loss, and PatchToPupilStray
    let mut per_camera = Vec::with_capacity(rig.cameras.len());
    let mut total_pupil_hits = 0_usize;
    let mut worst_fov_loss = 0.0_f64;
    let mut max_stray = 0.0_f64;

    for cam in &rig.cameras {
        let pupil = cam.entrance_pupil_world(&rig.world_se3_rig);
        let w_c = cam.world_se3_cam(&rig.world_se3_rig);
        let cam_z = (w_c.rotation * Vector3::z()).normalize();

        let mut pupil_hits = 0_usize;
        let mut leak_ids = Vec::new();
        let mut max_pupil_irr = 0.0_f64;

        for ch in point_leds {
            let p_led = mount_iso.transform_point(&Point3::from(ch.position_local));
            let aim = (mount_iso.rotation * Vector3::from(ch.aim_local)).normalize();
            let to_pupil = pupil - p_led;
            let r2 = to_pupil.norm_squared();
            if r2 <= 1e-10 {
                continue;
            }
            let d_out = to_pupil / r2.sqrt();
            let cos_emit = d_out.dot(&aim);
            if cos_emit <= 0.0 {
                continue;
            }
            let vis = query_disk_sampled_visibility(
                SegmentClass::DirectLedToPupil,
                p_led,
                aim,
                ch.emitter_radius_mm * 1e-3,
                pupil,
                -cam_z,
                cam.entrance_pupil_radius_m,
                &occluders,
                5,
            );
            if vis.visible {
                pupil_hits += 1;
                leak_ids.push(ch.channel_id.clone());
                let irr = vis.transmission
                    * ch.optical_w_per_unit_drive
                    * ch.beam.normalized_intensity(cos_emit)
                    / r2;
                max_pupil_irr = max_pupil_irr.max(irr);
            }
        }

        // TargetToPupil FOV occlusion
        let mut in_fov = 0_usize;
        let mut occluded = 0_usize;
        for iy in 0..4 {
            let fy = ((iy as f64) + 0.5) / 4.0 - 0.5;
            for ix in 0..4 {
                let fx = ((ix as f64) + 0.5) / 4.0 - 0.5;
                let p_t =
                    target_iso.transform_point(&Point3::new(fx * target_w_m, fy * target_h_m, 0.0));
                if let Some([u, v]) = cam.project_world([p_t.x, p_t.y, p_t.z], &rig.world_se3_rig)
                    && u >= 1.0
                    && u <= f64::from(cam.width_px) - 1.0
                    && v >= 1.0
                    && v <= f64::from(cam.height_px) - 1.0
                {
                    in_fov += 1;
                    let vis = query_segment_visibility(
                        SegmentClass::TargetToPupil,
                        p_t,
                        pupil,
                        &occluders,
                    );
                    if !vis.visible {
                        occluded += 1;
                    }
                }
            }
        }
        let fov_loss = if in_fov > 0 {
            (occluded as f64) / (in_fov as f64)
        } else {
            0.0
        };

        // Out-of-FOV reflector stray light onto pupil (geometric proxy using reflector patches visible to pupil)
        let mut stray_sum = 0.0_f64;
        let patch_beam = BeamProfile::CosinePower { fwhm_deg: 120.0 };
        for (p_idx, patch) in resolved.patches.iter().enumerate() {
            let p_w = mount_iso.transform_point(&Point3::from(patch.pos_local));
            let n_w = (mount_iso.rotation * Vector3::from(patch.normal_local)).normalize();
            let to_pupil = pupil - p_w;
            let r2 = to_pupil.norm_squared();
            if r2 <= 1e-8 {
                continue;
            }
            let d_out = to_pupil / r2.sqrt();
            let cos_emit = d_out.dot(&n_w);
            let cos_pupil = (-d_out).dot(&cam_z);
            if cos_emit <= 0.0 || cos_pupil <= 0.0 {
                continue;
            }
            // Only count patches outside or near edge of imaging FOV (since inside-FOV is already behind target)
            let vis =
                query_segment_visibility(SegmentClass::PatchToPupilStray, p_w, pupil, &occluders);
            if vis.visible {
                let flux = table_patch_flux.as_ref().map_or_else(
                    || reflected_patch_flux_proxy(&resolved.channels, &mount_iso, patch, p_w, n_w),
                    |flux| flux[p_idx],
                );
                stray_sum += flux * patch_beam.normalized_intensity(cos_emit) * cos_pupil / r2;
            }
        }

        total_pupil_hits += pupil_hits;
        worst_fov_loss = worst_fov_loss.max(fov_loss);
        max_stray = max_stray.max(stray_sum);

        per_camera.push(CameraVisibilityDiagnostic {
            camera_id: cam.id.clone(),
            direct_led_to_pupil_hits: pupil_hits,
            leaking_pupil_channel_ids: leak_ids,
            max_direct_pupil_irradiance_w_m2: max_pupil_irr,
            fov_occluded_fraction: fov_loss,
            out_of_fov_reflector_stray_w_m2: stray_sum,
        });
    }

    StationVisibilityDiagnostics {
        direct_led_to_pupil_total_hits: total_pupil_hits,
        direct_led_to_target_leaking_channels: direct_target_leaks.into_iter().collect(),
        max_direct_target_irradiance_w_m2: max_direct_target_irr,
        worst_camera_fov_occluded_fraction: worst_fov_loss,
        max_out_of_fov_stray_w_m2: max_stray,
        per_camera,
    }
}
