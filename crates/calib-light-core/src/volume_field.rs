use std::f64::consts::PI;

use nalgebra::{Point3, Vector3};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::annular_geom::{AnnularStationDesign, SurfacePatch, TransportMode};
use crate::material::TargetMaterial;
use crate::patch_quadrature::{EmissionNode, SpecularLobe, emission_nodes};
use crate::source::{BeamProfile, PolarizationState};
use crate::study_volume::WorkVolumeShape;
use crate::transport::StationTransport;
use crate::visibility::{PreparedOccluder, SegmentClass, query_segment_visibility};
use crate::work_volume::{RigPriority, StationEnvelopeConstraints};

/// Specification for evaluating 3D volumetric illumination across the derived multi-rig work volume.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VolumeFieldSpec {
    #[serde(default = "default_voxel_dims")]
    pub voxel_dims: [usize; 3],
    #[serde(default = "default_xz_dims")]
    pub axial_dims: [usize; 2],
    #[serde(default = "default_xy_slice_dims")]
    pub xy_slice_dims: [usize; 2],
    #[serde(default = "default_num_xy_slices")]
    pub num_xy_slices: usize,
    #[serde(default = "default_tilt_deg")]
    pub max_target_tilt_deg: f64,
    #[serde(default)]
    pub include_secondary_rigs_in_bounds: bool,
    /// Optional working-volume shape. When set, the voxel grid and `XY` slices span the shape's
    /// bounds and points outside the shape are excluded from every statistic (their values are
    /// `0`); otherwise the derived work box of the envelope is used.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shape: Option<WorkVolumeShape>,
}

fn default_voxel_dims() -> [usize; 3] {
    [13, 13, 9]
}
fn default_xz_dims() -> [usize; 2] {
    [96, 72]
}
fn default_xy_slice_dims() -> [usize; 2] {
    [32, 32]
}
fn default_num_xy_slices() -> usize {
    5
}
fn default_tilt_deg() -> f64 {
    15.0
}

impl Default for VolumeFieldSpec {
    fn default() -> Self {
        Self {
            voxel_dims: default_voxel_dims(),
            axial_dims: default_xz_dims(),
            xy_slice_dims: default_xy_slice_dims(),
            num_xy_slices: default_num_xy_slices(),
            max_target_tilt_deg: default_tilt_deg(),
            include_secondary_rigs_in_bounds: false,
            shape: None,
        }
    }
}

/// Summary metrics for one horizontal `Z` plane inside the 3D work volume.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VolumeZSliceSummary {
    pub z_m: f64,
    pub nx: usize,
    pub ny: usize,
    pub irradiance_w_m2: Vec<f64>,
    pub worst_glare_ratio: Vec<f64>,
    pub min_w_m2: f64,
    pub mean_w_m2: f64,
    pub max_w_m2: f64,
    pub uniformity_min_over_max: f64,
    pub cv: f64,
    pub p95_glare_ratio: f64,
    /// Per point, whether it lies inside [`VolumeFieldSpec::shape`]; empty without a shape.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub inside_shape: Vec<bool>,
}

/// 2D axial cross-section (`XZ` at `y=0` or `YZ` at `x=0`) spanning station structure + work volume.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AxialSliceField {
    pub axis_label: String,
    pub nx: usize,
    pub nz: usize,
    pub lateral_bounds_m: [f64; 2],
    pub z_bounds_m: [f64; 2],
    pub irradiance_w_m2: Vec<f64>,
    pub glare_ratio: Vec<f64>,
    /// `true` where a static station obstacle (`holder`, `baffle`, `reflector`) occupies `(x, z)`.
    pub obstacle_mask: Vec<bool>,
}

/// Complete 3D volumetric illumination dataset across the multi-rig work volume.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VolumeIlluminationField {
    pub design_id: String,
    pub design_name: String,
    pub voxel_bounds_m: [[f64; 2]; 3],
    pub voxel_dims: [usize; 3],
    pub voxel_irradiance_w_m2: Vec<f64>,
    pub voxel_min_tilt_irradiance_w_m2: Vec<f64>,
    pub voxel_worst_glare_ratio: Vec<f64>,
    /// Per voxel, whether it lies inside [`VolumeFieldSpec::shape`]; empty without a shape.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub voxel_inside_shape: Vec<bool>,
    pub volume_min_w_m2: f64,
    pub volume_mean_w_m2: f64,
    pub volume_max_w_m2: f64,
    pub volume_uniformity_min_over_max: f64,
    pub volume_cv: f64,
    pub volume_worst_glare_ratio: f64,
    pub axial_xz: AxialSliceField,
    pub xy_slices: Vec<VolumeZSliceSummary>,
}

/// Direct LED emitter (one per driven channel).
struct LedEmitter {
    pos: Point3<f64>,
    aim: Vector3<f64>,
    power_w: f64,
    wl_nm: f64,
    beam: BeamProfile,
    pol: PolarizationState,
    half_r_m: f64,
}

/// Extended emitting / reflecting patch with its driven flux per wavelength.
struct PatchSource<'a> {
    patch: &'a SurfacePatch,
    normal: Vector3<f64>,
    beam: BeamProfile,
    pol: PolarizationState,
    /// `(wavelength_nm, flux_w)` at the evaluated drives.
    flux_by_wl: Vec<(f64, f64)>,
}

/// Light arriving at an evaluation point from one emitter (node) at one wavelength.
#[derive(Clone, Copy)]
struct Incident {
    /// Unit direction toward the emitter.
    wi: Vector3<f64>,
    /// Normal irradiance per unit incidence cosine, `Φ · I(cos_e) / r²` (W/m²).
    base_i: f64,
    wl_nm: f64,
    pol: PolarizationState,
    /// Finite-source half angle used for the BRDF (rad).
    half_ang: f64,
}

/// Station-frame emitters of a design at fixed drives, plus the quadrature that resolves them.
struct FieldEmitters<'a> {
    leds: Vec<LedEmitter>,
    patches: Vec<PatchSource<'a>>,
    static_occluders: Vec<PreparedOccluder>,
    near_field: Option<f64>,
    specular_lobe_fraction: Option<f64>,
}

impl<'a> FieldEmitters<'a> {
    fn new(design: &AnnularStationDesign, transport: &'a StationTransport, drives: &[f64]) -> Self {
        let resolved = &transport.resolved_geom;
        let drive = |j: usize| drives.get(j).copied().unwrap_or(0.0).max(0.0);
        let direct = design.direct_led_channels(resolved.channels.len());
        let leds = if design.transport_mode != TransportMode::LegacyBlockDirect {
            resolved
                .channels
                .iter()
                .enumerate()
                .filter(|&(j, _)| direct[j] && drive(j) > 1e-12)
                .map(|(j, ch)| LedEmitter {
                    pos: Point3::from(ch.position_local),
                    aim: Vector3::from(ch.aim_local).normalize(),
                    power_w: ch.optical_w_per_unit_drive * drive(j),
                    wl_nm: ch.wavelength_nm,
                    beam: ch.beam.clone(),
                    pol: ch.polarization,
                    half_r_m: ch.emitter_radius_mm * 1e-3,
                })
                .collect()
        } else {
            Vec::new()
        };
        let patches = resolved
            .patches
            .iter()
            .enumerate()
            .filter_map(|(p_idx, patch)| {
                // Aggregate per wavelength for fast volumetric evaluation
                let mut flux_by_wl: Vec<(f64, f64)> = Vec::new();
                for (j, ch) in resolved.channels.iter().enumerate() {
                    let d = drive(j);
                    if d <= 1e-12 {
                        continue;
                    }
                    let flux = transport.linear_model.patch_flux_per_unit_drive_w[p_idx][j] * d;
                    if flux <= 1e-12 {
                        continue;
                    }
                    match flux_by_wl
                        .iter_mut()
                        .find(|(w, _)| (*w - ch.wavelength_nm).abs() < 0.2)
                    {
                        Some(entry) => entry.1 += flux,
                        None => flux_by_wl.push((ch.wavelength_nm, flux)),
                    }
                }
                (!flux_by_wl.is_empty()).then(|| PatchSource {
                    patch,
                    normal: Vector3::from(patch.normal_local).normalize(),
                    beam: BeamProfile::CosinePower {
                        fwhm_deg: patch.material.scatter_fwhm_deg.clamp(30.0, 170.0),
                    },
                    pol: if patch.is_direct_panel {
                        patch.material.output_polarizer
                    } else {
                        PolarizationState::Unpolarized
                    },
                    flux_by_wl,
                })
            })
            .collect();
        let refinement = transport.quadrature.refinement_for(&design.family);
        Self {
            leds,
            patches,
            static_occluders: resolved
                .local_occluders
                .iter()
                .map(PreparedOccluder::from_occluder)
                .collect(),
            near_field: refinement.max_size_over_distance,
            specular_lobe_fraction: refinement.specular_lobe_fraction,
        }
    }

    /// Visible direct-LED incidents at `p` (appended to `out`).
    fn led_incidents(&self, p: Point3<f64>, out: &mut Vec<Incident>) {
        for em in &self.leds {
            let to_p = p - em.pos;
            let r2 = to_p.norm_squared();
            if r2 <= 1e-8 {
                continue;
            }
            let r = r2.sqrt();
            let d_out = to_p / r;
            let cos_emit = d_out.dot(&em.aim);
            if cos_emit <= 0.0
                || !query_segment_visibility(
                    SegmentClass::DirectLedToTarget,
                    em.pos,
                    p,
                    &self.static_occluders,
                )
                .visible
            {
                continue;
            }
            out.push(Incident {
                wi: -d_out,
                base_i: em.power_w * em.beam.normalized_intensity(cos_emit) / r2,
                wl_nm: em.wl_nm,
                pol: em.pol,
                half_ang: (em.half_r_m / r).atan(),
            });
        }
    }

    /// Visible patch incidents at `p` over the patches' emission nodes (appended to `out`).
    /// With `lobe`, nodes are also refined around the specular lobe and carry no finite-source
    /// broadening (the transport's specular refinement); otherwise each node is broadened by the
    /// half angle it subtends.
    fn patch_incidents(
        &self,
        p: Point3<f64>,
        lobe: Option<&SpecularLobe>,
        nodes: &mut Vec<EmissionNode>,
        out: &mut Vec<Incident>,
    ) {
        for src in &self.patches {
            emission_nodes(src.patch, &p, self.near_field, lobe, nodes);
            for node in nodes.iter() {
                let to_p = p - node.pos_local;
                let r2 = to_p.norm_squared();
                if r2 <= 1e-8 {
                    continue;
                }
                let r = r2.sqrt();
                let d_out = to_p / r;
                let cos_emit = d_out.dot(&src.normal);
                if cos_emit <= 0.0
                    || !query_segment_visibility(
                        SegmentClass::PatchToTarget,
                        node.pos_local,
                        p,
                        &self.static_occluders,
                    )
                    .visible
                {
                    continue;
                }
                let half_ang = if lobe.is_some() {
                    0.0
                } else {
                    (node.radius_eq_m / r).atan()
                };
                let intensity = src.beam.normalized_intensity(cos_emit);
                for &(wl_nm, flux) in &src.flux_by_wl {
                    out.push(Incident {
                        wi: -d_out,
                        base_i: flux * node.flux_fraction * intensity / r2,
                        wl_nm,
                        pol: src.pol,
                        half_ang,
                    });
                }
            }
        }
    }
}

/// `(min, mean, max, cv)` of `values` restricted to `mask` (all values when `mask` is empty);
/// zeros when nothing is selected.
fn masked_stats(values: &[f64], mask: &[bool]) -> (f64, f64, f64, f64) {
    let selected: Vec<f64> = values
        .iter()
        .enumerate()
        .filter(|&(i, _)| mask.get(i).copied().unwrap_or(true))
        .map(|(_, &v)| v)
        .collect();
    if selected.is_empty() {
        return (0.0, 0.0, 0.0, 0.0);
    }
    let n = selected.len() as f64;
    let min = selected.iter().copied().fold(f64::INFINITY, f64::min);
    let max = selected.iter().copied().fold(0.0_f64, f64::max);
    let mean = selected.iter().sum::<f64>() / n;
    let var = selected.iter().map(|&v| (v - mean).powi(2)).sum::<f64>() / n;
    let cv = if mean > 1e-12 { var.sqrt() / mean } else { 0.0 };
    (min, mean, max, cv)
}

/// Evaluate volumetric irradiance and worst-camera glare ratio across the full 3D work volume,
/// axial `XZ` cross-section, and multi-height `XY` slices.
///
/// Extended patches are integrated over the same emission nodes as the transport (near-field
/// refinement of `transport.quadrature`); with specular refinement active the glare of every
/// pupil uses nodes refined around its own mirror direction. Points are evaluated in parallel;
/// the result is deterministic. Station frame == World frame.
pub fn evaluate_volume_illumination_field(
    design: &AnnularStationDesign,
    transport: &StationTransport,
    drives: &[f64],
    envelope: &StationEnvelopeConstraints,
    material: &TargetMaterial,
    spec: &VolumeFieldSpec,
) -> VolumeIlluminationField {
    let emitters = FieldEmitters::new(design, transport, drives);

    // Collect participating camera pupils (from primary rigs, or all if none primary)
    let has_primary = envelope
        .rigs
        .iter()
        .any(|r| r.priority == RigPriority::PrimaryHard);
    let mut pupils: Vec<(Point3<f64>, PolarizationState)> = Vec::new();
    for rv in &envelope.rigs {
        if has_primary
            && !spec.include_secondary_rigs_in_bounds
            && rv.priority != RigPriority::PrimaryHard
        {
            continue;
        }
        let rig_pose = crate::geometry::Pose3::identity();
        for cam in &rv.canonical_rig.cameras {
            pupils.push((cam.entrance_pupil_world(&rig_pose), cam.polarizer));
        }
    }

    let tilt_rad = spec.max_target_tilt_deg.clamp(0.0, 35.0).to_radians();
    let tilt_normals = [
        Vector3::new(0.0, 0.0, -1.0),
        Vector3::new(tilt_rad.sin(), 0.0, -tilt_rad.cos()).normalize(),
        Vector3::new(-tilt_rad.sin(), 0.0, -tilt_rad.cos()).normalize(),
        Vector3::new(0.0, tilt_rad.sin(), -tilt_rad.cos()).normalize(),
        Vector3::new(0.0, -tilt_rad.sin(), -tilt_rad.cos()).normalize(),
    ];

    // (horizontal E, min tilted E, worst glare ratio) at `p`.
    let eval_point = |p: Point3<f64>, eval_tilts: bool| -> (f64, f64, f64) {
        let n0 = tilt_normals[0];
        let mut nodes = Vec::new();
        let mut incidents = Vec::new();
        emitters.led_incidents(p, &mut incidents);
        let n_led = incidents.len();
        emitters.patch_incidents(p, None, &mut nodes, &mut incidents);
        let irradiance = |n: &Vector3<f64>, list: &[Incident]| -> f64 {
            list.iter()
                .map(|inc| inc.base_i * n.dot(&inc.wi))
                .filter(|&e| e > 0.0)
                .sum()
        };
        let e_horiz = irradiance(&n0, &incidents);
        let e_tilt_min = if eval_tilts {
            tilt_normals
                .iter()
                .map(|nt| irradiance(nt, &incidents))
                .fold(f64::INFINITY, f64::min)
        } else {
            e_horiz
        };

        // Glare ratio max_{pupil} (spec / diff) for the horizontal target.
        let mut worst_glare_ratio = 0.0_f64;
        let mut lobe_incidents = Vec::new();
        for &(pupil, cam_pol) in &pupils {
            let to_cam = pupil - p;
            let dc = to_cam.norm();
            if dc <= 1e-6 {
                continue;
            }
            let wo = to_cam / dc;
            if n0.dot(&wo) <= 0.05 {
                continue;
            }
            let lobe = emitters
                .specular_lobe_fraction
                .and_then(|k| SpecularLobe::for_receiver(material, &n0, &wo, k));
            let list: &[Incident] = match &lobe {
                Some(lobe) => {
                    lobe_incidents.clear();
                    lobe_incidents.extend_from_slice(&incidents[..n_led]);
                    emitters.patch_incidents(p, Some(lobe), &mut nodes, &mut lobe_incidents);
                    &lobe_incidents
                }
                None => &incidents,
            };
            let mut d_acc = 0.0;
            let mut s_acc = 0.0;
            for inc in list {
                let ci = n0.dot(&inc.wi);
                if ci <= 0.0 {
                    continue;
                }
                let e_inc = inc.base_i * ci;
                let brdf = material.evaluate_brdf_with_source_angle(
                    1.0,
                    n0,
                    inc.wi,
                    wo,
                    inc.wl_nm,
                    inc.pol,
                    cam_pol,
                    inc.half_ang,
                );
                d_acc += e_inc * brdf.diffuse_sr_inv;
                s_acc += e_inc * brdf.specular_sr_inv;
            }
            if d_acc > 1e-9 {
                worst_glare_ratio = worst_glare_ratio.max(s_acc / d_acc);
            }
        }
        (
            e_horiz,
            if e_tilt_min.is_finite() {
                e_tilt_min
            } else {
                0.0
            },
            worst_glare_ratio,
        )
    };
    let inside = |p: &Point3<f64>| {
        spec.shape
            .as_ref()
            .is_none_or(|s| s.contains([p.x, p.y, p.z]))
    };

    // 1. Work-volume bounds
    let bounds = match &spec.shape {
        Some(shape) => shape.bounds_m(),
        None if spec.include_secondary_rigs_in_bounds => envelope.full_work_box_m,
        None => envelope.primary_work_box_m,
    };
    let nx = spec.voxel_dims[0].clamp(5, 25);
    let ny = spec.voxel_dims[1].clamp(5, 25);
    let nz = spec.voxel_dims[2].clamp(3, 19);
    let axis = |k: usize, i: usize, n: usize| {
        bounds[k][0] + (bounds[k][1] - bounds[k][0]) * ((i as f64) + 0.5) / (n as f64)
    };

    let voxels: Vec<(f64, f64, f64, bool)> = (0..nx * ny * nz)
        .into_par_iter()
        .map(|idx| {
            let (ix, iy, iz) = (idx % nx, (idx / nx) % ny, idx / (nx * ny));
            let p = Point3::new(axis(0, ix, nx), axis(1, iy, ny), axis(2, iz, nz));
            if inside(&p) {
                let (e0, et, gr) = eval_point(p, true);
                (e0, et, gr, true)
            } else {
                (0.0, 0.0, 0.0, false)
            }
        })
        .collect();
    let voxel_irr: Vec<f64> = voxels.iter().map(|v| v.0).collect();
    let voxel_min_tilt: Vec<f64> = voxels.iter().map(|v| v.1).collect();
    let voxel_glare: Vec<f64> = voxels.iter().map(|v| v.2).collect();
    let voxel_inside_shape: Vec<bool> = if spec.shape.is_some() {
        voxels.iter().map(|v| v.3).collect()
    } else {
        Vec::new()
    };

    let (v_min, v_mean, v_max, v_cv) = masked_stats(&voxel_irr, &voxel_inside_shape);
    let v_unif = if v_max > 1e-12 { v_min / v_max } else { 0.0 };
    let v_worst_glare = voxel_glare.iter().copied().fold(0.0_f64, f64::max);

    // 2. Axial XZ slice at y = 0 covering full reflector diameter & work-volume height
    let ax_nx = spec.axial_dims[0].clamp(24, 160);
    let ax_nz = spec.axial_dims[1].clamp(24, 120);
    let r_view = design
        .family
        .outer_radius_m()
        .max(bounds[0][1].abs())
        .max(bounds[1][1].abs())
        * 1.08;
    let z_view_hi = (bounds[2][1] * 1.10).max(design.baffle.z_top_m + 0.08);
    let lat_bounds = [-r_view, r_view];
    let z_bounds = [0.0, z_view_hi];
    let axial: Vec<(f64, f64, bool)> = (0..ax_nx * ax_nz)
        .into_par_iter()
        .map(|idx| {
            let (ix, iz) = (idx % ax_nx, idx / ax_nx);
            let z =
                z_bounds[0] + (z_bounds[1] - z_bounds[0]) * ((iz as f64) + 0.5) / (ax_nz as f64);
            let x = lat_bounds[0]
                + (lat_bounds[1] - lat_bounds[0]) * ((ix as f64) + 0.5) / (ax_nx as f64);
            let r = x.abs();
            let in_holder = r <= design.holder_radius_m
                && z >= design.holder_z_min_m
                && z <= design.holder_z_max_m;
            let in_baffle = design.baffle.enabled
                && r >= design.baffle.inner_radius_m - design.baffle.overhang_inner_m
                && r <= design.baffle.outer_radius_m
                && z >= design.baffle.z_bottom_m.min(design.baffle.z_top_m)
                && z <= design.baffle.z_bottom_m.max(design.baffle.z_top_m);
            let in_refl = design.family.profile_z(r).is_some_and(|zp| {
                let ri = design.family.inner_radius_m().unwrap_or(10.0);
                r >= ri && r <= design.family.outer_radius_m() && (z - zp).abs() <= 0.004
            });
            if in_holder || in_baffle || in_refl {
                (0.0, 0.0, true)
            } else {
                let (e0, _, gr) = eval_point(Point3::new(x, 0.0, z), false);
                (e0, gr, false)
            }
        })
        .collect();

    // 3. Stacked horizontal XY slices across derived work-volume Z range
    let n_slices = spec.num_xy_slices.clamp(2, 9);
    let sx = spec.xy_slice_dims[0].clamp(8, 64);
    let sy = spec.xy_slice_dims[1].clamp(8, 64);
    let xy_slices = (0..n_slices)
        .map(|is| {
            let z = bounds[2][0]
                + (bounds[2][1] - bounds[2][0]) * (is as f64) / ((n_slices - 1) as f64);
            let points: Vec<(f64, f64, bool)> = (0..sx * sy)
                .into_par_iter()
                .map(|idx| {
                    let p = Point3::new(axis(0, idx % sx, sx), axis(1, idx / sx, sy), z);
                    if inside(&p) {
                        let (e0, _, gr) = eval_point(p, false);
                        (e0, gr, true)
                    } else {
                        (0.0, 0.0, false)
                    }
                })
                .collect();
            let s_irr: Vec<f64> = points.iter().map(|v| v.0).collect();
            let s_glare: Vec<f64> = points.iter().map(|v| v.1).collect();
            let inside_shape: Vec<bool> = if spec.shape.is_some() {
                points.iter().map(|v| v.2).collect()
            } else {
                Vec::new()
            };
            let (s_min, s_mean, s_max, s_cv) = masked_stats(&s_irr, &inside_shape);
            let mut g_sorted: Vec<f64> = s_glare
                .iter()
                .enumerate()
                .filter(|&(i, _)| inside_shape.get(i).copied().unwrap_or(true))
                .map(|(_, &g)| g)
                .collect();
            g_sorted.sort_by(|a, b| a.total_cmp(b));
            let p95_g = if g_sorted.is_empty() {
                0.0
            } else {
                g_sorted[(((g_sorted.len() - 1) as f64) * 0.95).round() as usize]
            };
            VolumeZSliceSummary {
                z_m: z,
                nx: sx,
                ny: sy,
                irradiance_w_m2: s_irr,
                worst_glare_ratio: s_glare,
                min_w_m2: s_min,
                mean_w_m2: s_mean,
                max_w_m2: s_max,
                uniformity_min_over_max: if s_max > 1e-12 { s_min / s_max } else { 0.0 },
                cv: s_cv,
                p95_glare_ratio: p95_g,
                inside_shape,
            }
        })
        .collect();

    VolumeIlluminationField {
        design_id: design.id.clone(),
        design_name: design.name.clone(),
        voxel_bounds_m: bounds,
        voxel_dims: [nx, ny, nz],
        voxel_irradiance_w_m2: voxel_irr,
        voxel_min_tilt_irradiance_w_m2: voxel_min_tilt,
        voxel_worst_glare_ratio: voxel_glare,
        voxel_inside_shape,
        volume_min_w_m2: v_min,
        volume_mean_w_m2: v_mean,
        volume_max_w_m2: v_max,
        volume_uniformity_min_over_max: v_unif,
        volume_cv: v_cv,
        volume_worst_glare_ratio: v_worst_glare,
        axial_xz: AxialSliceField {
            axis_label: "XZ (y=0)".into(),
            nx: ax_nx,
            nz: ax_nz,
            lateral_bounds_m: lat_bounds,
            z_bounds_m: z_bounds,
            irradiance_w_m2: axial.iter().map(|v| v.0).collect(),
            glare_ratio: axial.iter().map(|v| v.1).collect(),
            obstacle_mask: axial.iter().map(|v| v.2).collect(),
        },
        xy_slices,
    }
}

/// Render a high-resolution annotated SVG illustration of the 3D volumetric illumination:
/// - Top-Left: Axial `XZ (y=0)` irradiance cross-section with reflector/baffle/camera geometry and
///   derived 6-cam / 3-cam / stereo work-volume boxes;
/// - Top-Right: Axial `XZ (y=0)` worst-camera glare-ratio (`S/D`) cross-section;
/// - Bottom: Multi-`Z` horizontal `XY` slice strip spanning the full derived 3D work volume.
pub fn render_volume_illustration_svg(
    field: &VolumeIlluminationField,
    design: &AnnularStationDesign,
    envelope: &StationEnvelopeConstraints,
) -> String {
    let w_tot = 1320.0_f64;
    let h_tot = 840.0_f64;
    let mut svg = String::with_capacity(64_000);
    svg.push_str(&format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{w_tot}\" height=\"{h_tot}\" viewBox=\"0 0 {w_tot} {h_tot}\" style=\"background:#0f172a;font-family:ui-monospace,SFMono-Regular,Menlo,monospace\">\n"
    ));

    // Title
    svg.push_str(&format!(
        "<text x=\"28\" y=\"32\" fill=\"#f8fafc\" font-size=\"18\" font-weight=\"700\">3D Volumetric Illumination: {}</text>\n",
        escape_xml(&field.design_name)
    ));
    svg.push_str(&format!(
        "<text x=\"28\" y=\"52\" fill=\"#94a3b8\" font-size=\"12\">Work Volume Irradiance: min={:.2}, mean={:.2}, max={:.2} W/m^2 | Vol Uniformity(min/max)={:.3} | CV={:.3} | Max Glare(S/D)={:.3}</text>\n",
        field.volume_min_w_m2,
        field.volume_mean_w_m2,
        field.volume_max_w_m2,
        field.volume_uniformity_min_over_max,
        field.volume_cv,
        field.volume_worst_glare_ratio,
    ));

    let e_max = field
        .axial_xz
        .irradiance_w_m2
        .iter()
        .copied()
        .chain(
            field
                .xy_slices
                .iter()
                .flat_map(|s| s.irradiance_w_m2.iter().copied()),
        )
        .fold(1e-6_f64, f64::max);
    let g_max = field
        .axial_xz
        .glare_ratio
        .iter()
        .copied()
        .chain(
            field
                .xy_slices
                .iter()
                .flat_map(|s| s.worst_glare_ratio.iter().copied()),
        )
        .fold(0.15_f64, f64::max)
        .min(1.5);

    // Helper for drawing axial XZ panel
    let draw_axial = |svg: &mut String,
                      x0: f64,
                      y0: f64,
                      pw: f64,
                      ph: f64,
                      is_glare: bool,
                      title: &str| {
        svg.push_str(&format!(
            "<text x=\"{x0}\" y=\"{:.1}\" fill=\"#e2e8f0\" font-size=\"13\" font-weight=\"600\">{}</text>\n",
            y0 - 8.0,
            escape_xml(title)
        ));
        let ax = &field.axial_xz;
        let cw = pw / (ax.nx as f64);
        let ch = ph / (ax.nz as f64);
        for iz in 0..ax.nz {
            let py = y0 + ph - ((iz + 1) as f64) * ch;
            for ix in 0..ax.nx {
                let idx = iz * ax.nx + ix;
                let px = x0 + (ix as f64) * cw;
                let fill = if ax.obstacle_mask[idx] {
                    "#334155".to_string()
                } else if is_glare {
                    let t = (ax.glare_ratio[idx] / g_max).clamp(0.0, 1.0);
                    let (r, g, b) = viridis_or_hot_rgb(t, true);
                    format!("rgb({r},{g},{b})")
                } else {
                    let t = (ax.irradiance_w_m2[idx] / e_max).clamp(0.0, 1.0);
                    let (r, g, b) = inferno_rgb(t);
                    format!("rgb({r},{g},{b})")
                };
                svg.push_str(&format!(
                    "<rect x=\"{px:.1}\" y=\"{py:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"{fill}\"/>",
                    cw + 0.4,
                    ch + 0.4
                ));
            }
        }
        svg.push('\n');

        let to_px_x = |xm: f64| -> f64 {
            x0 + ((xm - ax.lateral_bounds_m[0]) / (ax.lateral_bounds_m[1] - ax.lateral_bounds_m[0]))
                .clamp(0.0, 1.0)
                * pw
        };
        let to_px_z = |zm: f64| -> f64 {
            y0 + ph
                - ((zm - ax.z_bounds_m[0]) / (ax.z_bounds_m[1] - ax.z_bounds_m[0])).clamp(0.0, 1.0)
                    * ph
        };

        // Overlay derived work-volume bounding boxes per rig
        let rig_colors = ["#22d3ee", "#4ade80", "#facc15"];
        for (r_idx, rv) in envelope.rigs.iter().enumerate() {
            let col = rig_colors[r_idx % rig_colors.len()];
            let dash = if rv.priority == RigPriority::SecondarySoft {
                " stroke-dasharray=\"5,4\""
            } else {
                ""
            };
            let xb0 = to_px_x(rv.pose_stats.x_bounds_m[0]);
            let xb1 = to_px_x(rv.pose_stats.x_bounds_m[1]);
            let zb0 = to_px_z(rv.pose_stats.corner_z_max_m);
            let zb1 = to_px_z(rv.pose_stats.corner_z_min_m);
            svg.push_str(&format!(
                "<rect x=\"{xb0:.1}\" y=\"{zb0:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"none\" stroke=\"{col}\" stroke-width=\"2\"{dash}/>\n",
                (xb1 - xb0).max(2.0),
                (zb1 - zb0).max(2.0)
            ));
            svg.push_str(&format!(
                "<text x=\"{:.1}\" y=\"{:.1}\" fill=\"{col}\" font-size=\"10\">{}</text>\n",
                xb0 + 4.0,
                zb0 + 12.0,
                escape_xml(&rv.rig_id)
            ));
        }

        // Overlay LED markers
        for ch_led in design.resolve_geometry(None).channels {
            if ch_led.position_local[1].abs() < 0.06 {
                let lx = to_px_x(ch_led.position_local[0]);
                let lz = to_px_z(ch_led.position_local[2]);
                svg.push_str(&format!(
                    "<circle cx=\"{lx:.1}\" cy=\"{lz:.1}\" r=\"3.2\" fill=\"#a855f7\" stroke=\"#ffffff\" stroke-width=\"0.8\"/>\n"
                ));
            }
        }

        // Frame & axis labels
        svg.push_str(&format!(
            "<rect x=\"{x0}\" y=\"{y0}\" width=\"{pw}\" height=\"{ph}\" fill=\"none\" stroke=\"#64748b\" stroke-width=\"1\"/>\n"
        ));
        svg.push_str(&format!(
            "<text x=\"{x0}\" y=\"{:.1}\" fill=\"#94a3b8\" font-size=\"10\">X: [{:.0}, {:.0}] mm | Z: [0, {:.0}] mm</text>\n",
            y0 + ph + 15.0,
            ax.lateral_bounds_m[0] * 1000.0,
            ax.lateral_bounds_m[1] * 1000.0,
            ax.z_bounds_m[1] * 1000.0
        ));
    };

    draw_axial(
        &mut svg,
        36.0,
        84.0,
        590.0,
        380.0,
        false,
        "Axial Cross-Section XZ (y=0): Irradiance (W/m^2, max annotated)",
    );
    draw_axial(
        &mut svg,
        686.0,
        84.0,
        590.0,
        380.0,
        true,
        &format!(
            "Axial Cross-Section XZ (y=0): Worst-Camera Specular Ratio S/D (scale 0..{g_max:.2})"
        ),
    );

    // Bottom Strip: Multi-Z horizontal XY slices across derived work volume
    let n_sl = field.xy_slices.len().max(1);
    let strip_y = 528.0_f64;
    svg.push_str(&format!(
        "<text x=\"36\" y=\"{:.1}\" fill=\"#e2e8f0\" font-size=\"13\" font-weight=\"600\">Horizontal XY Slices Across Work Volume (X/Y: [{:.0}, {:.0}] mm)</text>\n",
        strip_y - 12.0,
        field.voxel_bounds_m[0][0] * 1000.0,
        field.voxel_bounds_m[0][1] * 1000.0,
    ));
    let gap = 22.0_f64;
    let tile_w = ((1240.0 - gap * ((n_sl - 1) as f64)) / (n_sl as f64)).min(225.0);
    for (idx, sl) in field.xy_slices.iter().enumerate() {
        let tx0 = 36.0 + (idx as f64) * (tile_w + gap);
        let cw = tile_w / (sl.nx as f64);
        let ch = tile_w / (sl.ny as f64);
        for iy in 0..sl.ny {
            let py = strip_y + (iy as f64) * ch;
            for ix in 0..sl.nx {
                let val = sl.irradiance_w_m2[iy * sl.nx + ix];
                let t = (val / e_max).clamp(0.0, 1.0);
                let (r, g, b) = inferno_rgb(t);
                let px = tx0 + (ix as f64) * cw;
                svg.push_str(&format!(
                    "<rect x=\"{px:.1}\" y=\"{py:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"rgb({r},{g},{b})\"/>",
                    cw + 0.3,
                    ch + 0.3
                ));
            }
        }
        svg.push_str(&format!(
            "<rect x=\"{tx0}\" y=\"{strip_y}\" width=\"{tile_w}\" height=\"{tile_w}\" fill=\"none\" stroke=\"#64748b\" stroke-width=\"1\"/>\n"
        ));
        svg.push_str(&format!(
            "<text x=\"{tx0}\" y=\"{:.1}\" fill=\"#f8fafc\" font-size=\"11\" font-weight=\"600\">Z = {:.0} mm</text>\n",
            strip_y + tile_w + 16.0,
            sl.z_m * 1000.0
        ));
        svg.push_str(&format!(
            "<text x=\"{tx0}\" y=\"{:.1}\" fill=\"#94a3b8\" font-size=\"10\">mean={:.2} | min/max={:.2}</text>\n",
            strip_y + tile_w + 31.0,
            sl.mean_w_m2,
            sl.uniformity_min_over_max
        ));
        svg.push_str(&format!(
            "<text x=\"{tx0}\" y=\"{:.1}\" fill=\"#94a3b8\" font-size=\"10\">CV={:.3} | glare95={:.3}</text>\n",
            strip_y + tile_w + 45.0,
            sl.cv,
            sl.p95_glare_ratio
        ));
    }

    svg.push_str("</svg>\n");
    svg
}

/// Render a crisp raster PNG illustration of the 3D volumetric illumination field (`1280x820`).
pub fn render_volume_illustration_png(
    field: &VolumeIlluminationField,
    design: &AnnularStationDesign,
    envelope: &StationEnvelopeConstraints,
) -> image::RgbImage {
    let w = 1280_u32;
    let h = 820_u32;
    let mut img = image::RgbImage::from_pixel(w, h, image::Rgb([15, 23, 42]));

    let e_max = field
        .axial_xz
        .irradiance_w_m2
        .iter()
        .copied()
        .chain(
            field
                .xy_slices
                .iter()
                .flat_map(|s| s.irradiance_w_m2.iter().copied()),
        )
        .fold(1e-6_f64, f64::max);
    let g_max = field
        .axial_xz
        .glare_ratio
        .iter()
        .copied()
        .chain(
            field
                .xy_slices
                .iter()
                .flat_map(|s| s.worst_glare_ratio.iter().copied()),
        )
        .fold(0.15_f64, f64::max)
        .min(1.5);

    draw_text(
        &mut img,
        24,
        14,
        &format!(
            "3D VOLUMETRIC ILLUMINATION: {}",
            field.design_name.to_uppercase()
        ),
        [248, 250, 252],
        2,
    );
    draw_text(
        &mut img,
        24,
        36,
        &format!(
            "VOL MEAN={:.2} W/M2  UNIF(MIN/MAX)={:.3}  CV={:.3}  MAX GLARE(S/D)={:.3}",
            field.volume_mean_w_m2,
            field.volume_uniformity_min_over_max,
            field.volume_cv,
            field.volume_worst_glare_ratio
        ),
        [148, 163, 184],
        1,
    );

    let ax = &field.axial_xz;
    let draw_axial_panel = |img: &mut image::RgbImage,
                            x0: u32,
                            y0: u32,
                            pw: u32,
                            ph: u32,
                            is_glare: bool,
                            hdr: &str| {
        draw_text(img, x0, y0 - 16, hdr, [226, 232, 240], 1);
        for py in 0..ph {
            let iz = ((ph - 1 - py) as usize * ax.nz) / (ph as usize);
            for px in 0..pw {
                let ix = ((px as usize) * ax.nx) / (pw as usize);
                let idx = iz * ax.nx + ix;
                let rgb = if ax.obstacle_mask[idx] {
                    [51, 65, 85]
                } else if is_glare {
                    let t = (ax.glare_ratio[idx] / g_max).clamp(0.0, 1.0);
                    let (r, g, b) = viridis_or_hot_rgb(t, true);
                    [r, g, b]
                } else {
                    let t = (ax.irradiance_w_m2[idx] / e_max).clamp(0.0, 1.0);
                    let (r, g, b) = inferno_rgb(t);
                    [r, g, b]
                };
                img.put_pixel(x0 + px, y0 + py, image::Rgb(rgb));
            }
        }
        draw_rect_outline(img, x0, y0, pw, ph, [100, 116, 139]);

        let to_x = |xm: f64| -> u32 {
            let f = ((xm - ax.lateral_bounds_m[0])
                / (ax.lateral_bounds_m[1] - ax.lateral_bounds_m[0]))
                .clamp(0.0, 1.0);
            x0 + ((f * f64::from(pw - 1)).round() as u32)
        };
        let to_z = |zm: f64| -> u32 {
            let f =
                ((zm - ax.z_bounds_m[0]) / (ax.z_bounds_m[1] - ax.z_bounds_m[0])).clamp(0.0, 1.0);
            y0 + ph - 1 - ((f * f64::from(ph - 1)).round() as u32)
        };
        let cols = [[34, 211, 238], [74, 222, 128], [250, 204, 21]];
        for (ri, rv) in envelope.rigs.iter().enumerate() {
            let rx0 = to_x(rv.pose_stats.x_bounds_m[0]);
            let rx1 = to_x(rv.pose_stats.x_bounds_m[1]);
            let rz0 = to_z(rv.pose_stats.corner_z_max_m);
            let rz1 = to_z(rv.pose_stats.corner_z_min_m);
            if rx1 > rx0 && rz1 > rz0 {
                draw_rect_outline(img, rx0, rz0, rx1 - rx0, rz1 - rz0, cols[ri % cols.len()]);
                draw_text(
                    img,
                    rx0 + 3,
                    rz0 + 4,
                    &rv.rig_id.to_uppercase(),
                    cols[ri % cols.len()],
                    1,
                );
            }
        }
        // Overlay LED markers
        for ch_led in design.resolve_geometry(None).channels {
            if ch_led.position_local[1].abs() < 0.06 {
                let lx = to_x(ch_led.position_local[0]);
                let lz = to_z(ch_led.position_local[2]);
                draw_rect_outline(
                    img,
                    lx.saturating_sub(2),
                    lz.saturating_sub(2),
                    5,
                    5,
                    [192, 132, 252],
                );
            }
        }
    };

    draw_axial_panel(
        &mut img,
        24,
        74,
        596,
        370,
        false,
        &format!("AXIAL XZ (Y=0) IRRADIANCE 0..{:.1} W/M2", e_max),
    );
    draw_axial_panel(
        &mut img,
        660,
        74,
        596,
        370,
        true,
        &format!("AXIAL XZ (Y=0) GLARE RATIO S/D 0..{:.2}", g_max),
    );

    // Multi-Z XY slices along bottom
    let _n_sl = field.xy_slices.len().max(1);
    let tile_sz = 216_u32;
    let gap = 36_u32;
    let y_sl = 492_u32;
    draw_text(
        &mut img,
        24,
        y_sl - 18,
        "HORIZONTAL XY SLICES ACROSS WORK VOLUME (COLOR = IRRADIANCE W/M2)",
        [226, 232, 240],
        1,
    );
    for (idx, sl) in field.xy_slices.iter().enumerate() {
        let tx0 = 24 + (idx as u32) * (tile_sz + gap);
        if tx0 + tile_sz >= w {
            break;
        }
        for py in 0..tile_sz {
            let iy = ((py as usize) * sl.ny) / (tile_sz as usize);
            for px in 0..tile_sz {
                let ix = ((px as usize) * sl.nx) / (tile_sz as usize);
                let val = sl.irradiance_w_m2[iy * sl.nx + ix];
                let (r, g, b) = inferno_rgb((val / e_max).clamp(0.0, 1.0));
                img.put_pixel(tx0 + px, y_sl + py, image::Rgb([r, g, b]));
            }
        }
        draw_rect_outline(&mut img, tx0, y_sl, tile_sz, tile_sz, [100, 116, 139]);
        draw_text(
            &mut img,
            tx0,
            y_sl + tile_sz + 8,
            &format!("Z={:.0}MM MEAN={:.1}", sl.z_m * 1000.0, sl.mean_w_m2),
            [248, 250, 252],
            1,
        );
        draw_text(
            &mut img,
            tx0,
            y_sl + tile_sz + 22,
            &format!(
                "UNIF={:.2} GLARE95={:.3}",
                sl.uniformity_min_over_max, sl.p95_glare_ratio
            ),
            [148, 163, 184],
            1,
        );
    }

    let _ = PI;
    img
}

fn inferno_rgb(t: f64) -> (u8, u8, u8) {
    // 5-stop perceptual inferno ramp
    const STOPS: [(f64, [f64; 3]); 5] = [
        (0.00, [0.0, 0.0, 4.0]),
        (0.25, [87.0, 16.0, 110.0]),
        (0.50, [188.0, 55.0, 84.0]),
        (0.75, [249.0, 142.0, 9.0]),
        (1.00, [252.0, 255.0, 164.0]),
    ];
    let u = t.clamp(0.0, 1.0);
    for w in STOPS.windows(2) {
        if u <= w[1].0 {
            let k = (u - w[0].0) / (w[1].0 - w[0].0).max(1e-9);
            let r = (w[0].1[0] + k * (w[1].1[0] - w[0].1[0])).round() as u8;
            let g = (w[0].1[1] + k * (w[1].1[1] - w[0].1[1])).round() as u8;
            let b = (w[0].1[2] + k * (w[1].1[2] - w[0].1[2])).round() as u8;
            return (r, g, b);
        }
    }
    (252, 255, 164)
}

pub(crate) fn viridis_or_hot_rgb(t: f64, hot: bool) -> (u8, u8, u8) {
    if !hot {
        return inferno_rgb(t);
    }
    // Cool teal -> amber -> bright red for glare ratio
    let u = t.clamp(0.0, 1.0);
    if u < 0.5 {
        let k = u * 2.0;
        let r = (16.0 + k * 234.0) as u8;
        let g = (185.0 + k * 19.0) as u8;
        let b = (129.0 * (1.0 - k)) as u8;
        (r, g, b)
    } else {
        let k = (u - 0.5) * 2.0;
        let r = 250_u8;
        let g = (204.0 * (1.0 - k * 0.85)) as u8;
        let b = (21.0 * (1.0 - k) + k * 48.0) as u8;
        (r, g, b)
    }
}

pub(crate) fn escape_xml(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

pub(crate) fn draw_rect_outline(
    img: &mut image::RgbImage,
    x0: u32,
    y0: u32,
    w: u32,
    h: u32,
    rgb: [u8; 3],
) {
    let iw = img.width();
    let ih = img.height();
    let c = image::Rgb(rgb);
    for dx in 0..w {
        let x = x0 + dx;
        if x < iw {
            if y0 < ih {
                img.put_pixel(x, y0, c);
            }
            if y0 + h < ih {
                img.put_pixel(x, y0 + h, c);
            }
        }
    }
    for dy in 0..=h {
        let y = y0 + dy;
        if y < ih {
            if x0 < iw {
                img.put_pixel(x0, y, c);
            }
            if x0 + w < iw {
                img.put_pixel(x0 + w, y, c);
            }
        }
    }
}

fn glyph_5x7(ch: char) -> [u8; 7] {
    match ch {
        'A' => [
            0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001,
        ],
        'B' => [
            0b11110, 0b10001, 0b10001, 0b11110, 0b10001, 0b10001, 0b11110,
        ],
        'C' => [
            0b01110, 0b10001, 0b10000, 0b10000, 0b10000, 0b10001, 0b01110,
        ],
        'D' => [
            0b11100, 0b10010, 0b10001, 0b10001, 0b10001, 0b10010, 0b11100,
        ],
        'E' => [
            0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111,
        ],
        'F' => [
            0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000,
        ],
        'G' => [
            0b01110, 0b10001, 0b10000, 0b10111, 0b10001, 0b10001, 0b01110,
        ],
        'H' => [
            0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001,
        ],
        'I' => [
            0b01110, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110,
        ],
        'J' => [
            0b00111, 0b00010, 0b00010, 0b00010, 0b10010, 0b10010, 0b01100,
        ],
        'K' => [
            0b10001, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010, 0b10001,
        ],
        'L' => [
            0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b11111,
        ],
        'M' => [
            0b10001, 0b11011, 0b10101, 0b10101, 0b10001, 0b10001, 0b10001,
        ],
        'N' => [
            0b10001, 0b11001, 0b10101, 0b10011, 0b10001, 0b10001, 0b10001,
        ],
        'O' => [
            0b01110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110,
        ],
        'P' => [
            0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000, 0b10000,
        ],
        'Q' => [
            0b01110, 0b10001, 0b10001, 0b10001, 0b10101, 0b10010, 0b01101,
        ],
        'R' => [
            0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001,
        ],
        'S' => [
            0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110,
        ],
        'T' => [
            0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100,
        ],
        'U' => [
            0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110,
        ],
        'V' => [
            0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100,
        ],
        'W' => [
            0b10001, 0b10001, 0b10001, 0b10101, 0b10101, 0b11011, 0b10001,
        ],
        'X' => [
            0b10001, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001, 0b10001,
        ],
        'Y' => [
            0b10001, 0b10001, 0b01010, 0b00100, 0b00100, 0b00100, 0b00100,
        ],
        'Z' => [
            0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b11111,
        ],
        '0' => [
            0b01110, 0b10001, 0b10011, 0b10101, 0b11001, 0b10001, 0b01110,
        ],
        '1' => [
            0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110,
        ],
        '2' => [
            0b01110, 0b10001, 0b00001, 0b00110, 0b01000, 0b10000, 0b11111,
        ],
        '3' => [
            0b11110, 0b00001, 0b00001, 0b01110, 0b00001, 0b00001, 0b11110,
        ],
        '4' => [
            0b00010, 0b00110, 0b01010, 0b10010, 0b11111, 0b00010, 0b00010,
        ],
        '5' => [
            0b11111, 0b10000, 0b11110, 0b00001, 0b00001, 0b10001, 0b01110,
        ],
        '6' => [
            0b01110, 0b10000, 0b10000, 0b11110, 0b10001, 0b10001, 0b01110,
        ],
        '7' => [
            0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000,
        ],
        '8' => [
            0b01110, 0b10001, 0b10001, 0b01110, 0b10001, 0b10001, 0b01110,
        ],
        '9' => [
            0b01110, 0b10001, 0b10001, 0b01111, 0b00001, 0b00001, 0b01110,
        ],
        '.' => [
            0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b01100, 0b01100,
        ],
        ':' => [
            0b00000, 0b01100, 0b01100, 0b00000, 0b01100, 0b01100, 0b00000,
        ],
        '=' => [
            0b00000, 0b00000, 0b11111, 0b00000, 0b11111, 0b00000, 0b00000,
        ],
        '-' => [
            0b00000, 0b00000, 0b00000, 0b11111, 0b00000, 0b00000, 0b00000,
        ],
        '_' => [
            0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b11111,
        ],
        '/' => [
            0b00001, 0b00010, 0b00100, 0b00100, 0b01000, 0b10000, 0b00000,
        ],
        '(' => [
            0b00010, 0b00100, 0b01000, 0b01000, 0b01000, 0b00100, 0b00010,
        ],
        ')' => [
            0b01000, 0b00100, 0b00010, 0b00010, 0b00010, 0b00100, 0b01000,
        ],
        '+' => [
            0b00000, 0b00100, 0b00100, 0b11111, 0b00100, 0b00100, 0b00000,
        ],
        _ => [0; 7],
    }
}

pub(crate) fn draw_text(
    img: &mut image::RgbImage,
    x0: u32,
    y0: u32,
    text: &str,
    rgb: [u8; 3],
    scale: u32,
) {
    let iw = img.width();
    let ih = img.height();
    let c = image::Rgb(rgb);
    let sc = scale.max(1);
    for (ci, ch) in text.chars().enumerate() {
        let g = glyph_5x7(ch.to_ascii_uppercase());
        let gx = x0 + (ci as u32) * 6 * sc;
        for (ry, row_bits) in g.iter().enumerate() {
            for rx in 0..5_u32 {
                if (row_bits >> (4 - rx)) & 1 == 1 {
                    for sy in 0..sc {
                        for sx in 0..sc {
                            let px = gx + rx * sc + sx;
                            let py = y0 + (ry as u32) * sc + sy;
                            if px < iw && py < ih {
                                img.put_pixel(px, py, c);
                            }
                        }
                    }
                }
            }
        }
    }
}
