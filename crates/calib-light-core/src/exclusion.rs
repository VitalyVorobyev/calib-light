use nalgebra::{Point3, Vector3};
use serde::{Deserialize, Serialize};

use crate::annular_geom::{AnnularStationDesign, StationCandidateFamily, TransportMode};
use crate::camera::CameraRig;
use crate::geometry::Pose3;
use crate::material::TargetMaterial;
use crate::source::{BeamProfile, PolarizationState};
use crate::transport::StationTransport;
use crate::visibility::{SegmentClass, build_pose_occluders, query_segment_visibility};
use crate::work_volume::ToolEnvelopeSpec;

/// Per-patch specular exclusion summary aggregated across evaluated poses & cameras (for 3D Studio overlays).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PatchExclusionSummary {
    pub patch_id: String,
    pub sector_idx: usize,
    pub position_local: [f64; 3],
    pub normal_local: [f64; 3],
    /// Minimum geometric angular clearance (degrees) between patch direction and reverse-mirror ray across visible target points.
    pub min_angular_margin_deg: f64,
    /// Brightness-independent worst BRDF specular glare sensitivity (`sr^-1` weighted by throughput/distance).
    pub max_glare_sensitivity: f64,
    /// Drive-weighted predicted specular electron rate (`e- / ms`).
    pub max_drive_weighted_glare_e_ms: f64,
    /// Emitted optical power at active drive (`W`).
    pub active_power_w: f64,
}

/// Per-pose, per-camera exclusion breakdown.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraPoseExclusionSummary {
    pub pose_id: String,
    pub pose_index: usize,
    pub camera_id: String,
    pub min_angular_margin_deg: f64,
    pub max_glare_sensitivity: f64,
    pub max_predicted_glare_e_ms: f64,
    pub max_direct_led_glare_e_ms: f64,
    pub max_reflector_glare_e_ms: f64,
    pub worst_patch_id: Option<String>,
    pub worst_direct_led_id: Option<String>,
}

/// Attribution of the single worst specular glare contribution across all rows.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WorstGlareAttribution {
    pub pose_id: String,
    pub camera_id: String,
    pub sample_target_xy_m: [f64; 2],
    pub source_id: String,
    pub is_direct_led: bool,
    pub angular_margin_deg: f64,
    pub glare_sensitivity: f64,
    pub predicted_glare_e_ms: f64,
    pub score_unit: String,
}

/// Complete specular exclusion report for one rig/pose-set and station design.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ExclusionReport {
    pub rig_id: String,
    pub patch_summaries: Vec<PatchExclusionSummary>,
    pub per_camera_pose: Vec<CameraPoseExclusionSummary>,
    pub worst_reflector_glare: Option<WorstGlareAttribution>,
    pub worst_direct_led_glare: Option<WorstGlareAttribution>,
    pub global_min_angular_margin_deg: f64,
}

/// Evaluate reverse-mirror direction `l_s = 2 * dot(n, v) * n - v` for a surface point `p`, front
/// normal `n`, and pupil center `pupil`. Returns `None` if rear-facing (`dot(n, v) <= 0`).
#[inline]
pub fn reverse_mirror_direction(
    p: Point3<f64>,
    n: Vector3<f64>,
    pupil: Point3<f64>,
) -> Option<(Vector3<f64>, Vector3<f64>, f64)> {
    let to_pupil = pupil - p;
    let dist = to_pupil.norm();
    if dist <= 1e-8 {
        return None;
    }
    let v = to_pupil / dist;
    let ndotv = n.dot(&v);
    if ndotv <= 0.0 {
        return None;
    }
    let l_s = (n * (2.0 * ndotv) - v).normalize();
    Some((v, l_s, dist))
}

/// Evaluate specular exclusion maps, geometric margins, brightness-independent glare sensitivity,
/// and drive-weighted glare across `poses` and `rig.cameras`.
#[allow(clippy::too_many_arguments)]
pub fn evaluate_exclusion_analysis(
    rig_id: &str,
    rig: &CameraRig,
    poses: &[(&str, usize, Pose3)],
    target_w_m: f64,
    target_h_m: f64,
    material: &TargetMaterial,
    tool: &ToolEnvelopeSpec,
    design: &AnnularStationDesign,
    transport: &StationTransport,
    drives: &[f64],
    grid_nx: usize,
    grid_ny: usize,
) -> ExclusionReport {
    let nx = grid_nx.clamp(2, 15);
    let ny = grid_ny.clamp(2, 15);
    let resolved = &transport.resolved_geom;
    let n_patches = resolved.patches.len();

    let mut patch_min_margin = vec![f64::INFINITY; n_patches];
    let mut patch_max_sens = vec![0.0_f64; n_patches];
    let mut patch_max_glare = vec![0.0_f64; n_patches];

    let mut patch_active_power = vec![0.0_f64; n_patches];
    for (p_idx, row) in transport
        .linear_model
        .patch_flux_per_unit_drive_w
        .iter()
        .enumerate()
    {
        let mut pw = 0.0;
        for (j, &f) in row.iter().enumerate() {
            pw += f * drives.get(j).copied().unwrap_or(0.0).max(0.0);
        }
        patch_active_power[p_idx] = pw;
    }

    let include_direct = matches!(
        design.family,
        StationCandidateFamily::DirectRingReference { .. }
    ) || (design.transport_mode == TransportMode::PhysicalVisibility
        && !matches!(
            design.family,
            StationCandidateFamily::DirectDiffusePanels { .. }
        ));

    let mut per_camera_pose = Vec::new();
    let mut worst_refl: Option<WorstGlareAttribution> = None;
    let mut worst_dir: Option<WorstGlareAttribution> = None;
    let mut global_min_margin = f64::INFINITY;

    for &(pose_id, pose_idx, target_pose) in poses {
        let target_iso = target_pose.to_isometry();
        let n_world = (target_iso.rotation * Vector3::new(0.0, 0.0, -1.0)).normalize();
        let rig_iso = rig.rig_se3_world.to_isometry();
        let mount_iso = design
            .mount
            .to_world_isometry(&rig_iso, &rig.cameras, &target_iso)
            .unwrap_or(rig_iso);

        let occluders = build_pose_occluders(
            design,
            resolved,
            rig,
            &target_pose,
            target_w_m,
            target_h_m,
            tool,
        );

        let patch_w: Vec<(Point3<f64>, Vector3<f64>, f64)> = resolved
            .patches
            .iter()
            .map(|p| {
                (
                    mount_iso.transform_point(&Point3::from(p.pos_local)),
                    (mount_iso.rotation * Vector3::from(p.normal_local)).normalize(),
                    p.radius_eq_m,
                )
            })
            .collect();

        let led_w: Vec<(Point3<f64>, Vector3<f64>)> = resolved
            .channels
            .iter()
            .map(|c| {
                (
                    mount_iso.transform_point(&Point3::from(c.position_local)),
                    (mount_iso.rotation * Vector3::from(c.aim_local)).normalize(),
                )
            })
            .collect();

        for cam in &rig.cameras {
            let mut unit_cam = cam.clone();
            unit_cam.exposure_ms = 1.0;
            let w_se3_cam = cam.world_se3_cam(&rig.rig_se3_world);
            let cam_rot_inv = w_se3_cam.rotation.inverse();
            let pupil = cam.entrance_pupil_world(&rig.rig_se3_world);
            let w_px = f64::from(cam.width_px);
            let h_px = f64::from(cam.height_px);

            let mut cam_min_margin = f64::INFINITY;
            let mut cam_max_sens = 0.0_f64;
            let mut cam_max_refl = 0.0_f64;
            let mut cam_max_dir = 0.0_f64;
            let mut cam_worst_patch = None;
            let mut cam_worst_led = None;

            for iy in 0..ny {
                let fy = ((iy as f64) + 0.5) / (ny as f64) - 0.5;
                let y_t = fy * target_h_m;
                for ix in 0..nx {
                    let fx = ((ix as f64) + 0.5) / (nx as f64) - 0.5;
                    let x_t = fx * target_w_m;
                    let p_world = target_iso.transform_point(&Point3::new(x_t, y_t, 0.0));
                    let Some((wo_world, l_s, dist_cam)) =
                        reverse_mirror_direction(p_world, n_world, pupil)
                    else {
                        continue;
                    };
                    let Some([u, v]) =
                        cam.project_world([p_world.x, p_world.y, p_world.z], &rig.rig_se3_world)
                    else {
                        continue;
                    };
                    if u < 1.0 || u > w_px - 1.0 || v < 1.0 || v > h_px - 1.0 {
                        continue;
                    }
                    if !query_segment_visibility(
                        SegmentClass::TargetToPupil,
                        p_world,
                        pupil,
                        &occluders,
                    )
                    .visible
                    {
                        continue;
                    }

                    let dir_cam = (cam_rot_inv * (-wo_world)).normalize();
                    let z_cam = (dir_cam.z * dist_cam).max(1e-3);
                    let cos_cam = dir_cam.z.clamp(0.0, 1.0);
                    let pupil_half_ang = (cam.entrance_pupil_radius_m / dist_cam).atan();

                    // Evaluate patches
                    for (p_idx, patch) in resolved.patches.iter().enumerate() {
                        let (p_patch, n_patch, r_eq) = patch_w[p_idx];
                        let to_p = p_patch - p_world;
                        let r2 = to_p.norm_squared();
                        if r2 <= 1e-10 {
                            continue;
                        }
                        let r = r2.sqrt();
                        let wi = to_p / r;
                        let cos_inc = n_world.dot(&wi);
                        let cos_emit = (-wi).dot(&n_patch);
                        if cos_inc <= 0.0 || cos_emit <= 0.0 {
                            continue;
                        }
                        if !query_segment_visibility(
                            SegmentClass::PatchToTarget,
                            p_patch,
                            p_world,
                            &occluders,
                        )
                        .visible
                        {
                            continue;
                        }

                        let raw_ang = wi.dot(&l_s).clamp(-1.0, 1.0).acos();
                        let patch_half_ang = (r_eq / r).atan();
                        let margin_deg = (raw_ang - patch_half_ang - pupil_half_ang)
                            .to_degrees()
                            .max(0.0);

                        let wl = 405.0; // representative or dominant
                        let src_pol = if patch.is_direct_panel {
                            patch.material.output_polarizer
                        } else {
                            PolarizationState::Unpolarized
                        };
                        let brdf = material.evaluate_brdf_with_source_angle(
                            1.0,
                            n_world,
                            wi,
                            wo_world,
                            wl,
                            src_pol,
                            cam.polarizer,
                            (patch_half_ang + pupil_half_ang).min(0.4),
                        );
                        let beam = BeamProfile::CosinePower {
                            fwhm_deg: patch.material.scatter_fwhm_deg.clamp(30.0, 170.0),
                        };
                        // Brightness-independent glare sensitivity: e- / (ms * W_patch)
                        let sens = unit_cam.electrons_per_unit_radiance(cos_cam, z_cam, wl)
                            * beam.normalized_intensity(cos_emit)
                            * cos_inc
                            / r2
                            * brdf.specular_sr_inv;

                        // Drive-weighted specular electrons/ms summed across channels
                        let mut glare_e_ms = 0.0;
                        for (j, ch) in resolved.channels.iter().enumerate() {
                            let d = drives.get(j).copied().unwrap_or(0.0).max(0.0);
                            if d <= 1e-12 {
                                continue;
                            }
                            let flux =
                                transport.linear_model.patch_flux_per_unit_drive_w[p_idx][j] * d;
                            if flux <= 1e-12 {
                                continue;
                            }
                            let brdf_j = material.evaluate_brdf_with_source_angle(
                                1.0,
                                n_world,
                                wi,
                                wo_world,
                                ch.wavelength_nm,
                                src_pol,
                                cam.polarizer,
                                patch_half_ang,
                            );
                            glare_e_ms += unit_cam.electrons_per_unit_radiance(
                                cos_cam,
                                z_cam,
                                ch.wavelength_nm,
                            ) * flux
                                * beam.normalized_intensity(cos_emit)
                                * cos_inc
                                / r2
                                * brdf_j.specular_sr_inv;
                        }

                        patch_min_margin[p_idx] = patch_min_margin[p_idx].min(margin_deg);
                        patch_max_sens[p_idx] = patch_max_sens[p_idx].max(sens);
                        patch_max_glare[p_idx] = patch_max_glare[p_idx].max(glare_e_ms);

                        cam_min_margin = cam_min_margin.min(margin_deg);
                        global_min_margin = global_min_margin.min(margin_deg);
                        if sens > cam_max_sens {
                            cam_max_sens = sens;
                        }
                        if glare_e_ms > cam_max_refl {
                            cam_max_refl = glare_e_ms;
                            cam_worst_patch = Some(patch.patch_id.clone());
                        }
                        if worst_refl
                            .as_ref()
                            .is_none_or(|w| glare_e_ms > w.predicted_glare_e_ms)
                        {
                            worst_refl = Some(WorstGlareAttribution {
                                pose_id: pose_id.to_string(),
                                camera_id: cam.id.clone(),
                                sample_target_xy_m: [x_t, y_t],
                                source_id: patch.patch_id.clone(),
                                is_direct_led: false,
                                angular_margin_deg: margin_deg,
                                glare_sensitivity: sens,
                                predicted_glare_e_ms: glare_e_ms,
                                score_unit: "e-/ms".into(),
                            });
                        }
                    }

                    // Evaluate direct LED paths separately
                    if include_direct {
                        for (j, ch) in resolved.channels.iter().enumerate() {
                            let (p_led, aim_led) = led_w[j];
                            let to_l = p_led - p_world;
                            let r2 = to_l.norm_squared();
                            if r2 <= 1e-10 {
                                continue;
                            }
                            let r = r2.sqrt();
                            let wi = to_l / r;
                            let cos_inc = n_world.dot(&wi);
                            let cos_emit = (-wi).dot(&aim_led);
                            if cos_inc <= 0.0 || cos_emit <= 0.0 {
                                continue;
                            }
                            if !query_segment_visibility(
                                SegmentClass::DirectLedToTarget,
                                p_led,
                                p_world,
                                &occluders,
                            )
                            .visible
                            {
                                continue;
                            }
                            let raw_ang = wi.dot(&l_s).clamp(-1.0, 1.0).acos();
                            let led_half_ang = ((ch.emitter_radius_mm.max(0.0) * 1e-3) / r).atan();
                            let margin_deg = (raw_ang - led_half_ang - pupil_half_ang)
                                .to_degrees()
                                .max(0.0);
                            let d = drives.get(j).copied().unwrap_or(0.0).max(0.0);
                            let brdf = material.evaluate_brdf_with_source_angle(
                                1.0,
                                n_world,
                                wi,
                                wo_world,
                                ch.wavelength_nm,
                                ch.polarization,
                                cam.polarizer,
                                led_half_ang,
                            );
                            let e_unit = unit_cam.electrons_per_unit_radiance(
                                cos_cam,
                                z_cam,
                                ch.wavelength_nm,
                            ) * ch.beam.normalized_intensity(cos_emit)
                                * cos_inc
                                / r2
                                * brdf.specular_sr_inv;
                            let sens = e_unit;
                            let glare_e_ms = e_unit * ch.optical_w_per_unit_drive * d;

                            cam_min_margin = cam_min_margin.min(margin_deg);
                            global_min_margin = global_min_margin.min(margin_deg);
                            if glare_e_ms > cam_max_dir {
                                cam_max_dir = glare_e_ms;
                                cam_worst_led = Some(ch.channel_id.clone());
                            }
                            if worst_dir
                                .as_ref()
                                .is_none_or(|w| glare_e_ms > w.predicted_glare_e_ms)
                            {
                                worst_dir = Some(WorstGlareAttribution {
                                    pose_id: pose_id.to_string(),
                                    camera_id: cam.id.clone(),
                                    sample_target_xy_m: [x_t, y_t],
                                    source_id: ch.channel_id.clone(),
                                    is_direct_led: true,
                                    angular_margin_deg: margin_deg,
                                    glare_sensitivity: sens,
                                    predicted_glare_e_ms: glare_e_ms,
                                    score_unit: "e-/ms".into(),
                                });
                            }
                        }
                    }
                }
            }

            per_camera_pose.push(CameraPoseExclusionSummary {
                pose_id: pose_id.to_string(),
                pose_index: pose_idx,
                camera_id: cam.id.clone(),
                min_angular_margin_deg: if cam_min_margin.is_finite() {
                    cam_min_margin
                } else {
                    90.0
                },
                max_glare_sensitivity: cam_max_sens,
                max_predicted_glare_e_ms: cam_max_refl.max(cam_max_dir),
                max_direct_led_glare_e_ms: cam_max_dir,
                max_reflector_glare_e_ms: cam_max_refl,
                worst_patch_id: cam_worst_patch,
                worst_direct_led_id: cam_worst_led,
            });
        }
    }

    let patch_summaries = resolved
        .patches
        .iter()
        .enumerate()
        .map(|(i, p)| PatchExclusionSummary {
            patch_id: p.patch_id.clone(),
            sector_idx: p.sector_idx,
            position_local: p.pos_local,
            normal_local: p.normal_local,
            min_angular_margin_deg: if patch_min_margin[i].is_finite() {
                patch_min_margin[i]
            } else {
                90.0
            },
            max_glare_sensitivity: patch_max_sens[i],
            max_drive_weighted_glare_e_ms: patch_max_glare[i],
            active_power_w: patch_active_power[i],
        })
        .collect();

    ExclusionReport {
        rig_id: rig_id.to_string(),
        patch_summaries,
        per_camera_pose,
        worst_reflector_glare: worst_refl,
        worst_direct_led_glare: worst_dir,
        global_min_angular_margin_deg: if global_min_margin.is_finite() {
            global_min_margin
        } else {
            90.0
        },
    }
}
