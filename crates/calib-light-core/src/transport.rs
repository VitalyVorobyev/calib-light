use std::collections::HashMap;
use std::collections::hash_map::DefaultHasher;
use std::hash::{Hash, Hasher};
use std::sync::{Arc, Mutex, OnceLock};

use nalgebra::{DMatrix, Isometry3, Point3, Vector3};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::annular_geom::{
    AnnularStationDesign, LedChannel, NearFieldRefinement, QuadratureSpec, ResolvedRefinement,
    ResolvedStationGeometry, SpecularRefinement, StationCandidateFamily, SurfacePatch,
    TransportMode,
};
use crate::camera::CameraSpec;
use crate::error::CoreError;
use crate::geometry::Pose3;
use crate::illumination_map::ChannelIlluminationMap;
use crate::material::{BrdfComponents, TargetMaterial};
use crate::patch_quadrature::{EmissionNode, SpecularLobe, emission_nodes};
use crate::polarizer::PolarizationTerms;
use crate::scene::TargetSpec;
use crate::sector_mask::MaskCamera;
use crate::source::{BeamProfile, PolarizationState, ResolvedSource};
use crate::visibility::{
    PreparedOccluder, SegmentClass, build_pose_occluders, query_segment_visibility,
};
use crate::work_volume::{RigPriority, RigStationInput, ToolEnvelopeSpec};

/// Optional multi-bounce diffuse radiosity configuration for concave reflectors.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RadiosityConfig {
    #[serde(default)]
    pub enabled: bool,
    #[serde(default = "default_rad_iters")]
    pub max_iters: usize,
    #[serde(default = "default_rad_tol")]
    pub tolerance: f64,
}

fn default_rad_iters() -> usize {
    12
}
fn default_rad_tol() -> f64 {
    1e-5
}

impl Default for RadiosityConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            max_iters: default_rad_iters(),
            tolerance: default_rad_tol(),
        }
    }
}

/// Convergence and energy-conservation statistics from multi-bounce diffuse radiosity.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RadiosityStats {
    pub iterations: usize,
    pub max_residual: f64,
    pub bounce_gain_ratio: f64,
    pub max_form_factor_row_sum: f64,
}

/// Sector-by-channel spill summary and rank diagnostics for multi-bank LED arrays.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ChannelSpillSummary {
    pub channel_ids: Vec<String>,
    /// `sector_to_channel_flux[sector_idx][ch_idx]` (W of bounced patch flux in `sector_idx` per unit drive of `ch_idx`).
    pub sector_to_channel_flux: Vec<Vec<f64>>,
    /// Effective Shannon/entropy rank of normalized channel-to-patch irradiance matrix.
    pub effective_rank: f64,
    /// Singular-value condition number `sigma_max / sigma_min` (capped if rank-deficient).
    pub condition_number: f64,
}

/// Station-frame geometry of one `(rig, pose)` of a [`LinearResponseModel`], kept so that
/// geometry-driven control policies (e.g. [`crate::ControlPolicy::SectorMask`]) can be solved
/// from the model alone. The station frame is the design's mount frame.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PoseFrame {
    pub rig_id: String,
    pub pose_index: usize,
    pub pose_id: String,
    /// `T_station_from_target`.
    pub station_se3_target: Pose3,
    pub target_width_m: f64,
    pub target_height_m: f64,
    /// Rig cameras in the station frame. A camera whose field of view cannot be derived keeps an
    /// unbounded (conservative) field of view.
    pub cameras: Vec<MaskCamera>,
}

/// Row identifier for linear diffuse & specular photoelectron operators `D` and `S`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ResponseRowId {
    pub rig_id: String,
    pub rig_priority: RigPriority,
    pub pose_id: String,
    pub pose_index: usize,
    pub camera_id: String,
    pub sample_index: usize,
    pub sample_target_xy_m: [f64; 2],
    pub is_feature_roi: bool,
}

/// Exposure-independent linear photoelectron rate model (`e- / (ms * unit_drive)`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LinearResponseModel {
    pub design_id: String,
    pub cache_key: u64,
    pub channel_ids: Vec<String>,
    pub channel_wavelengths_nm: Vec<f64>,
    pub channel_opt_w_per_unit: Vec<f64>,
    pub channel_elec_w_per_unit: Vec<f64>,
    pub rows: Vec<ResponseRowId>,
    /// Total white-pattern diffuse rate `D_white[row][ch]` (`e- / (ms * unit_drive)`).
    pub d_white_rate: Vec<Vec<f64>>,
    /// Total black-pattern diffuse rate `D_black[row][ch]` (`e- / (ms * unit_drive)`).
    pub d_black_rate: Vec<Vec<f64>>,
    /// Total specular rate `S[row][ch]` (`e- / (ms * unit_drive)`).
    pub s_rate: Vec<Vec<f64>>,
    /// Direct LED-to-target leakage diffuse component of `d_white_rate`.
    pub d_white_direct_rate: Vec<Vec<f64>>,
    /// Direct LED-to-target leakage specular component of `s_rate`.
    pub s_direct_rate: Vec<Vec<f64>>,
    /// Fixed ambient white diffuse electron rate (`e- / ms`).
    pub ambient_white_rate: Vec<f64>,
    /// Fixed ambient black diffuse electron rate (`e- / ms`).
    pub ambient_black_rate: Vec<f64>,
    /// Fixed sensor dark current rate (`e- / ms`).
    pub dark_rate: Vec<f64>,
    /// Sensor full-well capacity (`e-`) per row.
    pub camera_full_well_e: Vec<f64>,
    /// Sensor gain (`DN / e-`) per row.
    pub camera_gain_dn_per_e: Vec<f64>,
    /// Sensor temporal read noise (`e-` RMS) per row; empty in models built before it was recorded.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub camera_read_noise_e: Vec<f64>,
    /// Emitted optical power (`W`) per `(patch_idx, ch_idx)` at unit drive.
    pub patch_flux_per_unit_drive_w: Vec<Vec<f64>>,
    /// Wavelength (`nm`) associated with each channel.
    pub radiosity_stats: Option<RadiosityStats>,
    pub spill_summary: ChannelSpillSummary,
    /// Number of target samples rejected because `TargetToPupil` was occluded.
    pub occluded_target_samples: usize,
    /// Mean optical throughput `sum(emitted patch flux) / sum(channel input optical power)` at uniform unit drive.
    pub mean_optical_throughput: f64,
    /// Station-frame geometry of every `(rig, pose)` the model was built for, in build order.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pose_frames: Vec<PoseFrame>,
}

impl LinearResponseModel {
    /// Geometry of pose `pose_index` of rig `rig_id`, if the model holds it.
    pub fn pose_frame(&self, rig_id: &str, pose_index: usize) -> Option<&PoseFrame> {
        self.pose_frames
            .iter()
            .find(|f| f.rig_id == rig_id && f.pose_index == pose_index)
    }

    pub fn n_rows(&self) -> usize {
        self.rows.len()
    }
    pub fn n_channels(&self) -> usize {
        self.channel_ids.len()
    }

    /// Evaluate exact linear diffuse, specular, ambient, and dark electron counts for a row at `drives` and `exposure_ms`.
    pub fn eval_row_electrons(
        &self,
        row: usize,
        drives: &[f64],
        exposure_ms: f64,
    ) -> (f64, f64, f64, f64, f64) {
        let mut dw = 0.0;
        let mut db = 0.0;
        let mut sp = 0.0;
        for (j, &w) in drives.iter().enumerate() {
            dw += self.d_white_rate[row][j] * w;
            db += self.d_black_rate[row][j] * w;
            sp += self.s_rate[row][j] * w;
        }
        (
            dw * exposure_ms,
            db * exposure_ms,
            sp * exposure_ms,
            self.ambient_white_rate[row] * exposure_ms,
            self.dark_rate[row] * exposure_ms,
        )
    }
}

/// Complete cached transport bundle for one [`AnnularStationDesign`] and pose/rig collection.
#[derive(Debug, Clone)]
pub struct StationTransport {
    pub resolved_geom: ResolvedStationGeometry,
    pub linear_model: LinearResponseModel,
    /// Quadrature the transport was built with (patch grid and refinement settings).
    pub quadrature: QuadratureSpec,
}

impl StationTransport {
    /// Convert a channel drive vector `drives` into [`ResolvedSource`]s in World coordinates for a
    /// specific rig & pose, preserving channel ID, exact wavelength, patch ID, and polarization.
    pub fn to_resolved_sources_for_pose(
        &self,
        design: &AnnularStationDesign,
        rig_se3_world: &Pose3,
        cameras: &[CameraSpec],
        target_pose: &Pose3,
        drives: &[f64],
    ) -> Vec<ResolvedSource> {
        let rig_iso = rig_se3_world.to_isometry();
        let target_iso = target_pose.to_isometry();
        let mount_iso = design
            .mount
            .to_world_isometry(&rig_iso, cameras, &target_iso)
            .unwrap_or(rig_iso);

        let mut out = Vec::new();
        let direct = design.direct_led_channels(self.resolved_geom.channels.len());
        if design.transport_mode != TransportMode::LegacyBlockDirect {
            for (j, ch) in self.resolved_geom.channels.iter().enumerate() {
                let d = drives.get(j).copied().unwrap_or(0.0).max(0.0);
                if !direct[j] || d <= 1e-12 {
                    continue;
                }
                let p_w = mount_iso.transform_point(&Point3::from(ch.position_local));
                let a_w = (mount_iso.rotation * Vector3::from(ch.aim_local)).normalize();
                out.push(ResolvedSource {
                    id: ch.channel_id.clone(),
                    group_id: ch.channel_id.clone(),
                    mount: design.mount.clone(),
                    position_world_m: [p_w.x, p_w.y, p_w.z],
                    aim_world: [a_w.x, a_w.y, a_w.z],
                    effective_power_w: ch.optical_w_per_unit_drive * d,
                    wavelength_nm: ch.wavelength_nm,
                    beam: ch.beam.clone(),
                    polarization: ch.polarization,
                    emitter_radius_mm: ch.emitter_radius_mm,
                    is_secondary: false,
                });
            }
        }

        // Secondary patch sources preserving channel ID, exact wavelength, and patch ID
        for (p_idx, patch) in self.resolved_geom.patches.iter().enumerate() {
            let p_w = mount_iso.transform_point(&Point3::from(patch.pos_local));
            let n_w = (mount_iso.rotation * Vector3::from(patch.normal_local)).normalize();
            let patch_r_mm = patch.radius_eq_m * 1000.0;
            let beam = BeamProfile::CosinePower {
                fwhm_deg: patch.material.scatter_fwhm_deg.clamp(30.0, 170.0),
            };
            let pol = if patch.is_direct_panel {
                patch.material.output_polarizer
            } else {
                PolarizationState::Unpolarized
            };
            for (j, ch) in self.resolved_geom.channels.iter().enumerate() {
                let d = drives.get(j).copied().unwrap_or(0.0).max(0.0);
                if d <= 1e-12 {
                    continue;
                }
                let flux = self.linear_model.patch_flux_per_unit_drive_w[p_idx][j] * d;
                if flux <= 1e-12 {
                    continue;
                }
                out.push(ResolvedSource {
                    id: format!("{}__{}", patch.patch_id, ch.channel_id),
                    group_id: ch.channel_id.clone(),
                    mount: design.mount.clone(),
                    position_world_m: [p_w.x, p_w.y, p_w.z],
                    aim_world: [n_w.x, n_w.y, n_w.z],
                    effective_power_w: flux,
                    wavelength_nm: ch.wavelength_nm,
                    beam: beam.clone(),
                    polarization: pol,
                    emitter_radius_mm: patch_r_mm,
                    is_secondary: true,
                });
            }
        }
        out
    }

    /// Aggregate secondary patch flux per `(patch_idx, exact_wavelength_nm, polarization)` for
    /// mathematically identical, high-speed `render_camera_image_with_resolved` execution.
    pub fn to_render_sources_for_pose(
        &self,
        design: &AnnularStationDesign,
        rig_se3_world: &Pose3,
        cameras: &[CameraSpec],
        target_pose: &Pose3,
        drives: &[f64],
    ) -> Vec<ResolvedSource> {
        let rig_iso = rig_se3_world.to_isometry();
        let target_iso = target_pose.to_isometry();
        let mount_iso = design
            .mount
            .to_world_isometry(&rig_iso, cameras, &target_iso)
            .unwrap_or(rig_iso);

        let mut out = Vec::new();
        let direct = design.direct_led_channels(self.resolved_geom.channels.len());
        if design.transport_mode != TransportMode::LegacyBlockDirect {
            for (j, ch) in self.resolved_geom.channels.iter().enumerate() {
                let d = drives.get(j).copied().unwrap_or(0.0).max(0.0);
                if !direct[j] || d <= 1e-12 {
                    continue;
                }
                let p_w = mount_iso.transform_point(&Point3::from(ch.position_local));
                let a_w = (mount_iso.rotation * Vector3::from(ch.aim_local)).normalize();
                out.push(ResolvedSource {
                    id: ch.channel_id.clone(),
                    group_id: ch.channel_id.clone(),
                    mount: design.mount.clone(),
                    position_world_m: [p_w.x, p_w.y, p_w.z],
                    aim_world: [a_w.x, a_w.y, a_w.z],
                    effective_power_w: ch.optical_w_per_unit_drive * d,
                    wavelength_nm: ch.wavelength_nm,
                    beam: ch.beam.clone(),
                    polarization: ch.polarization,
                    emitter_radius_mm: ch.emitter_radius_mm,
                    is_secondary: false,
                });
            }
        }

        for (p_idx, patch) in self.resolved_geom.patches.iter().enumerate() {
            let p_w = mount_iso.transform_point(&Point3::from(patch.pos_local));
            let n_w = (mount_iso.rotation * Vector3::from(patch.normal_local)).normalize();
            let patch_r_mm = patch.radius_eq_m * 1000.0;
            let beam = BeamProfile::CosinePower {
                fwhm_deg: patch.material.scatter_fwhm_deg.clamp(30.0, 170.0),
            };
            let pol = if patch.is_direct_panel {
                patch.material.output_polarizer
            } else {
                PolarizationState::Unpolarized
            };
            let mut by_wl: Vec<(f64, f64)> = Vec::new();
            for (j, ch) in self.resolved_geom.channels.iter().enumerate() {
                let d = drives.get(j).copied().unwrap_or(0.0).max(0.0);
                if d <= 1e-12 {
                    continue;
                }
                let flux = self.linear_model.patch_flux_per_unit_drive_w[p_idx][j] * d;
                if flux <= 1e-12 {
                    continue;
                }
                if let Some(entry) = by_wl
                    .iter_mut()
                    .find(|(w, _)| (*w - ch.wavelength_nm).abs() < 0.05)
                {
                    entry.1 += flux;
                } else {
                    by_wl.push((ch.wavelength_nm, flux));
                }
            }
            for (wl_idx, (wl_nm, flux)) in by_wl.into_iter().enumerate() {
                out.push(ResolvedSource {
                    id: format!("{}_w{wl_idx}", patch.patch_id),
                    group_id: format!("sec_{}", patch.sector_idx),
                    mount: design.mount.clone(),
                    position_world_m: [p_w.x, p_w.y, p_w.z],
                    aim_world: [n_w.x, n_w.y, n_w.z],
                    effective_power_w: flux,
                    wavelength_nm: wl_nm,
                    beam: beam.clone(),
                    polarization: pol,
                    emitter_radius_mm: patch_r_mm,
                    is_secondary: true,
                });
            }
        }
        out
    }
}

/// Configuration for building [`StationTransport`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TransportBuildConfig {
    pub sample_grid_nx: usize,
    pub sample_grid_ny: usize,
    pub radiosity: RadiosityConfig,
    pub ambient_w_m2: f64,
    pub ambient_wavelength_nm: f64,
    pub use_cache: bool,
}

impl Default for TransportBuildConfig {
    fn default() -> Self {
        Self {
            sample_grid_nx: 5,
            sample_grid_ny: 5,
            radiosity: RadiosityConfig::default(),
            ambient_w_m2: 0.5,
            ambient_wavelength_nm: 550.0,
            use_cache: true,
        }
    }
}

fn transport_cache() -> &'static Mutex<HashMap<u64, Arc<StationTransport>>> {
    static CACHE: OnceLock<Mutex<HashMap<u64, Arc<StationTransport>>>> = OnceLock::new();
    CACHE.get_or_init(|| Mutex::new(HashMap::new()))
}

fn hash_f64<H: Hasher>(h: &mut H, v: f64) {
    v.to_bits().hash(h);
}

fn compute_transport_cache_key(
    design: &AnnularStationDesign,
    quad: QuadratureSpec,
    rigs: &[(&RigStationInput, &[usize])],
    cfg: &TransportBuildConfig,
) -> u64 {
    let mut h = DefaultHasher::new();
    serde_json::to_string(design)
        .unwrap_or_default()
        .hash(&mut h);
    quad.hash(&mut h);
    cfg.sample_grid_nx.hash(&mut h);
    cfg.sample_grid_ny.hash(&mut h);
    cfg.radiosity.enabled.hash(&mut h);
    cfg.radiosity.max_iters.hash(&mut h);
    hash_f64(&mut h, cfg.radiosity.tolerance);
    hash_f64(&mut h, cfg.ambient_w_m2);
    hash_f64(&mut h, cfg.ambient_wavelength_nm);
    for (rig_in, pose_idxs) in rigs {
        rig_in.id.hash(&mut h);
        serde_json::to_string(&rig_in.rig)
            .unwrap_or_default()
            .hash(&mut h);
        serde_json::to_string(&rig_in.target)
            .unwrap_or_default()
            .hash(&mut h);
        for &pi in *pose_idxs {
            if let Some(p) = rig_in.poses.get(pi) {
                serde_json::to_string(p).unwrap_or_default().hash(&mut h);
            }
        }
    }
    h.finish()
}

/// Unit-drive irradiance `E[p][j]` (W/m^2) of LED point emitters on reflector patches, with
/// `LedToPatch` visibility against the static station occluders (station-local frame).
fn led_to_patch_irradiance(
    resolved: &ResolvedStationGeometry,
    static_occluders: &[PreparedOccluder],
) -> Vec<Vec<f64>> {
    let mut e_patch = vec![vec![0.0_f64; resolved.channels.len()]; resolved.patches.len()];
    for (p_idx, patch) in resolved.patches.iter().enumerate() {
        let p_pos = Point3::from(patch.pos_local);
        let p_n = Vector3::from(patch.normal_local).normalize();
        for (j, ch) in resolved.channels.iter().enumerate() {
            let c_pos = Point3::from(ch.position_local);
            let c_aim = Vector3::from(ch.aim_local).normalize();
            let to_p = p_pos - c_pos;
            let r2 = to_p.norm_squared();
            if r2 <= 1e-10 {
                continue;
            }
            let d = to_p / r2.sqrt();
            let cos_emit = d.dot(&c_aim);
            let cos_inc = p_n.dot(&(-d));
            if cos_emit <= 0.0 || cos_inc <= 0.0 {
                continue;
            }
            if !query_segment_visibility(SegmentClass::LedToPatch, c_pos, p_pos, static_occluders)
                .visible
            {
                continue;
            }
            e_patch[p_idx][j] =
                ch.optical_w_per_unit_drive * ch.beam.normalized_intensity(cos_emit) * cos_inc / r2;
        }
    }
    e_patch
}

/// [`PoseFrame`] of pose `pose_index` (named `pose_id`) of `rig_in`, given the station-frame target
/// and rig poses.
fn pose_frame(
    rig_in: &RigStationInput,
    pose_index: usize,
    pose_id: &str,
    station_se3_target: &Isometry3<f64>,
    station_se3_rig: &Isometry3<f64>,
) -> PoseFrame {
    let station_se3_rig = Pose3::from_isometry(station_se3_rig);
    let cameras = rig_in
        .rig
        .cameras
        .iter()
        .map(|cam| {
            MaskCamera::from_camera_spec(cam, &station_se3_rig).unwrap_or_else(|_| {
                let pupil = cam.entrance_pupil_world(&station_se3_rig);
                MaskCamera::new(cam.id.clone(), [pupil.x, pupil.y, pupil.z])
            })
        })
        .collect();
    PoseFrame {
        rig_id: rig_in.id.clone(),
        pose_index,
        pose_id: pose_id.to_string(),
        station_se3_target: Pose3::from_isometry(station_se3_target),
        target_width_m: rig_in.target.width_m,
        target_height_m: rig_in.target.height_m,
        cameras,
    }
}

/// Unique channel wavelengths (nm, merged within 0.1 nm) and the channel-to-unique index map.
struct ChannelWavelengths {
    unique_nm: Vec<f64>,
    channel_to_unique: Vec<usize>,
}

impl ChannelWavelengths {
    fn new(channel_wavelengths_nm: &[f64]) -> Self {
        let mut unique_nm: Vec<f64> = Vec::new();
        for &wl in channel_wavelengths_nm {
            if !unique_nm.iter().any(|&w| (w - wl).abs() < 0.1) {
                unique_nm.push(wl);
            }
        }
        let channel_to_unique = channel_wavelengths_nm
            .iter()
            .map(|&wl| {
                unique_nm
                    .iter()
                    .position(|&w| (w - wl).abs() < 0.1)
                    .unwrap_or(0)
            })
            .collect();
        Self {
            unique_nm,
            channel_to_unique,
        }
    }

    /// Per unique wavelength: does any channel of that wavelength put flux on a patch whose
    /// per-channel unit-drive flux (W) is `flux_per_channel`?
    fn lit_mask(&self, flux_per_channel: &[f64]) -> Vec<bool> {
        (0..self.unique_nm.len())
            .map(|w_idx| {
                self.channel_to_unique
                    .iter()
                    .zip(flux_per_channel)
                    .any(|(&w, &flux)| w == w_idx && flux > 1e-12)
            })
            .collect()
    }
}

/// Receiver side of one response row: a target sample seen by one camera.
struct RowReceiver<'a> {
    /// Sample point (World, m) and its station-local coordinates (m).
    p_world: Point3<f64>,
    receiver_local: Point3<f64>,
    /// Target front normal and unit direction toward the camera (World).
    n_world: Vector3<f64>,
    wo_world: Vector3<f64>,
    material: &'a TargetMaterial,
    camera_pol: PolarizationState,
    /// Source-film / analyser terms per unique wavelength when the design has a cross polariser.
    film_terms: Option<&'a [PolarizationTerms]>,
    /// Camera electrons per unit radiance (`e- / (ms * W/(m^2 sr))`) per unique wavelength.
    e_per_rad_wls: &'a [f64],
    /// Mirror-direction refinement of this row's specular lobe; when present, emitters are
    /// refined around the lobe and the specular BRDF is evaluated as a point BRDF.
    specular_lobe: Option<SpecularLobe>,
}

impl RowReceiver<'_> {
    /// Finite-source half angle (rad) used for the BRDF of a node of equivalent radius
    /// `radius_eq_m` at distance `r` (m): zero under specular refinement, whose nodes resolve
    /// the lobe explicitly, else the node's subtended half angle.
    fn source_half_angle(&self, radius_eq_m: f64, r: f64) -> f64 {
        if self.specular_lobe.is_some() {
            0.0
        } else {
            (radius_eq_m / r).atan()
        }
    }

    /// Polarisation terms of light leaving a patch of ideal state `patch_pol` at unique
    /// wavelength `w_idx`.
    fn patch_terms(&self, patch_pol: PolarizationState, w_idx: usize) -> PolarizationTerms {
        match self.film_terms {
            Some(terms) => terms[w_idx],
            None => PolarizationTerms::ideal(patch_pol, self.camera_pol),
        }
    }
}

/// Sum of the ideal-polariser BRDF terms `terms` (see [`crate::polarizer`]).
#[allow(clippy::too_many_arguments)]
fn polarized_brdf(
    material: &TargetMaterial,
    white_fraction: f64,
    n: Vector3<f64>,
    wi: Vector3<f64>,
    wo: Vector3<f64>,
    wavelength_nm: f64,
    terms: &PolarizationTerms,
    source_half_angle_rad: f64,
) -> BrdfComponents {
    terms.iter().fold(
        BrdfComponents {
            diffuse_sr_inv: 0.0,
            specular_sr_inv: 0.0,
        },
        |acc, &(source, camera, weight)| {
            let b = material.evaluate_brdf_with_source_angle(
                white_fraction,
                n,
                wi,
                wo,
                wavelength_nm,
                source,
                camera,
                source_half_angle_rad,
            );
            BrdfComponents {
                diffuse_sr_inv: acc.diffuse_sr_inv + weight * b.diffuse_sr_inv,
                specular_sr_inv: acc.specular_sr_inv + weight * b.specular_sr_inv,
            }
        },
    )
}

/// Receiver of one channel-rate evaluation: a target point seen from one camera.
struct SampleReceiver<'a> {
    /// Target point (World, m), front normal and unit direction toward the camera (World).
    p_world: Point3<f64>,
    n_world: Vector3<f64>,
    wo_world: Vector3<f64>,
    material: &'a TargetMaterial,
    /// The camera's own (ideal) polariser; unused for designs with a cross polariser.
    camera_pol: PolarizationState,
}

/// Per-channel unit-drive rates of one receiver (units of the `e_per_rad_wls` passed to
/// [`PoseLighting::sample_rates`] times W m⁻² sr⁻¹).
struct SampleRates {
    d_white: Vec<f64>,
    d_black: Vec<f64>,
    specular: Vec<f64>,
    d_white_direct: Vec<f64>,
    specular_direct: Vec<f64>,
}

/// Pose-independent inputs of channel-rate evaluation for one design: resolved geometry, patch
/// flux, wavelengths, direct-LED channels, refinement and polarisation. Shared by transport rows
/// and illumination maps so both evaluate identical physics.
struct LightingContext<'a> {
    design: &'a AnnularStationDesign,
    resolved: &'a ResolvedStationGeometry,
    patch_flux: &'a [Vec<f64>],
    wavelengths: ChannelWavelengths,
    patch_lit_wavelengths: Vec<Vec<bool>>,
    direct_channels: Vec<bool>,
    refinement: ResolvedRefinement,
    /// Cross-polariser terms per unique wavelength.
    film_terms: Option<Vec<PolarizationTerms>>,
}

impl<'a> LightingContext<'a> {
    fn new(
        design: &'a AnnularStationDesign,
        resolved: &'a ResolvedStationGeometry,
        patch_flux: &'a [Vec<f64>],
        quad: QuadratureSpec,
    ) -> Self {
        let channel_wavelengths_nm: Vec<f64> =
            resolved.channels.iter().map(|c| c.wavelength_nm).collect();
        let wavelengths = ChannelWavelengths::new(&channel_wavelengths_nm);
        let patch_lit_wavelengths = patch_flux
            .iter()
            .map(|flux| wavelengths.lit_mask(flux))
            .collect();
        let film_terms = design.cross_polarizer.as_ref().map(|pair| {
            wavelengths
                .unique_nm
                .iter()
                .map(|&wl| PolarizationTerms::film_pair(pair, wl))
                .collect()
        });
        Self {
            design,
            resolved,
            patch_flux,
            direct_channels: design.direct_led_channels(resolved.channels.len()),
            refinement: quad.refinement_for(&design.family),
            wavelengths,
            patch_lit_wavelengths,
            film_terms,
        }
    }

    /// Frames and occluders of `rig_in` observing a `tw × th` target at `target_pose`.
    fn for_pose(
        &self,
        rig_in: &RigStationInput,
        target_pose: &Pose3,
        tw: f64,
        th: f64,
    ) -> PoseLighting<'_> {
        let target_iso = target_pose.to_isometry();
        let rig_iso = rig_in.rig.rig_se3_world.to_isometry();
        let mount_iso = self
            .design
            .mount
            .to_world_isometry(&rig_iso, &rig_in.rig.cameras, &target_iso)
            .unwrap_or(rig_iso);
        let occluders = build_pose_occluders(
            self.design,
            self.resolved,
            &rig_in.rig,
            target_pose,
            tw,
            th,
            &rig_in.tool,
        );
        let patch_normals_world = self
            .resolved
            .patches
            .iter()
            .map(|p| (mount_iso.rotation * Vector3::from(p.normal_local)).normalize())
            .collect();
        let led_world = self
            .resolved
            .channels
            .iter()
            .map(|c| {
                (
                    mount_iso.transform_point(&Point3::from(c.position_local)),
                    (mount_iso.rotation * Vector3::from(c.aim_local)).normalize(),
                )
            })
            .collect();
        PoseLighting {
            ctx: self,
            mount_iso,
            station_from_world: mount_iso.inverse(),
            occluders,
            patch_normals_world,
            led_world,
        }
    }
}

/// [`LightingContext`] prepared for one `(rig, pose)`.
struct PoseLighting<'a> {
    ctx: &'a LightingContext<'a>,
    mount_iso: Isometry3<f64>,
    station_from_world: Isometry3<f64>,
    occluders: Vec<PreparedOccluder>,
    patch_normals_world: Vec<Vector3<f64>>,
    led_world: Vec<(Point3<f64>, Vector3<f64>)>,
}

impl PoseLighting<'_> {
    /// Unit-drive rates of every channel at receiver `rx`: direct LED light plus surface-patch
    /// light over the refined emission nodes, scaled by `e_per_rad_wls` (per unique wavelength;
    /// all ones gives radiance in W m⁻² sr⁻¹).
    fn sample_rates(
        &self,
        rx: &SampleReceiver,
        e_per_rad_wls: &[f64],
        node_buf: &mut Vec<EmissionNode>,
    ) -> SampleRates {
        let ctx = self.ctx;
        let n_ch = ctx.resolved.channels.len();
        let zeros = || vec![0.0_f64; n_ch];
        let mut out = SampleRates {
            d_white: zeros(),
            d_black: zeros(),
            specular: zeros(),
            d_white_direct: zeros(),
            specular_direct: zeros(),
        };
        let cross = ctx.design.cross_polarizer.as_ref();
        for (j, ch) in ctx.resolved.channels.iter().enumerate() {
            if !ctx.direct_channels[j] {
                continue;
            }
            let Some((wi, r, e_inc)) = led_incidence(
                ch,
                self.led_world[j],
                rx.p_world,
                &rx.n_world,
                &self.occluders,
            ) else {
                continue;
            };
            let half_ang = ((ch.emitter_radius_mm.max(0.0) * 1e-3) / r).atan();
            let terms = match cross {
                Some(pair) => {
                    PolarizationTerms::analyzer_only(pair, ch.polarization, ch.wavelength_nm)
                }
                None => PolarizationTerms::ideal(ch.polarization, rx.camera_pol),
            };
            let brdf = |white_fraction: f64| {
                polarized_brdf(
                    rx.material,
                    white_fraction,
                    rx.n_world,
                    wi,
                    rx.wo_world,
                    ch.wavelength_nm,
                    &terms,
                    half_ang,
                )
            };
            let (white, black) = (brdf(1.0), brdf(0.0));
            let scale = e_per_rad_wls[ctx.wavelengths.channel_to_unique[j]] * e_inc;
            out.d_white[j] += scale * white.diffuse_sr_inv;
            out.d_black[j] += scale * black.diffuse_sr_inv;
            out.specular[j] += scale * white.specular_sr_inv;
            out.d_white_direct[j] += scale * white.diffuse_sr_inv;
            out.specular_direct[j] += scale * white.specular_sr_inv;
        }

        let rotation = self.station_from_world.rotation;
        let receiver = RowReceiver {
            p_world: rx.p_world,
            receiver_local: self.station_from_world.transform_point(&rx.p_world),
            n_world: rx.n_world,
            wo_world: rx.wo_world,
            material: rx.material,
            camera_pol: rx.camera_pol,
            film_terms: ctx.film_terms.as_deref(),
            e_per_rad_wls,
            specular_lobe: ctx
                .refinement
                .specular_lobe_fraction
                .and_then(|lobe_fraction| {
                    SpecularLobe::for_receiver(
                        rx.material,
                        &(rotation * rx.n_world),
                        &(rotation * rx.wo_world),
                        lobe_fraction,
                    )
                }),
        };
        let mut rates = RowRatesMut {
            d_white: &mut out.d_white,
            d_black: &mut out.d_black,
            specular: &mut out.specular,
        };
        for (p_idx, patch) in ctx.resolved.patches.iter().enumerate() {
            let lit_wavelengths = &ctx.patch_lit_wavelengths[p_idx];
            if !lit_wavelengths.contains(&true) {
                continue;
            }
            emission_nodes(
                patch,
                &receiver.receiver_local,
                ctx.refinement.max_size_over_distance,
                receiver.specular_lobe.as_ref(),
                node_buf,
            );
            let emitter = PatchEmitter {
                patch,
                normal_world: self.patch_normals_world[p_idx],
                flux_per_channel: &ctx.patch_flux[p_idx],
                lit_wavelengths,
                nodes: node_buf,
            };
            add_patch_contributions(
                &receiver,
                &emitter,
                &self.mount_iso,
                &self.occluders,
                &ctx.wavelengths,
                &mut rates,
            );
        }
        out
    }
}

/// One emitting patch prepared for a pose.
struct PatchEmitter<'a> {
    patch: &'a SurfacePatch,
    /// Patch front normal (World).
    normal_world: Vector3<f64>,
    /// Emitted flux per unit drive of each channel (W).
    flux_per_channel: &'a [f64],
    /// Per unique wavelength: whether any channel of that wavelength lights the patch.
    lit_wavelengths: &'a [bool],
    /// Emission nodes of the patch for the current receiver (station-local).
    nodes: &'a [EmissionNode],
}

/// Mutable per-channel row accumulators (`e- / (ms * unit_drive)`).
struct RowRatesMut<'a> {
    d_white: &'a mut [f64],
    d_black: &'a mut [f64],
    specular: &'a mut [f64],
}

/// Angular emission profile of a surface patch (cosine-power lobe of its scatter FWHM).
fn patch_beam(patch: &SurfacePatch) -> BeamProfile {
    BeamProfile::CosinePower {
        fwhm_deg: patch.material.scatter_fwhm_deg.clamp(30.0, 170.0),
    }
}

/// Incidence of one emission node on a receiver.
struct NodeIncidence {
    /// Unit direction from the receiver toward the node (World).
    wi: Vector3<f64>,
    /// Node-to-receiver distance (m).
    r: f64,
    /// Receiver irradiance per watt of patch flux, `flux_fraction · I(cos_e) · cos_i / r²` (m⁻²).
    transfer: f64,
}

/// Unit-flux transfer from emission node `node` of a patch with front normal `normal_world` and
/// beam `beam` to the receiver at `p_world` with front normal `n_world`, or `None` when the node
/// is behind either surface, occluded (`PatchToTarget`) or degenerate.
fn node_incidence(
    node: &EmissionNode,
    mount_iso: &Isometry3<f64>,
    normal_world: &Vector3<f64>,
    beam: &BeamProfile,
    p_world: Point3<f64>,
    n_world: &Vector3<f64>,
    occluders: &[PreparedOccluder],
) -> Option<NodeIncidence> {
    let p_node = mount_iso.transform_point(&node.pos_local);
    let to_surf = p_world - p_node;
    let r2 = to_surf.norm_squared();
    if r2 <= 1e-10 {
        return None;
    }
    let r = r2.sqrt();
    let d_out = to_surf / r;
    let cos_emit = d_out.dot(normal_world);
    let wi = -d_out;
    let cos_inc = n_world.dot(&wi);
    if cos_emit <= 0.0 || cos_inc <= 0.0 {
        return None;
    }
    if !query_segment_visibility(SegmentClass::PatchToTarget, p_node, p_world, occluders).visible {
        return None;
    }
    let transfer = node.flux_fraction * beam.normalized_intensity(cos_emit) * cos_inc / r2;
    (transfer > 0.0).then_some(NodeIncidence { wi, r, transfer })
}

/// Direct unit-drive incidence of LED channel `ch` at World position / aim `(p_led, aim_led)` on
/// the receiver at `p_world` with front normal `n_world`: `(wi, r, E)` with `wi` the unit
/// direction toward the LED, `r` the distance (m) and `E` the irradiance (W/m²), or `None` when
/// either side faces away or `DirectLedToTarget` is occluded.
fn led_incidence(
    ch: &LedChannel,
    (p_led, aim_led): (Point3<f64>, Vector3<f64>),
    p_world: Point3<f64>,
    n_world: &Vector3<f64>,
    occluders: &[PreparedOccluder],
) -> Option<(Vector3<f64>, f64, f64)> {
    let to_surf = p_world - p_led;
    let r2 = to_surf.norm_squared();
    if r2 <= 1e-10 {
        return None;
    }
    let r = r2.sqrt();
    let d_out = to_surf / r;
    let cos_emit = d_out.dot(&aim_led);
    let wi = -d_out;
    let cos_inc = n_world.dot(&wi);
    if cos_emit <= 0.0 || cos_inc <= 0.0 {
        return None;
    }
    if !query_segment_visibility(SegmentClass::DirectLedToTarget, p_led, p_world, occluders).visible
    {
        return None;
    }
    let e_inc = ch.optical_w_per_unit_drive * ch.beam.normalized_intensity(cos_emit) * cos_inc / r2;
    Some((wi, r, e_inc))
}

/// Add the white/black diffuse and specular rates of one emitting patch to `rates`, integrating
/// over its emission nodes: each node carries `flux_fraction` of the patch flux and gets its own
/// `PatchToTarget` visibility, incidence geometry and finite-source BRDF broadening.
fn add_patch_contributions(
    rx: &RowReceiver,
    emitter: &PatchEmitter,
    mount_iso: &Isometry3<f64>,
    occluders: &[PreparedOccluder],
    wavelengths: &ChannelWavelengths,
    rates: &mut RowRatesMut,
) {
    let patch = emitter.patch;
    let beam = patch_beam(patch);
    let patch_pol = if patch.is_direct_panel {
        patch.material.output_polarizer
    } else {
        PolarizationState::Unpolarized
    };
    for node in emitter.nodes {
        let Some(NodeIncidence {
            wi,
            r,
            transfer: geom_transfer,
        }) = node_incidence(
            node,
            mount_iso,
            &emitter.normal_world,
            &beam,
            rx.p_world,
            &rx.n_world,
            occluders,
        )
        else {
            continue;
        };
        let half_ang = rx.source_half_angle(node.radius_eq_m, r);
        for (w_idx, &wl) in wavelengths.unique_nm.iter().enumerate() {
            if !emitter.lit_wavelengths[w_idx] {
                continue;
            }
            let terms = rx.patch_terms(patch_pol, w_idx);
            let brdf = |white_fraction: f64| {
                polarized_brdf(
                    rx.material,
                    white_fraction,
                    rx.n_world,
                    wi,
                    rx.wo_world,
                    wl,
                    &terms,
                    half_ang,
                )
            };
            let (white, black) = (brdf(1.0), brdf(0.0));
            let k_base = rx.e_per_rad_wls[w_idx] * geom_transfer;
            let k_dw = k_base * white.diffuse_sr_inv;
            let k_db = k_base * black.diffuse_sr_inv;
            let k_s = k_base * white.specular_sr_inv;
            for (j, (&ch_w, &flux)) in wavelengths
                .channel_to_unique
                .iter()
                .zip(emitter.flux_per_channel)
                .enumerate()
            {
                if ch_w == w_idx && flux > 0.0 {
                    rates.d_white[j] += k_dw * flux;
                    rates.d_black[j] += k_db * flux;
                    rates.specular[j] += k_s * flux;
                }
            }
        }
    }
}

/// Per-camera constants of the response-row loop of [`build_station_transport`].
struct RowCamera<'a> {
    cam: &'a CameraSpec,
    /// The camera at a 1 ms exposure (exact per-ms electron rates).
    unit_cam: CameraSpec,
    origin: Point3<f64>,
    pupil_world: Point3<f64>,
    rot_inv: nalgebra::UnitQuaternion<f64>,
    w_px: f64,
    h_px: f64,
    dark_per_ms: f64,
    full_well_e: f64,
    gain_dn_per_e: f64,
    read_noise_e: f64,
}

impl<'a> RowCamera<'a> {
    fn new(cam: &'a CameraSpec, rig_se3_world: &Pose3) -> Self {
        let mut unit_cam = cam.clone();
        unit_cam.exposure_ms = 1.0;
        let w_se3_cam = cam.world_se3_cam(rig_se3_world);
        Self {
            cam,
            unit_cam,
            origin: Point3::from(w_se3_cam.translation.vector),
            pupil_world: cam.entrance_pupil_world(rig_se3_world),
            rot_inv: w_se3_cam.rotation.inverse(),
            w_px: f64::from(cam.width_px),
            h_px: f64::from(cam.height_px),
            dark_per_ms: cam.dark_current_e_s.value.max(0.0) * 1.0e-3,
            full_well_e: cam.full_well_e.value.max(1.0),
            gain_dn_per_e: cam.gain_dn_per_e.value.max(1.0e-9),
            read_noise_e: cam.read_noise_e.value.max(0.0),
        }
    }
}

/// Channel rates of one visible target sample seen by one camera.
struct SampleRow {
    target_xy_m: [f64; 2],
    rates: SampleRates,
    /// Ambient white and black electron rates per ms.
    ambient: (f64, f64),
}

/// Outcome of one `(camera, sample)` of the response-row loop.
enum SampleOutcome {
    /// Back-facing, outside the image or its margin.
    Skip,
    /// Hidden from the entrance pupil by an occluder.
    Occluded,
    Row(Box<SampleRow>),
}

/// Build (or fetch from cache) the channel-preserving [`StationTransport`] across a set of rigs and pose indices.
pub fn build_station_transport(
    design: &AnnularStationDesign,
    quad_override: Option<QuadratureSpec>,
    rigs: &[(&RigStationInput, &[usize])],
    cfg: &TransportBuildConfig,
) -> Arc<StationTransport> {
    let quad = quad_override.unwrap_or(design.quadrature);
    let cache_key = compute_transport_cache_key(design, quad, rigs, cfg);
    if cfg.use_cache
        && let Ok(guard) = transport_cache().lock()
        && let Some(hit) = guard.get(&cache_key)
    {
        return Arc::clone(hit);
    }

    let resolved = design.resolve_geometry(Some(quad));
    let n_patches = resolved.patches.len();
    let n_ch = resolved.channels.len();

    let static_occluders: Vec<PreparedOccluder> = resolved
        .local_occluders
        .iter()
        .map(PreparedOccluder::from_occluder)
        .collect();

    // 1. Unit-drive source terms per (patch, channel): LED irradiance on reflector patches
    //    E[p][j] and self-exitance of surface-emitting cells S[p][j] (both W/m^2).
    let zeros = || vec![vec![0.0_f64; n_ch]; n_patches];
    let (e_patch, self_exitance) = match design.family.surface_emitter_transmission() {
        Some(transmission) => (zeros(), resolved.surface_emitter_exitance(transmission)),
        None => (
            led_to_patch_irradiance(&resolved, &static_occluders),
            zeros(),
        ),
    };

    // 2. Optional diffuse radiosity on incident irradiance B = E + F * (S + rho * B). Not applied to
    //    DirectDiffusePanels, whose material describes the lit diffuser front, not an
    //    inter-reflecting surface (legacy behaviour).
    let mut b_patch = e_patch.clone();
    let mut rad_stats = None;
    let radiosity_applies = !matches!(
        design.family,
        StationCandidateFamily::DirectDiffusePanels { .. }
    );
    if cfg.radiosity.enabled && n_patches > 0 && radiosity_applies {
        let mut f_mat = vec![0.0_f64; n_patches * n_patches];
        let mut max_row_sum = 0.0_f64;
        for p_idx in 0..n_patches {
            let pp = Point3::from(resolved.patches[p_idx].pos_local);
            let np = Vector3::from(resolved.patches[p_idx].normal_local).normalize();
            let rp_eq = resolved.patches[p_idx].radius_eq_m;
            let mut row_sum = 0.0_f64;
            for q_idx in 0..n_patches {
                if p_idx == q_idx {
                    continue;
                }
                let pq = Point3::from(resolved.patches[q_idx].pos_local);
                let nq = Vector3::from(resolved.patches[q_idx].normal_local).normalize();
                let rq_eq = resolved.patches[q_idx].radius_eq_m;
                let vec_pq = pq - pp;
                let r2 = vec_pq.norm_squared();
                let min_r2 = (rp_eq + rq_eq).powi(2).max(1e-6);
                if r2 <= 1e-10 {
                    continue;
                }
                let d_pq = vec_pq / r2.sqrt();
                let cos_p = np.dot(&d_pq);
                let cos_q = nq.dot(&(-d_pq));
                if cos_p <= 0.0 || cos_q <= 0.0 {
                    continue;
                }
                if !query_segment_visibility(SegmentClass::LedToPatch, pp, pq, &static_occluders)
                    .visible
                {
                    continue;
                }
                let f_pq = (cos_p * cos_q * resolved.patches[q_idx].area_m2)
                    / (std::f64::consts::PI * r2.max(min_r2));
                f_mat[p_idx * n_patches + q_idx] = f_pq;
                row_sum += f_pq;
            }
            if row_sum > 0.999 {
                let scale = 0.999 / row_sum;
                for q_idx in 0..n_patches {
                    f_mat[p_idx * n_patches + q_idx] *= scale;
                }
                row_sum = 0.999;
            }
            max_row_sum = max_row_sum.max(row_sum);
        }

        let mut iters = 0_usize;
        let mut max_res = 0.0_f64;
        for it in 0..cfg.radiosity.max_iters.clamp(1, 64) {
            iters = it + 1;
            max_res = 0.0;
            let mut next_b = e_patch.clone();
            for p_idx in 0..n_patches {
                let row = &f_mat[p_idx * n_patches..(p_idx + 1) * n_patches];
                for j in 0..n_ch {
                    let wl = resolved.channels[j].wavelength_nm;
                    let mut sum_fb = 0.0;
                    for (q_idx, &f_pq) in row.iter().enumerate() {
                        if f_pq > 0.0 {
                            let rho_q = resolved.patches[q_idx].material.reflectance_at(wl);
                            sum_fb +=
                                f_pq * rho_q * b_patch[q_idx][j] + f_pq * self_exitance[q_idx][j];
                        }
                    }
                    next_b[p_idx][j] += sum_fb;
                    max_res = max_res.max((next_b[p_idx][j] - b_patch[p_idx][j]).abs());
                }
            }
            b_patch = next_b;
            if max_res <= cfg.radiosity.tolerance {
                break;
            }
        }
        // Gain of the total patch source term (self-exitance + incident irradiance, area-weighted).
        let source_total = |b: &[Vec<f64>]| -> f64 {
            b.iter()
                .zip(&self_exitance)
                .zip(&resolved.patches)
                .map(|((b_row, s_row), patch)| {
                    let row_sum: f64 = b_row.iter().zip(s_row).map(|(b, s)| b + s).sum();
                    row_sum * patch.area_m2
                })
                .sum()
        };
        let e_sum = source_total(&e_patch);
        let b_sum = source_total(&b_patch);
        rad_stats = Some(RadiosityStats {
            iterations: iters,
            max_residual: max_res,
            bounce_gain_ratio: if e_sum > 1e-12 { b_sum / e_sum } else { 1.0 },
            max_form_factor_row_sum: max_row_sum,
        });
    }

    // 3. Patch emitted flux per unit drive, exitance (S + rho * B) times area, & channel spill
    let mut patch_flux = vec![vec![0.0_f64; n_ch]; n_patches];
    let n_sectors = design.sector_count();
    let mut sector_spill = vec![vec![0.0_f64; n_ch]; n_sectors];
    let mut total_emitted_unit = 0.0_f64;
    for (p_idx, patch) in resolved.patches.iter().enumerate() {
        let sec = patch.sector_idx.min(n_sectors - 1);
        for (j, ch) in resolved.channels.iter().enumerate() {
            let rho = patch.material.reflectance_at(ch.wavelength_nm);
            let flux = (self_exitance[p_idx][j] + rho * b_patch[p_idx][j]) * patch.area_m2;
            patch_flux[p_idx][j] = flux;
            sector_spill[sec][j] += flux;
            total_emitted_unit += flux;
        }
    }

    let total_input_opt: f64 = resolved
        .channels
        .iter()
        .map(|c| c.optical_w_per_unit_drive)
        .sum();
    let mean_optical_throughput = if total_input_opt > 1e-12 {
        total_emitted_unit / total_input_opt
    } else {
        0.0
    };

    // SVD of normalized patch_flux to compute effective rank & condition number
    let (effective_rank, condition_number) = if n_patches > 0 && n_ch > 0 {
        let mut mat = DMatrix::<f64>::zeros(n_patches, n_ch);
        for p in 0..n_patches {
            for j in 0..n_ch {
                mat[(p, j)] = patch_flux[p][j];
            }
        }
        let svd = mat.svd(false, false);
        let s = svd.singular_values;
        let s_max = s.iter().copied().fold(0.0_f64, f64::max);
        let s_min = s.iter().copied().fold(f64::INFINITY, f64::min);
        let s_sum: f64 = s.iter().sum();
        let eff_r = if s_sum > 1e-15 {
            let ent: f64 = s
                .iter()
                .filter(|&&v| v > 1e-15)
                .map(|&v| {
                    let p = v / s_sum;
                    -p * p.ln()
                })
                .sum();
            ent.exp()
        } else {
            0.0
        };
        let cond = if s_min > 1e-12 {
            (s_max / s_min).min(1e9)
        } else {
            1e9
        };
        (eff_r, cond)
    } else {
        (0.0, 1.0)
    };

    let channel_ids: Vec<String> = resolved
        .channels
        .iter()
        .map(|c| c.channel_id.clone())
        .collect();
    let channel_wavelengths_nm: Vec<f64> =
        resolved.channels.iter().map(|c| c.wavelength_nm).collect();
    let channel_opt_w_per_unit: Vec<f64> = resolved
        .channels
        .iter()
        .map(|c| c.optical_w_per_unit_drive)
        .collect();
    let channel_elec_w_per_unit: Vec<f64> = resolved
        .channels
        .iter()
        .map(|c| c.electrical_w_per_unit_drive)
        .collect();

    // 4. Build linear photoelectron rate rows across rigs, poses, cameras, and visible target samples.
    let nx = cfg.sample_grid_nx.clamp(2, 21);
    let ny = cfg.sample_grid_ny.clamp(2, 21);
    let mut rows = Vec::new();
    let mut d_white_rate = Vec::new();
    let mut d_black_rate = Vec::new();
    let mut s_rate = Vec::new();
    let mut d_white_direct_rate = Vec::new();
    let mut s_direct_rate = Vec::new();
    let mut ambient_white_rate = Vec::new();
    let mut ambient_black_rate = Vec::new();
    let mut dark_rate = Vec::new();
    let mut camera_full_well_e = Vec::new();
    let mut camera_gain_dn_per_e = Vec::new();
    let mut camera_read_noise_e = Vec::new();
    let mut occluded_target_samples = 0_usize;
    let mut pose_frames = Vec::new();

    let lighting = LightingContext::new(design, &resolved, &patch_flux, quad);

    for &(rig_in, pose_indices) in rigs {
        let (tw, th) = (
            rig_in.target.width_m.max(0.005),
            rig_in.target.height_m.max(0.005),
        );
        let mat = &rig_in.target.material;

        for &p_idx in pose_indices {
            let Some(np) = rig_in.poses.get(p_idx) else {
                continue;
            };
            let target_iso = np.pose.to_isometry();
            let n_world = (target_iso.rotation * Vector3::new(0.0, 0.0, -1.0)).normalize();
            let rig_iso = rig_in.rig.rig_se3_world.to_isometry();
            let pose_lighting = lighting.for_pose(rig_in, &np.pose, tw, th);
            let station_from_world = pose_lighting.station_from_world;
            pose_frames.push(pose_frame(
                rig_in,
                p_idx,
                &np.name,
                &(station_from_world * target_iso),
                &(station_from_world * rig_iso),
            ));

            // Per (camera, sample) rows in parallel, collected in the fixed camera / iy / ix
            // order: the result is identical to the sequential loop.
            let cams: Vec<RowCamera> = rig_in
                .rig
                .cameras
                .iter()
                .map(|cam| RowCamera::new(cam, &rig_in.rig.rig_se3_world))
                .collect();
            let tasks: Vec<(usize, usize, usize)> = (0..cams.len())
                .flat_map(|c| (0..ny).flat_map(move |iy| (0..nx).map(move |ix| (c, iy, ix))))
                .collect();
            let outcomes: Vec<SampleOutcome> = tasks
                .par_iter()
                .map_init(Vec::new, |node_buf, &(c, iy, ix)| {
                    let rc = &cams[c];
                    let cam = rc.cam;
                    let y_t = (((iy as f64) + 0.5) / (ny as f64) - 0.5) * th;
                    let x_t = (((ix as f64) + 0.5) / (nx as f64) - 0.5) * tw;
                    let p_world = target_iso.transform_point(&Point3::new(x_t, y_t, 0.0));
                    let to_cam = rc.origin - p_world;
                    if to_cam.dot(&n_world) <= 0.0 {
                        return SampleOutcome::Skip;
                    }
                    let Some([u, v]) = cam.project_world(
                        [p_world.x, p_world.y, p_world.z],
                        &rig_in.rig.rig_se3_world,
                    ) else {
                        return SampleOutcome::Skip;
                    };
                    if u < 2.0 || u > rc.w_px - 2.0 || v < 2.0 || v > rc.h_px - 2.0 {
                        return SampleOutcome::Skip;
                    }
                    if !query_segment_visibility(
                        SegmentClass::TargetToPupil,
                        p_world,
                        rc.pupil_world,
                        &pose_lighting.occluders,
                    )
                    .visible
                    {
                        return SampleOutcome::Occluded;
                    }

                    let dist_cam = to_cam.norm().max(1e-5);
                    let wo_world = to_cam / dist_cam;
                    let dir_cam = (rc.rot_inv * (-wo_world)).normalize();
                    let z_cam_m = (dir_cam.z * dist_cam).max(1e-3);
                    let cos_cam = dir_cam.z.clamp(0.0, 1.0);
                    let e_per_rad_wls: Vec<f64> = lighting
                        .wavelengths
                        .unique_nm
                        .iter()
                        .map(|&wl| {
                            rc.unit_cam
                                .electrons_per_unit_radiance(cos_cam, z_cam_m, wl)
                        })
                        .collect();
                    let rates = pose_lighting.sample_rates(
                        &SampleReceiver {
                            p_world,
                            n_world,
                            wo_world,
                            material: mat,
                            camera_pol: cam.polarizer,
                        },
                        &e_per_rad_wls,
                        node_buf,
                    );

                    // Ambient white & black electron rates per ms
                    let ambient = if cfg.ambient_w_m2 > 0.0 {
                        let rho_w = mat
                            .white_diffuse
                            .value
                            .sample(cfg.ambient_wavelength_nm)
                            .clamp(0.0, 1.0);
                        let rho_b = mat
                            .black_diffuse
                            .value
                            .sample(cfg.ambient_wavelength_nm)
                            .clamp(0.0, 1.0);
                        let pol_diff = match cam.polarizer {
                            PolarizationState::Unpolarized => 1.0,
                            PolarizationState::LinearVertical
                            | PolarizationState::LinearHorizontal => 0.5,
                        };
                        let cover_t = mat.cover_double_pass_transmittance(0.75, cos_cam.max(0.1));
                        let e_amb_unit = rc.unit_cam.electrons_per_unit_radiance(
                            cos_cam,
                            z_cam_m,
                            cfg.ambient_wavelength_nm,
                        ) * pol_diff
                            * cover_t
                            * cfg.ambient_w_m2
                            / std::f64::consts::PI;
                        (e_amb_unit * rho_w, e_amb_unit * rho_b)
                    } else {
                        (0.0, 0.0)
                    };
                    SampleOutcome::Row(Box::new(SampleRow {
                        target_xy_m: [x_t, y_t],
                        rates,
                        ambient,
                    }))
                })
                .collect();

            for (&(c, iy, ix), outcome) in tasks.iter().zip(outcomes) {
                let row = match outcome {
                    SampleOutcome::Skip => continue,
                    SampleOutcome::Occluded => {
                        occluded_target_samples += 1;
                        continue;
                    }
                    SampleOutcome::Row(row) => row,
                };
                let rc = &cams[c];
                rows.push(ResponseRowId {
                    rig_id: rig_in.id.clone(),
                    rig_priority: rig_in.priority,
                    pose_id: np.name.clone(),
                    pose_index: p_idx,
                    camera_id: rc.cam.id.clone(),
                    sample_index: iy * nx + ix,
                    sample_target_xy_m: row.target_xy_m,
                    is_feature_roi: true,
                });
                let SampleRow { rates, ambient, .. } = *row;
                d_white_rate.push(rates.d_white);
                d_black_rate.push(rates.d_black);
                s_rate.push(rates.specular);
                d_white_direct_rate.push(rates.d_white_direct);
                s_direct_rate.push(rates.specular_direct);
                ambient_white_rate.push(ambient.0);
                ambient_black_rate.push(ambient.1);
                dark_rate.push(rc.dark_per_ms);
                camera_full_well_e.push(rc.full_well_e);
                camera_gain_dn_per_e.push(rc.gain_dn_per_e);
                camera_read_noise_e.push(rc.read_noise_e);
            }
        }
    }

    let spill_summary = ChannelSpillSummary {
        channel_ids: channel_ids.clone(),
        sector_to_channel_flux: sector_spill,
        effective_rank,
        condition_number,
    };

    let transport = Arc::new(StationTransport {
        quadrature: quad,
        resolved_geom: resolved,
        linear_model: LinearResponseModel {
            design_id: design.id.clone(),
            cache_key,
            channel_ids,
            channel_wavelengths_nm,
            channel_opt_w_per_unit,
            channel_elec_w_per_unit,
            rows,
            d_white_rate,
            d_black_rate,
            s_rate,
            d_white_direct_rate,
            s_direct_rate,
            ambient_white_rate,
            ambient_black_rate,
            dark_rate,
            camera_full_well_e,
            camera_gain_dn_per_e,
            camera_read_noise_e,
            patch_flux_per_unit_drive_w: patch_flux,
            radiosity_stats: rad_stats,
            spill_summary,
            occluded_target_samples,
            mean_optical_throughput,
            pose_frames,
        },
    });

    if cfg.use_cache
        && let Ok(mut guard) = transport_cache().lock()
    {
        if guard.len() > 256 {
            guard.clear();
        }
        guard.insert(cache_key, Arc::clone(&transport));
    }
    transport
}

/// Camera-independent unit-drive irradiance on the target samples of one pose.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PoseIrradianceRows {
    pub pose_index: usize,
    pub pose_id: String,
    /// Target-frame sample coordinates (m), row-major (`iy * nx + ix`) on the same grid as the
    /// response rows of [`build_station_transport`].
    pub sample_target_xy_m: Vec<[f64; 2]>,
    /// Irradiance `E[sample][channel]` (W/m²) on the target front face at unit drive.
    pub e_w_m2: Vec<Vec<f64>>,
}

/// Unit-drive irradiance of every channel on every target sample (no camera culling) of the
/// poses `pose_indices` of `rig_in`, computed with the same emission nodes (near-field
/// refinement of `transport.quadrature`), `PatchToTarget` / `DirectLedToTarget` visibility and
/// patch flux as the response rows of `transport`. Grid sizes are clamped to `2..=21` like
/// [`TransportBuildConfig`].
pub fn evaluate_unit_irradiance_rows(
    design: &AnnularStationDesign,
    transport: &StationTransport,
    rig_in: &RigStationInput,
    pose_indices: &[usize],
    nx: usize,
    ny: usize,
) -> Vec<PoseIrradianceRows> {
    let (nx, ny) = (nx.clamp(2, 21), ny.clamp(2, 21));
    let resolved = &transport.resolved_geom;
    let patch_flux = &transport.linear_model.patch_flux_per_unit_drive_w;
    let n_ch = resolved.channels.len();
    let near_field = transport
        .quadrature
        .refinement_for(&design.family)
        .max_size_over_distance;
    let direct_channels = design.direct_led_channels(n_ch);
    let (tw, th) = (
        rig_in.target.width_m.max(0.005),
        rig_in.target.height_m.max(0.005),
    );
    let rig_iso = rig_in.rig.rig_se3_world.to_isometry();
    let mut node_buf = Vec::new();
    let mut out = Vec::with_capacity(pose_indices.len());
    for &p_idx in pose_indices {
        let Some(np) = rig_in.poses.get(p_idx) else {
            continue;
        };
        let target_iso = np.pose.to_isometry();
        let n_world = (target_iso.rotation * Vector3::new(0.0, 0.0, -1.0)).normalize();
        let mount_iso = design
            .mount
            .to_world_isometry(&rig_iso, &rig_in.rig.cameras, &target_iso)
            .unwrap_or(rig_iso);
        let station_from_world = mount_iso.inverse();
        let occluders = build_pose_occluders(
            design,
            resolved,
            &rig_in.rig,
            &np.pose,
            tw,
            th,
            &rig_in.tool,
        );
        let patch_normals: Vec<Vector3<f64>> = resolved
            .patches
            .iter()
            .map(|p| (mount_iso.rotation * Vector3::from(p.normal_local)).normalize())
            .collect();
        let mut rows = PoseIrradianceRows {
            pose_index: p_idx,
            pose_id: np.name.clone(),
            sample_target_xy_m: Vec::with_capacity(nx * ny),
            e_w_m2: Vec::with_capacity(nx * ny),
        };
        for iy in 0..ny {
            let y_t = (((iy as f64) + 0.5) / (ny as f64) - 0.5) * th;
            for ix in 0..nx {
                let x_t = (((ix as f64) + 0.5) / (nx as f64) - 0.5) * tw;
                let p_world = target_iso.transform_point(&Point3::new(x_t, y_t, 0.0));
                let mut e = vec![0.0_f64; n_ch];
                for (j, ch) in resolved.channels.iter().enumerate() {
                    if !direct_channels[j] {
                        continue;
                    }
                    let led = (
                        mount_iso.transform_point(&Point3::from(ch.position_local)),
                        (mount_iso.rotation * Vector3::from(ch.aim_local)).normalize(),
                    );
                    if let Some((_, _, e_inc)) =
                        led_incidence(ch, led, p_world, &n_world, &occluders)
                    {
                        e[j] += e_inc;
                    }
                }
                let receiver_local = station_from_world.transform_point(&p_world);
                for (patch_idx, patch) in resolved.patches.iter().enumerate() {
                    let flux = &patch_flux[patch_idx];
                    if !flux.iter().any(|&f| f > 0.0) {
                        continue;
                    }
                    emission_nodes(patch, &receiver_local, near_field, None, &mut node_buf);
                    let beam = patch_beam(patch);
                    for node in &node_buf {
                        if let Some(inc) = node_incidence(
                            node,
                            &mount_iso,
                            &patch_normals[patch_idx],
                            &beam,
                            p_world,
                            &n_world,
                            &occluders,
                        ) {
                            for (e_j, &f) in e.iter_mut().zip(flux) {
                                *e_j += inc.transfer * f;
                            }
                        }
                    }
                }
                rows.sample_target_xy_m.push([x_t, y_t]);
                rows.e_w_m2.push(e);
            }
        }
        out.push(rows);
    }
    out
}

/// Quadrature convergence sample at one patch resolution.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ConvergenceLevelReport {
    pub label: String,
    pub quadrature: QuadratureSpec,
    pub patch_count: usize,
    pub mean_diffuse_rate_e_ms: f64,
    pub p95_glare_rate_e_ms: f64,
    pub max_glare_rate_e_ms: f64,
}

/// Multi-resolution quadrature convergence report verifying monotonic stability of diffuse and glare signals.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct QuadratureConvergenceReport {
    pub levels: Vec<ConvergenceLevelReport>,
    pub diffuse_rel_delta_1_to_2: f64,
    pub diffuse_rel_delta_2_to_3: f64,
    pub glare_rel_delta_1_to_2: f64,
    pub glare_rel_delta_2_to_3: f64,
    pub converged_within_tolerance: bool,
}

/// Evaluate transport at three increasing patch resolutions (`coarse`, `medium`, `fine`) and
/// report successive relative differences for aggregate diffuse and nonzero glare signals.
///
/// When the design uses near-field and/or specular refinement, the levels also run at `2x`, `1x`
/// and `0.5x` its effective `size / distance` threshold and lobe fraction: refined leaves of
/// dyadic patch grids would otherwise coincide and hide the remaining quadrature error. Inactive
/// refinements keep the design's own setting at every level.
pub fn evaluate_quadrature_convergence(
    design: &AnnularStationDesign,
    rigs: &[(&RigStationInput, &[usize])],
    drives: &[f64],
    cfg: &TransportBuildConfig,
) -> QuadratureConvergenceReport {
    let refinement = design.quadrature.refinement_for(&design.family);
    let level = |base: QuadratureSpec, scale: f64| QuadratureSpec {
        near_field: refinement.max_size_over_distance.map_or(
            design.quadrature.near_field,
            |threshold| NearFieldRefinement::Enabled {
                max_size_over_distance: threshold * scale,
            },
        ),
        specular: refinement.specular_lobe_fraction.map_or(
            design.quadrature.specular,
            |lobe_fraction| SpecularRefinement::Enabled {
                lobe_fraction: lobe_fraction * scale,
            },
        ),
        ..base
    };
    let specs = [
        ("coarse", level(QuadratureSpec::coarse(), 2.0)),
        ("medium", level(QuadratureSpec::medium(), 1.0)),
        ("fine", level(QuadratureSpec::fine(), 0.5)),
    ];

    let mut levels = Vec::with_capacity(3);
    for (label, q) in specs {
        let mut no_cache_cfg = cfg.clone();
        no_cache_cfg.use_cache = false;
        let tr = build_station_transport(design, Some(q), rigs, &no_cache_cfg);
        let lm = &tr.linear_model;
        let n = lm.n_rows().max(1);
        let mut d_sum = 0.0_f64;
        let mut s_vals = Vec::with_capacity(lm.n_rows());
        for r in 0..lm.n_rows() {
            let (dw, _, sp, _, _) = lm.eval_row_electrons(r, drives, 1.0);
            d_sum += dw;
            s_vals.push(sp);
        }
        s_vals.sort_by(|a, b| a.total_cmp(b));
        let p95_glare = if s_vals.is_empty() {
            0.0
        } else {
            let idx = (((s_vals.len() - 1) as f64) * 0.95).round() as usize;
            s_vals[idx]
        };
        let max_glare = s_vals.last().copied().unwrap_or(0.0);
        levels.push(ConvergenceLevelReport {
            label: label.to_string(),
            quadrature: q,
            patch_count: tr.resolved_geom.patches.len(),
            mean_diffuse_rate_e_ms: d_sum / (n as f64),
            p95_glare_rate_e_ms: p95_glare,
            max_glare_rate_e_ms: max_glare,
        });
    }

    let rel_delta = |a: f64, b: f64| -> f64 {
        let denom = b.abs().max(1e-9);
        (b - a).abs() / denom
    };
    let d12 = rel_delta(
        levels[0].mean_diffuse_rate_e_ms,
        levels[1].mean_diffuse_rate_e_ms,
    );
    let d23 = rel_delta(
        levels[1].mean_diffuse_rate_e_ms,
        levels[2].mean_diffuse_rate_e_ms,
    );
    let g12 = rel_delta(levels[0].p95_glare_rate_e_ms, levels[1].p95_glare_rate_e_ms);
    let g23 = rel_delta(levels[1].p95_glare_rate_e_ms, levels[2].p95_glare_rate_e_ms);

    let g_ok = levels[2].p95_glare_rate_e_ms <= 1e-6 || g23 <= 0.05;
    QuadratureConvergenceReport {
        levels,
        diffuse_rel_delta_1_to_2: d12,
        diffuse_rel_delta_2_to_3: d23,
        glare_rel_delta_1_to_2: g12,
        glare_rel_delta_2_to_3: g23,
        converged_within_tolerance: d23 <= 0.02 && g_ok,
    }
}

/// Evaluate exact target-plane irradiance (`W/m^2`) from a [`StationTransport`] at arbitrary channel `drives`
/// using the exact same `PatchToTarget` & `DirectLedToTarget` visibility as [`LinearResponseModel`].
#[allow(clippy::too_many_arguments)]
pub fn evaluate_station_target_irradiance(
    design: &AnnularStationDesign,
    transport: &StationTransport,
    rig_se3_world: &Pose3,
    cameras: &[CameraSpec],
    target_pose: &Pose3,
    target_spec: &TargetSpec,
    tool: &ToolEnvelopeSpec,
    drives: &[f64],
    nx: usize,
    ny: usize,
) -> Vec<f64> {
    let rig = crate::camera::CameraRig {
        name: "eval".into(),
        rig_se3_world: *rig_se3_world,
        cameras: cameras.to_vec(),
    };
    let target_iso = target_pose.to_isometry();
    let n_world = (target_iso.rotation * Vector3::new(0.0, 0.0, -1.0)).normalize();
    let occluders = build_pose_occluders(
        design,
        &transport.resolved_geom,
        &rig,
        target_pose,
        target_spec.width_m,
        target_spec.height_m,
        tool,
    );
    let sources =
        transport.to_resolved_sources_for_pose(design, rig_se3_world, cameras, target_pose, drives);

    let mut out = vec![0.0_f64; nx * ny];
    for iy in 0..ny {
        let fy = ((iy as f64) + 0.5) / (ny as f64) - 0.5;
        for ix in 0..nx {
            let fx = ((ix as f64) + 0.5) / (nx as f64) - 0.5;
            let p_world = target_iso.transform_point(&Point3::new(
                fx * target_spec.width_m,
                fy * target_spec.height_m,
                0.0,
            ));
            let mut sum = 0.0;
            for src in &sources {
                sum += crate::radiometry::source_irradiance_at_with_occluders(
                    src,
                    p_world,
                    n_world,
                    &[],
                    &occluders,
                );
            }
            out[iy * nx + ix] = sum;
        }
    }
    out
}

/// Unit-drive radiance of every channel on an `nx × ny` node grid spanning the active area of
/// the target, toward camera `camera_index` of `rig_in` at pose `pose_index` (see
/// [`ChannelIlluminationMap`]). Every node is evaluated with the same emission nodes,
/// refinement, occluders, LED incidence and polarisation as the response rows of
/// [`build_station_transport`] (with unit camera response, i.e. in W m⁻² sr⁻¹); nodes facing away
/// from the camera are zero. Camera culling is left to the renderer.
///
/// # Errors
/// Unknown pose or camera index, or a grid smaller than `2 × 2`.
pub fn evaluate_channel_illumination_map(
    design: &AnnularStationDesign,
    transport: &StationTransport,
    rig_in: &RigStationInput,
    pose_index: usize,
    camera_index: usize,
    nx: usize,
    ny: usize,
) -> Result<ChannelIlluminationMap, CoreError> {
    let np = rig_in
        .poses
        .get(pose_index)
        .ok_or_else(|| CoreError::NotFound(format!("pose {pose_index} of rig `{}`", rig_in.id)))?;
    let cam = rig_in.rig.cameras.get(camera_index).ok_or_else(|| {
        CoreError::NotFound(format!("camera {camera_index} of rig `{}`", rig_in.id))
    })?;
    if nx < 2 || ny < 2 {
        return Err(CoreError::InvalidConfig(format!(
            "illumination map needs at least 2 x 2 nodes, got {nx} x {ny}"
        )));
    }
    let (tw, th) = (
        rig_in.target.width_m.max(0.005),
        rig_in.target.height_m.max(0.005),
    );
    let lighting = LightingContext::new(
        design,
        &transport.resolved_geom,
        &transport.linear_model.patch_flux_per_unit_drive_w,
        transport.quadrature,
    );
    let pose_lighting = lighting.for_pose(rig_in, &np.pose, tw, th);
    let target_iso = np.pose.to_isometry();
    let n_world = (target_iso.rotation * Vector3::new(0.0, 0.0, -1.0)).normalize();
    let cam_origin = Point3::from(
        cam.world_se3_cam(&rig_in.rig.rig_se3_world)
            .translation
            .vector,
    );
    let unit_response = vec![1.0; lighting.wavelengths.unique_nm.len()];
    let node_xy = |k: usize| {
        let f = |i: usize, n: usize| i as f64 / (n - 1) as f64 - 0.5;
        [f(k % nx, nx) * tw, f(k / nx, ny) * th]
    };
    let n_ch = transport.resolved_geom.channels.len();
    let rates: Vec<SampleRates> = (0..nx * ny)
        .into_par_iter()
        .map_init(Vec::new, |node_buf, k| {
            let [x, y] = node_xy(k);
            let p_world = target_iso.transform_point(&Point3::new(x, y, 0.0));
            let to_cam = cam_origin - p_world;
            if to_cam.dot(&n_world) <= 0.0 {
                let zeros = vec![0.0; n_ch];
                return SampleRates {
                    d_white: zeros.clone(),
                    d_black: zeros.clone(),
                    specular: zeros.clone(),
                    d_white_direct: zeros.clone(),
                    specular_direct: zeros,
                };
            }
            let receiver = SampleReceiver {
                p_world,
                n_world,
                wo_world: to_cam / to_cam.norm().max(1e-5),
                material: &rig_in.target.material,
                camera_pol: cam.polarizer,
            };
            pose_lighting.sample_rates(&receiver, &unit_response, node_buf)
        })
        .collect();
    let (mut white_diffuse, mut black_diffuse, mut specular) = (
        Vec::with_capacity(rates.len()),
        Vec::with_capacity(rates.len()),
        Vec::with_capacity(rates.len()),
    );
    for r in rates {
        white_diffuse.push(r.d_white);
        black_diffuse.push(r.d_black);
        specular.push(r.specular);
    }
    Ok(ChannelIlluminationMap {
        nx,
        ny,
        width_m: tw,
        height_m: th,
        wavelengths_nm: lighting.wavelengths.unique_nm.clone(),
        channel_wavelength: lighting.wavelengths.channel_to_unique.clone(),
        white_diffuse,
        black_diffuse,
        specular,
    })
}
