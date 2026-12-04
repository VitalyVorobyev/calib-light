use std::collections::hash_map::DefaultHasher;
use std::collections::{BTreeMap, HashMap};
use std::hash::{Hash, Hasher};
use std::sync::{Arc, Mutex, OnceLock};

use nalgebra::{DMatrix, Point3, Vector3};
use serde::{Deserialize, Serialize};

use crate::annular_geom::{
    AnnularStationDesign, QuadratureSpec, ResolvedStationGeometry, StationCandidateFamily,
    TransportMode,
};
use crate::camera::CameraSpec;
use crate::geometry::Pose3;
use crate::material::BrdfComponents;
use crate::scene::TargetSpec;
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
    /// Emitted optical power (`W`) per `(patch_idx, ch_idx)` at unit drive.
    pub patch_flux_per_unit_drive_w: Vec<Vec<f64>>,
    /// Wavelength (`nm`) associated with each channel.
    pub radiosity_stats: Option<RadiosityStats>,
    pub spill_summary: ChannelSpillSummary,
    /// Number of target samples rejected because `TargetToPupil` was occluded.
    pub occluded_target_samples: usize,
    /// Mean optical throughput `sum(emitted patch flux) / sum(channel input optical power)` at uniform unit drive.
    pub mean_optical_throughput: f64,
}

impl LinearResponseModel {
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
        let include_primary = matches!(
            design.family,
            StationCandidateFamily::DirectRingReference { .. }
        ) || design.transport_mode == TransportMode::PhysicalVisibility;

        if include_primary
            && design.transport_mode != TransportMode::LegacyBlockDirect
            && !matches!(
                design.family,
                StationCandidateFamily::DirectDiffusePanels { .. }
            )
        {
            for (j, ch) in self.resolved_geom.channels.iter().enumerate() {
                let d = drives.get(j).copied().unwrap_or(0.0).max(0.0);
                if d <= 1e-12 {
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
        let include_primary = matches!(
            design.family,
            StationCandidateFamily::DirectRingReference { .. }
        ) || (design.transport_mode == TransportMode::PhysicalVisibility
            && !matches!(
                design.family,
                StationCandidateFamily::DirectDiffusePanels { .. }
            ));

        if include_primary && design.transport_mode != TransportMode::LegacyBlockDirect {
            for (j, ch) in self.resolved_geom.channels.iter().enumerate() {
                let d = drives.get(j).copied().unwrap_or(0.0).max(0.0);
                if d <= 1e-12 {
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

    // 1. LED-to-patch irradiance matrix E[p][j] (W/m^2 per unit drive)
    let mut e_patch = vec![vec![0.0_f64; n_ch]; n_patches];
    let is_direct_panels = matches!(
        design.family,
        StationCandidateFamily::DirectDiffusePanels { .. }
    );

    if is_direct_panels {
        let trans = match design.family {
            StationCandidateFamily::DirectDiffusePanels { transmission, .. } => {
                transmission.clamp(0.05, 1.0)
            }
            _ => 0.78,
        };
        let mut sec_areas = BTreeMap::<usize, f64>::new();
        for p in &resolved.patches {
            *sec_areas.entry(p.sector_idx).or_insert(0.0) += p.area_m2;
        }
        for (p_idx, patch) in resolved.patches.iter().enumerate() {
            let sec_area = sec_areas
                .get(&patch.sector_idx)
                .copied()
                .unwrap_or(patch.area_m2)
                .max(1e-8);
            for (j, ch) in resolved.channels.iter().enumerate() {
                if ch.sector_idx == patch.sector_idx {
                    e_patch[p_idx][j] = trans * ch.optical_w_per_unit_drive / sec_area;
                }
            }
        }
    } else {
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
                if !query_segment_visibility(
                    SegmentClass::LedToPatch,
                    c_pos,
                    p_pos,
                    &static_occluders,
                )
                .visible
                {
                    continue;
                }
                e_patch[p_idx][j] =
                    ch.optical_w_per_unit_drive * ch.beam.normalized_intensity(cos_emit) * cos_inc
                        / r2;
            }
        }
    }

    // 2. Optional diffuse radiosity B = E + rho * F * B
    let mut b_patch = e_patch.clone();
    let mut rad_stats = None;
    if cfg.radiosity.enabled && n_patches > 0 && !is_direct_panels {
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
                            sum_fb += f_pq * rho_q * b_patch[q_idx][j];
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
        let e_sum: f64 = e_patch
            .iter()
            .enumerate()
            .map(|(p, r)| r.iter().sum::<f64>() * resolved.patches[p].area_m2)
            .sum();
        let b_sum: f64 = b_patch
            .iter()
            .enumerate()
            .map(|(p, r)| r.iter().sum::<f64>() * resolved.patches[p].area_m2)
            .sum();
        rad_stats = Some(RadiosityStats {
            iterations: iters,
            max_residual: max_res,
            bounce_gain_ratio: if e_sum > 1e-12 { b_sum / e_sum } else { 1.0 },
            max_form_factor_row_sum: max_row_sum,
        });
    }

    // 3. Patch emitted flux per unit drive & channel spill diagnostics
    let mut patch_flux = vec![vec![0.0_f64; n_ch]; n_patches];
    let n_sectors = design.led_array.n_sectors.max(1);
    let mut sector_spill = vec![vec![0.0_f64; n_ch]; n_sectors];
    let mut total_emitted_unit = 0.0_f64;
    for (p_idx, patch) in resolved.patches.iter().enumerate() {
        let sec = patch.sector_idx.min(n_sectors - 1);
        for (j, ch) in resolved.channels.iter().enumerate() {
            let rho = if patch.is_direct_panel {
                1.0
            } else {
                patch.material.reflectance_at(ch.wavelength_nm)
            };
            let flux = rho * b_patch[p_idx][j] * patch.area_m2;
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
    let mut occluded_target_samples = 0_usize;

    let include_direct = matches!(
        design.family,
        StationCandidateFamily::DirectRingReference { .. }
    ) || (design.transport_mode == TransportMode::PhysicalVisibility
        && !is_direct_panels);

    // Unique channel wavelengths for BRDF cache reuse
    let mut unique_wls: Vec<f64> = Vec::new();
    for &wl in &channel_wavelengths_nm {
        if !unique_wls.iter().any(|&w| (w - wl).abs() < 0.1) {
            unique_wls.push(wl);
        }
    }
    let ch_wl_idx: Vec<usize> = channel_wavelengths_nm
        .iter()
        .map(|&wl| {
            unique_wls
                .iter()
                .position(|&w| (w - wl).abs() < 0.1)
                .unwrap_or(0)
        })
        .collect();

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
            let mount_iso = design
                .mount
                .to_world_isometry(&rig_iso, &rig_in.rig.cameras, &target_iso)
                .unwrap_or(rig_iso);

            let pose_occluders = build_pose_occluders(
                design,
                &resolved,
                &rig_in.rig,
                &np.pose,
                tw,
                th,
                &rig_in.tool,
            );

            // World positions & normals of patches and LEDs for this pose
            let patch_world: Vec<(Point3<f64>, Vector3<f64>, f64)> = resolved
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

            let led_world: Vec<(Point3<f64>, Vector3<f64>)> = resolved
                .channels
                .iter()
                .map(|c| {
                    (
                        mount_iso.transform_point(&Point3::from(c.position_local)),
                        (mount_iso.rotation * Vector3::from(c.aim_local)).normalize(),
                    )
                })
                .collect();

            for cam in &rig_in.rig.cameras {
                let mut unit_cam = cam.clone();
                unit_cam.exposure_ms = 1.0; // exact per-ms electron rate
                let w_se3_cam = cam.world_se3_cam(&rig_in.rig.rig_se3_world);
                let cam_origin = Point3::from(w_se3_cam.translation.vector);
                let pupil_world = cam.entrance_pupil_world(&rig_in.rig.rig_se3_world);
                let cam_rot_inv = w_se3_cam.rotation.inverse();
                let w_px = f64::from(cam.width_px);
                let h_px = f64::from(cam.height_px);
                let dark_per_ms = cam.dark_current_e_s.value.max(0.0) * 1.0e-3;
                let fw = cam.full_well_e.value.max(1.0);
                let gain = cam.gain_dn_per_e.value.max(1.0e-9);

                for iy in 0..ny {
                    let fy = ((iy as f64) + 0.5) / (ny as f64) - 0.5;
                    let y_t = fy * th;
                    for ix in 0..nx {
                        let fx = ((ix as f64) + 0.5) / (nx as f64) - 0.5;
                        let x_t = fx * tw;
                        let p_world = target_iso.transform_point(&Point3::new(x_t, y_t, 0.0));
                        let to_cam = cam_origin - p_world;
                        if to_cam.dot(&n_world) <= 0.0 {
                            continue;
                        }
                        let Some([u, v]) = cam.project_world(
                            [p_world.x, p_world.y, p_world.z],
                            &rig_in.rig.rig_se3_world,
                        ) else {
                            continue;
                        };
                        if u < 2.0 || u > w_px - 2.0 || v < 2.0 || v > h_px - 2.0 {
                            continue;
                        }
                        if !query_segment_visibility(
                            SegmentClass::TargetToPupil,
                            p_world,
                            pupil_world,
                            &pose_occluders,
                        )
                        .visible
                        {
                            occluded_target_samples += 1;
                            continue;
                        }

                        let dist_cam = to_cam.norm().max(1e-5);
                        let wo_world = to_cam / dist_cam;
                        let dir_cam = (cam_rot_inv * (-wo_world)).normalize();
                        let z_cam_m = (dir_cam.z * dist_cam).max(1e-3);
                        let cos_cam = dir_cam.z.clamp(0.0, 1.0);
                        let e_per_rad_wls: Vec<f64> = unique_wls
                            .iter()
                            .map(|&wl| unit_cam.electrons_per_unit_radiance(cos_cam, z_cam_m, wl))
                            .collect();

                        let mut dw_row = vec![0.0_f64; n_ch];
                        let mut db_row = vec![0.0_f64; n_ch];
                        let mut s_row = vec![0.0_f64; n_ch];
                        let mut dw_dir_row = vec![0.0_f64; n_ch];
                        let mut s_dir_row = vec![0.0_f64; n_ch];

                        // Direct LED contributions (if enabled & unobstructed)
                        if include_direct {
                            for (j, ch) in resolved.channels.iter().enumerate() {
                                let (p_led, aim_led) = led_world[j];
                                let to_surf = p_world - p_led;
                                let r2 = to_surf.norm_squared();
                                if r2 <= 1e-10 {
                                    continue;
                                }
                                let r = r2.sqrt();
                                let d_out = to_surf / r;
                                let cos_emit = d_out.dot(&aim_led);
                                let wi = -d_out;
                                let cos_inc = n_world.dot(&wi);
                                if cos_emit <= 0.0 || cos_inc <= 0.0 {
                                    continue;
                                }
                                if !query_segment_visibility(
                                    SegmentClass::DirectLedToTarget,
                                    p_led,
                                    p_world,
                                    &pose_occluders,
                                )
                                .visible
                                {
                                    continue;
                                }
                                let e_inc = ch.optical_w_per_unit_drive
                                    * ch.beam.normalized_intensity(cos_emit)
                                    * cos_inc
                                    / r2;
                                let half_ang = ((ch.emitter_radius_mm.max(0.0) * 1e-3) / r).atan();
                                let BrdfComponents {
                                    diffuse_sr_inv: dw_b,
                                    specular_sr_inv: s_b,
                                } = mat.evaluate_brdf_with_source_angle(
                                    1.0,
                                    n_world,
                                    wi,
                                    wo_world,
                                    ch.wavelength_nm,
                                    ch.polarization,
                                    cam.polarizer,
                                    half_ang,
                                );
                                let BrdfComponents {
                                    diffuse_sr_inv: db_b,
                                    ..
                                } = mat.evaluate_brdf_with_source_angle(
                                    0.0,
                                    n_world,
                                    wi,
                                    wo_world,
                                    ch.wavelength_nm,
                                    ch.polarization,
                                    cam.polarizer,
                                    half_ang,
                                );
                                let scale = e_per_rad_wls[ch_wl_idx[j]] * e_inc;
                                dw_row[j] += scale * dw_b;
                                db_row[j] += scale * db_b;
                                s_row[j] += scale * s_b;
                                dw_dir_row[j] += scale * dw_b;
                                s_dir_row[j] += scale * s_b;
                            }
                        }

                        // Reflected patch contributions: compute BRDF kernel per (patch, unique_wl) once
                        for (p_idx, patch) in resolved.patches.iter().enumerate() {
                            let (p_patch, n_patch, r_eq) = patch_world[p_idx];
                            let to_surf = p_world - p_patch;
                            let r2 = to_surf.norm_squared();
                            if r2 <= 1e-10 {
                                continue;
                            }
                            let r = r2.sqrt();
                            let d_out = to_surf / r;
                            let cos_emit = d_out.dot(&n_patch);
                            let wi = -d_out;
                            let cos_inc = n_world.dot(&wi);
                            if cos_emit <= 0.0 || cos_inc <= 0.0 {
                                continue;
                            }
                            if !query_segment_visibility(
                                SegmentClass::PatchToTarget,
                                p_patch,
                                p_world,
                                &pose_occluders,
                            )
                            .visible
                            {
                                continue;
                            }
                            let beam = BeamProfile::CosinePower {
                                fwhm_deg: patch.material.scatter_fwhm_deg.clamp(30.0, 170.0),
                            };
                            let geom_transfer = beam.normalized_intensity(cos_emit) * cos_inc / r2;
                            if geom_transfer <= 0.0 {
                                continue;
                            }
                            let half_ang = (r_eq / r).atan();
                            let src_pol = if patch.is_direct_panel {
                                patch.material.output_polarizer
                            } else {
                                PolarizationState::Unpolarized
                            };

                            for (w_idx, &wl) in unique_wls.iter().enumerate() {
                                // Skip if no channel at this wavelength illuminates this patch
                                let any_flux =
                                    resolved.channels.iter().enumerate().any(|(j, _)| {
                                        ch_wl_idx[j] == w_idx && patch_flux[p_idx][j] > 1e-12
                                    });
                                if !any_flux {
                                    continue;
                                }
                                let BrdfComponents {
                                    diffuse_sr_inv: dw_b,
                                    specular_sr_inv: s_b,
                                } = mat.evaluate_brdf_with_source_angle(
                                    1.0,
                                    n_world,
                                    wi,
                                    wo_world,
                                    wl,
                                    src_pol,
                                    cam.polarizer,
                                    half_ang,
                                );
                                let BrdfComponents {
                                    diffuse_sr_inv: db_b,
                                    ..
                                } = mat.evaluate_brdf_with_source_angle(
                                    0.0,
                                    n_world,
                                    wi,
                                    wo_world,
                                    wl,
                                    src_pol,
                                    cam.polarizer,
                                    half_ang,
                                );
                                let k_base = e_per_rad_wls[w_idx] * geom_transfer;
                                let k_dw = k_base * dw_b;
                                let k_db = k_base * db_b;
                                let k_s = k_base * s_b;

                                for j in 0..n_ch {
                                    if ch_wl_idx[j] == w_idx {
                                        let flux = patch_flux[p_idx][j];
                                        if flux > 0.0 {
                                            dw_row[j] += k_dw * flux;
                                            db_row[j] += k_db * flux;
                                            s_row[j] += k_s * flux;
                                        }
                                    }
                                }
                            }
                        }

                        // Ambient white & black electron rates per ms
                        let (amb_w, amb_b) = if cfg.ambient_w_m2 > 0.0 {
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
                            let cover_t =
                                mat.cover_double_pass_transmittance(0.75, cos_cam.max(0.1));
                            let e_amb_unit = unit_cam.electrons_per_unit_radiance(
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

                        rows.push(ResponseRowId {
                            rig_id: rig_in.id.clone(),
                            rig_priority: rig_in.priority,
                            pose_id: np.name.clone(),
                            pose_index: p_idx,
                            camera_id: cam.id.clone(),
                            sample_index: iy * nx + ix,
                            sample_target_xy_m: [x_t, y_t],
                            is_feature_roi: true,
                        });
                        d_white_rate.push(dw_row);
                        d_black_rate.push(db_row);
                        s_rate.push(s_row);
                        d_white_direct_rate.push(dw_dir_row);
                        s_direct_rate.push(s_dir_row);
                        ambient_white_rate.push(amb_w);
                        ambient_black_rate.push(amb_b);
                        dark_rate.push(dark_per_ms);
                        camera_full_well_e.push(fw);
                        camera_gain_dn_per_e.push(gain);
                    }
                }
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
            patch_flux_per_unit_drive_w: patch_flux,
            radiosity_stats: rad_stats,
            spill_summary,
            occluded_target_samples,
            mean_optical_throughput,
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
pub fn evaluate_quadrature_convergence(
    design: &AnnularStationDesign,
    rigs: &[(&RigStationInput, &[usize])],
    drives: &[f64],
    cfg: &TransportBuildConfig,
) -> QuadratureConvergenceReport {
    let specs = [
        ("coarse", QuadratureSpec::coarse()),
        ("medium", QuadratureSpec::medium()),
        ("fine", QuadratureSpec::fine()),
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
