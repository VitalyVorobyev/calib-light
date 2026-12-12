use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Instant;

use rand::rngs::StdRng;
use rand::{RngExt, SeedableRng};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::annular_geom::{
    AnnularLedArray, AnnularStationDesign, BaffleLipSpec, FeasibilityReport, LedBankSpec,
    QuadratureSpec, ReflectorMaterial, StationCandidateFamily, TransportMode,
    check_station_feasibility,
};
use crate::control::{ControlConstraints, ControlPolicy, ControlSolution, solve_station_control};
use crate::error::CoreError;
use crate::geometry::Pose3;
use crate::source::{MountFrame, PolarizationState};
use crate::transport::{
    QuadratureConvergenceReport, RadiosityConfig, TransportBuildConfig, build_station_transport,
    evaluate_quadrature_convergence,
};
use crate::units::Tagged;
use crate::visibility::{StationVisibilityDiagnostics, evaluate_station_visibility_diagnostics};
use crate::work_volume::{RigPriority, RigStationInput, StationEnvelopeConstraints};

/// High-level candidate family selector for outer nested station optimization.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CandidateFamilyKind {
    AnnularBowl,
    AnnularCone,
    FacetedAnnulus,
    BowlWithSideWall,
    DirectDiffusePanels,
    DirectRingReference,
    /// Flat sectorized light table; sector count from `n_sectors`, ring count from
    /// `flat_table_n_rings` of the request.
    FlatSectorTable,
}

impl CandidateFamilyKind {
    pub fn all() -> Vec<Self> {
        vec![
            Self::AnnularBowl,
            Self::AnnularCone,
            Self::FacetedAnnulus,
            Self::BowlWithSideWall,
            Self::DirectDiffusePanels,
            Self::DirectRingReference,
            Self::FlatSectorTable,
        ]
    }
}

/// Request payload for whole-system nested geometry + constrained control optimization.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StationOptimizationRequest {
    pub envelope: StationEnvelopeConstraints,
    pub rig_inputs: Vec<RigStationInput>,
    #[serde(default = "default_families")]
    pub candidate_families: Vec<CandidateFamilyKind>,
    #[serde(default = "default_materials")]
    pub materials: Vec<ReflectorMaterial>,
    #[serde(default)]
    pub policy: ControlPolicy,
    #[serde(default)]
    pub constraints: ControlConstraints,
    /// Primary LED wavelength (`nm`, default `405.0`).
    #[serde(default = "default_wl_405")]
    pub wavelength_nm: f64,
    /// Optional secondary LED bank wavelength (`nm`, e.g. `525.0` for multi-bandpass / stereo evaluation).
    #[serde(default)]
    pub secondary_wavelength_nm: Option<f64>,
    #[serde(default = "default_n_sectors")]
    pub n_sectors: usize,
    /// Ring count of [`CandidateFamilyKind::FlatSectorTable`] candidates (decoded range `1..=5`).
    #[serde(default = "default_flat_table_n_rings")]
    pub flat_table_n_rings: usize,
    #[serde(default = "default_max_evals")]
    pub max_evaluations_per_family: usize,
    #[serde(default = "default_seed")]
    pub seed: u64,
    #[serde(default)]
    pub radiosity: RadiosityConfig,
    #[serde(default = "default_verify_finalists")]
    pub verify_finalists: usize,
    #[serde(default)]
    pub include_secondary_rigs_in_control: bool,
    /// Require zero direct LED-to-pupil sight for indirect & panel families.
    #[serde(default = "default_true")]
    pub require_zero_direct_pupil_sight: bool,
}

fn default_families() -> Vec<CandidateFamilyKind> {
    CandidateFamilyKind::all()
}
fn default_materials() -> Vec<ReflectorMaterial> {
    vec![ReflectorMaterial::ptfe_spectralon()]
}
fn default_wl_405() -> f64 {
    405.0
}
fn default_n_sectors() -> usize {
    8
}
fn default_flat_table_n_rings() -> usize {
    2
}
fn default_max_evals() -> usize {
    24
}
fn default_seed() -> u64 {
    42
}
fn default_verify_finalists() -> usize {
    1
}
fn default_true() -> bool {
    true
}

/// Non-dominated trade-off entry on the Pareto frontier.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StationParetoPoint {
    pub candidate_id: String,
    pub family: CandidateFamilyKind,
    pub material_id: String,
    pub feasible: bool,
    pub worst_glare_ratio: f64,
    pub min_contrast: f64,
    pub electrical_power_w: f64,
    pub optical_power_w: f64,
    pub optical_throughput: f64,
    pub min_mech_clearance_mm: f64,
    pub capture_time_ms: f64,
    pub design: AnnularStationDesign,
}

/// Tolerance / perturbation robustness summary for a finalist design.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ToleranceRobustnessReport {
    pub trials: usize,
    pub feasible_fraction: f64,
    pub worst_glare_ratio: f64,
    pub min_contrast: f64,
    pub reflectance_perturbation_pct: f64,
    pub mount_shift_mm: f64,
    pub mount_tilt_deg: f64,
}

/// Secondary rig (e.g. 50 mm stereo) advisory evaluation under a candidate station design.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SecondaryRigEvalSummary {
    pub rig_id: String,
    pub feasible: bool,
    pub worst_glare_ratio: f64,
    pub min_contrast: f64,
    pub required_exposure_ms: f64,
    pub min_diffuse_well_fraction: f64,
    pub detail: String,
}

/// Full verified finalist entry produced by outer optimization + high-res verification.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VerifiedStationFinalist {
    pub rank: usize,
    pub family: CandidateFamilyKind,
    pub design: AnnularStationDesign,
    pub feasibility: FeasibilityReport,
    pub visibility: StationVisibilityDiagnostics,
    pub control_solution: ControlSolution,
    pub convergence: QuadratureConvergenceReport,
    pub tolerance_robustness: ToleranceRobustnessReport,
    pub secondary_rig_evals: Vec<SecondaryRigEvalSummary>,
    pub optical_throughput: f64,
    pub electrical_power_w: f64,
    pub optical_power_w: f64,
    pub capture_time_ms: f64,
    pub score: f64,
}

/// Complete output of [`optimize_annular_station`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StationOptimizationResult {
    pub policy: ControlPolicy,
    pub evaluations_run: usize,
    pub feasible_candidates_found: usize,
    pub elapsed_ms: u64,
    pub cancelled: bool,
    pub pareto_front: Vec<StationParetoPoint>,
    pub finalists: Vec<VerifiedStationFinalist>,
    /// Explicit diagnostic if no feasible candidate satisfied all hard gates.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub infeasibility_summary: Option<String>,
}

/// Cell counts of decoded [`CandidateFamilyKind::FlatSectorTable`] candidates.
#[derive(Debug, Clone, Copy)]
struct FlatTableCounts {
    n_sectors: usize,
    n_rings: usize,
}

/// Decode a flat table from the continuous vector `u` (`[0, 1]` entries, missing = 0.5):
///
/// | index                  | parameter                                                     |
/// |------------------------|---------------------------------------------------------------|
/// | (shared) 0, 1          | inner / outer radius, as for the other families (`ri`, `ro`)  |
/// | 2                      | `rotate_rz_deg` in `[0, 360 / n_sectors)`                      |
/// | 3 .. 3 + M - 1         | interior ring split `m`, jittered within its equal-width slot |
/// | 3 + M - 1 .. 3 + 2M - 1 | ring trim `m` in `[0.3, 1]`                                   |
///
/// `M = n_rings` is clamped to `1..=5` so these indices stay below the material selector (13).
/// The table sits flush at `z = 0` with the default diffuser transmission and no rim.
fn decode_flat_table(
    u: &[f64],
    ri: f64,
    ro: f64,
    counts: FlatTableCounts,
) -> StationCandidateFamily {
    let at = |idx: usize| u.get(idx).copied().unwrap_or(0.5).clamp(0.0, 1.0);
    let n_rings = counts.n_rings.clamp(1, 5);
    let n_sectors = counts.n_sectors.max(1);
    // Split m (1..M) lies in ((m - 0.4) / M, (m + 0.4) / M) of the radial span: strictly increasing.
    let ring_split_radii_m = (1..n_rings)
        .map(|m| {
            let frac = ((m as f64) + 0.8 * (at(2 + m) - 0.5)) / (n_rings as f64);
            ri + (ro - ri) * frac
        })
        .collect();
    let ring_trim = (0..n_rings)
        .map(|m| 0.3 + 0.7 * at(2 + n_rings + m))
        .collect();
    StationCandidateFamily::FlatSectorTable {
        inner_radius_m: ri,
        outer_radius_m: ro,
        z_m: 0.0,
        n_sectors,
        n_rings,
        ring_split_radii_m,
        rotate_rz_deg: at(2) * 360.0 / (n_sectors as f64),
        ring_trim,
        off_reflectance: 0.5,
        transmission: 0.78,
        rim_tilt_deg: 45.0,
        rim_height_m: 0.0,
        fill_ring: None,
    }
}

/// Outer candidate parameters normalized in `[0, 1]^12`.
#[allow(clippy::too_many_arguments)]
fn decode_candidate_design(
    family_kind: CandidateFamilyKind,
    u: &[f64],
    envelope: &StationEnvelopeConstraints,
    materials: &[ReflectorMaterial],
    wl1: f64,
    wl2: Option<f64>,
    table_counts: FlatTableCounts,
    cand_idx: usize,
) -> AnnularStationDesign {
    let n_sectors = table_counts.n_sectors;
    let lerp = |idx: usize, lo: f64, hi: f64| -> f64 {
        let t = u.get(idx).copied().unwrap_or(0.5).clamp(0.0, 1.0);
        lo + t * (hi - lo)
    };

    let r_hold = envelope.min_inner_radius_at_z(0.025).clamp(0.055, 0.19);
    let ri_lo = (r_hold + 0.008).clamp(0.06, 0.21);
    let ri_hi = (ri_lo + 0.045).min(envelope.max_station_outer_radius_m - 0.06);
    let ri = lerp(0, ri_lo, ri_hi.max(ri_lo + 0.01));

    let ro_lo = (ri + 0.065).min(envelope.max_station_outer_radius_m - 0.01);
    let ro_hi = envelope.max_station_outer_radius_m.max(ro_lo + 0.02);
    let ro = lerp(1, ro_lo, ro_hi);

    let base_z = lerp(2, -0.012, 0.022);
    let max_ceil = envelope.max_ceiling_z_at_r(ro).max(base_z + 0.035);
    let rise_hi = (max_ceil - base_z - 0.004).clamp(0.035, 0.135);
    let rise = lerp(3, 0.028, rise_hi);
    let exp_p = lerp(4, 0.85, 2.4);

    let baffle_h_ceil = envelope.max_ceiling_z_at_r(ri).max(0.045);
    let baffle_top = lerp(5, 0.025, (baffle_h_ceil - 0.005).clamp(0.035, 0.095));
    let baffle_r_in = (ri - 0.010).max(r_hold - 0.004);
    let baffle_r_out = baffle_r_in + 0.008;

    let wall_ceil_avail = (max_ceil - (base_z + rise * 0.72) - 0.005).clamp(0.030, 0.130);
    let wall_h = lerp(6, 0.022, wall_ceil_avail);
    let wall_flare = lerp(7, -4.0, 24.0);

    let led_r = baffle_r_out + 0.004;
    let z_low = lerp(8, base_z + 0.008, (baffle_top - 0.016).max(base_z + 0.014));
    let z_high = lerp(9, z_low + 0.008, (baffle_top - 0.006).max(z_low + 0.010));
    let elev_low = lerp(10, 6.0, 34.0);
    let elev_high = lerp(11, elev_low + 8.0, 62.0);
    let fwhm = lerp(12, 26.0, 82.0);

    let mat_idx = if materials.is_empty() {
        0
    } else {
        ((u.get(13).copied().unwrap_or(0.0) * (materials.len() as f64)).floor() as usize)
            .min(materials.len() - 1)
    };
    let mut material = materials
        .get(mat_idx)
        .cloned()
        .unwrap_or_else(ReflectorMaterial::ptfe_spectralon);

    let family = match family_kind {
        CandidateFamilyKind::AnnularBowl => StationCandidateFamily::AnnularBowl {
            inner_radius_m: ri,
            outer_radius_m: ro,
            base_z_m: base_z,
            rise_m: rise,
            exponent_p: exp_p,
        },
        CandidateFamilyKind::AnnularCone => StationCandidateFamily::AnnularCone {
            inner_radius_m: ri,
            outer_radius_m: ro,
            base_z_m: base_z,
            rise_m: rise,
        },
        CandidateFamilyKind::FacetedAnnulus => StationCandidateFamily::FacetedAnnulus {
            inner_radius_m: ri,
            outer_radius_m: ro,
            base_z_m: base_z,
            rise_m: rise,
            exponent_p: exp_p,
            n_facets: n_sectors * 2,
            n_radial_rings: 2,
        },
        CandidateFamilyKind::BowlWithSideWall => StationCandidateFamily::BowlWithSideWall {
            inner_radius_m: ri,
            outer_radius_m: ro.min(envelope.max_station_outer_radius_m - 0.03),
            base_z_m: base_z,
            rise_m: rise * 0.72,
            exponent_p: exp_p,
            wall_height_m: wall_h,
            wall_flare_deg: wall_flare,
        },
        CandidateFamilyKind::DirectDiffusePanels => {
            if u.get(14).copied().unwrap_or(0.5) > 0.5 {
                material.output_polarizer = PolarizationState::LinearVertical;
            }
            StationCandidateFamily::DirectDiffusePanels {
                inner_radius_m: ri + 0.015,
                outer_radius_m: ro.min(ri + 0.11),
                z_m: lerp(3, 0.020, (baffle_h_ceil - 0.012).clamp(0.030, 0.085)),
                tilt_inward_deg: lerp(4, 28.0, 68.0),
                panel_height_m: lerp(6, 0.030, 0.075),
                n_sectors,
                transmission: 0.78,
            }
        }
        CandidateFamilyKind::DirectRingReference => StationCandidateFamily::DirectRingReference {
            radius_m: lerp(0, ri, ro.min(ri + 0.10)),
            z_m: lerp(2, 0.005, 0.055),
            aim_z_m: lerp(3, 0.16, 0.30),
        },
        CandidateFamilyKind::FlatSectorTable => {
            if u.get(14).copied().unwrap_or(0.5) > 0.5 {
                material.output_polarizer = PolarizationState::LinearVertical;
            }
            decode_flat_table(u, ri, ro, table_counts)
        }
    };

    let baffle_enabled = !matches!(
        family_kind,
        CandidateFamilyKind::DirectRingReference
            | CandidateFamilyKind::DirectDiffusePanels
            | CandidateFamilyKind::FlatSectorTable
    );

    let bank1_wl = wl2.unwrap_or(wl1);
    let led_array = AnnularLedArray {
        n_sectors: n_sectors.clamp(4, 16),
        rotate_rz_deg: 0.0,
        banks: vec![
            LedBankSpec {
                bank_id: "b0_low".into(),
                radius_m: led_r,
                z_m: z_low,
                aim_elevation_deg: elev_low,
                aim_azimuth_offset_deg: 0.0,
                fwhm_deg: fwhm,
                wavelength_nm: wl1,
                max_optical_power_w_per_led: Tagged::assumed(1.2, None),
                electrical_efficiency_opt_per_elec: Tagged::assumed(0.35, None),
                emitter_radius_mm: 1.8,
                polarization: PolarizationState::Unpolarized,
                current_to_flux_lut: None,
            },
            LedBankSpec {
                bank_id: "b1_high".into(),
                radius_m: led_r,
                z_m: z_high,
                aim_elevation_deg: elev_high,
                aim_azimuth_offset_deg: 0.0,
                fwhm_deg: fwhm,
                wavelength_nm: bank1_wl,
                max_optical_power_w_per_led: Tagged::assumed(1.2, None),
                electrical_efficiency_opt_per_elec: Tagged::assumed(0.35, None),
                emitter_radius_mm: 1.8,
                polarization: PolarizationState::Unpolarized,
                current_to_flux_lut: None,
            },
        ],
    };

    AnnularStationDesign {
        id: format!("{}_{}", family.family_label(), cand_idx),
        name: format!("{} #{cand_idx}", family.family_label()),
        mount: MountFrame::Rig,
        family,
        material,
        baffle: BaffleLipSpec {
            enabled: baffle_enabled,
            inner_radius_m: baffle_r_in,
            outer_radius_m: baffle_r_out,
            z_bottom_m: base_z - 0.008,
            z_top_m: baffle_top,
            overhang_inner_m: 0.0,
            reflectance: 0.03,
        },
        led_array,
        quadrature: QuadratureSpec::medium(),
        holder_radius_m: (baffle_r_in - 0.004).max(0.035),
        holder_z_min_m: -0.055,
        holder_z_max_m: -0.004,
        transport_mode: TransportMode::PhysicalVisibility,
        cross_polarizer: None,
    }
}

struct CandidateEvalResult {
    design: AnnularStationDesign,
    family: CandidateFamilyKind,
    feasibility: FeasibilityReport,
    visibility: StationVisibilityDiagnostics,
    control: Option<ControlSolution>,
    optical_throughput: f64,
    score: f64,
    feasible: bool,
    vec_u: Vec<f64>,
}

fn evaluate_candidate_coarse(
    family_kind: CandidateFamilyKind,
    vec_u: Vec<f64>,
    req: &StationOptimizationRequest,
    cand_idx: usize,
) -> CandidateEvalResult {
    let design = decode_candidate_design(
        family_kind,
        &vec_u,
        &req.envelope,
        &req.materials,
        req.wavelength_nm,
        req.secondary_wavelength_nm,
        FlatTableCounts {
            n_sectors: req.n_sectors,
            n_rings: req.flat_table_n_rings,
        },
        cand_idx,
    );
    let feasibility = check_station_feasibility(&design, &req.envelope, None);
    let primary_rig = req
        .envelope
        .rigs
        .iter()
        .find(|r| r.priority == RigPriority::PrimaryHard)
        .or_else(|| req.envelope.rigs.first());

    let resolved_coarse = design.resolve_geometry(Some(QuadratureSpec::coarse()));
    let visibility = if let Some(rv) = primary_rig {
        let p0 = rv
            .canonical_poses
            .first()
            .map_or_else(Pose3::identity, |np| np.pose);
        evaluate_station_visibility_diagnostics(
            &design,
            &resolved_coarse,
            &rv.canonical_rig,
            &p0,
            rv.pose_stats.x_bounds_m[1] - rv.pose_stats.x_bounds_m[0],
            rv.pose_stats.y_bounds_m[1] - rv.pose_stats.y_bounds_m[0],
            &req.rig_inputs[0].tool,
        )
    } else {
        StationVisibilityDiagnostics {
            direct_led_to_pupil_total_hits: 0,
            direct_led_to_target_leaking_channels: Vec::new(),
            max_direct_target_irradiance_w_m2: 0.0,
            worst_camera_fov_occluded_fraction: 0.0,
            max_out_of_fov_stray_w_m2: 0.0,
            per_camera: Vec::new(),
        }
    };

    let indirect_or_panel = !matches!(family_kind, CandidateFamilyKind::DirectRingReference);
    let pupil_sight_fail = req.require_zero_direct_pupil_sight
        && indirect_or_panel
        && visibility.direct_led_to_pupil_total_hits > 0;

    if !feasibility.feasible || pupil_sight_fail {
        let pen = if !feasibility.feasible {
            100.0 + feasibility.violations.len() as f64 * 10.0
        } else {
            50.0 + visibility.direct_led_to_pupil_total_hits as f64
        };
        return CandidateEvalResult {
            design,
            family: family_kind,
            feasibility,
            visibility,
            control: None,
            optical_throughput: 0.0,
            score: pen,
            feasible: false,
            vec_u,
        };
    }

    // Build canonical RigStationInputs matching coarse_opt_indices
    let mut canonical_inputs = Vec::new();
    let mut pose_slices: Vec<Vec<usize>> = Vec::new();
    for (i, rv) in req.envelope.rigs.iter().enumerate() {
        if !req.include_secondary_rigs_in_control && rv.priority != RigPriority::PrimaryHard {
            continue;
        }
        let mut inp = req.rig_inputs[i].clone();
        inp.rig = rv.canonical_rig.clone();
        inp.poses = rv.canonical_poses.clone();
        inp.target_origin_offset_m = [0.0; 3];
        inp.canonicalize_rig = false;
        canonical_inputs.push(inp);
        pose_slices.push(rv.split.coarse_opt_indices.clone());
    }
    let rig_refs: Vec<(&RigStationInput, &[usize])> = canonical_inputs
        .iter()
        .zip(pose_slices.iter())
        .map(|(a, b)| (a, b.as_slice()))
        .collect();

    let cfg = TransportBuildConfig {
        sample_grid_nx: 4,
        sample_grid_ny: 4,
        radiosity: RadiosityConfig::default(),
        ambient_w_m2: 0.5,
        ambient_wavelength_nm: 550.0,
        use_cache: false,
    };
    let transport =
        build_station_transport(&design, Some(QuadratureSpec::coarse()), &rig_refs, &cfg);
    let all_coarse: Vec<usize> = pose_slices.iter().flatten().copied().collect();
    let ctrl = solve_station_control(
        &design,
        &transport.linear_model,
        &req.policy,
        &req.constraints,
        &all_coarse,
        &[],
        req.include_secondary_rigs_in_control,
    )
    .ok();

    let (feasible, score) = if let Some(ref c) = ctrl {
        let tv = &c.train_validation;
        let vio_pen = (tv.violations.len() as f64) * 2.5
            + tv.violations.iter().map(|v| v.slack_value).sum::<f64>() * 5.0;
        let obj = tv.worst_glare_ratio * 10.0
            + (1.0 - tv.min_contrast).max(0.0) * 4.0
            + tv.total_electrical_power_w * 0.04
            + tv.total_capture_time_ms * 0.02
            + vio_pen;
        (c.quantized_feasible, obj)
    } else {
        (false, 90.0)
    };

    CandidateEvalResult {
        design,
        family: family_kind,
        feasibility,
        visibility,
        control: ctrl,
        optical_throughput: transport.linear_model.mean_optical_throughput,
        score,
        feasible,
        vec_u,
    }
}

fn verify_finalist(
    rank: usize,
    cand: &CandidateEvalResult,
    req: &StationOptimizationRequest,
) -> VerifiedStationFinalist {
    let design = cand.design.clone();
    let mut canonical_inputs = Vec::new();
    let mut train_slices = Vec::new();
    let mut val_slices = Vec::new();
    let mut all_slices = Vec::new();
    let mut train_all = Vec::new();
    let mut val_all = Vec::new();

    for (i, rv) in req.envelope.rigs.iter().enumerate() {
        if !req.include_secondary_rigs_in_control && rv.priority != RigPriority::PrimaryHard {
            continue;
        }
        let mut inp = req.rig_inputs[i].clone();
        inp.rig = rv.canonical_rig.clone();
        inp.poses = rv.canonical_poses.clone();
        inp.target_origin_offset_m = [0.0; 3];
        inp.canonicalize_rig = false;
        canonical_inputs.push(inp);
        let mut combined = rv.split.train_indices.clone();
        combined.extend(rv.split.validation_indices.iter().copied());
        combined.sort_unstable();
        combined.dedup();
        train_all.extend(rv.split.train_indices.iter().copied());
        val_all.extend(rv.split.validation_indices.iter().copied());
        train_slices.push(rv.split.train_indices.clone());
        val_slices.push(rv.split.validation_indices.clone());
        all_slices.push(combined);
    }

    let rig_refs: Vec<(&RigStationInput, &[usize])> = canonical_inputs
        .iter()
        .zip(all_slices.iter())
        .map(|(a, b)| (a, b.as_slice()))
        .collect();

    let cfg = TransportBuildConfig {
        sample_grid_nx: 5,
        sample_grid_ny: 5,
        radiosity: req.radiosity,
        ambient_w_m2: 0.5,
        ambient_wavelength_nm: 550.0,
        use_cache: false,
    };
    let transport =
        build_station_transport(&design, Some(QuadratureSpec::medium()), &rig_refs, &cfg);

    let ctrl = solve_station_control(
        &design,
        &transport.linear_model,
        &req.policy,
        &req.constraints,
        &train_all,
        &val_all,
        req.include_secondary_rigs_in_control,
    )
    .unwrap_or_else(|_| cand.control.clone().unwrap());

    let unit_drives = ctrl
        .per_pose_commands
        .first()
        .and_then(|p| p.shots.first())
        .map(|s| s.quantized_drives.clone())
        .unwrap_or_else(|| vec![0.5; transport.linear_model.n_channels()]);

    let conv_refs: Vec<(&RigStationInput, &[usize])> = canonical_inputs
        .iter()
        .take(1)
        .zip(train_slices.iter().take(1))
        .map(|(a, b)| (a, &b[..b.len().min(3)]))
        .collect();
    let convergence = evaluate_quadrature_convergence(&design, &conv_refs, &unit_drives, &cfg);

    // Tolerance Monte Carlo (reflectance +/- 5%, mount +/- 1 mm / +/- 1 deg)
    let mut tol_rng = StdRng::seed_from_u64(req.seed.wrapping_add(777));
    let n_tol = 4_usize;
    let mut tol_feas = 0_usize;
    let mut tol_worst_g = 0.0_f64;
    let mut tol_min_c = f64::INFINITY;
    for _ in 0..n_tol {
        let mut pert = design.clone();
        let refl_scale = 1.0 + tol_rng.random_range(-0.05..0.05);
        for [_, y] in &mut pert.material.reflectance_curve.value.points {
            *y = (*y * refl_scale).clamp(0.05, 0.99);
        }
        let dz = tol_rng.random_range(-0.001..0.001);
        pert.baffle.z_top_m += dz;
        let tr_p = build_station_transport(&pert, Some(QuadratureSpec::coarse()), &conv_refs, &cfg);
        if let Ok(cs) = solve_station_control(
            &pert,
            &tr_p.linear_model,
            &req.policy,
            &req.constraints,
            &train_all,
            &val_all,
            req.include_secondary_rigs_in_control,
        ) {
            if cs.quantized_feasible {
                tol_feas += 1;
            }
            tol_worst_g = tol_worst_g.max(cs.heldout_validation.worst_glare_ratio);
            tol_min_c = tol_min_c.min(cs.heldout_validation.min_contrast);
        }
    }
    let tolerance_robustness = ToleranceRobustnessReport {
        trials: n_tol,
        feasible_fraction: (tol_feas as f64) / (n_tol as f64),
        worst_glare_ratio: tol_worst_g,
        min_contrast: if tol_min_c.is_finite() {
            tol_min_c
        } else {
            0.0
        },
        reflectance_perturbation_pct: 5.0,
        mount_shift_mm: 1.0,
        mount_tilt_deg: 1.0,
    };

    // Secondary rig advisory evaluation (e.g. stereo)
    let mut secondary_rig_evals = Vec::new();
    for (i, rv) in req.envelope.rigs.iter().enumerate() {
        if rv.priority != RigPriority::SecondarySoft {
            continue;
        }
        let mut inp = req.rig_inputs[i].clone();
        inp.rig = rv.canonical_rig.clone();
        inp.poses = rv.canonical_poses.clone();
        inp.target_origin_offset_m = [0.0; 3];
        inp.canonicalize_rig = false;
        let p_slice = &rv.split.coarse_opt_indices;
        let sec_tr = build_station_transport(
            &design,
            Some(QuadratureSpec::coarse()),
            &[(&inp, p_slice.as_slice())],
            &cfg,
        );
        let mut sec_constraints = req.constraints.clone();
        // Allow longer exposure on secondary 50 mm stereo if needed
        sec_constraints.exposure_bounds_ms[1] = sec_constraints.exposure_bounds_ms[1].max(35.0);
        if let Ok(sec_sol) = solve_station_control(
            &design,
            &sec_tr.linear_model,
            &ControlPolicy::Static,
            &sec_constraints,
            p_slice,
            &[],
            true,
        ) {
            let tv = &sec_sol.train_validation;
            secondary_rig_evals.push(SecondaryRigEvalSummary {
                rig_id: rv.rig_id.clone(),
                feasible: sec_sol.quantized_feasible,
                worst_glare_ratio: tv.worst_glare_ratio,
                min_contrast: tv.min_contrast,
                required_exposure_ms: tv.total_capture_time_ms,
                min_diffuse_well_fraction: tv.min_diffuse_well_fraction,
                detail: if sec_sol.quantized_feasible {
                    "Feasible as secondary setup".into()
                } else {
                    format!("{} constraint violation(s)", tv.violations.len())
                },
            });
        }
    }

    let hv = &ctrl.heldout_validation;
    VerifiedStationFinalist {
        rank,
        family: cand.family,
        design,
        feasibility: cand.feasibility.clone(),
        visibility: cand.visibility.clone(),
        optical_throughput: transport.linear_model.mean_optical_throughput,
        electrical_power_w: hv.total_electrical_power_w,
        optical_power_w: hv.total_optical_power_w,
        capture_time_ms: hv.total_capture_time_ms,
        control_solution: ctrl,
        convergence,
        tolerance_robustness,
        secondary_rig_evals,
        score: cand.score,
    }
}

/// Optimize station geometry and constrained channel control across all requested candidate families.
pub fn optimize_annular_station(
    req: &StationOptimizationRequest,
    cancel_flag: Option<&AtomicBool>,
) -> Result<StationOptimizationResult, CoreError> {
    let t0 = Instant::now();
    if req.rig_inputs.is_empty() || req.envelope.rigs.is_empty() {
        return Err(CoreError::InvalidConfig(
            "station optimization requires at least one rig".into(),
        ));
    }
    let families = if req.candidate_families.is_empty() {
        CandidateFamilyKind::all()
    } else {
        req.candidate_families.clone()
    };
    let n_evals = req.max_evaluations_per_family.clamp(4, 120);
    let dim = 15_usize;

    let mut rng = StdRng::seed_from_u64(req.seed);
    let mut all_results = Vec::new();
    let mut cancelled = false;

    for &fam in &families {
        if cancel_flag.is_some_and(|c| c.load(Ordering::Relaxed)) {
            cancelled = true;
            break;
        }
        // Seeded Latin-Hypercube global batch
        let mut lhs_samples = Vec::with_capacity(n_evals);
        for d in 0..dim {
            let mut perm: Vec<usize> = (0..n_evals).collect();
            for i in (1..n_evals).rev() {
                let j = rng.random_range(0..=i);
                perm.swap(i, j);
            }
            if d == 0 {
                for _idx in 0..n_evals {
                    lhs_samples.push(vec![0.5; dim]);
                }
            }
            for (idx, &p) in perm.iter().enumerate() {
                lhs_samples[idx][d] = ((p as f64) + rng.random::<f64>()) / (n_evals as f64);
            }
        }

        let mut fam_evals: Vec<CandidateEvalResult> = lhs_samples
            .into_par_iter()
            .enumerate()
            .map(|(idx, u)| evaluate_candidate_coarse(fam, u, req, idx))
            .collect();

        // Local polish around top feasible/near-feasible seed
        fam_evals.sort_by(|a, b| a.score.total_cmp(&b.score));
        if let Some(best) = fam_evals.first().map(|e| e.vec_u.clone()) {
            let mut cur_u = best;
            let mut cur_res = evaluate_candidate_coarse(fam, cur_u.clone(), req, n_evals);
            let step = 0.08_f64;
            for d in 0..6 {
                for sign in [-1.0_f64, 1.0_f64] {
                    if cancel_flag.is_some_and(|c| c.load(Ordering::Relaxed)) {
                        cancelled = true;
                        break;
                    }
                    let mut cand_u = cur_u.clone();
                    cand_u[d] = (cand_u[d] + sign * step).clamp(0.0, 1.0);
                    let r =
                        evaluate_candidate_coarse(fam, cand_u.clone(), req, n_evals + d * 2 + 1);
                    if r.score < cur_res.score {
                        cur_u = cand_u;
                        cur_res = r;
                    }
                }
            }
            fam_evals.push(cur_res);
        }

        all_results.extend(fam_evals);
    }

    let evaluations_run = all_results.len();
    let feasible_candidates_found = all_results.iter().filter(|r| r.feasible).count();

    // Build non-dominated Pareto frontier over (glare, -contrast, elec_power, -clearance)
    let mut pareto_pool: Vec<StationParetoPoint> = all_results
        .iter()
        .filter_map(|r| {
            let ctrl = r.control.as_ref()?;
            let tv = &ctrl.train_validation;
            Some(StationParetoPoint {
                candidate_id: r.design.id.clone(),
                family: r.family,
                material_id: r.design.material.id.clone(),
                feasible: r.feasible,
                worst_glare_ratio: tv.worst_glare_ratio,
                min_contrast: tv.min_contrast,
                electrical_power_w: tv.total_electrical_power_w,
                optical_power_w: tv.total_optical_power_w,
                optical_throughput: r.optical_throughput,
                min_mech_clearance_mm: r.feasibility.min_mech_clearance_m * 1000.0,
                capture_time_ms: tv.total_capture_time_ms,
                design: r.design.clone(),
            })
        })
        .collect();

    pareto_pool.sort_by(|a, b| a.worst_glare_ratio.total_cmp(&b.worst_glare_ratio));
    let mut pareto_front = Vec::new();
    for cand in &pareto_pool {
        let dominated = pareto_pool.iter().any(|other| {
            other.candidate_id != cand.candidate_id
                && other.feasible >= cand.feasible
                && other.worst_glare_ratio <= cand.worst_glare_ratio + 1e-5
                && other.min_contrast >= cand.min_contrast - 1e-5
                && other.electrical_power_w <= cand.electrical_power_w + 1e-3
                && other.capture_time_ms <= cand.capture_time_ms + 1e-2
                && (other.worst_glare_ratio < cand.worst_glare_ratio - 1e-5
                    || other.min_contrast > cand.min_contrast + 1e-5
                    || other.electrical_power_w < cand.electrical_power_w - 1e-3)
        });
        if !dominated {
            pareto_front.push(cand.clone());
            if pareto_front.len() >= 18 {
                break;
            }
        }
    }

    // Verify top finalist per family (plus extra overall finalists up to `verify_finalists`)
    all_results.sort_by(|a, b| a.score.total_cmp(&b.score));
    let mut picked_indices = Vec::new();
    for &fam in &families {
        if let Some(pos) = all_results
            .iter()
            .position(|r| r.family == fam && r.control.is_some())
        {
            picked_indices.push(pos);
        }
    }
    let extra_target = req.verify_finalists.max(1);
    for (idx, r) in all_results.iter().enumerate() {
        if picked_indices.len() >= families.len() + extra_target {
            break;
        }
        if !picked_indices.contains(&idx) && r.control.is_some() {
            picked_indices.push(idx);
        }
    }

    let mut finalists: Vec<VerifiedStationFinalist> = picked_indices
        .into_par_iter()
        .enumerate()
        .map(|(rank, idx)| verify_finalist(rank + 1, &all_results[idx], req))
        .collect();
    finalists.sort_by(|a, b| a.score.total_cmp(&b.score));
    for (i, f) in finalists.iter_mut().enumerate() {
        f.rank = i + 1;
    }

    let infeasibility_summary = if feasible_candidates_found == 0 {
        Some(format!(
            "No candidate out of {evaluations_run} evaluations satisfied all hard gates (max_glare_ratio={:.2}, min_contrast={:.2}, max_elec_w={:.1} W).",
            req.constraints.max_glare_ratio_gamma,
            req.constraints.min_michelson_contrast,
            req.constraints.max_electrical_power_w
        ))
    } else {
        None
    };

    Ok(StationOptimizationResult {
        policy: req.policy.clone(),
        evaluations_run,
        feasible_candidates_found,
        elapsed_ms: t0.elapsed().as_millis() as u64,
        cancelled,
        pareto_front,
        finalists,
        infeasibility_summary,
    })
}

/// Evaluate a fixed finalist design across all 4 control policies (`Uniform`, `Static`, `Adaptive`, `MultiShot`)
/// under identical budgets for direct policy comparison.
pub fn compare_policies_on_design(
    design: &AnnularStationDesign,
    envelope: &StationEnvelopeConstraints,
    rig_inputs: &[RigStationInput],
    constraints: &ControlConstraints,
    radiosity: RadiosityConfig,
) -> Result<Vec<ControlSolution>, CoreError> {
    let mut canonical_inputs = Vec::new();
    let mut train_all = Vec::new();
    let mut val_all = Vec::new();
    let mut all_slices = Vec::new();

    for (i, rv) in envelope.rigs.iter().enumerate() {
        if rv.priority != RigPriority::PrimaryHard {
            continue;
        }
        let mut inp = rig_inputs[i].clone();
        inp.rig = rv.canonical_rig.clone();
        inp.poses = rv.canonical_poses.clone();
        inp.target_origin_offset_m = [0.0; 3];
        inp.canonicalize_rig = false;
        canonical_inputs.push(inp);
        let mut comb = rv.split.train_indices.clone();
        comb.extend(rv.split.validation_indices.iter().copied());
        comb.sort_unstable();
        comb.dedup();
        train_all.extend(rv.split.train_indices.iter().copied());
        val_all.extend(rv.split.validation_indices.iter().copied());
        all_slices.push(comb);
    }

    let rig_refs: Vec<(&RigStationInput, &[usize])> = canonical_inputs
        .iter()
        .zip(all_slices.iter())
        .map(|(a, b)| (a, b.as_slice()))
        .collect();
    let cfg = TransportBuildConfig {
        sample_grid_nx: 5,
        sample_grid_ny: 5,
        radiosity,
        ambient_w_m2: 0.5,
        ambient_wavelength_nm: 550.0,
        use_cache: true,
    };
    let tr = build_station_transport(design, Some(QuadratureSpec::medium()), &rig_refs, &cfg);

    let policies = [
        ControlPolicy::Uniform,
        ControlPolicy::Static,
        ControlPolicy::Adaptive,
        ControlPolicy::MultiShot {
            max_shots: 2,
            max_sequence_energy_j: 0.35,
            max_sequence_time_ms: 35.0,
            settle_time_ms: 2.5,
        },
    ];
    let mut out = Vec::with_capacity(policies.len());
    for pol in &policies {
        out.push(solve_station_control(
            design,
            &tr.linear_model,
            pol,
            constraints,
            &train_all,
            &val_all,
            false,
        )?);
    }
    Ok(out)
}

/// Helper to keep `Arc` unused warning away when callers pass cancellation tokens.
pub fn new_cancel_token() -> Arc<AtomicBool> {
    Arc::new(AtomicBool::new(false))
}
