//! Volume study driver: ranks station designs by per-pose illumination quality over a working
//! volume, for several target variants and sensors.
//!
//! For every `(candidate, target variant, sensor)` job the driver samples the study poses
//! ([`sample_study_poses`]), applies the mechanical gate ([`mechanical_gate`]) and evaluates the
//! reachable poses: it builds the channel transport once, the camera-independent irradiance rows
//! once, and then evaluates every policy of the candidate on them ([`evaluate_pose_kpi`]). Jobs
//! run in parallel and are reported in deterministic order; the report contains every raw
//! number, and the ranking is derived from it.

use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::annular_geom::{AnnularStationDesign, QuadratureSpec};
use crate::camera::CameraRig;
use crate::error::CoreError;
use crate::geometry::{NamedPose, Pose3, PoseSweepConfig};
use crate::illumination_map::ChannelIlluminationMap;
use crate::material::TargetMaterial;
use crate::pattern::{RingGridCoding, RingGridLattice, TargetPattern};
use crate::scene::{SCENE_SCHEMA_VERSION, SceneConfig, TargetSpec};
use crate::sector_mask::SectorMaskParams;
use crate::source::LightingLayout;
use crate::study_camera_kpi::{MARGIN_CAP, PoseRows};
use crate::study_candidates::{CandidateSet, GateContext, StudyCandidate, build_candidates};
use crate::study_kpi::{
    ChannelEmitters, ContrastRequirement, KpiContext, PoseKpi, StudyPolicy, StudyPowerModel,
    StudyThresholds, balanced_mask, evaluate_pose_kpi, gdr, geometric_channel_mask,
    merge_camera_shots, oracle_mask, row_sums,
};
use crate::study_sensor::{GenericSensorSpec, StudyRig, tune_bandpass};
use crate::study_volume::{
    MechanicalGateReport, MechanicalStatus, PoseSampleSet, PoseSamplerSpec, PoseStratum,
    StationHeightProfile, StudyPose, WorkVolumeShape, mechanical_gate, sample_study_poses,
};
use crate::transport::{
    LinearResponseModel, PoseFrame, PoseIrradianceRows, RadiosityConfig, StationTransport,
    TransportBuildConfig, build_station_transport, evaluate_channel_illumination_map,
    evaluate_unit_irradiance_rows,
};
use crate::volume_field::{
    VolumeFieldSpec, VolumeIlluminationField, evaluate_volume_illumination_field,
};
use crate::work_volume::{
    RigPriority, RigStationInput, StationEnvelopeConstraints, ToolEnvelopeSpec,
    combine_station_envelopes,
};

/// ED103TC2 active area (m), handoff §1.
pub const ED103TC2_ACTIVE_M: [f64; 2] = [0.20966, 0.15725];
/// ED103TC2 outer housing (m), handoff §1; assumed concentric with the active area.
pub const ED103TC2_HOUSING_M: [f64; 2] = [0.288, 0.188];

/// One target × wavelength combination of the study.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StudyTargetVariant {
    pub id: String,
    pub material: TargetMaterial,
    /// Study (LED and filter) wavelength (nm).
    pub wavelength_nm: f64,
    /// Active area (m).
    pub width_m: f64,
    pub height_m: f64,
    /// Target sample grid `[nx, ny]` (each clamped to `2..=21`).
    #[serde(default = "default_sample_grid")]
    pub sample_grid: [usize; 2],
    /// Front-face outline (m) swept by the mechanical gate; the active area when absent.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub housing_m: Option<[f64; 2]>,
    pub contrast: ContrastRequirement,
    /// Printed or displayed pattern (detector verification and feature pitch); see
    /// [`StudyTargetVariant::pattern`] for the default.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pattern: Option<TargetPattern>,
}

fn default_sample_grid() -> [usize; 2] {
    [5, 5]
}

/// PuzzleBoard of `cell_size_m` cells filling a `width_m × height_m` active area.
fn puzzleboard_filling(width_m: f64, height_m: f64, cell_size_m: f64) -> TargetPattern {
    let fit = |extent: f64| ((extent / cell_size_m).floor() as u32).max(2);
    TargetPattern::PuzzleBoard {
        rows: fit(height_m),
        cols: fit(width_m),
        cell_size_m,
        origin_row: 0,
        origin_col: 0,
        dot_diameter_rel: 1.0 / 3.0,
    }
}

impl StudyTargetVariant {
    /// ED103TC2 at `wavelength_nm` with [`TargetMaterial::eink_ed103tc2`]`(sigma_ag_deg,
    /// rho_white_405)`; contrast requirement `C_eff ≥ 6` below 465 nm and `≥ 10` above
    /// (handoff §5: 405 nm and 525 nm).
    pub fn eink(sigma_ag_deg: f64, rho_white_405: f64, wavelength_nm: f64) -> Self {
        let min_c_eff = if wavelength_nm < 465.0 { 6.0 } else { 10.0 };
        Self {
            id: format!(
                "eink_s{sigma_ag_deg:.0}_r{:03.0}_{wavelength_nm:.0}",
                rho_white_405 * 100.0
            ),
            material: TargetMaterial::eink_ed103tc2(sigma_ag_deg, rho_white_405),
            wavelength_nm,
            width_m: ED103TC2_ACTIVE_M[0],
            height_m: ED103TC2_ACTIVE_M[1],
            sample_grid: default_sample_grid(),
            housing_m: Some(ED103TC2_HOUSING_M),
            contrast: ContrastRequirement::Absolute { min_c_eff },
            // `upward_eink_mono` preset: PuzzleBoard with 11 mm cells, here filling the panel.
            pattern: Some(puzzleboard_filling(
                ED103TC2_ACTIVE_M[0],
                ED103TC2_ACTIVE_M[1],
                0.011,
            )),
        }
    }

    /// Printed RingGrid board ([`TargetMaterial::ringgrid_matte_laminated_print`]) with the
    /// ED103TC2 active size and no housing beyond it; requires two thirds of its native diffuse
    /// contrast `ρ_white / ρ_black`.
    pub fn ringgrid(wavelength_nm: f64) -> Self {
        Self {
            id: format!("ringgrid_{wavelength_nm:.0}"),
            material: TargetMaterial::ringgrid_matte_laminated_print(),
            wavelength_nm,
            width_m: ED103TC2_ACTIVE_M[0],
            height_m: ED103TC2_ACTIVE_M[1],
            sample_grid: default_sample_grid(),
            housing_m: None,
            contrast: ContrastRequirement::FractionOfNative {
                fraction: 2.0 / 3.0,
            },
            // Coded hex RingGrid of the bench preset (8.5 mm pitch: rings 14.7 mm apart in a
            // row, rows 12.75 mm apart), 12 × 14 rings filling the active area.
            pattern: Some(TargetPattern::RingGrid {
                lattice: RingGridLattice::Hex,
                coding: RingGridCoding::Coded,
                rows: 12,
                long_row_cols: 14,
                pitch_m: 0.0085,
                outer_radius_m: 0.0046,
                inner_radius_m: 0.0028,
                ring_width_m: Some(0.00085),
            }),
        }
    }

    /// Native diffuse contrast `ρ_white / ρ_black` at the study wavelength.
    pub fn native_contrast(&self) -> f64 {
        let w = self.material.white_diffuse.value.sample(self.wavelength_nm);
        let b = self.material.black_diffuse.value.sample(self.wavelength_nm);
        if b > 0.0 { w / b } else { f64::INFINITY }
    }

    /// Minimum effective contrast of a feasible pose.
    pub fn min_c_eff(&self) -> f64 {
        self.contrast.min_c_eff(self.native_contrast())
    }

    /// Outline (m) swept by the mechanical gate.
    pub fn gate_outline_m(&self) -> [f64; 2] {
        self.housing_m.unwrap_or([self.width_m, self.height_m])
    }

    /// The pattern; specs without one get a 10 × 10 PuzzleBoard on the shorter side (the
    /// placeholder earlier studies used).
    pub fn pattern(&self) -> TargetPattern {
        self.pattern.clone().unwrap_or(TargetPattern::PuzzleBoard {
            rows: 10,
            cols: 10,
            cell_size_m: self.width_m.min(self.height_m) / 10.0,
            origin_row: 0,
            origin_col: 0,
            dot_diameter_rel: 1.0 / 3.0,
        })
    }

    /// Feature pitch (m): the RingGrid `pitch_m` (≈ ring outer diameter) or the checker cell
    /// size; the scale over which glare gradients bias a feature.
    pub fn feature_pitch_m(&self) -> f64 {
        match self.pattern() {
            TargetPattern::RingGrid { pitch_m, .. } => pitch_m,
            TargetPattern::PuzzleBoard { cell_size_m, .. } => cell_size_m,
        }
    }

    /// Sample grid `[nx, ny]` as the transport clamps it.
    pub fn effective_sample_grid(&self) -> [usize; 2] {
        self.sample_grid.map(|n| n.clamp(2, 21))
    }
}

/// Nominal targets: E-Ink (σ_AG 15°, ρ_w(405) 0.20) and RingGrid, each at 405 and 525 nm.
pub fn nominal_targets() -> Vec<StudyTargetVariant> {
    vec![
        StudyTargetVariant::eink(15.0, 0.20, 405.0),
        StudyTargetVariant::eink(15.0, 0.20, 525.0),
        StudyTargetVariant::ringgrid(405.0),
        StudyTargetVariant::ringgrid(525.0),
    ]
}

/// Sensitivity targets added to the nominal set: σ_AG 5° and 25° at both wavelengths and
/// ρ_w(405) 0.15 and 0.25 at 405 nm (ρ_w(405) does not affect 525 nm).
pub fn sensitivity_targets() -> Vec<StudyTargetVariant> {
    let mut out = Vec::new();
    for sigma in [5.0, 25.0] {
        for wl in [405.0, 525.0] {
            out.push(StudyTargetVariant::eink(sigma, 0.20, wl));
        }
    }
    for rho in [0.15, 0.25] {
        out.push(StudyTargetVariant::eink(15.0, rho, 405.0));
    }
    out
}

/// Complete, serializable volume-study specification.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct StationStudySpec {
    pub volume: WorkVolumeShape,
    pub sampler: PoseSamplerSpec,
    /// Seed of the train / held-out split.
    pub seed: u64,
    /// Parametric generic sensor (built per wavelength), if any.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub generic_sensor: Option<GenericSensorSpec>,
    /// Real rigs in the station frame (filters are retuned to each study wavelength).
    pub rigs: Vec<StudyRig>,
    pub targets: Vec<StudyTargetVariant>,
    pub candidates: Vec<StudyCandidate>,
    pub thresholds: StudyThresholds,
    pub power: StudyPowerModel,
    /// Quadrature used for every candidate (overrides the designs' own).
    pub quadrature: QuadratureSpec,
    pub radiosity: RadiosityConfig,
}

impl Default for StationStudySpec {
    /// Nominal study on the generic sensor only.
    fn default() -> Self {
        let mut spec = Self {
            volume: WorkVolumeShape::default(),
            sampler: PoseSamplerSpec::default(),
            seed: 0,
            generic_sensor: Some(GenericSensorSpec::default()),
            rigs: Vec::new(),
            targets: nominal_targets(),
            candidates: Vec::new(),
            thresholds: StudyThresholds::default(),
            power: StudyPowerModel::default(),
            quadrature: QuadratureSpec::coarse(),
            radiosity: RadiosityConfig {
                enabled: true,
                ..RadiosityConfig::default()
            },
        };
        spec.candidates = spec
            .build_candidates(CandidateSet::Nominal)
            .expect("default study spec is valid");
        spec
    }
}

impl StationStudySpec {
    /// Pose samples of every target variant (same order as `targets`).
    pub fn pose_sets(&self) -> Result<Vec<PoseSampleSet>, CoreError> {
        self.targets
            .iter()
            .map(|t| {
                sample_study_poses(
                    &self.sampler,
                    &self.volume,
                    t.width_m,
                    t.height_m,
                    self.seed,
                )
            })
            .collect()
    }

    /// Candidates of `set` for this spec's volume, targets and thresholds.
    pub fn build_candidates(&self, set: CandidateSet) -> Result<Vec<StudyCandidate>, CoreError> {
        let pose_sets = self.pose_sets()?;
        let gate = GateContext {
            targets: pose_sets
                .iter()
                .zip(&self.targets)
                .map(|(set, t)| (set.poses.as_slice(), t.gate_outline_m()))
                .collect(),
            clearance_m: self.sampler.min_clearance_above_station_m,
        };
        Ok(build_candidates(set, &gate, self.thresholds.max_gdr))
    }

    /// Sensor ids in study order (generic sensor first, then the real rigs).
    pub fn sensor_ids(&self) -> Vec<String> {
        self.generic_sensor
            .iter()
            .map(|g| g.id.clone())
            .chain(self.rigs.iter().map(|r| r.id.clone()))
            .collect()
    }

    /// Sensors of the study at `wavelength_nm`: `(id, station-frame rig)`.
    pub(crate) fn sensors_at(
        &self,
        wavelength_nm: f64,
    ) -> Result<Vec<(String, CameraRig)>, CoreError> {
        let peak = GenericSensorSpec::default().filter_peak_transmission;
        let mut out = Vec::new();
        if let Some(generic) = &self.generic_sensor {
            out.push((generic.id.clone(), generic.build_rig(wavelength_nm)?));
        }
        for rig in &self.rigs {
            let mut r = rig.rig.clone();
            let curve = self
                .generic_sensor
                .as_ref()
                .map_or(&peak, |g| &g.filter_peak_transmission);
            tune_bandpass(&mut r, wavelength_nm, curve);
            out.push((rig.id.clone(), r));
        }
        Ok(out)
    }

    pub(crate) fn validate(&self) -> Result<(), CoreError> {
        self.volume.validate()?;
        if self.targets.is_empty() {
            return Err(CoreError::InvalidConfig(
                "study has no target variants".into(),
            ));
        }
        if self.generic_sensor.is_none() && self.rigs.is_empty() {
            return Err(CoreError::InvalidConfig("study has no sensor".into()));
        }
        let mut ids = std::collections::BTreeSet::new();
        if let Some(dup) = self.candidates.iter().find(|c| !ids.insert(&c.id)) {
            return Err(CoreError::InvalidConfig(format!(
                "duplicate candidate id `{}`",
                dup.id
            )));
        }
        Ok(())
    }
}

/// Worst / 5 %-tail / median of one KPI over poses; "worst" is the minimum for
/// higher-is-better KPIs and the maximum otherwise, `p5` the value with 5 % of poses on the bad
/// side of it (nearest rank).
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct KpiSummary {
    pub worst: f64,
    pub p5: f64,
    pub median: f64,
}

impl KpiSummary {
    fn of(values: impl Iterator<Item = f64>, higher_is_better: bool) -> Self {
        let mut v: Vec<f64> = values.collect();
        if v.is_empty() {
            return Self {
                worst: 0.0,
                p5: 0.0,
                median: 0.0,
            };
        }
        v.sort_by(|a, b| {
            if higher_is_better {
                a.total_cmp(b)
            } else {
                b.total_cmp(a)
            }
        });
        let at = |q: f64| v[((v.len() - 1) as f64 * q).round() as usize];
        Self {
            worst: v[0],
            p5: at(0.05),
            median: at(0.5),
        }
    }
}

/// Per-height breakdown of one aggregate.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ZBreakdown {
    pub z_level_m: f64,
    pub n_poses: usize,
    /// Handoff-reference feasible share of all poses at this height.
    pub feasible_share: f64,
    pub worst_uniformity: f64,
    pub worst_gdr: f64,
    pub worst_c_eff: f64,
    /// Severe and degraded shares of the `(pose, camera)` pairs at this height (see
    /// [`SeveritySummary`]).
    #[serde(default)]
    pub severe_share: f64,
    #[serde(default)]
    pub degraded_share: f64,
    /// Median whole-target irradiance uniformity and median / worst worst-camera signal
    /// uniformity.
    #[serde(default)]
    pub median_uniformity: f64,
    #[serde(default)]
    pub median_camera_uniformity: f64,
    #[serde(default)]
    pub worst_camera_uniformity: f64,
    /// Worst-camera CNR and glare-gradient proxy, worst over the poses.
    #[serde(default)]
    pub min_cnr: f64,
    #[serde(default)]
    pub max_glare_gradient: f64,
}

/// Severity of the `(pose, camera)` pairs of one stratum.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct StratumSeverity {
    pub z_level_m: f64,
    pub tilt_deg: f64,
    pub n_pairs: usize,
    pub severe_share: f64,
    pub degraded_share: f64,
}

/// Severity of the `(pose, camera)` pairs of one `(candidate, policy, target, rig)`.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct SeveritySummary {
    /// `(pose, camera)` pairs of the reachable poses (cameras seeing the target).
    pub n_pairs: usize,
    /// Severe / degraded pairs over all pairs. An unreachable (colliding) pose counts as severe,
    /// with as many pairs as the mean number of cameras per reachable pose.
    pub severe_share: f64,
    pub degraded_share: f64,
    /// Smallest camera margin to the severe limits (`< 1` iff some pair is severe; the
    /// magnitude of the worst case), the pose and the `camera:criterion` attaining it.
    pub worst_severe_margin: f64,
    pub worst_pose_id: String,
    pub worst_limiting: String,
    /// Median over the pairs of the margin to the degraded limits: a smooth quality score
    /// (higher is better, capped at [`MARGIN_CAP`]).
    pub median_degraded_margin: f64,
    /// Breakdown by `(z, tilt)` stratum (where the severe cases sit in the volume).
    pub by_stratum: Vec<StratumSeverity>,
}

/// Pair-weighted severe and degraded shares of `kpis` plus `n_unreachable` severe poses.
fn severity_shares(kpis: &[&PoseKpi], n_unreachable: usize) -> (usize, f64, f64) {
    let pairs: usize = kpis.iter().map(|k| k.severity.n_cameras).sum();
    let severe: usize = kpis.iter().map(|k| k.severity.n_severe).sum();
    let degraded: usize = kpis.iter().map(|k| k.severity.n_degraded).sum();
    let per_pose = if kpis.is_empty() {
        1.0
    } else {
        (pairs as f64 / kpis.len() as f64).max(1.0)
    };
    let missing = n_unreachable as f64 * per_pose;
    let total = pairs as f64 + missing;
    if total <= 0.0 {
        return (0, 0.0, 0.0);
    }
    (
        pairs,
        (severe as f64 + missing) / total,
        degraded as f64 / total,
    )
}

fn severity_summary(
    kpis: &[PoseKpi],
    poses: &[StudyPose],
    n_unreachable: usize,
) -> SeveritySummary {
    let all: Vec<&PoseKpi> = kpis.iter().collect();
    let (n_pairs, severe_share, degraded_share) = severity_shares(&all, n_unreachable);
    let worst = kpis
        .iter()
        .filter(|k| k.severity.n_cameras > 0)
        .min_by(|a, b| {
            a.severity
                .severe_margin
                .total_cmp(&b.severity.severe_margin)
        });
    let mut margins: Vec<f64> = kpis
        .iter()
        .flat_map(|k| k.cameras.iter().map(|c| c.degraded_margin))
        .collect();
    margins.sort_by(f64::total_cmp);
    let stratum_of = |id: &str| poses.iter().find(|p| p.id == id).map(|p| &p.stratum);
    let mut keys: Vec<(f64, f64)> = poses
        .iter()
        .map(|p| (p.stratum.z_level_m, p.stratum.tilt_deg))
        .collect();
    keys.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    keys.dedup();
    let by_stratum = keys
        .into_iter()
        .map(|(z, tilt)| {
            let at: Vec<&PoseKpi> = kpis
                .iter()
                .filter(|k| {
                    stratum_of(&k.pose_id).is_some_and(|s| s.z_level_m == z && s.tilt_deg == tilt)
                })
                .collect();
            let (n_pairs, severe_share, degraded_share) = severity_shares(&at, 0);
            StratumSeverity {
                z_level_m: z,
                tilt_deg: tilt,
                n_pairs,
                severe_share,
                degraded_share,
            }
        })
        .collect();
    SeveritySummary {
        n_pairs,
        severe_share,
        degraded_share,
        worst_severe_margin: worst.map_or(MARGIN_CAP, |k| k.severity.severe_margin),
        worst_pose_id: worst.map(|k| k.pose_id.clone()).unwrap_or_default(),
        worst_limiting: worst
            .map(|k| k.severity.limiting.clone())
            .unwrap_or_default(),
        median_degraded_margin: margins.get(margins.len() / 2).copied().unwrap_or(0.0),
        by_stratum,
    }
}

/// The pose with the smallest margin and its generating parameters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WorstPose {
    pub pose_id: String,
    pub stratum: PoseStratum,
    pub margin: f64,
    pub uniformity: f64,
    pub max_gdr: f64,
    pub min_c_eff: f64,
}

/// Aggregate KPIs of one `(candidate, policy, target, rig)`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StudyAggregate {
    pub mechanical_status: MechanicalStatus,
    pub n_poses_total: usize,
    pub n_poses_reachable: usize,
    /// Feasible poses over reachable poses.
    pub feasible_share_reachable: f64,
    /// Feasible poses over all poses (colliding poses count as infeasible); used for ranking.
    pub feasible_share_all: f64,
    pub uniformity: KpiSummary,
    pub irradiance_cv: KpiSummary,
    pub camera_diffuse_uniformity: KpiSummary,
    pub max_gdr: KpiSummary,
    pub min_c_eff: KpiSummary,
    pub on_channel_fraction: KpiSummary,
    pub total_electrical_w: KpiSummary,
    pub exposure_at_rated_ms: KpiSummary,
    pub share_reaching_well_at_rated: f64,
    /// `max / min` over poses of the mean unit-drive irradiance (compensated by the per-pose
    /// global level).
    pub mean_level_dynamic_range: f64,
    pub per_z: Vec<ZBreakdown>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub worst_pose: Option<WorstPose>,
    /// Severity of the `(pose, camera)` pairs (drives the ranking).
    #[serde(default)]
    pub severity: SeveritySummary,
    /// Worst-camera KPIs over poses.
    #[serde(default)]
    pub worst_camera_uniformity: KpiSummary,
    #[serde(default)]
    pub min_cnr: KpiSummary,
    #[serde(default)]
    pub max_glare_gradient: KpiSummary,
    #[serde(default)]
    pub min_michelson: KpiSummary,
}

pub(crate) fn aggregate(
    kpis: &[PoseKpi],
    poses: &[StudyPose],
    gate: &MechanicalGateReport,
) -> StudyAggregate {
    let n_total = gate.n_poses;
    let n_feasible = kpis.iter().filter(|k| k.feasible).count();
    let share = |n: usize, d: usize| if d > 0 { n as f64 / d as f64 } else { 0.0 };
    let stratum_of = |id: &str| poses.iter().find(|p| p.id == id).map(|p| &p.stratum);
    let means: Vec<f64> = kpis.iter().map(|k| k.mean_irradiance_unit_w_m2).collect();
    let (m_lo, m_hi) = means
        .iter()
        .fold((f64::INFINITY, 0.0_f64), |(a, b), &m| (a.min(m), b.max(m)));
    let mut z_levels: Vec<f64> = poses.iter().map(|p| p.stratum.z_level_m).collect();
    z_levels.sort_by(f64::total_cmp);
    z_levels.dedup();
    let per_z = z_levels
        .into_iter()
        .map(|z| {
            let at_z: Vec<&PoseKpi> = kpis
                .iter()
                .filter(|k| stratum_of(&k.pose_id).is_some_and(|s| s.z_level_m == z))
                .collect();
            let n_z_total = poses.iter().filter(|p| p.stratum.z_level_m == z).count();
            let median =
                |f: fn(&PoseKpi) -> f64| KpiSummary::of(at_z.iter().map(|k| f(k)), true).median;
            let (_, severe_share, degraded_share) =
                severity_shares(&at_z, n_z_total.saturating_sub(at_z.len()));
            ZBreakdown {
                z_level_m: z,
                n_poses: at_z.len(),
                feasible_share: share(at_z.iter().filter(|k| k.feasible).count(), n_z_total),
                severe_share,
                degraded_share,
                median_uniformity: median(|k| k.uniformity),
                median_camera_uniformity: median(|k| k.worst_camera_uniformity),
                worst_camera_uniformity: at_z
                    .iter()
                    .map(|k| k.worst_camera_uniformity)
                    .fold(f64::INFINITY, f64::min),
                min_cnr: at_z.iter().map(|k| k.min_cnr).fold(f64::INFINITY, f64::min),
                max_glare_gradient: at_z
                    .iter()
                    .map(|k| k.max_glare_gradient)
                    .fold(0.0, f64::max),
                worst_uniformity: at_z
                    .iter()
                    .map(|k| k.uniformity)
                    .fold(f64::INFINITY, f64::min),
                worst_gdr: at_z.iter().map(|k| k.max_gdr).fold(0.0, f64::max),
                worst_c_eff: at_z
                    .iter()
                    .map(|k| k.min_c_eff)
                    .fold(f64::INFINITY, f64::min),
            }
        })
        .collect();
    let worst_pose = kpis
        .iter()
        .min_by(|a, b| a.margin.total_cmp(&b.margin))
        .and_then(|k| {
            Some(WorstPose {
                pose_id: k.pose_id.clone(),
                stratum: stratum_of(&k.pose_id)?.clone(),
                margin: k.margin,
                uniformity: k.uniformity,
                max_gdr: k.max_gdr,
                min_c_eff: k.min_c_eff,
            })
        });
    StudyAggregate {
        mechanical_status: gate.status,
        n_poses_total: n_total,
        n_poses_reachable: kpis.len(),
        feasible_share_reachable: share(n_feasible, kpis.len()),
        feasible_share_all: share(n_feasible, n_total),
        uniformity: KpiSummary::of(kpis.iter().map(|k| k.uniformity), true),
        irradiance_cv: KpiSummary::of(kpis.iter().map(|k| k.irradiance_cv), false),
        camera_diffuse_uniformity: KpiSummary::of(
            kpis.iter().map(|k| k.camera_diffuse_uniformity),
            true,
        ),
        max_gdr: KpiSummary::of(kpis.iter().map(|k| k.max_gdr), false),
        min_c_eff: KpiSummary::of(kpis.iter().map(|k| k.min_c_eff), true),
        on_channel_fraction: KpiSummary::of(kpis.iter().map(|k| k.on_channel_fraction), true),
        total_electrical_w: KpiSummary::of(kpis.iter().map(|k| k.total_electrical_w), false),
        exposure_at_rated_ms: KpiSummary::of(kpis.iter().map(|k| k.exposure_at_rated_ms), false),
        share_reaching_well_at_rated: share(
            kpis.iter().filter(|k| k.reaches_well_at_rated).count(),
            kpis.len(),
        ),
        mean_level_dynamic_range: if m_lo > 0.0 {
            m_hi / m_lo
        } else {
            f64::INFINITY
        },
        per_z,
        worst_pose,
        severity: severity_summary(kpis, poses, n_total.saturating_sub(kpis.len())),
        worst_camera_uniformity: KpiSummary::of(
            kpis.iter().map(|k| k.worst_camera_uniformity),
            true,
        ),
        min_cnr: KpiSummary::of(kpis.iter().map(|k| k.min_cnr), true),
        max_glare_gradient: KpiSummary::of(kpis.iter().map(|k| k.max_glare_gradient), false),
        min_michelson: KpiSummary::of(kpis.iter().map(|k| k.min_michelson), true),
    }
}

/// Evaluation of one policy in one job.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PolicyEvaluation {
    pub label: String,
    pub policy: StudyPolicy,
    pub poses: Vec<PoseKpi>,
    pub aggregate: StudyAggregate,
}

/// Result of one `(candidate, target variant, sensor)` job.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StudyJobResult {
    pub candidate_id: String,
    pub target_id: String,
    pub rig_id: String,
    pub gate: MechanicalGateReport,
    /// Response rows (pose × camera × visible sample) of the transport.
    pub n_rows: usize,
    pub policies: Vec<PolicyEvaluation>,
}

/// One row of the derived ranking (per candidate × policy); see [`rank_candidates`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CandidateRanking {
    pub rank: usize,
    pub candidate_id: String,
    pub group: String,
    pub policy: String,
    /// Maximum over targets and sensors of the severe `(pose, camera)` share.
    #[serde(default)]
    pub severe_share: f64,
    /// Target and sensor attaining it.
    pub limiting_target_id: String,
    pub limiting_rig_id: String,
    /// Minimum over targets and sensors of the worst camera margin to the severe limits
    /// (`< 1` iff some pair is severe).
    #[serde(default)]
    pub worst_severe_margin: f64,
    /// Maximum over targets and sensors of the degraded share.
    #[serde(default)]
    pub degraded_share: f64,
    /// Minimum over targets and sensors of the median degraded margin (quality score).
    #[serde(default)]
    pub quality: f64,
    /// Reference only (`handoff_strict`, not the acceptance criterion): minimum over targets and
    /// sensors of the handoff feasible share (all poses) ...
    pub min_feasible_share: f64,
    /// ... and of the worst-pose whole-target irradiance uniformity.
    pub worst_uniformity: f64,
    pub outer_radius_m: f64,
    pub n_channels: usize,
    /// Maximum over targets and sensors of the median total electrical power (W).
    pub max_median_electrical_w: f64,
    /// `reduced_volume` if any target collides.
    pub mechanical_status: MechanicalStatus,
    /// Per-camera policy: an upper bound needing one shot per camera.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub requires_per_camera_shots: bool,
    /// Optics beyond the emitters (`cross_polarizer`, `fill_ring`): complexity that must earn
    /// its place by removing severe cases.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub extras: Vec<String>,
}

impl CandidateRanking {
    /// Complexity order for "is a simpler design as good": fewer extra optics, fewer channels,
    /// smaller footprint.
    pub fn complexity_cmp(&self, other: &CandidateRanking) -> std::cmp::Ordering {
        self.extras
            .len()
            .cmp(&other.extras.len())
            .then(self.n_channels.cmp(&other.n_channels))
            .then(self.outer_radius_m.total_cmp(&other.outer_radius_m))
    }
}

/// Severity order of two ranking rows (`Less` = better), the order of [`rank_candidates`]:
/// (1) lower severe share, (2) — only when some pair is severe — larger worst severe margin,
/// (3) lower degraded share, (4) higher quality, (5) smaller outer radius, (6) fewer channels,
/// (7) lower median power; ties by candidate id and policy label.
pub fn severity_cmp(a: &CandidateRanking, b: &CandidateRanking) -> std::cmp::Ordering {
    severity_key_cmp(a, b)
        .then(a.candidate_id.cmp(&b.candidate_id))
        .then(a.policy.cmp(&b.policy))
}

/// [`severity_cmp`] without the id tie-breaks (`Equal` = equally good).
pub(crate) fn severity_key_cmp(a: &CandidateRanking, b: &CandidateRanking) -> std::cmp::Ordering {
    a.severe_share
        .total_cmp(&b.severe_share)
        .then(
            b.worst_severe_margin
                .min(1.0)
                .total_cmp(&a.worst_severe_margin.min(1.0)),
        )
        .then(a.degraded_share.total_cmp(&b.degraded_share))
        .then(b.quality.total_cmp(&a.quality))
        .then(a.outer_radius_m.total_cmp(&b.outer_radius_m))
        .then(a.n_channels.cmp(&b.n_channels))
        .then(
            a.max_median_electrical_w
                .total_cmp(&b.max_median_electrical_w),
        )
}

/// Per-target sampled poses.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TargetPoses {
    pub target_id: String,
    pub poses: PoseSampleSet,
}

/// Full study report (deterministic: no timings).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StationStudyReport {
    pub spec: StationStudySpec,
    pub sensor_ids: Vec<String>,
    pub poses: Vec<TargetPoses>,
    pub jobs: Vec<StudyJobResult>,
    pub ranking: Vec<CandidateRanking>,
    pub cancelled: bool,
}

/// Progress of [`run_station_study`].
#[derive(Debug, Clone, PartialEq)]
pub struct StudyProgress {
    pub completed_jobs: usize,
    pub total_jobs: usize,
    pub label: String,
}

/// `design` with every LED bank at `wavelength_nm` (table cells take bank 0's wavelength).
pub fn design_at_wavelength(
    design: &AnnularStationDesign,
    wavelength_nm: f64,
) -> AnnularStationDesign {
    let mut d = design.clone();
    for bank in &mut d.led_array.banks {
        bank.wavelength_nm = wavelength_nm;
    }
    d
}

/// Station-frame rig input of a study job: `rig` (already in the station frame) observing
/// `target` at `poses`.
fn study_rig_input(
    rig_id: &str,
    rig: &CameraRig,
    target: &StudyTargetVariant,
    poses: &[&StudyPose],
) -> RigStationInput {
    RigStationInput {
        id: rig_id.to_string(),
        name: rig_id.to_string(),
        priority: RigPriority::PrimaryHard,
        weight: 1.0,
        rig: rig.clone(),
        target: TargetSpec {
            width_m: target.width_m,
            height_m: target.height_m,
            material: target.material.clone(),
            // The photometric transport ignores the pattern; detector verification uses it.
            pattern: target.pattern(),
        },
        poses: poses
            .iter()
            .map(|p| NamedPose {
                name: p.id.clone(),
                pose: p.station_se3_target,
            })
            .collect(),
        target_origin_offset_m: [0.0; 3],
        station_se3_rig_override: None,
        canonicalize_rig: false,
        tool: ToolEnvelopeSpec::default(),
    }
}

/// Everything one job evaluates on: the transport, its irradiance rows and the per-pose rows.
pub(crate) struct JobModel {
    design: AnnularStationDesign,
    rig_in: RigStationInput,
    transport: std::sync::Arc<StationTransport>,
    pub(crate) emitters: ChannelEmitters,
    pub(crate) irradiance: Vec<PoseIrradianceRows>,
    /// Response rows of each evaluated pose (same order as `irradiance`), grouped by camera.
    pub(crate) pose_rows: Vec<PoseRows>,
}

impl JobModel {
    pub(crate) fn build(
        spec: &StationStudySpec,
        candidate: &StudyCandidate,
        target: &StudyTargetVariant,
        rig_id: &str,
        rig: &CameraRig,
        poses: &[&StudyPose],
    ) -> Self {
        let design = AnnularStationDesign {
            quadrature: spec.quadrature,
            ..design_at_wavelength(&candidate.design, target.wavelength_nm)
        };
        let rig_in = study_rig_input(rig_id, rig, target, poses);
        let indices: Vec<usize> = (0..poses.len()).collect();
        let grid = target.effective_sample_grid();
        let cfg = TransportBuildConfig {
            sample_grid_nx: grid[0],
            sample_grid_ny: grid[1],
            radiosity: spec.radiosity,
            ambient_w_m2: 0.0,
            ambient_wavelength_nm: target.wavelength_nm,
            use_cache: false,
        };
        let transport = build_station_transport(&design, None, &[(&rig_in, &indices)], &cfg);
        let irradiance =
            evaluate_unit_irradiance_rows(&design, &transport, &rig_in, &indices, grid[0], grid[1]);
        let mut rows_of = vec![Vec::new(); poses.len()];
        for (r, row) in transport.linear_model.rows.iter().enumerate() {
            rows_of[row.pose_index].push(r);
        }
        let pose_rows = rows_of
            .iter()
            .map(|rows| PoseRows::new(&transport.linear_model, rows, grid))
            .collect();
        let emitters = ChannelEmitters::of(&design, &transport.resolved_geom);
        Self {
            design,
            rig_in,
            transport,
            emitters,
            irradiance,
            pose_rows,
        }
    }

    fn model(&self) -> &LinearResponseModel {
        &self.transport.linear_model
    }

    pub(crate) fn context<'a>(
        &'a self,
        spec: &'a StationStudySpec,
        target: &StudyTargetVariant,
    ) -> KpiContext<'a> {
        KpiContext {
            model: self.model(),
            emitters: &self.emitters,
            power: &spec.power,
            thresholds: &spec.thresholds,
            wavelength_nm: target.wavelength_nm,
            min_c_eff: target.min_c_eff(),
            feature_pitch_m: target.feature_pitch_m(),
        }
    }

    /// Pose frame of pose `i`.
    fn frame(&self, i: usize) -> Result<&PoseFrame, CoreError> {
        self.model()
            .pose_frame(&self.rig_in.id, i)
            .ok_or_else(|| CoreError::NotFound(format!("pose frame {}/{i}", self.rig_in.id)))
    }

    /// Geometric masks of pose `i` at `margins_deg` (see [`geometric_ladder`]).
    pub(crate) fn geometric_ladder(
        &self,
        target: &StudyTargetVariant,
        i: usize,
        margins_deg: &[f64],
    ) -> Result<Vec<Vec<bool>>, CoreError> {
        geometric_ladder(
            &self.design,
            self.frame(i)?,
            target.effective_sample_grid(),
            margins_deg,
            None,
        )
    }

    /// Geometric mask of pose `i` with `params` (the study's [`StudyPolicy::GeometricMask`]).
    pub(crate) fn geometric_mask(
        &self,
        target: &StudyTargetVariant,
        i: usize,
        params: &SectorMaskParams,
    ) -> Result<Vec<bool>, CoreError> {
        geometric_mask(
            &self.design,
            self.frame(i)?,
            target.effective_sample_grid(),
            params,
            None,
        )
    }

    /// KPIs of pose `i` (id `pose_id`) under every policy (policy order). Oracle masks are
    /// seeded with the geometric masks of the same pose's geometric policies.
    fn pose_kpis(
        &self,
        spec: &StationStudySpec,
        policies: &[StudyPolicy],
        target: &StudyTargetVariant,
        i: usize,
        pose_id: &str,
    ) -> Result<Vec<PoseKpi>, CoreError> {
        let ctx = self.context(spec, target);
        let pose = PolicyPose {
            design: &self.design,
            emitters: &self.emitters,
            frame: self.frame(i)?,
            grid: target.effective_sample_grid(),
            pose_id,
            rows: &self.pose_rows[i],
            irradiance: &self.irradiance[i].e_w_m2,
        };
        let seeds: Vec<Vec<bool>> = if policies
            .iter()
            .any(|p| matches!(p, StudyPolicy::OracleMask { .. }))
        {
            policies
                .iter()
                .filter_map(|p| match p {
                    StudyPolicy::GeometricMask(params) => Some(params),
                    _ => None,
                })
                .map(|params| geometric_mask(pose.design, pose.frame, pose.grid, params, None))
                .collect::<Result<_, _>>()?
        } else {
            Vec::new()
        };
        policies
            .iter()
            .map(|policy| policy_kpi(&ctx, &pose, policy, &seeds))
            .collect()
    }
}

/// Geometric channel mask of a pose with `params` (see [`geometric_channel_mask`]), from the
/// footprints of `camera_id` alone when given.
pub(crate) fn geometric_mask(
    design: &AnnularStationDesign,
    frame: &PoseFrame,
    grid: [usize; 2],
    params: &SectorMaskParams,
    camera_id: Option<&str>,
) -> Result<Vec<bool>, CoreError> {
    match camera_id {
        Some(id) => {
            let mut one = frame.clone();
            one.cameras.retain(|c| c.id == id);
            geometric_channel_mask(design, &one, grid, params)
        }
        None => geometric_channel_mask(design, frame, grid, params),
    }
}

/// Geometric masks of a pose at `margins_deg` (default parameters otherwise; empty for
/// non-table designs): the ladder of the balanced policies.
pub(crate) fn geometric_ladder(
    design: &AnnularStationDesign,
    frame: &PoseFrame,
    grid: [usize; 2],
    margins_deg: &[f64],
    camera_id: Option<&str>,
) -> Result<Vec<Vec<bool>>, CoreError> {
    if design.family.flat_table_layout().is_none() {
        return Ok(Vec::new());
    }
    margins_deg
        .iter()
        .map(|&margin_deg| {
            let params = SectorMaskParams {
                margin_deg,
                ..SectorMaskParams::default()
            };
            geometric_mask(design, frame, grid, &params, camera_id)
        })
        .collect()
}

/// One pose as the policies see it: design, emitters, pose frame, sample grid, response rows
/// and unit irradiance.
pub(crate) struct PolicyPose<'a> {
    pub design: &'a AnnularStationDesign,
    pub emitters: &'a ChannelEmitters,
    pub frame: &'a PoseFrame,
    pub grid: [usize; 2],
    pub pose_id: &'a str,
    pub rows: &'a PoseRows,
    pub irradiance: &'a [Vec<f64>],
}

/// KPIs of `pose` under `policy`: the study's per-policy mask logic, shared by the study driver
/// and the interactive evaluation. Oracle masks are seeded with `oracle_seeds`.
///
/// # Errors
/// Invalid policy inputs (e.g. a geometric mask on a non-table design).
pub(crate) fn policy_kpi(
    ctx: &KpiContext,
    pose: &PolicyPose,
    policy: &StudyPolicy,
    oracle_seeds: &[Vec<bool>],
) -> Result<PoseKpi, CoreError> {
    let n = ctx.model.n_channels();
    let eval =
        |rows: &PoseRows, mask| evaluate_pose_kpi(ctx, pose.pose_id, rows, pose.irradiance, mask);
    Ok(match policy {
        StudyPolicy::AllOn => eval(pose.rows, vec![true; n]),
        StudyPolicy::GeometricMask(params) => eval(
            pose.rows,
            geometric_mask(pose.design, pose.frame, pose.grid, params, None)?,
        ),
        StudyPolicy::OracleMask {
            max_gdr,
            min_on_fraction,
        } => {
            let floor = pose.emitters.on_floor(*min_on_fraction);
            let mask = oracle_mask(ctx.model, pose.rows.rows(), *max_gdr, &floor, oracle_seeds);
            eval(pose.rows, mask)
        }
        StudyPolicy::BalancedMask {
            margins_deg,
            refine,
            min_on_fraction,
        } => {
            let ladder = geometric_ladder(pose.design, pose.frame, pose.grid, margins_deg, None)?;
            let floor = pose.emitters.on_floor(*min_on_fraction);
            eval(
                pose.rows,
                balanced_mask(ctx, pose.rows, &ladder, *refine, &floor),
            )
        }
        StudyPolicy::PerCameraMask {
            margins_deg,
            min_on_fraction,
        } => {
            let floor = pose.emitters.on_floor(*min_on_fraction);
            let mut shots = Vec::new();
            for camera_id in pose.rows.camera_ids() {
                let cam_rows = pose.rows.only_camera(camera_id);
                let ladder = geometric_ladder(
                    pose.design,
                    pose.frame,
                    pose.grid,
                    margins_deg,
                    Some(camera_id),
                )?;
                let mask = balanced_mask(ctx, &cam_rows, &ladder, true, &floor);
                shots.push(eval(&cam_rows, mask));
            }
            merge_camera_shots(pose.pose_id, shots)
        }
    })
}

/// Evaluate one job.
fn run_job(
    spec: &StationStudySpec,
    candidate: &StudyCandidate,
    target: &StudyTargetVariant,
    rig_id: &str,
    rig: &CameraRig,
    poses: &[StudyPose],
) -> Result<StudyJobResult, CoreError> {
    let gate = job_gate(spec, candidate, target, poses);
    let reachable: Vec<&StudyPose> = poses.iter().filter(|p| gate.is_reachable(&p.id)).collect();
    let job = JobModel::build(spec, candidate, target, rig_id, rig, &reachable);
    let mut per_policy: Vec<Vec<PoseKpi>> = vec![Vec::new(); candidate.policies.len()];
    for (i, pose) in reachable.iter().enumerate() {
        let kpis = job.pose_kpis(spec, &candidate.policies, target, i, &pose.id)?;
        for (acc, kpi) in per_policy.iter_mut().zip(kpis) {
            acc.push(kpi);
        }
    }
    let policies = candidate
        .policies
        .iter()
        .zip(per_policy)
        .map(|(policy, kpis)| PolicyEvaluation {
            label: policy.label(),
            policy: policy.clone(),
            aggregate: aggregate(&kpis, poses, &gate),
            poses: kpis,
        })
        .collect();
    Ok(StudyJobResult {
        candidate_id: candidate.id.clone(),
        target_id: target.id.clone(),
        rig_id: rig_id.to_string(),
        n_rows: job.model().n_rows(),
        gate,
        policies,
    })
}

/// Mechanical gate of `candidate` for `target` at `poses`.
pub(crate) fn job_gate(
    spec: &StationStudySpec,
    candidate: &StudyCandidate,
    target: &StudyTargetVariant,
    poses: &[StudyPose],
) -> MechanicalGateReport {
    let profile = StationHeightProfile::from_design(&AnnularStationDesign {
        quadrature: spec.quadrature,
        ..candidate.design.clone()
    });
    mechanical_gate(
        &profile,
        poses,
        target.gate_outline_m(),
        spec.sampler.min_clearance_above_station_m,
    )
}

/// Derived lexicographic ranking of every `(candidate, policy)` by severity (worst target and
/// sensor), sorted by [`severity_cmp`]; the worst severe margin only matters when some pair is
/// severe, so one catastrophic corner is visible. The handoff feasible share is carried as a
/// reference column only.
pub fn rank_candidates(spec: &StationStudySpec, jobs: &[StudyJobResult]) -> Vec<CandidateRanking> {
    let mut rows: Vec<CandidateRanking> = Vec::new();
    for candidate in &spec.candidates {
        let resolved = candidate.design.resolve_geometry(Some(spec.quadrature));
        let n_channels = resolved.channels.len();
        let mut extras = Vec::new();
        if candidate.design.cross_polarizer.is_some() {
            extras.push("cross_polarizer".to_string());
        }
        if candidate
            .design
            .family
            .flat_table_layout()
            .is_some_and(|l| l.fill.is_some())
        {
            extras.push("fill_ring".to_string());
        }
        for policy in &candidate.policies {
            let label = policy.label();
            let evals: Vec<(&StudyJobResult, &StudyAggregate)> = jobs
                .iter()
                .filter(|j| j.candidate_id == candidate.id)
                .filter_map(|j| {
                    j.policies
                        .iter()
                        .find(|p| p.label == label)
                        .map(|p| (j, &p.aggregate))
                })
                .collect();
            let Some((lim_job, _)) = evals.iter().max_by(|a, b| {
                a.1.severity
                    .severe_share
                    .total_cmp(&b.1.severity.severe_share)
                    .then(
                        b.1.severity
                            .worst_severe_margin
                            .total_cmp(&a.1.severity.worst_severe_margin),
                    )
            }) else {
                continue;
            };
            let max =
                |f: fn(&StudyAggregate) -> f64| evals.iter().map(|(_, a)| f(a)).fold(0.0, f64::max);
            let min = |f: fn(&StudyAggregate) -> f64| {
                evals
                    .iter()
                    .map(|(_, a)| f(a))
                    .fold(f64::INFINITY, f64::min)
            };
            rows.push(CandidateRanking {
                rank: 0,
                candidate_id: candidate.id.clone(),
                group: candidate.group.clone(),
                policy: label.clone(),
                severe_share: max(|a| a.severity.severe_share),
                limiting_target_id: lim_job.target_id.clone(),
                limiting_rig_id: lim_job.rig_id.clone(),
                worst_severe_margin: min(|a| a.severity.worst_severe_margin),
                degraded_share: max(|a| a.severity.degraded_share),
                quality: min(|a| a.severity.median_degraded_margin),
                min_feasible_share: min(|a| a.feasible_share_all),
                worst_uniformity: min(|a| a.uniformity.worst),
                outer_radius_m: candidate.design.family.outer_radius_m(),
                n_channels,
                max_median_electrical_w: max(|a| a.total_electrical_w.median),
                mechanical_status: if evals
                    .iter()
                    .any(|(j, _)| j.gate.status == MechanicalStatus::ReducedVolume)
                {
                    MechanicalStatus::ReducedVolume
                } else {
                    MechanicalStatus::Clear
                },
                requires_per_camera_shots: policy.requires_per_camera_shots(),
                extras: extras.clone(),
            });
        }
    }
    rows.sort_by(severity_cmp);
    for (i, row) in rows.iter_mut().enumerate() {
        row.rank = i + 1;
    }
    rows
}

/// The simplest single-shot row of `ranking` (see [`CandidateRanking::complexity_cmp`]) that is
/// as good as the top single-shot row within tolerances: severe share at most `severe_tol`
/// above, no severe worst case unless the top has one, degraded share at most `degraded_tol`
/// above.
pub fn simplest_equivalent(
    ranking: &[CandidateRanking],
    severe_tol: f64,
    degraded_tol: f64,
) -> Option<&CandidateRanking> {
    let mut single = ranking.iter().filter(|r| !r.requires_per_camera_shots);
    let top = single.next()?;
    ranking
        .iter()
        .filter(|r| !r.requires_per_camera_shots)
        .filter(|r| {
            r.severe_share <= top.severe_share + severe_tol
                && (r.worst_severe_margin >= 1.0 || top.worst_severe_margin < 1.0)
                && r.degraded_share <= top.degraded_share + degraded_tol
        })
        .min_by(|a, b| a.complexity_cmp(b).then(a.rank.cmp(&b.rank)))
}

/// Run the study. Jobs (`candidate × target × sensor`) run in parallel; results are in
/// candidate, target, sensor order. When `cancel` is raised, remaining jobs are skipped and the
/// report is returned with `cancelled = true` and the completed jobs only.
///
/// # Errors
/// Invalid spec (volume, targets, sensors, duplicate ids) or invalid policy inputs (e.g. a
/// geometric mask on a non-table design).
pub fn run_station_study(
    spec: &StationStudySpec,
    cancel: Option<&AtomicBool>,
    progress: Option<&(dyn Fn(&StudyProgress) + Sync)>,
) -> Result<StationStudyReport, CoreError> {
    spec.validate()?;
    let pose_sets = spec.pose_sets()?;
    let mut sensors_by_target = Vec::with_capacity(spec.targets.len());
    for target in &spec.targets {
        sensors_by_target.push(spec.sensors_at(target.wavelength_nm)?);
    }
    let sensor_ids: Vec<String> = sensors_by_target[0]
        .iter()
        .map(|(id, _)| id.clone())
        .collect();
    let jobs: Vec<(usize, usize, usize)> = (0..spec.candidates.len())
        .flat_map(|c| {
            let sensors = &sensors_by_target;
            (0..spec.targets.len()).flat_map(move |t| (0..sensors[t].len()).map(move |s| (c, t, s)))
        })
        .collect();
    let total_jobs = jobs.len();
    let done = AtomicUsize::new(0);
    let is_cancelled = || cancel.is_some_and(|c| c.load(Ordering::Relaxed));
    let results: Vec<Option<Result<StudyJobResult, CoreError>>> = jobs
        .par_iter()
        .map(|&(c, t, s)| {
            if is_cancelled() {
                return None;
            }
            let (rig_id, rig) = &sensors_by_target[t][s];
            let candidate = &spec.candidates[c];
            let target = &spec.targets[t];
            let result = run_job(spec, candidate, target, rig_id, rig, &pose_sets[t].poses);
            let completed = done.fetch_add(1, Ordering::Relaxed) + 1;
            if let Some(report) = progress {
                report(&StudyProgress {
                    completed_jobs: completed,
                    total_jobs,
                    label: format!("{} / {} / {rig_id}", candidate.id, target.id),
                });
            }
            Some(result)
        })
        .collect();
    let cancelled = results.iter().any(Option::is_none);
    let jobs: Vec<StudyJobResult> = results.into_iter().flatten().collect::<Result<_, _>>()?;
    let ranking = rank_candidates(spec, &jobs);
    Ok(StationStudyReport {
        spec: spec.clone(),
        sensor_ids,
        poses: spec
            .targets
            .iter()
            .zip(pose_sets)
            .map(|(t, poses)| TargetPoses {
                target_id: t.id.clone(),
                poses,
            })
            .collect(),
        jobs,
        ranking,
        cancelled,
    })
}

/// Per-sample maps of one pose under one policy, at the pose's global level.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PoseMap {
    pub candidate_id: String,
    pub policy: String,
    pub target_id: String,
    pub rig_id: String,
    pub pose_id: String,
    pub nx: usize,
    pub ny: usize,
    /// Irradiance (W/m²) at the global level, row-major `iy * nx + ix`.
    pub irradiance_w_m2: Vec<f64>,
    /// Worst glare-to-diffuse ratio over the cameras seeing each sample (`None` if unseen).
    pub gdr: Vec<Option<f64>>,
    /// Worst effective contrast over the cameras seeing each sample (`None` if unseen).
    pub c_eff: Vec<Option<f64>>,
    pub mask: Vec<bool>,
    pub kpi: PoseKpi,
}

/// One `(candidate, target variant, sensor)` job prepared on a subset of its poses, so that
/// callers outside the study driver (pose maps, detector verification) evaluate exactly what the
/// study evaluates: same transport, masks, levels and exposures.
pub struct PreparedStudyJob {
    pub candidate: StudyCandidate,
    pub target: StudyTargetVariant,
    /// The selected poses that pass the mechanical gate, in study order.
    pub poses: Vec<StudyPose>,
    job: JobModel,
}

impl PreparedStudyJob {
    /// Prepare candidate `candidate_id` on target `target_id` and sensor `rig_id` at the study
    /// poses `pose_ids` (unknown or unreachable ids are skipped).
    ///
    /// # Errors
    /// Unknown candidate, target or sensor id, or an invalid spec.
    pub fn prepare(
        spec: &StationStudySpec,
        candidate_id: &str,
        target_id: &str,
        rig_id: &str,
        pose_ids: &[String],
    ) -> Result<Self, CoreError> {
        let not_found = |what: &str, id: &str| CoreError::NotFound(format!("{what} `{id}`"));
        let candidate = spec
            .candidates
            .iter()
            .find(|c| c.id == candidate_id)
            .ok_or_else(|| not_found("candidate", candidate_id))?;
        let (t_idx, target) = spec
            .targets
            .iter()
            .enumerate()
            .find(|(_, t)| t.id == target_id)
            .ok_or_else(|| not_found("target", target_id))?;
        let (_, rig) = spec
            .sensors_at(target.wavelength_nm)?
            .into_iter()
            .find(|(id, _)| id == rig_id)
            .ok_or_else(|| not_found("sensor", rig_id))?;
        let all_poses = spec.pose_sets()?.swap_remove(t_idx).poses;
        let gate = job_gate(spec, candidate, target, &all_poses);
        let poses: Vec<StudyPose> = all_poses
            .into_iter()
            .filter(|p| pose_ids.contains(&p.id) && gate.is_reachable(&p.id))
            .collect();
        let refs: Vec<&StudyPose> = poses.iter().collect();
        let job = JobModel::build(spec, candidate, target, rig_id, &rig, &refs);
        Ok(Self {
            candidate: candidate.clone(),
            target: target.clone(),
            poses,
            job,
        })
    }

    /// The candidate's design as evaluated (study wavelength and quadrature).
    pub fn design(&self) -> &AnnularStationDesign {
        &self.job.design
    }

    /// Station-frame rig input (sensor, target with its pattern, selected poses).
    pub fn rig_input(&self) -> &RigStationInput {
        &self.job.rig_in
    }

    pub fn transport(&self) -> &StationTransport {
        &self.job.transport
    }

    /// KPIs of pose `i` under every policy of the candidate (policy order).
    ///
    /// # Errors
    /// Invalid policy inputs.
    pub fn pose_kpis(&self, spec: &StationStudySpec, i: usize) -> Result<Vec<PoseKpi>, CoreError> {
        let pose = self
            .poses
            .get(i)
            .ok_or_else(|| CoreError::NotFound(format!("prepared pose {i}")))?;
        self.job
            .pose_kpis(spec, &self.candidate.policies, &self.target, i, &pose.id)
    }

    /// Unit-drive channel radiance toward camera `camera_index` at pose `i` on an
    /// `nodes[0] × nodes[1]` node grid; [`PreparedStudyJob::drives`] turns it into the map of a
    /// policy.
    ///
    /// # Errors
    /// Unknown pose or camera, or a grid below `2 × 2`.
    pub fn channel_illumination_map(
        &self,
        i: usize,
        camera_index: usize,
        nodes: [usize; 2],
    ) -> Result<ChannelIlluminationMap, CoreError> {
        evaluate_channel_illumination_map(
            &self.job.design,
            &self.job.transport,
            &self.job.rig_in,
            i,
            camera_index,
            nodes[0],
            nodes[1],
        )
    }

    /// Render scene of the job: the station-frame rig observing the target (with its pattern)
    /// at the selected poses in the dark (the station light comes from illumination maps).
    pub fn scene(&self) -> SceneConfig {
        let rig_in = &self.job.rig_in;
        let mut scene = SceneConfig {
            schema_version: SCENE_SCHEMA_VERSION,
            name: rig_in.name.clone(),
            description: self.job.design.name.clone(),
            rig: rig_in.rig.clone(),
            target: rig_in.target.clone(),
            lighting: LightingLayout::default(),
            active_pose: rig_in
                .poses
                .first()
                .map_or_else(Pose3::identity, |p| p.pose),
            pose_sweep: PoseSweepConfig::Explicit {
                poses: rig_in.poses.clone(),
            },
        };
        scene.lighting.ambient.irradiance_w_m2.value = 0.0;
        scene
    }

    /// Channel drives of `kpi` for camera `camera_id`: its mask (the camera's own for per-camera
    /// policies) at its global level.
    pub fn drives(kpi: &PoseKpi, camera_id: &str) -> Vec<f64> {
        let mask = kpi
            .cameras
            .iter()
            .position(|c| c.camera_id == camera_id)
            .and_then(|k| kpi.camera_masks.get(k))
            .unwrap_or(&kpi.mask);
        mask.iter()
            .map(|&on| if on { kpi.global_level } else { 0.0 })
            .collect()
    }
}

/// Recompute the per-sample maps of `pose_ids` for one `(candidate, policy, target, sensor)`
/// exactly as the study does (same transport, masks and level). Unknown or unreachable pose ids
/// are skipped.
///
/// # Errors
/// Unknown candidate, policy label, target or sensor id, or invalid policy inputs.
pub fn evaluate_pose_maps(
    spec: &StationStudySpec,
    candidate_id: &str,
    policy_label: &str,
    target_id: &str,
    rig_id: &str,
    pose_ids: &[String],
) -> Result<Vec<PoseMap>, CoreError> {
    let prepared = PreparedStudyJob::prepare(spec, candidate_id, target_id, rig_id, pose_ids)?;
    let policy_idx = prepared
        .candidate
        .policies
        .iter()
        .position(|p| p.label() == policy_label)
        .ok_or_else(|| CoreError::NotFound(format!("policy `{policy_label}`")))?;
    let [nx, ny] = prepared.target.effective_sample_grid();
    let job = &prepared.job;
    let mut out = Vec::with_capacity(prepared.poses.len());
    for (i, pose) in prepared.poses.iter().enumerate() {
        let kpi = prepared.pose_kpis(spec, i)?.swap_remove(policy_idx);
        let mask = kpi.mask.clone();
        let mut gdr_map = vec![None; nx * ny];
        let mut c_eff = vec![None; nx * ny];
        for &r in job.pose_rows[i].rows() {
            let (dw, db, s) = row_sums(job.model(), r, &mask);
            let k = job.model().rows[r].sample_index;
            let g = gdr(dw, s);
            gdr_map[k] = Some(gdr_map[k].map_or(g, |v: f64| v.max(g)));
            if db + s > 0.0 {
                let c = (dw + s) / (db + s);
                c_eff[k] = Some(c_eff[k].map_or(c, |v: f64| v.min(c)));
            }
        }
        let irradiance_w_m2 = job.irradiance[i]
            .e_w_m2
            .iter()
            .map(|row| {
                kpi.global_level
                    * row
                        .iter()
                        .zip(&mask)
                        .filter(|&(_, &m)| m)
                        .map(|(e, _)| e)
                        .sum::<f64>()
            })
            .collect();
        out.push(PoseMap {
            candidate_id: prepared.candidate.id.clone(),
            policy: policy_label.to_string(),
            target_id: prepared.target.id.clone(),
            rig_id: rig_id.to_string(),
            pose_id: pose.id.clone(),
            nx,
            ny,
            irradiance_w_m2,
            gdr: gdr_map,
            c_eff,
            mask,
            kpi,
        });
    }
    Ok(out)
}

/// All-ON volumetric field of one candidate with the context needed to render it.
#[derive(Debug, Clone)]
pub struct StudyVolumeField {
    /// The candidate's design at the target's wavelength with the study quadrature.
    pub design: AnnularStationDesign,
    /// Envelope of sensor `rig_id` observing the target at every sampled pose (pupils, bounds).
    pub envelope: StationEnvelopeConstraints,
    pub field: VolumeIlluminationField,
}

/// Volumetric illumination field of candidate `candidate_id` with every channel at full drive,
/// at the wavelength and material of target `target_id`, for the pupils of sensor `rig_id`, over
/// the study's working volume (`field_spec.shape` is replaced by `spec.volume`). Masks are
/// pose-specific, so the field is that of the all-ON state.
///
/// # Errors
/// Unknown candidate, target or sensor id, or an invalid spec.
pub fn study_volume_field(
    spec: &StationStudySpec,
    candidate_id: &str,
    target_id: &str,
    rig_id: &str,
    field_spec: &VolumeFieldSpec,
) -> Result<StudyVolumeField, CoreError> {
    let candidate = spec
        .candidates
        .iter()
        .find(|c| c.id == candidate_id)
        .ok_or_else(|| CoreError::NotFound(format!("candidate `{candidate_id}`")))?;
    let (t_idx, target) = spec
        .targets
        .iter()
        .enumerate()
        .find(|(_, t)| t.id == target_id)
        .ok_or_else(|| CoreError::NotFound(format!("target `{target_id}`")))?;
    let (_, rig) = spec
        .sensors_at(target.wavelength_nm)?
        .into_iter()
        .find(|(id, _)| id == rig_id)
        .ok_or_else(|| CoreError::NotFound(format!("sensor `{rig_id}`")))?;
    let poses = spec.pose_sets()?.swap_remove(t_idx).poses;
    let pose_refs: Vec<&StudyPose> = poses.iter().collect();
    let rig_in = study_rig_input(rig_id, &rig, target, &pose_refs);
    let envelope = combine_station_envelopes(
        std::slice::from_ref(&rig_in),
        spec.sampler.min_clearance_above_station_m,
        0.0,
    )?;
    let design = AnnularStationDesign {
        quadrature: spec.quadrature,
        ..design_at_wavelength(&candidate.design, target.wavelength_nm)
    };
    let cfg = TransportBuildConfig {
        sample_grid_nx: target.sample_grid[0],
        sample_grid_ny: target.sample_grid[1],
        radiosity: spec.radiosity,
        ambient_w_m2: 0.0,
        ambient_wavelength_nm: target.wavelength_nm,
        use_cache: false,
    };
    // Patch fluxes only: no response rows are needed.
    let transport = build_station_transport(&design, None, &[(&rig_in, &[])], &cfg);
    let drives = vec![1.0; transport.linear_model.n_channels()];
    let field_spec = VolumeFieldSpec {
        shape: Some(spec.volume.clone()),
        ..field_spec.clone()
    };
    let field = evaluate_volume_illumination_field(
        &design,
        &transport,
        &drives,
        &envelope,
        &target.material,
        &field_spec,
    );
    Ok(StudyVolumeField {
        design,
        envelope,
        field,
    })
}
