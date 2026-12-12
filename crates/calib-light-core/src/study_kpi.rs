//! Per-pose binary channel masks (illumination policies) and the per-pose KPIs of a station study.
//!
//! All rates come from a [`LinearResponseModel`] (`e⁻ / (ms · unit drive)`) and the
//! camera-independent unit-drive irradiance rows of [`crate::evaluate_unit_irradiance_rows`]. A
//! policy chooses a binary ON/OFF vector `m` per pose; the pose is then driven at one global level
//! `g` (all ON channels at drive `g`), which fixes absolute signal and power but cancels in every
//! ratio KPI (uniformity, glare-to-diffuse ratio, contrast).

use std::cmp::Ordering;
use std::f64::consts::PI;

use nalgebra::{Point3, Vector3};
use serde::{Deserialize, Serialize};

use crate::annular_geom::{AnnularStationDesign, ResolvedStationGeometry};
use crate::error::CoreError;
use crate::sector_mask::{MaskTarget, SectorMaskParams, compute_sector_mask};
use crate::study_camera_kpi::{
    CameraKpi, MARGIN_CAP, PoseRows, PoseSeverity, SeverityThresholds, camera_kpis_limited,
    exposure_factors,
};
use crate::transport::{LinearResponseModel, PoseFrame};
use crate::units::{SpectralCurve, Tagged};

/// Illumination policy evaluated per pose.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum StudyPolicy {
    /// Every channel ON.
    AllOn,
    /// Flat tables only: geometric sector mask of [`compute_sector_mask`] from the pose, the rig
    /// cameras and the table layout; rim cells are switched by their angle to the specular
    /// footprints (see [`geometric_channel_mask`]).
    GeometricMask(SectorMaskParams),
    /// Any family: greedy ON/OFF search on the pose's own response rows (see [`oracle_mask`]).
    OracleMask { max_gdr: f64, min_on_fraction: f64 },
    /// Per pose, the mask with the best severity objective ([`PoseSeverity::objective_cmp`]:
    /// fewest severe cameras, then fewest degraded, then margins) among all-ON and the geometric
    /// masks at `margins_deg` (flat tables only; other families: all-ON); with `refine`,
    /// followed by a greedy ON→OFF descent on that objective (see [`balanced_mask`]). All-ON is
    /// a candidate, so the result is never worse than all-ON.
    BalancedMask {
        margins_deg: Vec<f64>,
        refine: bool,
        min_on_fraction: f64,
    },
    /// Upper bound only: a refined [`StudyPolicy::BalancedMask`] chosen per camera (geometric
    /// masks from that camera's footprints alone); needs one shot per camera.
    PerCameraMask {
        margins_deg: Vec<f64>,
        min_on_fraction: f64,
    },
}

impl StudyPolicy {
    /// Short stable label used in tables and file names.
    pub fn label(&self) -> String {
        match self {
            StudyPolicy::AllOn => "all_on".into(),
            StudyPolicy::GeometricMask(p) => format!("geo_m{}", p.margin_deg),
            StudyPolicy::OracleMask { max_gdr, .. } => format!("oracle_g{max_gdr}"),
            StudyPolicy::BalancedMask { refine: false, .. } => "balanced".into(),
            StudyPolicy::BalancedMask { refine: true, .. } => "balanced_oracle".into(),
            StudyPolicy::PerCameraMask { .. } => "per_camera_ub".into(),
        }
    }

    /// Whether the policy needs one exposure per camera with a different mask (an upper bound,
    /// not a single-shot policy).
    pub fn requires_per_camera_shots(&self) -> bool {
        matches!(self, StudyPolicy::PerCameraMask { .. })
    }
}

/// Channel ON flags (one per channel of `design`) of the geometric sector mask for one pose.
///
/// Table cells follow [`compute_sector_mask`] on the bridged layout
/// ([`crate::StationCandidateFamily::sector_table_layout`]); its `min_on_fraction` fallback is
/// an area fraction of the table cells. Rim cells (if any) are switched OFF when some specular
/// footprint axis passes within `margin_deg` of the cell: the cell surface is sampled on a
/// `5 × 3` (azimuth × slant) grid and each sample's angle to the mirror direction is reduced by
/// the angle subtended by half the sample spacing, which makes the test conservative. Fill-ring
/// LEDs (if any) are switched OFF when a footprint axis passes within `margin_deg` plus the
/// emitter's angular radius of the LED.
///
/// # Errors
/// [`CoreError::InvalidConfig`] if the design is not a flat table or the mask inputs are invalid.
pub fn geometric_channel_mask(
    design: &AnnularStationDesign,
    frame: &PoseFrame,
    grid: [usize; 2],
    params: &SectorMaskParams,
) -> Result<Vec<bool>, CoreError> {
    let (Some(table), Some(layout)) = (
        design.family.sector_table_layout(),
        design.family.flat_table_layout(),
    ) else {
        return Err(CoreError::InvalidConfig(format!(
            "geometric sector mask needs a flat sector table, design `{}` is `{}`",
            design.id,
            design.family.family_label()
        )));
    };
    let target = MaskTarget {
        station_se3_target: frame.station_se3_target,
        width_m: frame.target_width_m,
        height_m: frame.target_height_m,
        grid,
    };
    let params = SectorMaskParams {
        outline_samples: 0,
        ..params.clone()
    };
    let mask = compute_sector_mask(&target, &frame.cameras, &table, &params)?;
    let mut on = mask.on;
    if let Some(rim) = layout.rim {
        let margin = params.margin_deg.to_radians();
        const N_AZ: usize = 5;
        const N_SLANT: usize = 3;
        let slant = rim.height_m / rim.tilt_rad.sin();
        for sector in 0..layout.n_sectors {
            let phi0 = layout.sector_start_rad(sector);
            let dphi = layout.sector_width_rad();
            let half_spacing =
                0.5 * (rim.top_radius_m * dphi / N_AZ as f64).max(slant / N_SLANT as f64);
            let hit = mask.footprints.iter().any(|fp| {
                let apex = Point3::from(fp.target_point_station_m);
                let axis = Vector3::from(fp.mirror_dir_station);
                (0..N_AZ).any(|ia| {
                    let phi = phi0 + dphi * (ia as f64 + 0.5) / N_AZ as f64;
                    (0..N_SLANT).any(|is| {
                        let t = (is as f64 + 0.5) / N_SLANT as f64;
                        let r = rim.base_radius_m + t * (rim.top_radius_m - rim.base_radius_m);
                        let p = Point3::new(
                            r * phi.cos(),
                            r * phi.sin(),
                            layout.z_m + t * rim.height_m,
                        );
                        let d = p - apex;
                        let dist = d.norm();
                        dist > 0.0 && d.angle(&axis) - (half_spacing / dist).atan() <= margin
                    })
                })
            });
            on.push(!hit);
        }
    }
    if let Some(fill) = &layout.fill {
        let margin = params.margin_deg.to_radians();
        for k in 0..fill.n_leds {
            let (pos, _) = fill.led_frame(k, layout.rotate_rz_rad);
            let p = Point3::from(pos);
            let hit = mask.footprints.iter().any(|fp| {
                let d = p - Point3::from(fp.target_point_station_m);
                let dist = d.norm();
                dist > 0.0
                    && d.angle(&Vector3::from(fp.mirror_dir_station))
                        - (fill.emitter_radius_mm * 1e-3 / dist).atan()
                        <= margin
            });
            on.push(!hit);
        }
    }
    Ok(on)
}

/// Per-row sums `(D_white, D_black, S)` of `model` over the ON channels of `mask`.
pub(crate) fn row_sums(model: &LinearResponseModel, row: usize, mask: &[bool]) -> (f64, f64, f64) {
    let mut sums = (0.0, 0.0, 0.0);
    for (j, _) in mask.iter().enumerate().filter(|&(_, &on)| on) {
        sums.0 += model.d_white_rate[row][j];
        sums.1 += model.d_black_rate[row][j];
        sums.2 += model.s_rate[row][j];
    }
    sums
}

/// Glare-to-diffuse ratio `S / D_white` of one row: `0` without light, `∞` for pure glare.
pub(crate) fn gdr(d_white: f64, s: f64) -> f64 {
    if d_white > 0.0 {
        s / d_white
    } else if s > 0.0 {
        f64::INFINITY
    } else {
        0.0
    }
}

/// ON-area floor of the oracle searches: channel weights (cell areas, or ones for LED-fed
/// families) and the minimum ON weight.
#[derive(Debug, Clone, PartialEq)]
pub struct OnFloor {
    weights: Vec<f64>,
    min_on_weight: f64,
}

impl OnFloor {
    /// Floor of `min_on_fraction` of the total weight; channels of zero weight (e.g. fill LEDs of
    /// a table) never count toward it. Without positive weights, every channel weighs one.
    pub fn new(weights: &[f64], min_on_fraction: f64) -> Self {
        let weights = if weights.iter().any(|&w| w > 0.0) {
            weights.iter().map(|&w| w.max(0.0)).collect()
        } else {
            vec![1.0; weights.len()]
        };
        let total: f64 = weights.iter().sum();
        Self {
            min_on_weight: min_on_fraction.clamp(0.0, 1.0) * total,
            weights,
        }
    }

    fn on_weight(&self, mask: &[bool]) -> f64 {
        self.weights
            .iter()
            .zip(mask)
            .filter(|&(_, &on)| on)
            .map(|(w, _)| w)
            .sum()
    }

    /// Whether `mask` respects the floor (with a relative tolerance for summation order).
    fn admits(&self, mask: &[bool]) -> bool {
        self.admits_weight(self.on_weight(mask))
    }

    fn admits_weight(&self, on_weight: f64) -> bool {
        on_weight >= self.min_on_weight * (1.0 - 1e-9) && on_weight > 0.0
    }
}

/// One greedy descent of [`oracle_mask`] from `start`; returns the final mask and its worst GDR.
fn greedy_descent(
    model: &LinearResponseModel,
    rows: &[usize],
    start: Vec<bool>,
    max_gdr: f64,
    floor: &OnFloor,
) -> (Vec<bool>, f64) {
    let mut mask = start;
    let mut sums: Vec<(f64, f64)> = rows
        .iter()
        .map(|&r| {
            let (dw, _, s) = row_sums(model, r, &mask);
            (dw, s)
        })
        .collect();
    let worst = |sums: &[(f64, f64)]| sums.iter().map(|&(d, s)| gdr(d, s)).fold(0.0, f64::max);
    let mut current = worst(&sums);
    let mut on_weight = floor.on_weight(&mask);
    loop {
        if current < max_gdr {
            return (mask, current);
        }
        let mut best: Option<(usize, f64)> = None;
        for j in (0..mask.len())
            .filter(|&j| mask[j] && floor.admits_weight(on_weight - floor.weights[j]))
        {
            let g = rows
                .iter()
                .zip(&sums)
                .map(|(&r, &(d, s))| gdr(d - model.d_white_rate[r][j], s - model.s_rate[r][j]))
                .fold(0.0, f64::max);
            if best.is_none_or(|(_, bg)| g < bg) {
                best = Some((j, g));
            }
        }
        match best {
            Some((j, g)) if g < current => {
                mask[j] = false;
                on_weight -= floor.weights[j];
                for (&r, sum) in rows.iter().zip(sums.iter_mut()) {
                    sum.0 -= model.d_white_rate[r][j];
                    sum.1 -= model.s_rate[r][j];
                }
                current = g;
            }
            _ => return (mask, current),
        }
    }
}

/// Oracle ON/OFF mask of one pose from its response `rows`.
///
/// Deterministic greedy descent: from a start mask, repeatedly switch OFF the ON channel whose
/// removal minimises the worst-row `S / D_white` (ties: lowest channel index) among those whose
/// removal keeps the ON area above `floor`, and stop as soon as the worst GDR is `< max_gdr` or
/// no admissible removal lowers the worst GDR. The descent runs from all-ON and from every seed
/// respecting the floor; the result is the best terminal mask: among those meeting `max_gdr` the
/// one with most channels ON (then lowest GDR), otherwise the one with lowest GDR (then most ON);
/// remaining ties go to the earliest run.
///
/// The floor is an area fraction of the emitting cells ([`OnFloor`]), the same measure as the
/// geometric mask's fallback; LED-fed families weigh every channel equally.
///
/// Guarantee: for any seed `m` respecting the floor, the result's worst GDR is
/// `≤ max(worst_gdr(m), max_gdr)` — so seeding with the geometric mask makes the oracle never
/// worse than it beyond the target limit. The worst GDR is also never above the all-ON value. No
/// optimality claim is made beyond that.
pub fn oracle_mask(
    model: &LinearResponseModel,
    rows: &[usize],
    max_gdr: f64,
    floor: &OnFloor,
    seeds: &[Vec<bool>],
) -> Vec<bool> {
    let n = model.n_channels();
    let starts = std::iter::once(vec![true; n]).chain(
        seeds
            .iter()
            .filter(|s| s.len() == n && floor.admits(s))
            .cloned(),
    );
    let mut best: Option<(Vec<bool>, f64)> = None;
    for start in starts {
        let (mask, g) = greedy_descent(model, rows, start, max_gdr, floor);
        let n_on = |m: &[bool]| m.iter().filter(|&&on| on).count();
        let better = match &best {
            None => true,
            Some((bm, bg)) => {
                let (meets, b_meets) = (g < max_gdr, *bg < max_gdr);
                match (meets, b_meets) {
                    (true, false) => true,
                    (false, true) => false,
                    (true, true) => n_on(&mask) > n_on(bm) || (n_on(&mask) == n_on(bm) && g < *bg),
                    (false, false) => g < *bg || (g == *bg && n_on(&mask) > n_on(bm)),
                }
            }
        };
        if better {
            best = Some((mask, g));
        }
    }
    best.map_or_else(|| vec![true; n], |(m, _)| m)
}

/// Required effective contrast of a target variant.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ContrastRequirement {
    /// `C_eff ≥ min_c_eff`.
    Absolute { min_c_eff: f64 },
    /// `C_eff ≥ fraction · ρ_white / ρ_black` (native diffuse contrast at the study wavelength).
    FractionOfNative { fraction: f64 },
}

impl ContrastRequirement {
    /// Minimum `C_eff` for a target of native contrast `native`.
    pub fn min_c_eff(&self, native: f64) -> f64 {
        match *self {
            ContrastRequirement::Absolute { min_c_eff } => min_c_eff,
            ContrastRequirement::FractionOfNative { fraction } => fraction * native,
        }
    }
}

/// Absolute-level and electrical-power model of a study (all values `Assumed` unless measured).
///
/// Operating point of a pose under a mask: every camera exposes at most
/// `exposure_bounds_ms[1]`, so the drive level must be at least `max_c k_c / t_max`
/// ([`crate::exposure_factors`]) to bring every camera's brightest white sample to the well fill
/// (`required_level`). The rated loads cap the drive: a surface-emitting cell may not draw more
/// than `rated_cell_load_w_m2 × area`, and all ON channels together not more than
/// `rated_total_electrical_w`. When the cap is below the required level the pose is
/// *exposure-limited*: it runs at the cap and the cameras that need more light stay below the
/// well fill (lower CNR).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct StudyPowerModel {
    /// Target white-signal fill of the brightest row as a fraction of full well.
    pub well_fill_fraction: f64,
    /// Reference exposure (ms) at which the fill is reached.
    pub reference_exposure_ms: f64,
    /// Admissible exposure range (ms).
    pub exposure_bounds_ms: [f64; 2],
    /// LED wall-plug efficiency versus wavelength (nm).
    pub led_wall_plug_efficiency: Tagged<SpectralCurve>,
    /// Cavity + diffuser efficiency of surface-emitting cells (LED optical → exitance).
    pub cavity_diffuser_efficiency: Tagged<f64>,
    /// Rated electrical power per channel (W).
    pub rated_channel_electrical_w: Tagged<f64>,
    /// Rated electrical load per emitting area (W/m²) of a surface-emitting cell; `None`
    /// (`null`): uncapped. LED channels without a cell area are not capped by it.
    pub rated_cell_load_w_m2: Option<Tagged<f64>>,
    /// Rated electrical power (W) of all ON channels together; `None`: uncapped.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rated_total_electrical_w: Option<Tagged<f64>>,
}

/// Default rated cell load (W/m²): 0.1 W/cm², a continuous rating for mid-power LEDs on an
/// aluminium-core board behind the diffuser cavity, cooled through a finned heat sink with forced
/// air (natural convection alone dissipates only ≈ 0.03–0.05 W/cm² at a 40 K rise).
pub const DEFAULT_RATED_CELL_LOAD_W_M2: f64 = 1000.0;

impl Default for StudyPowerModel {
    fn default() -> Self {
        Self {
            well_fill_fraction: 0.70,
            reference_exposure_ms: 20.0,
            exposure_bounds_ms: [0.2, 20.0],
            led_wall_plug_efficiency: Tagged::assumed(
                SpectralCurve::from_points(vec![[405.0, 0.35], [525.0, 0.30]]),
                Some("Handoff §5 LED wall-plug efficiency".into()),
            ),
            cavity_diffuser_efficiency: Tagged::assumed(
                0.50,
                Some("Handoff §5 cavity + diffuser efficiency".into()),
            ),
            rated_channel_electrical_w: Tagged::assumed(
                3.0,
                Some("Nominal rated electrical power per channel".into()),
            ),
            rated_cell_load_w_m2: Some(Tagged::assumed(
                DEFAULT_RATED_CELL_LOAD_W_M2,
                Some(
                    "0.1 W/cm²: continuous LED board load behind a diffuser, finned heat sink \
                     with forced air"
                        .into(),
                ),
            )),
            rated_total_electrical_w: None,
        }
    }
}

/// Thresholds of a study: the per-camera severity model that drives the ranking, and the handoff
/// thresholds kept as a reference (`handoff_strict`, not an acceptance criterion; its contrast
/// limit is per target variant).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct StudyThresholds {
    /// Handoff reference: pass iff worst-row `S / D_white < max_gdr` ...
    pub max_gdr: f64,
    /// ... and irradiance uniformity `E_min / E_max ≥ min_uniformity` (and the contrast).
    pub min_uniformity: f64,
    /// Per-camera severity model.
    pub severity: SeverityThresholds,
}

impl Default for StudyThresholds {
    fn default() -> Self {
        Self {
            max_gdr: 0.05,
            min_uniformity: 0.70,
            severity: SeverityThresholds::default(),
        }
    }
}

/// Per-channel emitter facts needed by the power model.
#[derive(Debug, Clone, PartialEq)]
pub struct ChannelEmitters {
    /// LED optical power per unit drive (W).
    pub optical_w_per_unit: Vec<f64>,
    /// Emitting cell area (m²) per channel for surface-emitting families (`0` for LED channels
    /// such as a table's fill ring), `None` for LED-fed families.
    pub cell_area_m2: Option<Vec<f64>>,
    /// Diffuser transmission of surface emitters (`1` otherwise).
    pub transmission: f64,
}

impl ChannelEmitters {
    /// Emitter facts of `design` resolved as `resolved` (channel order of the transport).
    pub fn of(design: &AnnularStationDesign, resolved: &ResolvedStationGeometry) -> Self {
        let transmission = design.family.surface_emitter_transmission();
        let cell_area_m2 = transmission.map(|_| {
            resolved
                .channels
                .iter()
                .map(|ch| {
                    resolved
                        .patches
                        .iter()
                        .filter(|p| p.sector_idx == ch.sector_idx && p.ring_idx == ch.ring_idx)
                        .map(|p| p.area_m2)
                        .sum()
                })
                .collect()
        });
        Self {
            optical_w_per_unit: resolved
                .channels
                .iter()
                .map(|c| c.optical_w_per_unit_drive)
                .collect(),
            cell_area_m2,
            transmission: transmission.unwrap_or(1.0),
        }
    }

    /// Emitting cell area (m²) of channel `j`, `None` for LED channels.
    fn cell_area(&self, j: usize) -> Option<f64> {
        self.cell_area_m2
            .as_ref()?
            .get(j)
            .copied()
            .filter(|&a| a > 0.0)
    }

    /// Unit-drive radiance (W m⁻² sr⁻¹) of channel `j`'s cell, `L = T · P / (π A)`.
    fn unit_radiance(&self, j: usize) -> Option<f64> {
        self.cell_area(j)
            .map(|area| self.transmission * self.optical_w_per_unit[j] / (PI * area))
    }

    /// Mask floor of `min_on_fraction` of the emitting cell area (channel count for LED-fed
    /// families).
    pub fn on_floor(&self, min_on_fraction: f64) -> OnFloor {
        let weights: Vec<f64> = (0..self.optical_w_per_unit.len())
            .map(|j| self.cell_area(j).unwrap_or(0.0))
            .collect();
        OnFloor::new(&weights, min_on_fraction)
    }
}

/// KPIs of one pose under one mask.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PoseKpi {
    pub pose_id: String,
    /// Response rows (camera × visible sample) of the pose.
    pub n_rows: usize,
    pub n_on: usize,
    pub on_channel_fraction: f64,
    /// ON fraction of the emitting area (surface emitters only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub on_area_fraction: Option<f64>,
    /// Irradiance uniformity `E_min / E_max` over the target sample grid (camera independent).
    pub uniformity: f64,
    /// Coefficient of variation of the irradiance over the sample grid.
    pub irradiance_cv: f64,
    /// Worst over cameras of the white diffuse signal uniformity `min / max` over its rows.
    pub camera_diffuse_uniformity: f64,
    /// Worst-row glare-to-diffuse ratio `S / D_white`.
    pub max_gdr: f64,
    /// Worst-row effective contrast `(D_white + S) / (D_black + S)`.
    pub min_c_eff: f64,
    /// Mean irradiance (W/m²) at unit drive of the ON channels.
    pub mean_irradiance_unit_w_m2: f64,
    /// Mean irradiance per unit cell radiance (sr): `E_mean / L_max` over ON cells, surface
    /// emitters only.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mean_irradiance_per_radiance_sr: Option<f64>,
    /// Global drive level reaching the well fill at the reference exposure.
    pub global_level: f64,
    /// Largest required cell radiance (W m⁻² sr⁻¹) at `global_level`, surface emitters only.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_cell_radiance_w_m2_sr: Option<f64>,
    /// Largest and total electrical power (W) of the ON channels at `global_level`.
    pub max_channel_electrical_w: f64,
    pub total_electrical_w: f64,
    /// Exposure (ms) reaching the well fill with the hottest ON channel at rated power.
    pub exposure_at_rated_ms: f64,
    pub reaches_well_at_rated: bool,
    /// Drive level bringing every camera's brightest white sample to the well fill within the
    /// longest admissible exposure (see [`StudyPowerModel`]).
    #[serde(default)]
    pub required_level: f64,
    /// Drive level used: `required_level`, or the rated-load cap when that is lower.
    #[serde(default)]
    pub operating_level: f64,
    /// The rated loads cap the drive below `required_level`: some camera stays below the well
    /// fill at the longest exposure.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub exposure_limited: bool,
    /// Worst camera's achieved / target well fill (`1` unless exposure-limited).
    #[serde(default = "one")]
    pub min_fill_ratio: f64,
    /// Largest cell and total electrical power (W) of the ON channels at `operating_level`.
    #[serde(default)]
    pub operating_max_channel_electrical_w: f64,
    #[serde(default)]
    pub operating_total_electrical_w: f64,
    pub gdr_ok: bool,
    pub contrast_ok: bool,
    pub uniformity_ok: bool,
    /// Handoff reference verdict.
    pub feasible: bool,
    /// Most violated normalised KPI, `min(U/U_min, GDR_max/GDR, C/C_min)` (`≥ 1` iff all pass).
    pub margin: f64,
    /// ON flags per channel (for per-camera masks: the union of the camera masks).
    pub mask: Vec<bool>,
    /// Per-camera KPIs (camera = unit of exposure).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cameras: Vec<CameraKpi>,
    /// Worst-camera aggregates of `cameras`: white-signal uniformity, CNR (with the severity
    /// model's exposure mode), glare-gradient proxy and Michelson contrast.
    #[serde(default)]
    pub worst_camera_uniformity: f64,
    #[serde(default)]
    pub min_cnr: f64,
    #[serde(default)]
    pub max_glare_gradient: f64,
    #[serde(default)]
    pub min_michelson: f64,
    /// Severity of the pose's cameras.
    #[serde(default)]
    pub severity: PoseSeverity,
    /// Per-camera masks (order of `cameras`) of a per-camera policy.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub camera_masks: Vec<Vec<bool>>,
    /// Set for per-camera policies, which need one shot per camera (upper bound only).
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub requires_per_camera_shots: bool,
}

fn one() -> f64 {
    1.0
}

/// Drive levels of one pose under one mask (see [`StudyPowerModel`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OperatingPoint {
    /// Level filling every camera within the longest exposure.
    pub required_level: f64,
    /// Highest level the rated loads admit for the mask (`∞` when uncapped).
    pub cap_level: f64,
    /// `min(required_level, cap_level)`.
    pub operating_level: f64,
    /// Largest `level × exposure` product a camera can reach (`∞` unless exposure-limited).
    pub max_product: f64,
}

impl OperatingPoint {
    /// Whether the cap binds.
    pub fn exposure_limited(&self) -> bool {
        self.max_product.is_finite()
    }
}

/// Inputs of [`evaluate_pose_kpi`] that are fixed per study job.
pub struct KpiContext<'a> {
    pub model: &'a LinearResponseModel,
    pub emitters: &'a ChannelEmitters,
    pub power: &'a StudyPowerModel,
    pub thresholds: &'a StudyThresholds,
    pub wavelength_nm: f64,
    /// Minimum effective contrast for the target variant.
    pub min_c_eff: f64,
    /// Feature pitch (m) of the target pattern (glare-gradient proxy).
    pub feature_pitch_m: f64,
}

impl KpiContext<'_> {
    /// Per-camera KPIs of `rows` at global level `level` with `level × exposure` products capped
    /// at `max_product`.
    fn cameras(
        &self,
        rows: &PoseRows,
        sums: &[(f64, f64, f64)],
        level: f64,
        max_product: f64,
    ) -> Vec<CameraKpi> {
        camera_kpis_limited(
            rows,
            sums,
            self.power.well_fill_fraction,
            self.feature_pitch_m,
            level,
            max_product,
        )
    }

    /// Severity of `mask` with per-row sums `sums` at its operating point (the drive level
    /// itself cancels; only an exposure limit changes the classes).
    fn severity(&self, rows: &PoseRows, sums: &[(f64, f64, f64)], mask: &[bool]) -> PoseSeverity {
        let op = self.operating_point(rows, sums, mask);
        self.thresholds
            .severity
            .classify_pose(&mut self.cameras(rows, sums, 1.0, op.max_product))
    }

    /// Electrical power (W) of channel `j` per unit drive: cells through the cavity and
    /// diffuser, LEDs directly.
    fn unit_electrical_w(&self, j: usize) -> f64 {
        let wall_plug = self
            .power
            .led_wall_plug_efficiency
            .value
            .sample(self.wavelength_nm)
            .max(1e-6);
        let optical = self.emitters.optical_w_per_unit[j];
        match self.emitters.unit_radiance(j) {
            // pi * L * A / (eta_cav * eta_wp) with L = T * P / (pi * A).
            Some(_) => {
                let cavity = self.power.cavity_diffuser_efficiency.value.max(1e-6);
                self.emitters.transmission * optical / (cavity * wall_plug)
            }
            None => optical / wall_plug,
        }
    }

    /// Highest drive level the rated loads admit for `mask` (`∞` when nothing caps it).
    pub fn cap_level(&self, mask: &[bool]) -> f64 {
        let mut cap = f64::INFINITY;
        let mut total = 0.0;
        for j in (0..mask.len()).filter(|&j| mask[j]) {
            let unit = self.unit_electrical_w(j);
            total += unit;
            if let (Some(load), Some(area)) =
                (&self.power.rated_cell_load_w_m2, self.emitters.cell_area(j))
                && unit > 0.0
            {
                cap = cap.min(load.value * area / unit);
            }
        }
        if let Some(rated) = &self.power.rated_total_electrical_w
            && total > 0.0
        {
            cap = cap.min(rated.value / total);
        }
        cap.max(0.0)
    }

    /// Operating point of `mask` with per-row sums `sums` (see [`StudyPowerModel`]).
    pub fn operating_point(
        &self,
        rows: &PoseRows,
        sums: &[(f64, f64, f64)],
        mask: &[bool],
    ) -> OperatingPoint {
        let t_max = self.power.exposure_bounds_ms[1].max(1e-9);
        let required_level = exposure_factors(rows, sums, self.power.well_fill_fraction)
            .into_iter()
            .fold(0.0, f64::max)
            / t_max;
        let cap_level = self.cap_level(mask);
        if required_level <= cap_level {
            OperatingPoint {
                required_level,
                cap_level,
                operating_level: required_level,
                max_product: f64::INFINITY,
            }
        } else {
            OperatingPoint {
                required_level,
                cap_level,
                operating_level: cap_level,
                max_product: cap_level * t_max,
            }
        }
    }
}

/// Evaluate the KPIs of one pose with response `rows`, unit irradiance `irradiance[sample][ch]`
/// and ON flags `mask`.
pub fn evaluate_pose_kpi(
    ctx: &KpiContext,
    pose_id: &str,
    rows: &PoseRows,
    irradiance: &[Vec<f64>],
    mask: Vec<bool>,
) -> PoseKpi {
    let model = ctx.model;
    let n = mask.len().max(1);
    let n_on = mask.iter().filter(|&&on| on).count();
    let on_area_fraction = ctx.emitters.cell_area_m2.as_ref().map(|areas| {
        let total: f64 = areas.iter().sum();
        let on: f64 = areas
            .iter()
            .zip(&mask)
            .filter(|&(_, &m)| m)
            .map(|(a, _)| a)
            .sum();
        if total > 0.0 { on / total } else { 0.0 }
    });

    // Camera-independent irradiance over the sample grid.
    let e: Vec<f64> = irradiance
        .iter()
        .map(|row| {
            row.iter()
                .zip(&mask)
                .filter(|&(_, &m)| m)
                .map(|(e, _)| e)
                .sum()
        })
        .collect();
    let (e_min, e_max) = e
        .iter()
        .fold((f64::INFINITY, 0.0_f64), |(a, b), &v| (a.min(v), b.max(v)));
    let e_mean = if e.is_empty() {
        0.0
    } else {
        e.iter().sum::<f64>() / e.len() as f64
    };
    let uniformity = if e_max > 0.0 { e_min / e_max } else { 0.0 };
    let irradiance_cv = if e_mean > 0.0 {
        (e.iter().map(|v| (v - e_mean).powi(2)).sum::<f64>() / e.len() as f64).sqrt() / e_mean
    } else {
        0.0
    };

    // Camera rows: glare, contrast, per-camera diffuse uniformity and the global level.
    let sums = rows.sums(model, &mask);
    let mut max_gdr = 0.0_f64;
    let mut min_c_eff = f64::INFINITY;
    let mut level = f64::INFINITY;
    let mut per_camera: Vec<(&str, f64, f64)> = Vec::new();
    for (&r, &(dw, db, s)) in rows.rows().iter().zip(&sums) {
        max_gdr = max_gdr.max(gdr(dw, s));
        if db + s > 0.0 {
            min_c_eff = min_c_eff.min((dw + s) / (db + s));
        }
        let peak = (dw + s) * ctx.power.reference_exposure_ms;
        if peak > 0.0 {
            level = level.min(ctx.power.well_fill_fraction * model.camera_full_well_e[r] / peak);
        }
        let cam = model.rows[r].camera_id.as_str();
        match per_camera.iter_mut().find(|(c, ..)| *c == cam) {
            Some(entry) => {
                entry.1 = entry.1.min(dw);
                entry.2 = entry.2.max(dw);
            }
            None => per_camera.push((cam, dw, dw)),
        }
    }
    let camera_diffuse_uniformity = per_camera
        .iter()
        .map(|&(_, lo, hi)| if hi > 0.0 { lo / hi } else { 0.0 })
        .fold(1.0_f64, f64::min);
    let min_c_eff = if min_c_eff.is_finite() {
        min_c_eff
    } else {
        0.0
    };
    let global_level = if level.is_finite() { level } else { 0.0 };

    // Power at the global level and at the operating level.
    let op = ctx.operating_point(rows, &sums, &mask);
    let mut max_channel_electrical_w = 0.0_f64;
    let mut total_electrical_w = 0.0;
    let mut max_radiance: Option<f64> = None;
    for j in (0..mask.len()).filter(|&j| mask[j]) {
        if let Some(l) = ctx.emitters.unit_radiance(j) {
            max_radiance = Some(max_radiance.map_or(l, |m: f64| m.max(l)));
        }
        let electrical = global_level * ctx.unit_electrical_w(j);
        max_channel_electrical_w = max_channel_electrical_w.max(electrical);
        total_electrical_w += electrical;
    }
    let to_operating = if global_level > 0.0 {
        op.operating_level / global_level
    } else {
        0.0
    };
    let rated = ctx.power.rated_channel_electrical_w.value.max(1e-9);
    let exposure_at_rated_ms = ctx.power.reference_exposure_ms * max_channel_electrical_w / rated;
    let reaches_well_at_rated =
        global_level > 0.0 && exposure_at_rated_ms <= ctx.power.exposure_bounds_ms[1];

    let has_rows = !rows.rows().is_empty();
    let gdr_ok = has_rows && max_gdr < ctx.thresholds.max_gdr;
    let contrast_ok = has_rows && min_c_eff >= ctx.min_c_eff;
    let uniformity_ok = uniformity >= ctx.thresholds.min_uniformity;
    let ratio = |num: f64, den: f64| if den > 0.0 { num / den } else { f64::INFINITY };
    let margin = if has_rows {
        ratio(uniformity, ctx.thresholds.min_uniformity)
            .min(ratio(ctx.thresholds.max_gdr, max_gdr))
            .min(ratio(min_c_eff, ctx.min_c_eff))
            .min(MARGIN_CAP)
    } else {
        0.0
    };

    let mut cameras = ctx.cameras(rows, &sums, global_level, op.max_product);
    let severity = ctx.thresholds.severity.classify_pose(&mut cameras);
    let min_fill_ratio = exposure_factors(rows, &sums, ctx.power.well_fill_fraction)
        .into_iter()
        .filter(|&k| k > 0.0)
        .map(|k| (op.max_product / k).min(1.0))
        .fold(1.0, f64::min);
    let worst = |f: fn(&CameraKpi) -> f64| cameras.iter().map(f).fold(f64::INFINITY, f64::min);
    let finite_or_zero = |v: f64| if v.is_finite() { v } else { 0.0 };
    let exposure = ctx.thresholds.severity.exposure;
    PoseKpi {
        pose_id: pose_id.to_string(),
        n_rows: rows.rows().len(),
        n_on,
        on_channel_fraction: n_on as f64 / n as f64,
        on_area_fraction,
        uniformity,
        irradiance_cv,
        camera_diffuse_uniformity,
        max_gdr,
        min_c_eff,
        mean_irradiance_unit_w_m2: e_mean,
        mean_irradiance_per_radiance_sr: max_radiance.filter(|&l| l > 0.0).map(|l| e_mean / l),
        global_level,
        max_cell_radiance_w_m2_sr: max_radiance.map(|l| l * global_level),
        max_channel_electrical_w,
        total_electrical_w,
        exposure_at_rated_ms,
        reaches_well_at_rated,
        required_level: op.required_level,
        operating_level: op.operating_level,
        exposure_limited: op.exposure_limited(),
        min_fill_ratio,
        operating_max_channel_electrical_w: max_channel_electrical_w * to_operating,
        operating_total_electrical_w: total_electrical_w * to_operating,
        gdr_ok,
        contrast_ok,
        uniformity_ok,
        feasible: gdr_ok && contrast_ok && uniformity_ok,
        margin,
        mask,
        worst_camera_uniformity: finite_or_zero(worst(|c| c.uniformity)),
        min_cnr: finite_or_zero(
            cameras
                .iter()
                .map(|c| c.cnr(exposure))
                .fold(f64::INFINITY, f64::min),
        ),
        max_glare_gradient: cameras.iter().map(|c| c.glare_gradient).fold(0.0, f64::max),
        min_michelson: finite_or_zero(worst(|c| c.min_michelson)),
        severity,
        cameras,
        camera_masks: Vec::new(),
        requires_per_camera_shots: false,
    }
}

/// Severity-balanced mask of one pose (see [`StudyPolicy::BalancedMask`]): the candidate of
/// `ladder` (all-ON is prepended) with the best severity objective
/// ([`PoseSeverity::objective_cmp`]; ties: the earliest, so all-ON wins ties), then — with
/// `refine` — a greedy descent switching OFF, one at a time, the channel whose removal improves
/// the objective most (ties: lowest index), keeping the ON area above `floor`, until no removal
/// improves it. Every mask is scored at its own operating point, so a mask whose cells would
/// exceed the rated load is judged with the well fill it can actually reach.
///
/// Guarantee: the objective of the result is no worse than that of all-ON (and of every ladder
/// candidate), all scored under the same rated-load caps.
pub fn balanced_mask(
    ctx: &KpiContext,
    rows: &PoseRows,
    ladder: &[Vec<bool>],
    refine: bool,
    floor: &OnFloor,
) -> Vec<bool> {
    let model = ctx.model;
    let n = model.n_channels();
    let mut best = vec![true; n];
    let mut best_score = ctx.severity(rows, &rows.sums(model, &best), &best);
    for mask in ladder.iter().filter(|m| m.len() == n) {
        let score = ctx.severity(rows, &rows.sums(model, mask), mask);
        if score.objective_cmp(&best_score) == Ordering::Greater {
            best_score = score;
            best = mask.clone();
        }
    }
    if !refine {
        return best;
    }
    let mut sums = rows.sums(model, &best);
    let mut on_weight = floor.on_weight(&best);
    let mut trial = sums.clone();
    let mut trial_mask = best.clone();
    loop {
        let mut step: Option<(usize, PoseSeverity)> = None;
        for j in (0..n).filter(|&j| best[j] && floor.admits_weight(on_weight - floor.weights[j])) {
            for ((t, s), &r) in trial.iter_mut().zip(&sums).zip(rows.rows()) {
                *t = (
                    s.0 - model.d_white_rate[r][j],
                    s.1 - model.d_black_rate[r][j],
                    s.2 - model.s_rate[r][j],
                );
            }
            trial_mask.clone_from(&best);
            trial_mask[j] = false;
            let score = ctx.severity(rows, &trial, &trial_mask);
            let incumbent = step.as_ref().map_or(&best_score, |(_, s)| s);
            if score.objective_cmp(incumbent) == Ordering::Greater {
                step = Some((j, score));
            }
        }
        let Some((j, score)) = step else {
            return best;
        };
        best[j] = false;
        on_weight -= floor.weights[j];
        best_score = score;
        for (s, &r) in sums.iter_mut().zip(rows.rows()) {
            s.0 -= model.d_white_rate[r][j];
            s.1 -= model.d_black_rate[r][j];
            s.2 -= model.s_rate[r][j];
        }
    }
}

/// Merge the KPIs of per-camera shots (one per camera, each evaluated on that camera's rows with
/// its own mask) into one pose KPI: ratio KPIs take the worst shot, power the hottest shot, the
/// mask is the union, the handoff verdict requires every shot to pass and the camera severities
/// add up. The global level is the first
/// shot's; the other shots' camera exposures are rescaled to it.
pub fn merge_camera_shots(pose_id: &str, shots: Vec<PoseKpi>) -> PoseKpi {
    let mut iter = shots.into_iter();
    let Some(mut out) = iter.next() else {
        return PoseKpi {
            pose_id: pose_id.to_string(),
            requires_per_camera_shots: true,
            ..PoseKpi::default()
        };
    };
    out.camera_masks = vec![out.mask.clone(); out.cameras.len()];
    for mut shot in iter {
        // Express the shot's exposures at the merged global level (signal ∝ level × exposure),
        // so that `PreparedStudyJob::drives` and the camera exposure reproduce the shot.
        if out.global_level > 0.0 {
            let scale = shot.global_level / out.global_level;
            for cam in &mut shot.cameras {
                cam.exposure_ms *= scale;
                cam.shared_exposure_ms *= scale;
            }
        }
        out.n_rows += shot.n_rows;
        for (m, &s) in out.mask.iter_mut().zip(&shot.mask) {
            *m |= s;
        }
        out.uniformity = out.uniformity.min(shot.uniformity);
        out.irradiance_cv = out.irradiance_cv.max(shot.irradiance_cv);
        out.camera_diffuse_uniformity = out
            .camera_diffuse_uniformity
            .min(shot.camera_diffuse_uniformity);
        out.max_gdr = out.max_gdr.max(shot.max_gdr);
        out.min_c_eff = out.min_c_eff.min(shot.min_c_eff);
        out.mean_irradiance_unit_w_m2 = out
            .mean_irradiance_unit_w_m2
            .min(shot.mean_irradiance_unit_w_m2);
        out.max_channel_electrical_w = out
            .max_channel_electrical_w
            .max(shot.max_channel_electrical_w);
        out.total_electrical_w = out.total_electrical_w.max(shot.total_electrical_w);
        out.exposure_at_rated_ms = out.exposure_at_rated_ms.max(shot.exposure_at_rated_ms);
        out.reaches_well_at_rated &= shot.reaches_well_at_rated;
        out.required_level = out.required_level.max(shot.required_level);
        out.operating_level = out.operating_level.max(shot.operating_level);
        out.exposure_limited |= shot.exposure_limited;
        out.min_fill_ratio = out.min_fill_ratio.min(shot.min_fill_ratio);
        out.operating_max_channel_electrical_w = out
            .operating_max_channel_electrical_w
            .max(shot.operating_max_channel_electrical_w);
        out.operating_total_electrical_w = out
            .operating_total_electrical_w
            .max(shot.operating_total_electrical_w);
        out.gdr_ok &= shot.gdr_ok;
        out.contrast_ok &= shot.contrast_ok;
        out.uniformity_ok &= shot.uniformity_ok;
        out.feasible &= shot.feasible;
        out.margin = out.margin.min(shot.margin);
        out.worst_camera_uniformity = out
            .worst_camera_uniformity
            .min(shot.worst_camera_uniformity);
        out.min_cnr = out.min_cnr.min(shot.min_cnr);
        out.max_glare_gradient = out.max_glare_gradient.max(shot.max_glare_gradient);
        out.min_michelson = out.min_michelson.min(shot.min_michelson);
        out.severity.merge(&shot.severity);
        out.camera_masks
            .extend(std::iter::repeat_n(shot.mask.clone(), shot.cameras.len()));
        out.cameras.extend(shot.cameras);
    }
    out.n_on = out.mask.iter().filter(|&&on| on).count();
    out.on_channel_fraction = out.n_on as f64 / out.mask.len().max(1) as f64;
    out.pose_id = pose_id.to_string();
    out.requires_per_camera_shots = true;
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::study_camera_kpi::{ExposureMode, ProxyLimits, Severity};
    use crate::transport::ResponseRowId;
    use crate::work_volume::RigPriority;

    /// Two-channel, two-row model: channel 0 diffuse only, channel 1 glare-heavy on row 1.
    fn two_channel_model() -> LinearResponseModel {
        let row = |cam: &str, s: usize| ResponseRowId {
            rig_id: "r".into(),
            rig_priority: RigPriority::PrimaryHard,
            pose_id: "p".into(),
            pose_index: 0,
            camera_id: cam.into(),
            sample_index: s,
            sample_target_xy_m: [0.0, 0.0],
            is_feature_roi: true,
        };
        LinearResponseModel {
            design_id: "d".into(),
            cache_key: 0,
            channel_ids: vec!["a".into(), "b".into()],
            channel_wavelengths_nm: vec![525.0; 2],
            channel_opt_w_per_unit: vec![1.0, 2.0],
            channel_elec_w_per_unit: vec![3.0, 6.0],
            rows: vec![row("c0", 0), row("c0", 1)],
            d_white_rate: vec![vec![100.0, 50.0], vec![80.0, 40.0]],
            d_black_rate: vec![vec![10.0, 5.0], vec![8.0, 4.0]],
            s_rate: vec![vec![0.0, 1.0], vec![0.0, 30.0]],
            d_white_direct_rate: vec![vec![0.0; 2]; 2],
            s_direct_rate: vec![vec![0.0; 2]; 2],
            ambient_white_rate: vec![0.0; 2],
            ambient_black_rate: vec![0.0; 2],
            dark_rate: vec![0.0; 2],
            camera_full_well_e: vec![10_000.0; 2],
            camera_gain_dn_per_e: vec![0.1; 2],
            camera_read_noise_e: vec![5.0; 2],
            patch_flux_per_unit_drive_w: Vec::new(),
            radiosity_stats: None,
            spill_summary: crate::transport::ChannelSpillSummary {
                channel_ids: vec!["a".into(), "b".into()],
                sector_to_channel_flux: Vec::new(),
                effective_rank: 2.0,
                condition_number: 1.0,
            },
            occluded_target_samples: 0,
            mean_optical_throughput: 1.0,
            pose_frames: Vec::new(),
        }
    }

    #[test]
    fn kpi_arithmetic_on_two_channel_model() {
        let model = two_channel_model();
        let emitters = ChannelEmitters {
            optical_w_per_unit: vec![1.0, 2.0],
            cell_area_m2: Some(vec![0.1, 0.3]),
            transmission: 0.8,
        };
        let power = StudyPowerModel::default();
        let thresholds = StudyThresholds {
            severity: SeverityThresholds {
                exposure: ExposureMode::PerCamera,
                severe: ProxyLimits {
                    max_gdr: 0.25,
                    ..ProxyLimits::NONE
                },
                degraded: ProxyLimits {
                    max_gdr: 0.2,
                    ..ProxyLimits::NONE
                },
            },
            ..StudyThresholds::default()
        };
        let ctx = KpiContext {
            model: &model,
            emitters: &emitters,
            power: &power,
            thresholds: &thresholds,
            wavelength_nm: 525.0,
            min_c_eff: 6.0,
            feature_pitch_m: 0.005,
        };
        let irradiance = vec![vec![2.0, 1.0], vec![1.0, 1.0]];
        let rows = PoseRows::new(&model, &[0, 1], [2, 1]);
        let k = evaluate_pose_kpi(&ctx, "p", &rows, &irradiance, vec![true, true]);
        // E = [3, 2]: U = 2/3, mean 2.5, CV = 0.5/2.5.
        assert!((k.uniformity - 2.0 / 3.0).abs() < 1e-12);
        assert!((k.irradiance_cv - 0.2).abs() < 1e-12);
        // Row 1: S/D = 30/120 = 0.25; C = (120+30)/(12+30).
        assert!((k.max_gdr - 0.25).abs() < 1e-12);
        assert!((k.min_c_eff - 150.0 / 42.0).abs() < 1e-12);
        assert!((k.camera_diffuse_uniformity - 120.0 / 150.0).abs() < 1e-12);
        // Brightest row: D+S = 151 e-/ms → g = 0.7 * 10000 / (20 * 151).
        let g = 0.7 * 10_000.0 / (20.0 * 151.0);
        assert!((k.global_level - g).abs() < 1e-12);
        // Electrical: T * g * P / (0.5 * 0.30) per channel.
        let elec = |p: f64| 0.8 * g * p / (0.5 * 0.30);
        assert!((k.total_electrical_w - (elec(1.0) + elec(2.0))).abs() < 1e-9);
        assert!((k.max_channel_electrical_w - elec(2.0)).abs() < 1e-9);
        assert!((k.exposure_at_rated_ms - 20.0 * elec(2.0) / 3.0).abs() < 1e-9);
        // L = T P / (pi A): 0.8/(0.1 pi) vs 1.6/(0.3 pi) → max is channel 0.
        let l_max = 0.8 / (0.1 * PI);
        assert!((k.max_cell_radiance_w_m2_sr.expect("surface") - g * l_max).abs() < 1e-9);
        assert!((k.mean_irradiance_per_radiance_sr.expect("surface") - 2.5 / l_max).abs() < 1e-12);
        assert_eq!(k.on_area_fraction, Some(1.0));
        assert!(!k.gdr_ok && !k.contrast_ok && !k.uniformity_ok && !k.feasible);
        assert!((k.margin - 0.05 / 0.25).abs() < 1e-12);

        // Channel 1 OFF: glare vanishes.
        let k0 = evaluate_pose_kpi(&ctx, "p", &rows, &irradiance, vec![true, false]);
        assert_eq!(k0.max_gdr, 0.0);
        assert!((k0.min_c_eff - 10.0).abs() < 1e-12);
        assert_eq!(k0.on_area_fraction, Some(0.25));
        assert!(k0.gdr_ok && k0.contrast_ok);

        // One camera: the worst-camera aggregates are that camera's KPIs.
        assert_eq!(k.cameras.len(), 1);
        let cam = &k.cameras[0];
        assert!((k.max_gdr - cam.max_gdr).abs() < 1e-12);
        assert!((k.min_cnr - cam.min_cnr).abs() < 1e-12);
        // White signal D + S: 151 and 150.
        assert!((k.worst_camera_uniformity - 150.0 / 151.0).abs() < 1e-12);
        // Row 1 has GDR exactly 0.25: on the severe limit (not severe), degraded (limit 0.2).
        assert!((k.severity.severe_margin - 1.0).abs() < 1e-12);
        assert!((k.severity.degraded_margin - 0.8).abs() < 1e-12);
        assert_eq!(k.severity.worst(), Severity::Degraded);
        assert_eq!(k.cameras[0].severity, Severity::Degraded);
    }

    #[test]
    fn oracle_floor_is_an_area_fraction() {
        let model = two_channel_model();
        // Channel 0 holds 10 % of the area: a 50 % floor forbids leaving only it ON.
        let floor = OnFloor::new(&[0.1, 0.9], 0.5);
        assert_eq!(
            oracle_mask(&model, &[0, 1], 0.05, &floor, &[]),
            vec![true, true]
        );
        // With 90 % of the area on channel 0 the same floor admits switching channel 1 off.
        let floor = OnFloor::new(&[0.9, 0.1], 0.5);
        assert_eq!(
            oracle_mask(&model, &[0, 1], 0.05, &floor, &[]),
            vec![true, false]
        );
        // Zero-weight (fill) channels never hold the floor; without weights it counts channels.
        assert!(!OnFloor::new(&[0.0, 1.0], 0.5).admits(&[true, false]));
        assert!(OnFloor::new(&[0.0, 0.0], 0.5).admits(&[true, false]));
    }

    #[test]
    fn balanced_mask_is_never_worse_than_all_on() {
        let model = two_channel_model();
        let emitters = ChannelEmitters {
            optical_w_per_unit: vec![1.0, 2.0],
            cell_area_m2: None,
            transmission: 1.0,
        };
        let power = StudyPowerModel::default();
        let rows = PoseRows::new(&model, &[0, 1], [2, 1]);
        for max_gdr in [0.01, 0.1, 0.3, 1.0] {
            let thresholds = StudyThresholds {
                severity: SeverityThresholds {
                    exposure: ExposureMode::PerCamera,
                    severe: ProxyLimits {
                        max_gdr: 2.0 * max_gdr,
                        ..ProxyLimits::NONE
                    },
                    degraded: ProxyLimits {
                        max_gdr,
                        ..ProxyLimits::NONE
                    },
                },
                ..StudyThresholds::default()
            };
            let ctx = KpiContext {
                model: &model,
                emitters: &emitters,
                power: &power,
                thresholds: &thresholds,
                wavelength_nm: 525.0,
                min_c_eff: 6.0,
                feature_pitch_m: 0.005,
            };
            let score = |mask: &[bool]| ctx.severity(&rows, &rows.sums(&model, mask), mask);
            let all_on = score(&[true, true]);
            // A deliberately bad ladder entry (only the glare channel) is never chosen.
            let ladder = vec![vec![false, true]];
            for refine in [false, true] {
                let floor = OnFloor::new(&[1.0, 1.0], 0.0);
                let mask = balanced_mask(&ctx, &rows, &ladder, refine, &floor);
                assert_ne!(
                    score(&mask).objective_cmp(&all_on),
                    Ordering::Less,
                    "gdr {max_gdr} refine {refine}"
                );
            }
            // Refinement drops the glare channel when that helps.
            let floor = OnFloor::new(&[1.0, 1.0], 0.0);
            let refined = balanced_mask(&ctx, &rows, &[], true, &floor);
            assert_eq!(refined, vec![true, false], "gdr {max_gdr}");
        }
    }

    /// Emitters of [`two_channel_model`] as surface cells of 0.1 and 0.3 m² (T = 0.8): at
    /// 525 nm (wall plug 0.30, cavity 0.5) the cells draw 16/3 and 32/3 W per unit drive.
    fn two_cells() -> ChannelEmitters {
        ChannelEmitters {
            optical_w_per_unit: vec![1.0, 2.0],
            cell_area_m2: Some(vec![0.1, 0.3]),
            transmission: 0.8,
        }
    }

    fn capped_power(load_w_m2: Option<f64>, total_w: Option<f64>) -> StudyPowerModel {
        StudyPowerModel {
            rated_cell_load_w_m2: load_w_m2.map(|v| Tagged::assumed(v, None)),
            rated_total_electrical_w: total_w.map(|v| Tagged::assumed(v, None)),
            ..StudyPowerModel::default()
        }
    }

    #[test]
    fn rated_load_caps_the_drive_and_the_well_fill() {
        let model = two_channel_model();
        let emitters = two_cells();
        let thresholds = StudyThresholds::default();
        let rows = PoseRows::new(&model, &[0, 1], [2, 1]);
        let irradiance = vec![vec![1.0, 1.0]];
        let unit = [16.0 / 3.0, 32.0 / 3.0];
        let eval = |power: &StudyPowerModel, mask: Vec<bool>| {
            let ctx = KpiContext {
                model: &model,
                emitters: &emitters,
                power,
                thresholds: &thresholds,
                wavelength_nm: 525.0,
                min_c_eff: 6.0,
                feature_pitch_m: 0.005,
            };
            evaluate_pose_kpi(&ctx, "p", &rows, &irradiance, mask)
        };
        // Channel 0 alone: brightest white D + S = 100 e⁻/ms per unit drive, so the camera needs
        // level × exposure = 0.7 · 10 000 / 100 = 70, i.e. level 3.5 at 20 ms.
        let free = eval(&capped_power(None, None), vec![true, false]);
        assert!((free.required_level - 3.5).abs() < 1e-12);
        assert_eq!(free.operating_level, free.required_level);
        assert!(!free.exposure_limited);
        assert_eq!(free.min_fill_ratio, 1.0);
        assert!((free.operating_max_channel_electrical_w - 3.5 * unit[0]).abs() < 1e-9);
        // 150 W/m² on 0.1 m² = 15 W → cap level 15 / (16/3) = 2.8125 < 3.5.
        let capped = eval(&capped_power(Some(150.0), None), vec![true, false]);
        assert!((capped.required_level - 3.5).abs() < 1e-12);
        assert!((capped.operating_level - 2.8125).abs() < 1e-12);
        assert!(capped.exposure_limited);
        assert!((capped.min_fill_ratio - 2.8125 / 3.5).abs() < 1e-12);
        assert!((capped.operating_max_channel_electrical_w - 15.0).abs() < 1e-9);
        assert!((capped.operating_total_electrical_w - 15.0).abs() < 1e-9);
        // CNR at the darkest row (D_w 80, D_b 8, S 0) with product 2.8125 · 20 = 56.25 instead
        // of 70; read noise 5 e⁻.
        let cnr = |p: f64| p * 72.0 / (p * 80.0 + 25.0).sqrt();
        assert!((free.min_cnr - cnr(70.0)).abs() < 1e-9);
        assert!((capped.min_cnr - cnr(56.25)).abs() < 1e-9);
        // Ratio KPIs and the reference-level power do not depend on the cap.
        assert_eq!(capped.max_gdr, free.max_gdr);
        assert_eq!(capped.global_level, free.global_level);
        assert_eq!(
            capped.max_channel_electrical_w,
            free.max_channel_electrical_w
        );
        // All ON needs level 7000 / 151 / 20 ≈ 2.318 < 2.8125: not limited.
        let all_on = eval(&capped_power(Some(150.0), None), vec![true, true]);
        assert!(!all_on.exposure_limited);
        assert!((all_on.required_level - 7000.0 / 151.0 / 20.0).abs() < 1e-12);
        // A 20 W total cap (16 W per unit drive) limits all ON to level 1.25.
        let total = eval(&capped_power(None, Some(20.0)), vec![true, true]);
        assert!(total.exposure_limited);
        assert!((total.operating_level - 1.25).abs() < 1e-12);
        assert!((total.operating_total_electrical_w - 20.0).abs() < 1e-9);
    }

    #[test]
    fn balanced_mask_stays_at_least_all_on_under_the_cap() {
        let model = two_channel_model();
        let emitters = two_cells();
        let rows = PoseRows::new(&model, &[0, 1], [2, 1]);
        // All ON is severe by glare (GDR 0.25 on row 1, margin 0.8); channel 0 alone is
        // glare-free and fails only if it cannot be driven bright enough (CNR < 62).
        let thresholds = StudyThresholds {
            severity: SeverityThresholds {
                exposure: ExposureMode::PerCamera,
                severe: ProxyLimits {
                    max_gdr: 0.2,
                    min_cnr: 62.0,
                    ..ProxyLimits::NONE
                },
                degraded: ProxyLimits::NONE,
            },
            ..StudyThresholds::default()
        };
        let floor = OnFloor::new(&[1.0, 1.0], 0.0);
        let mut chosen = Vec::new();
        for load in [None, Some(1000.0), Some(150.0), Some(90.0), Some(10.0)] {
            let power = capped_power(load, None);
            let ctx = KpiContext {
                model: &model,
                emitters: &emitters,
                power: &power,
                thresholds: &thresholds,
                wavelength_nm: 525.0,
                min_c_eff: 6.0,
                feature_pitch_m: 0.005,
            };
            let score = |mask: &[bool]| ctx.severity(&rows, &rows.sums(&model, mask), mask);
            let all_on = score(&[true, true]);
            for refine in [false, true] {
                for ladder in [vec![], vec![vec![true, false]], vec![vec![false, true]]] {
                    let mask = balanced_mask(&ctx, &rows, &ladder, refine, &floor);
                    assert_ne!(
                        score(&mask).objective_cmp(&all_on),
                        Ordering::Less,
                        "load {load:?} refine {refine} ladder {ladder:?}"
                    );
                }
            }
            chosen.push(balanced_mask(&ctx, &rows, &[], true, &floor));
        }
        // Uncapped and loosely capped: dropping the glare channel wins. At 90 W/m² channel 0
        // alone is capped to level × exposure 33.75 (CNR ≈ 46.6, margin 0.75 < 0.8), so all ON
        // is kept.
        assert_eq!(chosen[0], vec![true, false]);
        assert_eq!(chosen[1], vec![true, false]);
        assert_eq!(chosen[2], vec![true, false]);
        assert_eq!(chosen[3], vec![true, true]);
    }

    #[test]
    fn per_camera_shots_merge_to_the_worst_shot() {
        let mut model = two_channel_model();
        model.rows[1].camera_id = "c1".into();
        let emitters = ChannelEmitters {
            optical_w_per_unit: vec![1.0, 2.0],
            cell_area_m2: None,
            transmission: 1.0,
        };
        let power = StudyPowerModel::default();
        let thresholds = StudyThresholds::default();
        let ctx = KpiContext {
            model: &model,
            emitters: &emitters,
            power: &power,
            thresholds: &thresholds,
            wavelength_nm: 525.0,
            min_c_eff: 6.0,
            feature_pitch_m: 0.005,
        };
        let rows = PoseRows::new(&model, &[0, 1], [2, 1]);
        let irradiance = vec![vec![1.0, 1.0]];
        let shots: Vec<PoseKpi> = [("c0", vec![true, true]), ("c1", vec![true, false])]
            .into_iter()
            .map(|(id, mask)| {
                evaluate_pose_kpi(&ctx, "p", &rows.only_camera(id), &irradiance, mask)
            })
            .collect();
        let merged = merge_camera_shots("p", shots.clone());
        assert!(merged.requires_per_camera_shots);
        assert_eq!(merged.mask, vec![true, true]);
        assert_eq!(
            merged.camera_masks,
            vec![vec![true, true], vec![true, false]]
        );
        assert_eq!(merged.cameras.len(), 2);
        assert!((merged.max_gdr - shots[0].max_gdr.max(shots[1].max_gdr)).abs() < 1e-12);
        assert_eq!(merged.severity.n_cameras, 2);
        assert_eq!(
            merged.severity.degraded_margin,
            shots[0]
                .severity
                .degraded_margin
                .min(shots[1].severity.degraded_margin)
        );
        assert_eq!(merged.n_rows, 2);
        // Level × exposure of every camera is that of its own shot.
        for (cam, shot) in merged.cameras.iter().zip(&shots) {
            let own = &shot.cameras[0];
            assert!(
                (merged.global_level * cam.exposure_ms - shot.global_level * own.exposure_ms).abs()
                    < 1e-9 * shot.global_level * own.exposure_ms
            );
        }
    }

    #[test]
    fn oracle_switches_off_the_glare_channel_and_respects_the_floor() {
        let model = two_channel_model();
        let free = OnFloor::new(&[1.0, 1.0], 0.0);
        assert_eq!(
            oracle_mask(&model, &[0, 1], 0.05, &free, &[]),
            vec![true, false]
        );
        // Floor of both channels: nothing may be switched off.
        let full = OnFloor::new(&[1.0, 1.0], 1.0);
        assert_eq!(
            oracle_mask(&model, &[0, 1], 0.05, &full, &[]),
            vec![true, true]
        );
        // Already below the limit: stays all-ON.
        assert_eq!(
            oracle_mask(&model, &[0], 0.05, &free, &[]),
            vec![true, true]
        );
    }
}
