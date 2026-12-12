use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};
use std::hash::{Hash, Hasher};

use nalgebra::{Isometry3, Point3, Vector3};
use serde::{Deserialize, Serialize};

use crate::camera::CameraRig;
use crate::geometry::Pose3;
use crate::polarizer::CrossPolarizerSpec;
use crate::sector_mask::SectorTableLayout;
use crate::source::{BeamProfile, LightSource, MountFrame, PolarizationState};
use crate::units::{SpectralCurve, Tagged};
use crate::work_volume::{StationEnvelopeConstraints, ToolEnvelopeSpec};

/// Transport calculation mode distinguishing legacy `block_direct_light` from full ray-visibility transport.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum TransportMode {
    LegacyBlockDirect,
    #[default]
    PhysicalVisibility,
}

/// Spectral reflectance and angular scatter specification for reflector / diffuse panel surfaces.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReflectorMaterial {
    pub id: String,
    pub name: String,
    /// Hemispherical diffuse reflectance `rho(lambda)` in `[0, 1]`.
    pub reflectance_curve: Tagged<SpectralCurve>,
    /// Secondary patch angular scatter FWHM in degrees (~120 deg = ideal Lambertian cosine).
    #[serde(default = "default_scatter_fwhm")]
    pub scatter_fwhm_deg: f64,
    /// True if diffuse scattering fully depolarizes incident light.
    #[serde(default = "default_true")]
    pub depolarizing: bool,
    /// Optional linear polarizer placed on the output face (valid only for `DirectDiffusePanels`).
    #[serde(default)]
    pub output_polarizer: PolarizationState,
}

fn default_scatter_fwhm() -> f64 {
    120.0
}
fn default_true() -> bool {
    true
}

impl ReflectorMaterial {
    /// Sample hemispherical reflectance at `wavelength_nm`.
    pub fn reflectance_at(&self, wavelength_nm: f64) -> f64 {
        self.reflectance_curve
            .value
            .sample(wavelength_nm)
            .clamp(0.0, 0.995)
    }

    /// Sintered PTFE / Spectralon-like matte reflector (high UV/blue 405 nm reflectance ~0.95).
    pub fn ptfe_spectralon() -> Self {
        Self {
            id: "ptfe_spectralon".into(),
            name: "PTFE / Spectralon".into(),
            reflectance_curve: Tagged::datasheet(
                SpectralCurve::from_points(vec![
                    [365.0, 0.94],
                    [405.0, 0.955],
                    [450.0, 0.97],
                    [525.0, 0.98],
                    [630.0, 0.985],
                    [850.0, 0.985],
                ]),
                Some("Representative sintered PTFE diffuse reflectance curve".into()),
            ),
            scatter_fwhm_deg: 120.0,
            depolarizing: true,
            output_polarizer: PolarizationState::Unpolarized,
        }
    }

    /// BaSO4 matte diffuse coating (~0.92 at 405 nm).
    pub fn baso4_matte() -> Self {
        Self {
            id: "baso4_matte".into(),
            name: "BaSO4 Matte Coating".into(),
            reflectance_curve: Tagged::datasheet(
                SpectralCurve::from_points(vec![
                    [365.0, 0.88],
                    [405.0, 0.92],
                    [450.0, 0.95],
                    [525.0, 0.96],
                    [630.0, 0.965],
                    [850.0, 0.96],
                ]),
                Some("Representative BaSO4 optical diffuse paint".into()),
            ),
            scatter_fwhm_deg: 120.0,
            depolarizing: true,
            output_polarizer: PolarizationState::Unpolarized,
        }
    }

    /// Bead-blasted aluminum reflector (~0.78 at 405 nm, slightly narrower scatter).
    pub fn bead_blasted_aluminum() -> Self {
        Self {
            id: "bead_blasted_al".into(),
            name: "Bead-Blasted Aluminum".into(),
            reflectance_curve: Tagged::assumed(
                SpectralCurve::from_points(vec![
                    [365.0, 0.74],
                    [405.0, 0.78],
                    [450.0, 0.82],
                    [525.0, 0.84],
                    [630.0, 0.85],
                    [850.0, 0.83],
                ]),
                Some("Approximate diffuse bead-blasted aluminum reflectance".into()),
            ),
            scatter_fwhm_deg: 95.0,
            depolarizing: false,
            output_polarizer: PolarizationState::Unpolarized,
        }
    }

    /// Standard TiO2 matte white paint / white PLA (drops sharply in near-UV/405 nm due to TiO2 absorption).
    pub fn matte_white_paint_tio2() -> Self {
        Self {
            id: "matte_white_tio2".into(),
            name: "Matte White TiO2 Paint".into(),
            reflectance_curve: Tagged::assumed(
                SpectralCurve::from_points(vec![
                    [365.0, 0.14],
                    [405.0, 0.42],
                    [430.0, 0.76],
                    [450.0, 0.86],
                    [525.0, 0.90],
                    [630.0, 0.91],
                    [850.0, 0.88],
                ]),
                Some("Representative TiO2 pigment absorption edge near 405 nm".into()),
            ),
            scatter_fwhm_deg: 120.0,
            depolarizing: true,
            output_polarizer: PolarizationState::Unpolarized,
        }
    }

    /// List built-in reflector material alternatives for system optimization.
    pub fn all_presets() -> Vec<Self> {
        vec![
            Self::ptfe_spectralon(),
            Self::baso4_matte(),
            Self::bead_blasted_aluminum(),
            Self::matte_white_paint_tio2(),
        ]
    }
}

impl Default for ReflectorMaterial {
    fn default() -> Self {
        Self::ptfe_spectralon()
    }
}

/// Candidate station illumination architecture family.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum StationCandidateFamily {
    /// Open concave annular bowl following `z(r) = base_z_m + rise_m * ((r - ri)/(ro - ri))^exponent_p`.
    AnnularBowl {
        inner_radius_m: f64,
        outer_radius_m: f64,
        base_z_m: f64,
        rise_m: f64,
        exponent_p: f64,
    },
    /// Straight-walled annular cone (`p = 1.0`).
    AnnularCone {
        inner_radius_m: f64,
        outer_radius_m: f64,
        base_z_m: f64,
        rise_m: f64,
    },
    /// True planar trapezoidal facets arranged around `n_facets` sectors (with `n_radial_rings` elevation rings).
    FacetedAnnulus {
        inner_radius_m: f64,
        outer_radius_m: f64,
        base_z_m: f64,
        rise_m: f64,
        exponent_p: f64,
        n_facets: usize,
        #[serde(default = "default_facet_rings")]
        n_radial_rings: usize,
    },
    /// Concave annular bowl extended by an outer cylindrical/flared side wall.
    BowlWithSideWall {
        inner_radius_m: f64,
        outer_radius_m: f64,
        base_z_m: f64,
        rise_m: f64,
        exponent_p: f64,
        wall_height_m: f64,
        wall_flare_deg: f64,
    },
    /// Direct segmented diffuse glowing panels arranged in an outer ring (supports optional output polarizer).
    DirectDiffusePanels {
        inner_radius_m: f64,
        outer_radius_m: f64,
        z_m: f64,
        tilt_inward_deg: f64,
        panel_height_m: f64,
        n_sectors: usize,
        #[serde(default = "default_panel_trans")]
        transmission: f64,
    },
    /// Direct unreflected LED ring baseline (with optional LED polarization).
    DirectRingReference {
        radius_m: f64,
        z_m: f64,
        aim_z_m: f64,
    },
    /// Flat, flush, sectorized Lambertian light table: an annulus in the plane `z = z_m` (station
    /// frame) emitting toward `+Z`, split into `n_sectors` azimuthal sectors x `n_rings` radial
    /// rings, each cell an independently switchable channel. The binding cell, channel and radiance
    /// conventions are documented on [`FlatTableLayout`].
    FlatSectorTable {
        inner_radius_m: f64,
        outer_radius_m: f64,
        z_m: f64,
        n_sectors: usize,
        n_rings: usize,
        /// Interior ring boundaries (m); see [`ring_boundaries_m`] for validation and fallback.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        ring_split_radii_m: Vec<f64>,
        /// Azimuth of the start of sector 0 (deg, measured from `+X` toward `+Y`).
        #[serde(default)]
        rotate_rz_deg: f64,
        /// Fixed hardware radiance trim per ring in `[0, 1]` (index `n_rings` addresses the rim);
        /// missing entries default to `1.0`.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        ring_trim: Vec<f64>,
        /// Diffuse reflectance of the cell surface (lit or unlit) seen by optional inter-reflection.
        #[serde(default = "default_table_off_reflectance")]
        off_reflectance: f64,
        /// Diffuser transmission: fraction of a channel's LED optical power leaving its cell.
        #[serde(default = "default_panel_trans")]
        transmission: f64,
        /// Inclination of the optional rim band above the table plane (deg, clamped to `10..=90`).
        #[serde(default = "default_rim_tilt_deg")]
        rim_tilt_deg: f64,
        /// Height of the optional rim band above the table plane (m); `0` disables the rim.
        #[serde(default)]
        rim_height_m: f64,
        /// Optional ring of aimed LEDs just outside the sensor head (low-height fill).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        fill_ring: Option<FillRingSpec>,
    },
}

/// Low-height fill of a [`StationCandidateFamily::FlatSectorTable`]: `n_leds` aimed LEDs on a ring
/// of radius `radius_m` at height `z_m` (station frame), each aimed toward the station axis at
/// `aim_elevation_deg` above the table plane, each an independently switchable channel. They
/// light the target directly (no diffuser); their light reflected by the table is not modelled.
/// This is the LED-machinery form of an inward-tilted, non-Lambertian inner emitter ring.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FillRingSpec {
    pub radius_m: f64,
    pub z_m: f64,
    /// LED count, clamped to `1..=64`.
    pub n_leds: usize,
    /// Aim elevation above the table plane toward the axis (deg, clamped to `0..=90`).
    pub aim_elevation_deg: f64,
    /// Beam full width at half maximum (deg).
    pub fwhm_deg: f64,
    /// Optical power per LED at unit drive (W).
    pub optical_power_w_per_led: Tagged<f64>,
    /// Optical / electrical efficiency.
    pub electrical_efficiency: Tagged<f64>,
    /// Emitter radius (mm).
    pub emitter_radius_mm: f64,
}

/// Validated [`FillRingSpec`] of a table layout.
#[derive(Debug, Clone, PartialEq)]
pub struct FillRing {
    pub radius_m: f64,
    pub z_m: f64,
    pub n_leds: usize,
    pub aim_elevation_rad: f64,
    pub fwhm_deg: f64,
    pub optical_power_w_per_led: f64,
    pub electrical_efficiency: f64,
    pub emitter_radius_mm: f64,
}

impl FillRing {
    fn from_spec(spec: &FillRingSpec) -> Self {
        Self {
            radius_m: spec.radius_m.max(0.0),
            z_m: spec.z_m,
            n_leds: spec.n_leds.clamp(1, 64),
            aim_elevation_rad: spec.aim_elevation_deg.clamp(0.0, 90.0).to_radians(),
            fwhm_deg: spec.fwhm_deg.clamp(5.0, 170.0),
            optical_power_w_per_led: spec.optical_power_w_per_led.value.max(0.0),
            electrical_efficiency: spec.electrical_efficiency.value.clamp(0.05, 0.95),
            emitter_radius_mm: spec.emitter_radius_mm.max(0.0),
        }
    }

    /// Station-frame position (m) and unit aim of LED `k` (LED `k` at azimuth
    /// `rot + (k + 1/2) · 2π / n_leds`).
    pub fn led_frame(&self, k: usize, rotate_rz_rad: f64) -> ([f64; 3], [f64; 3]) {
        let phi = rotate_rz_rad + TAU * (k as f64 + 0.5) / self.n_leds as f64;
        let (sp, cp) = phi.sin_cos();
        let (se, ce) = self.aim_elevation_rad.sin_cos();
        (
            [self.radius_m * cp, self.radius_m * sp, self.z_m],
            [-ce * cp, -ce * sp, se],
        )
    }
}

fn default_facet_rings() -> usize {
    2
}
fn default_panel_trans() -> f64 {
    0.78
}
fn default_table_off_reflectance() -> f64 {
    0.5
}
fn default_rim_tilt_deg() -> f64 {
    45.0
}

/// Full width at half maximum (deg) of a [`BeamProfile::CosinePower`] lobe equal to an ideal
/// Lambertian (`cos^1`) emitter.
pub const LAMBERTIAN_FWHM_DEG: f64 = 120.0;

/// Radial boundaries `[r_0 = inner, r_1, .., r_{n_rings} = outer]` (m) of the rings of a
/// [`StationCandidateFamily::FlatSectorTable`].
///
/// `ring_split_radii_m` supplies the interior boundaries `r_1 .. r_{n_rings-1}`. It is used only if
/// it has exactly `n_rings - 1` finite entries and the complete boundary list is strictly
/// increasing (`inner < r_1 < .. < outer`); otherwise the rings fall back to equal radial width.
/// `n_rings == 0` is treated as one ring.
pub fn ring_boundaries_m(
    inner_radius_m: f64,
    outer_radius_m: f64,
    n_rings: usize,
    ring_split_radii_m: &[f64],
) -> Vec<f64> {
    let n_rings = n_rings.max(1);
    let mut bounds = Vec::with_capacity(n_rings + 1);
    bounds.push(inner_radius_m);
    bounds.extend_from_slice(ring_split_radii_m);
    bounds.push(outer_radius_m);
    let valid = ring_split_radii_m.len() == n_rings - 1
        && bounds.iter().all(|r| r.is_finite())
        && bounds.windows(2).all(|w| w[0] < w[1]);
    if valid {
        return bounds;
    }
    let width = (outer_radius_m - inner_radius_m) / (n_rings as f64);
    (0..=n_rings)
        .map(|m| inner_radius_m + width * (m as f64))
        .collect()
}

/// Channel index of flat-table cell `(ring_idx, sector_idx)`: ring-major,
/// `j = ring_idx * n_sectors + sector_idx`.
pub fn flat_table_channel_index(ring_idx: usize, sector_idx: usize, n_sectors: usize) -> usize {
    ring_idx * n_sectors + sector_idx
}

/// Stable channel id `"s{sector}_r{ring}"` of flat-table cell `(sector_idx, ring_idx)`.
pub fn flat_table_channel_id(sector_idx: usize, ring_idx: usize) -> String {
    format!("s{sector_idx}_r{ring_idx}")
}

/// Exact horizontal annular-sector extent of a patch in the station frame: radius
/// `r_inner_m..r_outer_m`, azimuth `phi_start_rad..phi_end_rad` (from `+X` toward `+Y`), plane
/// `z = z_m`, front normal `+Z`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AnnularSectorExtent {
    pub r_inner_m: f64,
    pub r_outer_m: f64,
    pub phi_start_rad: f64,
    pub phi_end_rad: f64,
    pub z_m: f64,
}

impl AnnularSectorExtent {
    /// Exact area `(r_o^2 - r_i^2) * (phi_1 - phi_0) / 2` (m^2).
    pub fn area_m2(&self) -> f64 {
        0.5 * (self.r_outer_m.powi(2) - self.r_inner_m.powi(2))
            * (self.phi_end_rad - self.phi_start_rad)
    }

    /// Area-weighted mean radius `2/3 * (r_o^3 - r_i^3) / (r_o^2 - r_i^2)` (m).
    pub fn mean_radius_m(&self) -> f64 {
        let (ri, ro) = (self.r_inner_m, self.r_outer_m);
        let den = ro * ro - ri * ri;
        if den <= 0.0 {
            return 0.5 * (ri + ro);
        }
        (2.0 / 3.0) * (ro.powi(3) - ri.powi(3)) / den
    }

    /// Representative quadrature point on the sector: area-weighted mean radius at mid azimuth (m).
    pub fn representative_point(&self) -> Point3<f64> {
        let r = self.mean_radius_m();
        let (s, c) = (0.5 * (self.phi_start_rad + self.phi_end_rad)).sin_cos();
        Point3::new(r * c, r * s, self.z_m)
    }
}

/// Inclined outer rim band of a flat table, rising from `(base_radius_m, z)` to
/// `(top_radius_m, z + height_m)` with its front face pointing inward and upward.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RimBand {
    /// Inclination above the table plane (rad), in `[10, 90]` deg.
    pub tilt_rad: f64,
    pub height_m: f64,
    pub base_radius_m: f64,
    pub top_radius_m: f64,
}

/// Validated, clamped cell layout of a [`StationCandidateFamily::FlatSectorTable`] (station frame,
/// SI units).
///
/// Binding conventions:
/// - sector `k` spans azimuth `[rot + k * D, rot + (k + 1) * D)`, `D = 2 pi / n_sectors`, azimuth
///   measured from `+X` toward `+Y`, `rot = rotate_rz_rad`;
/// - ring `m` spans radius `[r_m, r_{m+1})` with `r = ring_boundaries_m` (see [`ring_boundaries_m`]);
/// - the optional rim is ring `n_rings`, sectorized like the table;
/// - channel index `j = ring_idx * n_sectors + sector_idx` ([`flat_table_channel_index`]) and
///   channel id `"s{sector}_r{ring}"` ([`flat_table_channel_id`]).
///
/// Radiometry: every cell is an ideal Lambertian emitter of uniform radiance. A channel whose LED
/// optical power at unit drive is `P = trim * P_led` (W, trim folded into the channel power) emits
/// radiant exitance `M = transmission * P / A_cell` (W/m^2), so that `M * A_cell` equals the
/// transmitted power, and radiance `L = M / pi` (W/(m^2 sr)). This is the same LED-power-to-panel
/// mapping as [`StationCandidateFamily::DirectDiffusePanels`].
#[derive(Debug, Clone, PartialEq)]
pub struct FlatTableLayout {
    pub z_m: f64,
    /// Sector count, clamped to `1..=64`.
    pub n_sectors: usize,
    /// Table ring count (rim excluded), clamped to `1..=16`.
    pub n_rings: usize,
    /// `n_rings + 1` strictly increasing radii (m).
    pub ring_boundaries_m: Vec<f64>,
    /// Start azimuth of sector 0 (rad).
    pub rotate_rz_rad: f64,
    /// Radiance trim in `[0, 1]` per channel ring (length [`Self::n_channel_rings`]).
    pub ring_trim: Vec<f64>,
    /// Cell diffuse reflectance in `[0, 1]`.
    pub off_reflectance: f64,
    /// Diffuser transmission in `[0.05, 1]`.
    pub transmission: f64,
    pub rim: Option<RimBand>,
    /// Optional fill LEDs; their channels follow the cell channels.
    pub fill: Option<FillRing>,
}

impl FlatTableLayout {
    /// Angular width `D = 2 pi / n_sectors` of one sector (rad).
    pub fn sector_width_rad(&self) -> f64 {
        TAU / (self.n_sectors as f64)
    }

    /// Start azimuth `rot + k * D` of sector `sector_idx` (rad).
    pub fn sector_start_rad(&self, sector_idx: usize) -> f64 {
        self.rotate_rz_rad + self.sector_width_rad() * (sector_idx as f64)
    }

    /// Number of channel rings: table rings plus one if the rim is present.
    pub fn n_channel_rings(&self) -> usize {
        self.n_rings + usize::from(self.rim.is_some())
    }

    /// Cell channel count `n_sectors * n_channel_rings()` (fill LEDs excluded).
    pub fn n_channels(&self) -> usize {
        self.n_sectors * self.n_channel_rings()
    }

    /// Fill LED channel count (`0` without a fill ring).
    pub fn n_fill_channels(&self) -> usize {
        self.fill.as_ref().map_or(0, |f| f.n_leds)
    }

    /// All channels: cells, then fill LEDs.
    pub fn n_total_channels(&self) -> usize {
        self.n_channels() + self.n_fill_channels()
    }

    /// Outermost radius of the emitting structure: rim top if present, else table outer edge (m).
    pub fn outer_extent_m(&self) -> f64 {
        self.rim
            .map_or(self.ring_boundaries_m[self.n_rings], |rim| rim.top_radius_m)
    }

    /// Exact extent of table cell `(ring_idx, sector_idx)`; `None` for the rim ring or beyond.
    pub fn cell_extent(&self, ring_idx: usize, sector_idx: usize) -> Option<AnnularSectorExtent> {
        (ring_idx < self.n_rings).then(|| self.table_cell_extent(ring_idx, sector_idx))
    }

    /// Extent of table cell `(ring_idx, sector_idx)` for `ring_idx < n_rings`.
    fn table_cell_extent(&self, ring_idx: usize, sector_idx: usize) -> AnnularSectorExtent {
        AnnularSectorExtent {
            r_inner_m: self.ring_boundaries_m[ring_idx],
            r_outer_m: self.ring_boundaries_m[ring_idx + 1],
            phi_start_rad: self.sector_start_rad(sector_idx),
            phi_end_rad: self.sector_start_rad(sector_idx + 1),
            z_m: self.z_m,
        }
    }

    /// Representative point (m), front unit normal and exact area (m^2) of cell
    /// `(ring_idx, sector_idx)`; the rim ring uses its frustum mid-profile point. `None` if
    /// `ring_idx` addresses neither a table ring nor an existing rim.
    pub fn cell_frame(
        &self,
        ring_idx: usize,
        sector_idx: usize,
    ) -> Option<([f64; 3], [f64; 3], f64)> {
        if let Some(ext) = self.cell_extent(ring_idx, sector_idx) {
            let p = ext.representative_point();
            return Some(([p.x, p.y, p.z], [0.0, 0.0, 1.0], ext.area_m2()));
        }
        let rim = self.rim.filter(|_| ring_idx == self.n_rings)?;
        let phi_mid = self.sector_start_rad(sector_idx) + 0.5 * self.sector_width_rad();
        let (s, c) = phi_mid.sin_cos();
        let r_mid = 0.5 * (rim.base_radius_m + rim.top_radius_m);
        let (st, ct) = rim.tilt_rad.sin_cos();
        let slant = rim.height_m / st;
        Some((
            [r_mid * c, r_mid * s, self.z_m + 0.5 * rim.height_m],
            [-st * c, -st * s, ct],
            r_mid * slant * self.sector_width_rad(),
        ))
    }
}

impl StationCandidateFamily {
    pub fn family_label(&self) -> &'static str {
        match self {
            StationCandidateFamily::AnnularBowl { .. } => "annular_bowl",
            StationCandidateFamily::AnnularCone { .. } => "annular_cone",
            StationCandidateFamily::FacetedAnnulus { .. } => "faceted_annulus",
            StationCandidateFamily::BowlWithSideWall { .. } => "bowl_with_side_wall",
            StationCandidateFamily::DirectDiffusePanels { .. } => "direct_diffuse_panels",
            StationCandidateFamily::DirectRingReference { .. } => "direct_ring_reference",
            StationCandidateFamily::FlatSectorTable { .. } => "flat_sector_table",
        }
    }

    /// Validated cell layout if this is a [`StationCandidateFamily::FlatSectorTable`].
    pub fn flat_table_layout(&self) -> Option<FlatTableLayout> {
        let StationCandidateFamily::FlatSectorTable {
            inner_radius_m,
            outer_radius_m,
            z_m,
            n_sectors,
            n_rings,
            ref ring_split_radii_m,
            rotate_rz_deg,
            ref ring_trim,
            off_reflectance,
            transmission,
            rim_tilt_deg,
            rim_height_m,
            ref fill_ring,
        } = *self
        else {
            return None;
        };
        let inner = inner_radius_m.max(0.0);
        let outer = outer_radius_m.max(inner + 1e-3);
        let n_rings = n_rings.clamp(1, 16);
        let rim = (rim_height_m > 1e-4).then(|| {
            let tilt_rad = rim_tilt_deg.clamp(10.0, 90.0).to_radians();
            RimBand {
                tilt_rad,
                height_m: rim_height_m,
                base_radius_m: outer,
                top_radius_m: outer + rim_height_m * tilt_rad.cos() / tilt_rad.sin(),
            }
        });
        let n_channel_rings = n_rings + usize::from(rim.is_some());
        Some(FlatTableLayout {
            z_m,
            n_sectors: n_sectors.clamp(1, 64),
            n_rings,
            ring_boundaries_m: ring_boundaries_m(inner, outer, n_rings, ring_split_radii_m),
            rotate_rz_rad: rotate_rz_deg.to_radians(),
            ring_trim: (0..n_channel_rings)
                .map(|m| ring_trim.get(m).map_or(1.0, |t| clamp_unit_or(*t, 1.0)))
                .collect(),
            off_reflectance: clamp_unit_or(off_reflectance, default_table_off_reflectance()),
            transmission: transmission.clamp(0.05, 1.0),
            rim,
            fill: fill_ring.as_ref().map(FillRing::from_spec),
        })
    }

    /// Mask-geometry view ([`SectorTableLayout`]) of the table rings of a
    /// [`StationCandidateFamily::FlatSectorTable`], `None` for other families.
    ///
    /// Takes the validated values of [`Self::flat_table_layout`] (clamped radii and counts, resolved
    /// ring boundaries passed verbatim as interior splits) and the family's own `rotate_rz_deg`,
    /// so cell `(sector, ring)` covers exactly the same annular sector in both views and
    /// [`SectorTableLayout::cell_index`] equals [`flat_table_channel_index`]. The rim ring, if any,
    /// is not part of the plane layout.
    pub fn sector_table_layout(&self) -> Option<SectorTableLayout> {
        let StationCandidateFamily::FlatSectorTable { rotate_rz_deg, .. } = *self else {
            return None;
        };
        let layout = self.flat_table_layout()?;
        let bounds = &layout.ring_boundaries_m;
        Some(SectorTableLayout {
            inner_radius_m: bounds[0],
            outer_radius_m: bounds[layout.n_rings],
            z_m: layout.z_m,
            n_sectors: layout.n_sectors,
            n_rings: layout.n_rings,
            ring_split_radii_m: bounds[1..layout.n_rings].to_vec(),
            rotate_rz_deg,
        })
    }

    /// `true` if the family's channels include LED point emitters with open line of sight to the
    /// work volume; `false` for families whose channels emit only through extended Lambertian
    /// surfaces (diffuse panels, flat table cells).
    pub fn has_point_led_emitters(&self) -> bool {
        !matches!(
            self,
            StationCandidateFamily::DirectDiffusePanels { .. }
                | StationCandidateFamily::FlatSectorTable { .. }
        )
    }

    /// Diffuser transmission in `[0.05, 1]` for surface-emitting families, `None` otherwise.
    pub fn surface_emitter_transmission(&self) -> Option<f64> {
        match *self {
            StationCandidateFamily::DirectDiffusePanels { transmission, .. }
            | StationCandidateFamily::FlatSectorTable { transmission, .. } => {
                Some(transmission.clamp(0.05, 1.0))
            }
            _ => None,
        }
    }

    /// Evaluate radial profile height `z(r)` for annular reflector families.
    pub fn profile_z(&self, r_m: f64) -> Option<f64> {
        match *self {
            StationCandidateFamily::AnnularBowl {
                inner_radius_m,
                outer_radius_m,
                base_z_m,
                rise_m,
                exponent_p,
            }
            | StationCandidateFamily::FacetedAnnulus {
                inner_radius_m,
                outer_radius_m,
                base_z_m,
                rise_m,
                exponent_p,
                ..
            }
            | StationCandidateFamily::BowlWithSideWall {
                inner_radius_m,
                outer_radius_m,
                base_z_m,
                rise_m,
                exponent_p,
                ..
            } => {
                let span = (outer_radius_m - inner_radius_m).max(1e-4);
                let u = ((r_m - inner_radius_m) / span).clamp(0.0, 1.0);
                Some(base_z_m + rise_m * u.powf(exponent_p.clamp(0.4, 4.0)))
            }
            StationCandidateFamily::AnnularCone {
                inner_radius_m,
                outer_radius_m,
                base_z_m,
                rise_m,
            } => {
                let span = (outer_radius_m - inner_radius_m).max(1e-4);
                let u = ((r_m - inner_radius_m) / span).clamp(0.0, 1.0);
                Some(base_z_m + rise_m * u)
            }
            StationCandidateFamily::FlatSectorTable { z_m, .. } => Some(z_m),
            StationCandidateFamily::DirectDiffusePanels { .. }
            | StationCandidateFamily::DirectRingReference { .. } => None,
        }
    }

    /// Inner radius (m) of annular reflector / table families, `None` for panel and ring families.
    pub fn inner_radius_m(&self) -> Option<f64> {
        match *self {
            StationCandidateFamily::AnnularBowl { inner_radius_m, .. }
            | StationCandidateFamily::AnnularCone { inner_radius_m, .. }
            | StationCandidateFamily::FacetedAnnulus { inner_radius_m, .. }
            | StationCandidateFamily::BowlWithSideWall { inner_radius_m, .. }
            | StationCandidateFamily::FlatSectorTable { inner_radius_m, .. } => {
                Some(inner_radius_m)
            }
            StationCandidateFamily::DirectDiffusePanels { .. }
            | StationCandidateFamily::DirectRingReference { .. } => None,
        }
    }

    /// Analytic radial outer radius of the station structure.
    pub fn outer_radius_m(&self) -> f64 {
        match *self {
            StationCandidateFamily::AnnularBowl { outer_radius_m, .. }
            | StationCandidateFamily::AnnularCone { outer_radius_m, .. }
            | StationCandidateFamily::FacetedAnnulus { outer_radius_m, .. }
            | StationCandidateFamily::DirectDiffusePanels { outer_radius_m, .. } => outer_radius_m,
            StationCandidateFamily::BowlWithSideWall {
                outer_radius_m,
                wall_height_m,
                wall_flare_deg,
                ..
            } => {
                outer_radius_m
                    + (wall_height_m.max(0.0) * wall_flare_deg.to_radians().tan()).max(0.0)
            }
            StationCandidateFamily::DirectRingReference { radius_m, .. } => radius_m,
            StationCandidateFamily::FlatSectorTable { .. } => {
                self.flat_table_layout().map_or(0.0, |l| l.outer_extent_m())
            }
        }
    }
}

/// `v` clamped to `[0, 1]`, or `fallback` if `v` is not finite.
fn clamp_unit_or(v: f64, fallback: f64) -> f64 {
    if v.is_finite() {
        v.clamp(0.0, 1.0)
    } else {
        fallback
    }
}

/// Distance-adaptive near-field refinement of extended patches in patch-to-target transport.
///
/// A patch (and recursively each sub-element) is split in its own parameterization while
/// `element_size / distance_to_receiver > max_size_over_distance` (dimensionless), each leaf
/// carrying its area share of the patch flux (uniform radiance over the patch).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case")]
pub enum NearFieldRefinement {
    /// Disabled for legacy families, enabled with
    /// [`NearFieldRefinement::FLAT_TABLE_MAX_SIZE_OVER_DISTANCE`] for
    /// [`StationCandidateFamily::FlatSectorTable`].
    #[default]
    FamilyDefault,
    /// Patches are point emitters at their representative point.
    Disabled,
    /// Refine while `size / distance > max_size_over_distance` (must be finite and `> 0`).
    Enabled { max_size_over_distance: f64 },
}

impl NearFieldRefinement {
    /// Default threshold applied to flat tables under [`NearFieldRefinement::FamilyDefault`].
    pub const FLAT_TABLE_MAX_SIZE_OVER_DISTANCE: f64 = 0.1;

    /// Effective `size / distance` threshold for `family`, `None` when refinement is off (an
    /// explicit non-finite or non-positive threshold also disables it).
    pub fn threshold_for(self, family: &StationCandidateFamily) -> Option<f64> {
        match self {
            NearFieldRefinement::FamilyDefault => {
                matches!(family, StationCandidateFamily::FlatSectorTable { .. })
                    .then_some(Self::FLAT_TABLE_MAX_SIZE_OVER_DISTANCE)
            }
            NearFieldRefinement::Disabled => None,
            NearFieldRefinement::Enabled {
                max_size_over_distance,
            } => (max_size_over_distance.is_finite() && max_size_over_distance > 0.0)
                .then_some(max_size_over_distance),
        }
    }

    fn is_family_default(&self) -> bool {
        *self == NearFieldRefinement::FamilyDefault
    }
}

impl Hash for NearFieldRefinement {
    fn hash<H: Hasher>(&self, state: &mut H) {
        std::mem::discriminant(self).hash(state);
        if let NearFieldRefinement::Enabled {
            max_size_over_distance,
        } = self
        {
            max_size_over_distance.to_bits().hash(state);
        }
    }
}

/// Mirror-direction refinement of extended emitters for the specular (glare) term.
///
/// A specular receiver sees an extended emitter through its BRDF lobe, whose angular width
/// `w` ([`crate::TargetMaterial::specular_lobe_width_rad`]) can be far smaller than the patch.
/// When active, an emission node with angular size `s = size / distance` (as seen from the
/// receiver) at angular distance `d` from the mirror direction of the view ray is split while
/// `s > lobe_fraction · max(w, max(0, d − s))`, and the specular BRDF is evaluated without
/// finite-source broadening (a point-BRDF Riemann sum). Every node therefore spans at most a
/// `lobe_fraction` share of the local variation scale of the GGX integrand (`w` at the peak,
/// `≈ d` in the `d⁻⁴` tail), so the relative quadrature error is `O(lobe_fraction²)` and
/// vanishes as `lobe_fraction → 0`.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case")]
pub enum SpecularRefinement {
    /// Active with [`SpecularRefinement::DEFAULT_LOBE_FRACTION`] exactly when near-field
    /// refinement is active (so legacy point-emitter families stay bit-identical).
    #[default]
    FamilyDefault,
    /// Specular uses the near-field nodes and finite-source broadening (legacy behaviour).
    Disabled,
    /// Refine with the given lobe fraction (must be finite and `> 0`).
    Enabled { lobe_fraction: f64 },
}

impl SpecularRefinement {
    /// Default node-size-to-lobe-scale ratio.
    pub const DEFAULT_LOBE_FRACTION: f64 = 0.25;

    /// Effective lobe fraction given whether near-field refinement is active, `None` when the
    /// specular refinement is off (an explicit non-finite or non-positive fraction disables it).
    pub fn lobe_fraction(self, near_field_active: bool) -> Option<f64> {
        match self {
            SpecularRefinement::FamilyDefault => {
                near_field_active.then_some(Self::DEFAULT_LOBE_FRACTION)
            }
            SpecularRefinement::Disabled => None,
            SpecularRefinement::Enabled { lobe_fraction } => {
                (lobe_fraction.is_finite() && lobe_fraction > 0.0).then_some(lobe_fraction)
            }
        }
    }

    fn is_family_default(&self) -> bool {
        *self == SpecularRefinement::FamilyDefault
    }
}

impl Hash for SpecularRefinement {
    fn hash<H: Hasher>(&self, state: &mut H) {
        std::mem::discriminant(self).hash(state);
        if let SpecularRefinement::Enabled { lobe_fraction } = self {
            lobe_fraction.to_bits().hash(state);
        }
    }
}

/// Configurable quadrature resolution (no hard 96-patch cap).
#[derive(Debug, Clone, Copy, PartialEq, Hash, Serialize, Deserialize)]
pub struct QuadratureSpec {
    pub n_radial: usize,
    pub n_azimuth: usize,
    /// Near-field patch refinement used by patch-to-target transport.
    #[serde(
        default,
        skip_serializing_if = "NearFieldRefinement::is_family_default"
    )]
    pub near_field: NearFieldRefinement,
    /// Mirror-direction refinement of the specular term of patch-to-target transport.
    #[serde(default, skip_serializing_if = "SpecularRefinement::is_family_default")]
    pub specular: SpecularRefinement,
}

/// Effective refinement settings of a [`QuadratureSpec`] for one family.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ResolvedRefinement {
    /// Near-field `size / distance` threshold, `None` when off.
    pub max_size_over_distance: Option<f64>,
    /// Specular lobe fraction, `None` when off.
    pub specular_lobe_fraction: Option<f64>,
}

impl Default for QuadratureSpec {
    fn default() -> Self {
        Self::medium()
    }
}

impl QuadratureSpec {
    /// Effective near-field and specular refinement for `family`.
    pub fn refinement_for(&self, family: &StationCandidateFamily) -> ResolvedRefinement {
        let max_size_over_distance = self.near_field.threshold_for(family);
        ResolvedRefinement {
            max_size_over_distance,
            specular_lobe_fraction: self
                .specular
                .lobe_fraction(max_size_over_distance.is_some()),
        }
    }

    pub fn coarse() -> Self {
        Self {
            n_radial: 4,
            n_azimuth: 16,
            near_field: NearFieldRefinement::FamilyDefault,
            specular: SpecularRefinement::FamilyDefault,
        }
    }
    pub fn medium() -> Self {
        Self {
            n_radial: 6,
            n_azimuth: 32,
            near_field: NearFieldRefinement::FamilyDefault,
            specular: SpecularRefinement::FamilyDefault,
        }
    }
    pub fn fine() -> Self {
        Self {
            n_radial: 10,
            n_azimuth: 48,
            near_field: NearFieldRefinement::FamilyDefault,
            specular: SpecularRefinement::FamilyDefault,
        }
    }
}

/// Deterministic surface element / facet shared across transport, visibility, exclusion maps, and 3D Studio rendering.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SurfacePatch {
    pub patch_id: String,
    pub surface_id: String,
    pub sector_idx: usize,
    pub radial_idx: usize,
    pub pos_local: [f64; 3],
    pub normal_local: [f64; 3],
    pub area_m2: f64,
    pub radius_eq_m: f64,
    /// Four counter-clockwise vertices when viewed along `+normal_local` (m).
    pub quad_vertices_local: [[f64; 3]; 4],
    pub material: ReflectorMaterial,
    pub is_direct_panel: bool,
    /// Emitter ring of the cell this patch belongs to (flat-table ring or rim; `0` otherwise).
    /// A surface-emitting patch is fed by every channel with equal `(sector_idx, ring_idx)`.
    #[serde(default)]
    pub ring_idx: usize,
    /// Exact annular-sector extent for flat-table cell patches; `None` means the quad vertices
    /// define the patch surface.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub annular_extent: Option<AnnularSectorExtent>,
}

/// Single elevation bank specification repeated across `n_sectors` azimuthal sectors.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LedBankSpec {
    pub bank_id: String,
    pub radius_m: f64,
    pub z_m: f64,
    /// Elevation angle above horizontal outward radial direction (`+` tilts upward toward outer bowl rim).
    pub aim_elevation_deg: f64,
    #[serde(default)]
    pub aim_azimuth_offset_deg: f64,
    pub fwhm_deg: f64,
    pub wavelength_nm: f64,
    pub max_optical_power_w_per_led: Tagged<f64>,
    #[serde(default = "default_opt_eff")]
    pub electrical_efficiency_opt_per_elec: Tagged<f64>,
    #[serde(default = "default_emitter_r_mm")]
    pub emitter_radius_mm: f64,
    #[serde(default)]
    pub polarization: PolarizationState,
    /// Optional `[driver_norm_0_1, relative_flux_0_1]` nonlinearity curve.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub current_to_flux_lut: Option<Vec<[f64; 2]>>,
}

fn default_opt_eff() -> Tagged<f64> {
    Tagged::assumed(0.35, Some("Nominal 405 nm LED wall-plug efficiency".into()))
}
fn default_emitter_r_mm() -> f64 {
    1.8
}

impl LedBankSpec {
    /// Map normalized driver command `[0, 1]` to normalized optical flux `[0, 1]`.
    pub fn driver_to_flux(&self, cmd: f64) -> f64 {
        let u = cmd.clamp(0.0, 1.0);
        let Some(lut) = &self.current_to_flux_lut else {
            return u;
        };
        if lut.len() < 2 {
            return u;
        }
        if u <= lut[0][0] {
            return lut[0][1].clamp(0.0, 1.0);
        }
        let last = lut.len() - 1;
        if u >= lut[last][0] {
            return lut[last][1].clamp(0.0, 1.0);
        }
        for w in lut.windows(2) {
            if u <= w[1][0] {
                let dx = (w[1][0] - w[0][0]).max(1e-9);
                let t = (u - w[0][0]) / dx;
                return (w[0][1] + t * (w[1][1] - w[0][1])).clamp(0.0, 1.0);
            }
        }
        u
    }
}

/// Symmetric multi-sector, multi-bank LED array (default 8 sectors x 2 elevation banks = 16 channels).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AnnularLedArray {
    pub n_sectors: usize,
    #[serde(default)]
    pub rotate_rz_deg: f64,
    pub banks: Vec<LedBankSpec>,
}

impl AnnularLedArray {
    /// Effective sector count, clamped to `2..=32`.
    pub fn sector_count(&self) -> usize {
        self.n_sectors.clamp(2, 32)
    }
}

impl Default for AnnularLedArray {
    fn default() -> Self {
        Self {
            n_sectors: 8,
            rotate_rz_deg: 0.0,
            banks: vec![
                LedBankSpec {
                    bank_id: "b0_low".into(),
                    radius_m: 0.130,
                    z_m: 0.022,
                    aim_elevation_deg: 18.0,
                    aim_azimuth_offset_deg: 0.0,
                    fwhm_deg: 45.0,
                    wavelength_nm: 405.0,
                    max_optical_power_w_per_led: Tagged::assumed(
                        1.0,
                        Some("Assumed nominal 405 nm LED radiant flux per channel".into()),
                    ),
                    electrical_efficiency_opt_per_elec: default_opt_eff(),
                    emitter_radius_mm: 1.8,
                    polarization: PolarizationState::Unpolarized,
                    current_to_flux_lut: None,
                },
                LedBankSpec {
                    bank_id: "b1_high".into(),
                    radius_m: 0.130,
                    z_m: 0.036,
                    aim_elevation_deg: 34.0,
                    aim_azimuth_offset_deg: 0.0,
                    fwhm_deg: 45.0,
                    wavelength_nm: 405.0,
                    max_optical_power_w_per_led: Tagged::assumed(
                        1.0,
                        Some("Assumed nominal 405 nm LED radiant flux per channel".into()),
                    ),
                    electrical_efficiency_opt_per_elec: default_opt_eff(),
                    emitter_radius_mm: 1.8,
                    polarization: PolarizationState::Unpolarized,
                    current_to_flux_lut: None,
                },
            ],
        }
    }
}

/// Matte black optical baffle lip protecting camera pupils and target from direct LED leakage.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BaffleLipSpec {
    #[serde(default = "default_true")]
    pub enabled: bool,
    pub inner_radius_m: f64,
    pub outer_radius_m: f64,
    pub z_bottom_m: f64,
    pub z_top_m: f64,
    /// Optional inward horizontal lip overhang at `z_top_m` (m).
    #[serde(default)]
    pub overhang_inner_m: f64,
    #[serde(default = "default_lip_refl")]
    pub reflectance: f64,
}

fn default_lip_refl() -> f64 {
    0.03
}

impl Default for BaffleLipSpec {
    fn default() -> Self {
        Self {
            enabled: true,
            inner_radius_m: 0.120,
            outer_radius_m: 0.125,
            z_bottom_m: -0.010,
            z_top_m: 0.068,
            overhang_inner_m: 0.0,
            reflectance: 0.03,
        }
    }
}

/// Expanded individual LED channel with stable ID and electrical-to-optical scaling.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LedChannel {
    pub channel_id: String,
    pub sector_idx: usize,
    pub bank_idx: usize,
    pub bank_id: String,
    pub position_local: [f64; 3],
    pub aim_local: [f64; 3],
    pub max_optical_power_w: f64,
    pub electrical_w_per_unit_drive: f64,
    pub optical_w_per_unit_drive: f64,
    pub wavelength_nm: f64,
    pub beam: BeamProfile,
    pub polarization: PolarizationState,
    pub emitter_radius_mm: f64,
    /// Emitter ring addressed by this channel (flat-table ring or rim; `0` otherwise).
    #[serde(default)]
    pub ring_idx: usize,
}

impl LedChannel {
    /// Convert to [`LightSource`] at a given normalized drive `[0, 1]`.
    pub fn to_light_source(&self, mount: MountFrame, drive: f64) -> LightSource {
        LightSource {
            id: self.channel_id.clone(),
            name: format!("{} ({:.0} nm)", self.channel_id, self.wavelength_nm),
            group_id: self.channel_id.clone(),
            enabled: drive > 1e-9,
            mount,
            position_m: self.position_local,
            aim_direction: self.aim_local,
            optical_power_w: Tagged::assumed(
                (self.optical_w_per_unit_drive * drive.max(0.0)).max(0.0),
                Some("Annular station channel drive".into()),
            ),
            wavelength_nm: self.wavelength_nm,
            beam: self.beam.clone(),
            polarization: self.polarization,
            emitter_radius_mm: self.emitter_radius_mm,
        }
    }
}

/// Explicit triangle in local or world coordinates.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct OccluderTriangle {
    pub vertices: [[f64; 3]; 3],
    pub one_sided: bool,
}

/// Physical occluder primitive used for path-specific visibility queries.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum StationOccluder {
    /// Finite cylinder/annulus in its local `world_pose` (`z_min..z_max`, `r_inner..r_outer`).
    AnnularCylinder {
        id: String,
        world_pose: Pose3,
        z_min_m: f64,
        z_max_m: f64,
        inner_radius_m: f64,
        outer_radius_m: f64,
    },
    /// Solid capped cylinder in `world_pose` (`z_min..z_max`, `radius_m`).
    SolidCylinder {
        id: String,
        world_pose: Pose3,
        z_min_m: f64,
        z_max_m: f64,
        radius_m: f64,
    },
    /// Triangle mesh occluder (e.g., reflector outer shell, faceted wall, CAD tool mesh).
    TriangleMesh {
        id: String,
        world_pose: Pose3,
        triangles: Vec<OccluderTriangle>,
    },
}

impl StationOccluder {
    pub fn id(&self) -> &str {
        match self {
            StationOccluder::AnnularCylinder { id, .. }
            | StationOccluder::SolidCylinder { id, .. }
            | StationOccluder::TriangleMesh { id, .. } => id,
        }
    }
}

/// Complete parametric annular / direct illumination station design.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AnnularStationDesign {
    pub id: String,
    pub name: String,
    #[serde(default = "default_rig_mount")]
    pub mount: MountFrame,
    pub family: StationCandidateFamily,
    #[serde(default)]
    pub material: ReflectorMaterial,
    #[serde(default)]
    pub baffle: BaffleLipSpec,
    #[serde(default)]
    pub led_array: AnnularLedArray,
    #[serde(default)]
    pub quadrature: QuadratureSpec,
    #[serde(default = "default_holder_r")]
    pub holder_radius_m: f64,
    #[serde(default = "default_holder_z_min")]
    pub holder_z_min_m: f64,
    #[serde(default = "default_holder_z_max")]
    pub holder_z_max_m: f64,
    #[serde(default)]
    pub transport_mode: TransportMode,
    /// Optional crossed polariser pair (source film on every emitting patch, analysers on every
    /// camera).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cross_polarizer: Option<CrossPolarizerSpec>,
}

fn default_rig_mount() -> MountFrame {
    MountFrame::Rig
}
fn default_holder_r() -> f64 {
    0.118
}
fn default_holder_z_min() -> f64 {
    -0.055
}
fn default_holder_z_max() -> f64 {
    -0.004
}

impl Default for AnnularStationDesign {
    fn default() -> Self {
        Self {
            id: "annular_bowl_405".into(),
            name: "Indirect Annular Bowl (405 nm, 8x2)".into(),
            mount: MountFrame::Rig,
            family: StationCandidateFamily::AnnularBowl {
                inner_radius_m: 0.134,
                outer_radius_m: 0.255,
                base_z_m: 0.008,
                rise_m: 0.088,
                exponent_p: 1.65,
            },
            material: ReflectorMaterial::ptfe_spectralon(),
            baffle: BaffleLipSpec::default(),
            led_array: AnnularLedArray::default(),
            quadrature: QuadratureSpec::medium(),
            holder_radius_m: 0.118,
            holder_z_min_m: -0.055,
            holder_z_max_m: -0.004,
            transport_mode: TransportMode::PhysicalVisibility,
            cross_polarizer: None,
        }
    }
}

/// Resolved geometry for one [`AnnularStationDesign`]: patches, LED channels, and occluders.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ResolvedStationGeometry {
    pub patches: Vec<SurfacePatch>,
    pub channels: Vec<LedChannel>,
    /// Static station occluders in Station/Rig local coordinates (`mount` frame).
    pub local_occluders: Vec<StationOccluder>,
    /// Total active surface area (`m^2`).
    pub total_patch_area_m2: f64,
}

impl ResolvedStationGeometry {
    /// Unit-drive self-exitance `S[p][j]` (W/m^2) of surface-emitting patches (diffuse panels,
    /// flat-table cells).
    ///
    /// A cell is the set of patches sharing `(sector_idx, ring_idx)`; every channel with the same
    /// `(sector_idx, ring_idx)` feeds it, spreading its transmitted power uniformly over the cell
    /// area: `S = transmission * optical_w_per_unit_drive / A_cell`, so `S * A_cell` equals the
    /// transmitted power and the cell radiance is `S / pi`.
    pub fn surface_emitter_exitance(&self, transmission: f64) -> Vec<Vec<f64>> {
        let mut cell_areas = BTreeMap::<(usize, usize), f64>::new();
        for p in &self.patches {
            *cell_areas.entry((p.sector_idx, p.ring_idx)).or_insert(0.0) += p.area_m2;
        }
        self.patches
            .iter()
            .map(|patch| {
                let cell = (patch.sector_idx, patch.ring_idx);
                let cell_area = cell_areas
                    .get(&cell)
                    .copied()
                    .unwrap_or(patch.area_m2)
                    .max(1e-8);
                self.channels
                    .iter()
                    .map(|ch| {
                        if (ch.sector_idx, ch.ring_idx) == cell {
                            transmission * ch.optical_w_per_unit_drive / cell_area
                        } else {
                            0.0
                        }
                    })
                    .collect()
            })
            .collect()
    }
}

impl AnnularStationDesign {
    /// Per channel (of `n_channels`), whether it is an LED lighting the target directly: every
    /// channel of the direct ring reference and of LED-fed families under physical visibility,
    /// and the fill LEDs of a flat table (whose cell channels emit through surface patches).
    pub fn direct_led_channels(&self, n_channels: usize) -> Vec<bool> {
        let all_direct = matches!(
            self.family,
            StationCandidateFamily::DirectRingReference { .. }
        ) || (self.transport_mode == TransportMode::PhysicalVisibility
            && self.family.has_point_led_emitters());
        let first_fill = self
            .family
            .flat_table_layout()
            .map_or(n_channels, |layout| layout.n_channels());
        (0..n_channels)
            .map(|j| all_direct || j >= first_fill)
            .collect()
    }

    /// Azimuthal sector count used to label patches and address channels: the table's own
    /// `n_sectors` for [`StationCandidateFamily::FlatSectorTable`], otherwise the LED array's.
    pub fn sector_count(&self) -> usize {
        self.family
            .flat_table_layout()
            .map_or_else(|| self.led_array.sector_count(), |l| l.n_sectors)
    }

    /// Discretize the candidate geometry, expand LED channels, and build occluders deterministically.
    pub fn resolve_geometry(
        &self,
        quad_override: Option<QuadratureSpec>,
    ) -> ResolvedStationGeometry {
        let quad = quad_override.unwrap_or(self.quadrature);
        let patches =
            build_station_patches(&self.family, &self.material, quad, self.sector_count());
        let channels = build_led_channels(&self.family, &self.led_array);
        let total_patch_area_m2 = patches.iter().map(|p| p.area_m2).sum();

        let mut local_occluders = Vec::new();
        if self.holder_radius_m > 0.005 && self.holder_z_max_m > self.holder_z_min_m {
            local_occluders.push(StationOccluder::SolidCylinder {
                id: "central_holder".into(),
                world_pose: Pose3::identity(),
                z_min_m: self.holder_z_min_m,
                z_max_m: self.holder_z_max_m,
                radius_m: self.holder_radius_m,
            });
        }

        if self.baffle.enabled {
            let z_lo = self.baffle.z_bottom_m.min(self.baffle.z_top_m);
            let z_hi = self.baffle.z_bottom_m.max(self.baffle.z_top_m);
            let r_in = self.baffle.inner_radius_m.max(0.005);
            let r_out = self.baffle.outer_radius_m.max(r_in + 0.001);
            local_occluders.push(StationOccluder::AnnularCylinder {
                id: "baffle_lip".into(),
                world_pose: Pose3::identity(),
                z_min_m: z_lo,
                z_max_m: z_hi,
                inner_radius_m: r_in,
                outer_radius_m: r_out,
            });
            if self.baffle.overhang_inner_m > 1e-4 {
                let ov_in = (r_in - self.baffle.overhang_inner_m).max(0.005);
                local_occluders.push(StationOccluder::AnnularCylinder {
                    id: "baffle_overhang".into(),
                    world_pose: Pose3::identity(),
                    z_min_m: (z_hi - 0.004).max(z_lo),
                    z_max_m: z_hi,
                    inner_radius_m: ov_in,
                    outer_radius_m: r_in,
                });
            }
        }

        // Reflector/panel shell occluder mesh for backside shadowing and grazing checks.
        if !patches.is_empty() {
            let mut tris = Vec::with_capacity(patches.len() * 2);
            for p in &patches {
                let v = p.quad_vertices_local;
                tris.push(OccluderTriangle {
                    vertices: [v[0], v[1], v[2]],
                    one_sided: false,
                });
                tris.push(OccluderTriangle {
                    vertices: [v[0], v[2], v[3]],
                    one_sided: false,
                });
            }
            local_occluders.push(StationOccluder::TriangleMesh {
                id: "reflector_shell".into(),
                world_pose: Pose3::identity(),
                triangles: tris,
            });
        }

        ResolvedStationGeometry {
            patches,
            channels,
            local_occluders,
            total_patch_area_m2,
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn push_quad_patch(
    out: &mut Vec<SurfacePatch>,
    patch_id: String,
    surface_id: &str,
    sector_idx: usize,
    radial_idx: usize,
    v0: Point3<f64>,
    v1: Point3<f64>,
    v2: Point3<f64>,
    v3: Point3<f64>,
    material: &ReflectorMaterial,
    is_direct_panel: bool,
) {
    let e0 = v1 - v0;
    let e1 = v2 - v0;
    let e2 = v3 - v0;
    let c1 = e0.cross(&e1);
    let c2 = e1.cross(&e2);
    let area = 0.5 * (c1.norm() + c2.norm());
    if area <= 1e-12 {
        return;
    }
    let n_sum = c1 + c2;
    let normal = if n_sum.norm_squared() > 1e-18 {
        n_sum.normalize()
    } else {
        Vector3::z()
    };
    let center = (v0.coords + v1.coords + v2.coords + v3.coords) * 0.25;
    out.push(SurfacePatch {
        patch_id,
        surface_id: surface_id.to_string(),
        sector_idx,
        radial_idx,
        pos_local: [center.x, center.y, center.z],
        normal_local: [normal.x, normal.y, normal.z],
        area_m2: area,
        radius_eq_m: (area / PI).sqrt(),
        quad_vertices_local: [
            [v0.x, v0.y, v0.z],
            [v1.x, v1.y, v1.z],
            [v2.x, v2.y, v2.z],
            [v3.x, v3.y, v3.z],
        ],
        material: material.clone(),
        is_direct_panel,
        ring_idx: 0,
        annular_extent: None,
    });
}

/// Deterministic surface quadrature over the candidate geometry with selectable `(n_radial, n_azimuth)`.
///
/// Reflector patches are labelled with one of `n_sectors` equal azimuthal sectors starting at
/// `+X` (see [`AnnularStationDesign::sector_count`]); flat-table patches carry their own cell
/// `(sector_idx, ring_idx)`.
pub fn build_station_patches(
    family: &StationCandidateFamily,
    material: &ReflectorMaterial,
    quad: QuadratureSpec,
    n_sectors: usize,
) -> Vec<SurfacePatch> {
    let n_r = quad.n_radial.clamp(2, 32);
    let n_phi = quad.n_azimuth.clamp(8, 128);
    let n_sectors = n_sectors.max(1);

    match *family {
        StationCandidateFamily::DirectRingReference { .. } => Vec::new(),
        StationCandidateFamily::FlatSectorTable { .. } => {
            family.flat_table_layout().map_or_else(Vec::new, |l| {
                build_flat_table_patches(&l, material, n_r, n_phi)
            })
        }
        StationCandidateFamily::AnnularBowl {
            inner_radius_m,
            outer_radius_m,
            base_z_m,
            rise_m,
            exponent_p,
        } => build_curved_annulus_patches(
            "bowl",
            inner_radius_m,
            outer_radius_m,
            base_z_m,
            rise_m,
            exponent_p,
            n_r,
            n_phi,
            n_sectors,
            material,
        ),
        StationCandidateFamily::AnnularCone {
            inner_radius_m,
            outer_radius_m,
            base_z_m,
            rise_m,
        } => build_curved_annulus_patches(
            "cone",
            inner_radius_m,
            outer_radius_m,
            base_z_m,
            rise_m,
            1.0,
            n_r,
            n_phi,
            n_sectors,
            material,
        ),
        StationCandidateFamily::FacetedAnnulus {
            inner_radius_m,
            outer_radius_m,
            base_z_m,
            rise_m,
            exponent_p,
            n_facets,
            n_radial_rings,
        } => {
            let nf = n_facets.clamp(4, 64);
            let nr = n_radial_rings.clamp(1, 8);
            let sub_phi = (n_phi / nf).max(1);
            let sub_r = (n_r / nr).max(1);
            let ri = inner_radius_m.max(0.02);
            let ro = outer_radius_m.max(ri + 0.01);
            let p_exp = exponent_p.clamp(0.4, 4.0);
            let z_fn = |r: f64| -> f64 {
                let u = ((r - ri) / (ro - ri)).clamp(0.0, 1.0);
                base_z_m + rise_m * u.powf(p_exp)
            };
            let mut out = Vec::with_capacity(nf * nr * sub_phi * sub_r);
            for ir_ring in 0..nr {
                let r_f0 = ri + (ro - ri) * (ir_ring as f64) / (nr as f64);
                let r_f1 = ri + (ro - ri) * ((ir_ring + 1) as f64) / (nr as f64);
                let z_f0 = z_fn(r_f0);
                let z_f1 = z_fn(r_f1);
                for ifacet in 0..nf {
                    let phi0 = TAU * (ifacet as f64) / (nf as f64);
                    let phi1 = TAU * ((ifacet + 1) as f64) / (nf as f64);
                    let (s0, c0) = phi0.sin_cos();
                    let (s1, c1) = phi1.sin_cos();
                    // Planar corners of this trapezoidal facet
                    let c_in0 = Vector3::new(r_f0 * c0, r_f0 * s0, z_f0);
                    let c_in1 = Vector3::new(r_f0 * c1, r_f0 * s1, z_f0);
                    let c_out0 = Vector3::new(r_f1 * c0, r_f1 * s0, z_f1);
                    let c_out1 = Vector3::new(r_f1 * c1, r_f1 * s1, z_f1);

                    for sr in 0..sub_r {
                        let u0 = (sr as f64) / (sub_r as f64);
                        let u1 = ((sr + 1) as f64) / (sub_r as f64);
                        for sp in 0..sub_phi {
                            let v0_t = (sp as f64) / (sub_phi as f64);
                            let v1_t = ((sp + 1) as f64) / (sub_phi as f64);
                            let interp = |u: f64, v: f64| -> Point3<f64> {
                                let a = c_in0 * (1.0 - v) + c_in1 * v;
                                let b = c_out0 * (1.0 - v) + c_out1 * v;
                                Point3::from(a * (1.0 - u) + b * u)
                            };
                            // Winding so normal faces inward/upward (+Z / -radial):
                            // (phi increases CCW, r increases outward -> d_phi x d_r points inward/up)
                            let p00 = interp(u0, v0_t);
                            let p01 = interp(u0, v1_t);
                            let p11 = interp(u1, v1_t);
                            let p10 = interp(u1, v0_t);
                            let sector_idx = (ifacet * n_sectors) / nf;
                            push_quad_patch(
                                &mut out,
                                format!("facet_{ir_ring}_{ifacet}_{sr}_{sp}"),
                                "faceted_annulus",
                                sector_idx,
                                ir_ring * sub_r + sr,
                                p00,
                                p10,
                                p11,
                                p01,
                                material,
                                false,
                            );
                        }
                    }
                }
            }
            out
        }
        StationCandidateFamily::BowlWithSideWall {
            inner_radius_m,
            outer_radius_m,
            base_z_m,
            rise_m,
            exponent_p,
            wall_height_m,
            wall_flare_deg,
        } => {
            let n_r_bowl = (n_r * 2 / 3).max(2);
            let n_r_wall = (n_r - n_r_bowl).max(2);
            let mut out = build_curved_annulus_patches(
                "bowl",
                inner_radius_m,
                outer_radius_m,
                base_z_m,
                rise_m,
                exponent_p,
                n_r_bowl,
                n_phi,
                n_sectors,
                material,
            );
            let z_rim = base_z_m + rise_m;
            let h_wall = wall_height_m.max(0.005);
            let flare_r = h_wall * wall_flare_deg.clamp(-15.0, 45.0).to_radians().tan();
            let r_base = outer_radius_m.max(0.03);
            let dphi = TAU / (n_phi as f64);
            for iz in 0..n_r_wall {
                let f0 = (iz as f64) / (n_r_wall as f64);
                let f1 = ((iz + 1) as f64) / (n_r_wall as f64);
                let r0 = (r_base + f0 * flare_r).max(0.02);
                let r1 = (r_base + f1 * flare_r).max(0.02);
                let z0 = z_rim + f0 * h_wall;
                let z1 = z_rim + f1 * h_wall;
                for ip in 0..n_phi {
                    let phi0 = (ip as f64) * dphi;
                    let phi1 = ((ip + 1) as f64) * dphi;
                    let (s0, c0) = phi0.sin_cos();
                    let (s1, c1) = phi1.sin_cos();
                    let p00 = Point3::new(r0 * c0, r0 * s0, z0);
                    let p01 = Point3::new(r0 * c1, r0 * s1, z0);
                    let p11 = Point3::new(r1 * c1, r1 * s1, z1);
                    let p10 = Point3::new(r1 * c0, r1 * s0, z1);
                    let sector_idx = (ip * n_sectors) / n_phi;
                    push_quad_patch(
                        &mut out,
                        format!("wall_{iz}_{ip}"),
                        "side_wall",
                        sector_idx,
                        n_r_bowl + iz,
                        p00,
                        p10,
                        p11,
                        p01,
                        material,
                        false,
                    );
                }
            }
            out
        }
        StationCandidateFamily::DirectDiffusePanels {
            inner_radius_m,
            outer_radius_m,
            z_m,
            tilt_inward_deg,
            panel_height_m,
            n_sectors,
            ..
        } => {
            let n_sec = n_sectors.clamp(2, 32);
            let sub_r = (n_r / 2).clamp(1, 6);
            let sub_phi = (n_phi / n_sec).clamp(1, 6);
            let r_mid = 0.5 * (inner_radius_m + outer_radius_m);
            let width_rad = (outer_radius_m - inner_radius_m)
                .max(panel_height_m)
                .max(0.015);
            let tilt_rad = tilt_inward_deg.clamp(5.0, 85.0).to_radians();
            let dphi_sec = (TAU / (n_sec as f64)) * 0.86; // small gap between panels
            let mut out = Vec::with_capacity(n_sec * sub_r * sub_phi);

            for isec in 0..n_sec {
                let phi_c = TAU * (isec as f64) / (n_sec as f64);
                for sr in 0..sub_r {
                    let u0 = (sr as f64) / (sub_r as f64) - 0.5;
                    let u1 = ((sr + 1) as f64) / (sub_r as f64) - 0.5;
                    // Outward-tilted canopy face so normal points INWARD (-r) and UPWARD (+Z) toward target volume.
                    let r0 = r_mid + u0 * width_rad * tilt_rad.cos();
                    let r1 = r_mid + u1 * width_rad * tilt_rad.cos();
                    let z0 = z_m + u0 * width_rad * tilt_rad.sin();
                    let z1 = z_m + u1 * width_rad * tilt_rad.sin();
                    for sp in 0..sub_phi {
                        let phi0 =
                            phi_c - 0.5 * dphi_sec + dphi_sec * (sp as f64) / (sub_phi as f64);
                        let phi1 = phi_c - 0.5 * dphi_sec
                            + dphi_sec * ((sp + 1) as f64) / (sub_phi as f64);
                        let (s0, c0) = phi0.sin_cos();
                        let (s1, c1) = phi1.sin_cos();
                        let p00 = Point3::new(r0 * c0, r0 * s0, z0);
                        let p01 = Point3::new(r0 * c1, r0 * s1, z0);
                        let p11 = Point3::new(r1 * c1, r1 * s1, z1);
                        let p10 = Point3::new(r1 * c0, r1 * s0, z1);
                        push_quad_patch(
                            &mut out,
                            format!("panel_{isec}_{sr}_{sp}"),
                            "direct_diffuse_panel",
                            isec,
                            sr,
                            p00,
                            p10,
                            p11,
                            p01,
                            material,
                            true,
                        );
                    }
                }
            }
            out
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn build_curved_annulus_patches(
    surface_id: &str,
    inner_radius_m: f64,
    outer_radius_m: f64,
    base_z_m: f64,
    rise_m: f64,
    exponent_p: f64,
    n_r: usize,
    n_phi: usize,
    n_sectors: usize,
    material: &ReflectorMaterial,
) -> Vec<SurfacePatch> {
    let ri = inner_radius_m.max(0.02);
    let ro = outer_radius_m.max(ri + 0.01);
    let p_exp = exponent_p.clamp(0.4, 4.0);
    let dr = (ro - ri) / (n_r as f64);
    let dphi = TAU / (n_phi as f64);
    let z_fn = |r: f64| -> f64 {
        let u = ((r - ri) / (ro - ri)).clamp(0.0, 1.0);
        base_z_m + rise_m * u.powf(p_exp)
    };
    let mut out = Vec::with_capacity(n_r * n_phi);
    for ir in 0..n_r {
        let r0 = ri + (ir as f64) * dr;
        let r1 = r0 + dr;
        let z0 = z_fn(r0);
        let z1 = z_fn(r1);
        for ip in 0..n_phi {
            let phi0 = (ip as f64) * dphi;
            let phi1 = ((ip + 1) as f64) * dphi;
            let (s0, c0) = phi0.sin_cos();
            let (s1, c1) = phi1.sin_cos();
            let p00 = Point3::new(r0 * c0, r0 * s0, z0);
            let p01 = Point3::new(r0 * c1, r0 * s1, z0);
            let p11 = Point3::new(r1 * c1, r1 * s1, z1);
            let p10 = Point3::new(r1 * c0, r1 * s0, z1);
            let sector_idx = (ip * n_sectors) / n_phi;
            push_quad_patch(
                &mut out,
                format!("{surface_id}_{ir}_{ip}"),
                surface_id,
                sector_idx,
                ir,
                p00,
                p10,
                p11,
                p01,
                material,
                false,
            );
        }
    }
    out
}

/// Surface material of flat-table cells: an ideal Lambertian diffuser whose diffuse reflectance
/// (lit or unlit) is `off_reflectance`, keeping the design's optional output polarizer.
fn flat_table_cell_material(base: &ReflectorMaterial, off_reflectance: f64) -> ReflectorMaterial {
    ReflectorMaterial {
        id: "flat_table_cell".into(),
        name: "Flat table cell diffuser".into(),
        reflectance_curve: Tagged::assumed(
            SpectralCurve::constant(off_reflectance),
            Some("FlatSectorTable off_reflectance".into()),
        ),
        scatter_fwhm_deg: LAMBERTIAN_FWHM_DEG,
        depolarizing: true,
        output_polarizer: base.output_polarizer,
    }
}

/// Patches of a flat table: every table cell is tiled by `sub_r x sub_phi` exact annular-sector
/// patches (`sub_r = n_r / n_rings`, `sub_phi = n_phi / n_sectors`, both at least 1), followed by
/// quad patches for the optional rim.
fn build_flat_table_patches(
    layout: &FlatTableLayout,
    material: &ReflectorMaterial,
    n_r: usize,
    n_phi: usize,
) -> Vec<SurfacePatch> {
    let cell_material = flat_table_cell_material(material, layout.off_reflectance);
    let sub_r = (n_r / layout.n_rings).max(1);
    let sub_phi = (n_phi / layout.n_sectors).max(1);
    let lerp = |a: f64, b: f64, i: usize, n: usize| a + (b - a) * (i as f64) / (n as f64);
    let mut out = Vec::with_capacity(layout.n_channels() * sub_r * sub_phi);
    for ring in 0..layout.n_rings {
        for sector in 0..layout.n_sectors {
            let cell = layout.table_cell_extent(ring, sector);
            for sr in 0..sub_r {
                for sp in 0..sub_phi {
                    let ext = AnnularSectorExtent {
                        r_inner_m: lerp(cell.r_inner_m, cell.r_outer_m, sr, sub_r),
                        r_outer_m: lerp(cell.r_inner_m, cell.r_outer_m, sr + 1, sub_r),
                        phi_start_rad: lerp(cell.phi_start_rad, cell.phi_end_rad, sp, sub_phi),
                        phi_end_rad: lerp(cell.phi_start_rad, cell.phi_end_rad, sp + 1, sub_phi),
                        z_m: cell.z_m,
                    };
                    out.push(annular_sector_patch(
                        format!("table_r{ring}_s{sector}_{sr}_{sp}"),
                        (sector, ring, ring * sub_r + sr),
                        ext,
                        &cell_material,
                    ));
                }
            }
        }
    }
    if let Some(rim) = layout.rim {
        out.extend(build_rim_patches(
            layout,
            &rim,
            &cell_material,
            sub_r,
            sub_phi,
        ));
    }
    out
}

/// Flat-table patch with exact annular-sector area and representative point; `labels` is
/// `(sector_idx, ring_idx, radial_idx)`.
fn annular_sector_patch(
    patch_id: String,
    (sector_idx, ring_idx, radial_idx): (usize, usize, usize),
    ext: AnnularSectorExtent,
    material: &ReflectorMaterial,
) -> SurfacePatch {
    let corner = |r: f64, phi: f64| {
        let (s, c) = phi.sin_cos();
        [r * c, r * s, ext.z_m]
    };
    let center = ext.representative_point();
    let area = ext.area_m2();
    SurfacePatch {
        patch_id,
        surface_id: "flat_sector_table".into(),
        sector_idx,
        radial_idx,
        pos_local: [center.x, center.y, center.z],
        normal_local: [0.0, 0.0, 1.0],
        area_m2: area,
        radius_eq_m: (area / PI).sqrt(),
        quad_vertices_local: [
            corner(ext.r_inner_m, ext.phi_start_rad),
            corner(ext.r_outer_m, ext.phi_start_rad),
            corner(ext.r_outer_m, ext.phi_end_rad),
            corner(ext.r_inner_m, ext.phi_end_rad),
        ],
        material: material.clone(),
        is_direct_panel: true,
        ring_idx,
        annular_extent: Some(ext),
    }
}

/// Quad patches of the inclined rim band (ring index `n_rings`), sectorized like the table.
fn build_rim_patches(
    layout: &FlatTableLayout,
    rim: &RimBand,
    material: &ReflectorMaterial,
    sub_r: usize,
    sub_phi: usize,
) -> Vec<SurfacePatch> {
    let ring = layout.n_rings;
    let profile = |i: usize| {
        let t = (i as f64) / (sub_r as f64);
        (
            rim.base_radius_m + (rim.top_radius_m - rim.base_radius_m) * t,
            layout.z_m + rim.height_m * t,
        )
    };
    let mut out = Vec::with_capacity(layout.n_sectors * sub_r * sub_phi);
    for sector in 0..layout.n_sectors {
        let phi_start = layout.sector_start_rad(sector);
        let dphi = layout.sector_width_rad() / (sub_phi as f64);
        for sr in 0..sub_r {
            let ((r0, z0), (r1, z1)) = (profile(sr), profile(sr + 1));
            for sp in 0..sub_phi {
                let (s0, c0) = (phi_start + dphi * (sp as f64)).sin_cos();
                let (s1, c1) = (phi_start + dphi * ((sp + 1) as f64)).sin_cos();
                push_quad_patch(
                    &mut out,
                    format!("rim_s{sector}_{sr}_{sp}"),
                    "flat_table_rim",
                    sector,
                    ring * sub_r + sr,
                    Point3::new(r0 * c0, r0 * s0, z0),
                    Point3::new(r1 * c0, r1 * s0, z1),
                    Point3::new(r1 * c1, r1 * s1, z1),
                    Point3::new(r0 * c1, r0 * s1, z0),
                    material,
                    true,
                );
            }
        }
    }
    for patch in &mut out {
        patch.ring_idx = ring;
    }
    out
}

/// One channel per flat-table cell in ring-major order (`j = ring * n_sectors + sector`), all
/// driven by the first LED bank spec (power, efficiency, wavelength, LUT); the ring trim scales the
/// channel's optical and electrical power.
fn flat_table_channels(layout: &FlatTableLayout, array: &AnnularLedArray) -> Vec<LedChannel> {
    let bank = array
        .banks
        .first()
        .cloned()
        .unwrap_or_else(|| AnnularLedArray::default().banks[0].clone());
    let p_led = bank.max_optical_power_w_per_led.value.max(0.01);
    let eff = bank
        .electrical_efficiency_opt_per_elec
        .value
        .clamp(0.05, 0.95);
    let mut out = Vec::with_capacity(layout.n_total_channels());
    for ring in 0..layout.n_channel_rings() {
        let p_opt = p_led * layout.ring_trim[ring];
        for sector in 0..layout.n_sectors {
            let Some((position, normal, area)) = layout.cell_frame(ring, sector) else {
                continue;
            };
            out.push(LedChannel {
                channel_id: flat_table_channel_id(sector, ring),
                sector_idx: sector,
                bank_idx: 0,
                bank_id: bank.bank_id.clone(),
                position_local: position,
                aim_local: normal,
                max_optical_power_w: p_opt,
                electrical_w_per_unit_drive: p_opt / eff,
                optical_w_per_unit_drive: p_opt,
                wavelength_nm: bank.wavelength_nm,
                beam: BeamProfile::CosinePower {
                    fwhm_deg: LAMBERTIAN_FWHM_DEG,
                },
                polarization: bank.polarization,
                emitter_radius_mm: (area / PI).sqrt() * 1e3,
                ring_idx: ring,
            });
        }
    }
    if let Some(fill) = &layout.fill {
        // Fill LEDs: one past the last channel ring, so no surface patch belongs to them.
        let ring_idx = layout.n_channel_rings();
        let p_opt = fill.optical_power_w_per_led;
        for k in 0..fill.n_leds {
            let (position_local, aim_local) = fill.led_frame(k, layout.rotate_rz_rad);
            out.push(LedChannel {
                channel_id: format!("fill_s{k}"),
                sector_idx: k,
                bank_idx: 0,
                bank_id: bank.bank_id.clone(),
                position_local,
                aim_local,
                max_optical_power_w: p_opt,
                electrical_w_per_unit_drive: p_opt / fill.electrical_efficiency,
                optical_w_per_unit_drive: p_opt,
                wavelength_nm: bank.wavelength_nm,
                beam: BeamProfile::CosinePower {
                    fwhm_deg: fill.fwhm_deg,
                },
                polarization: PolarizationState::Unpolarized,
                emitter_radius_mm: fill.emitter_radius_mm,
                ring_idx,
            });
        }
    }
    out
}

/// Expand [`AnnularLedArray`] into concrete [`LedChannel`] emitters with stable sector/bank IDs.
///
/// For [`StationCandidateFamily::FlatSectorTable`] the channels are the table cells (see
/// [`FlatTableLayout`]); the array's sector count and rotation are not used there.
pub fn build_led_channels(
    family: &StationCandidateFamily,
    array: &AnnularLedArray,
) -> Vec<LedChannel> {
    if let Some(layout) = family.flat_table_layout() {
        return flat_table_channels(&layout, array);
    }
    let n_sec = array.sector_count();
    let rz_rad = array.rotate_rz_deg.to_radians();
    let mut out = Vec::with_capacity(n_sec * array.banks.len().max(1));

    match *family {
        StationCandidateFamily::DirectRingReference {
            radius_m,
            z_m,
            aim_z_m,
        } => {
            let bank = array
                .banks
                .first()
                .cloned()
                .unwrap_or_else(|| AnnularLedArray::default().banks[0].clone());
            for isec in 0..n_sec {
                let phi = TAU * ((isec as f64) + 0.5) / (n_sec as f64) + rz_rad;
                let (sp, cp) = phi.sin_cos();
                let pos = [radius_m * cp, radius_m * sp, z_m];
                let aim_vec = Vector3::new(-pos[0], -pos[1], aim_z_m - z_m).normalize();
                let p_opt = bank.max_optical_power_w_per_led.value.max(0.01);
                let eff = bank
                    .electrical_efficiency_opt_per_elec
                    .value
                    .clamp(0.05, 0.95);
                out.push(LedChannel {
                    channel_id: format!("s{isec}_b0"),
                    sector_idx: isec,
                    bank_idx: 0,
                    bank_id: bank.bank_id.clone(),
                    position_local: pos,
                    aim_local: [aim_vec.x, aim_vec.y, aim_vec.z],
                    max_optical_power_w: p_opt,
                    electrical_w_per_unit_drive: p_opt / eff,
                    optical_w_per_unit_drive: p_opt,
                    wavelength_nm: bank.wavelength_nm,
                    beam: BeamProfile::CosinePower {
                        fwhm_deg: bank.fwhm_deg.clamp(5.0, 170.0),
                    },
                    polarization: bank.polarization,
                    emitter_radius_mm: bank.emitter_radius_mm,
                    ring_idx: 0,
                });
            }
        }
        _ => {
            for (b_idx, bank) in array.banks.iter().enumerate() {
                let elev = bank.aim_elevation_deg.to_radians();
                let az_off = bank.aim_azimuth_offset_deg.to_radians();
                let p_opt = bank.max_optical_power_w_per_led.value.max(0.01);
                let eff = bank
                    .electrical_efficiency_opt_per_elec
                    .value
                    .clamp(0.05, 0.95);
                for isec in 0..n_sec {
                    let phi = TAU * ((isec as f64) + 0.5) / (n_sec as f64) + rz_rad;
                    let (sp, cp) = phi.sin_cos();
                    let pos = [bank.radius_m * cp, bank.radius_m * sp, bank.z_m];
                    let phi_aim = phi + az_off;
                    let (sa, ca) = phi_aim.sin_cos();
                    let aim_vec =
                        Vector3::new(elev.cos() * ca, elev.cos() * sa, elev.sin()).normalize();
                    out.push(LedChannel {
                        channel_id: format!("s{isec}_b{b_idx}"),
                        sector_idx: isec,
                        bank_idx: b_idx,
                        bank_id: bank.bank_id.clone(),
                        position_local: pos,
                        aim_local: [aim_vec.x, aim_vec.y, aim_vec.z],
                        max_optical_power_w: p_opt,
                        electrical_w_per_unit_drive: p_opt / eff,
                        optical_w_per_unit_drive: p_opt,
                        wavelength_nm: bank.wavelength_nm,
                        beam: BeamProfile::CosinePower {
                            fwhm_deg: bank.fwhm_deg.clamp(5.0, 170.0),
                        },
                        polarization: bank.polarization,
                        emitter_radius_mm: bank.emitter_radius_mm,
                        ring_idx: 0,
                    });
                }
            }
        }
    }
    out
}

/// Hard mechanical violation or clearance warning for a candidate station design.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GeometryViolation {
    pub kind: String,
    pub offending_id: String,
    pub margin_m_or_deg: f64,
    pub detail: String,
}

/// Mechanical and camera-FOV clearance report for [`AnnularStationDesign`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FeasibilityReport {
    pub feasible: bool,
    pub min_mech_clearance_m: f64,
    pub min_fov_clearance_deg: f64,
    pub outer_radius_m: f64,
    pub max_structure_z_m: f64,
    pub violations: Vec<GeometryViolation>,
}

/// Check candidate station geometry against derived multi-rig mechanical keep-out and ceiling constraints.
pub fn check_station_feasibility(
    design: &AnnularStationDesign,
    envelope: &StationEnvelopeConstraints,
    _tool: Option<&ToolEnvelopeSpec>,
) -> FeasibilityReport {
    let mut violations = Vec::new();
    let mut min_mech_clearance = f64::INFINITY;
    let mut min_fov_clearance_deg = f64::INFINITY;

    let outer_r = design.family.outer_radius_m();
    if outer_r > envelope.max_station_outer_radius_m + 1e-6 {
        let margin = envelope.max_station_outer_radius_m - outer_r;
        min_mech_clearance = min_mech_clearance.min(margin);
        violations.push(GeometryViolation {
            kind: "outer_radius_exceeded".into(),
            offending_id: design.id.clone(),
            margin_m_or_deg: margin,
            detail: format!(
                "outer radius {:.1} mm exceeds max station limit {:.1} mm",
                outer_r * 1000.0,
                envelope.max_station_outer_radius_m * 1000.0
            ),
        });
    }

    let resolved = design.resolve_geometry(Some(QuadratureSpec::coarse()));
    let mut max_z = design.holder_z_max_m;

    // 1. Check inner aperture & ceiling against resolved surface patches.
    for p in &resolved.patches {
        let r = p.pos_local[0].hypot(p.pos_local[1]);
        let z = p.pos_local[2];
        max_z = max_z.max(z);
        let req_r = envelope.min_inner_radius_at_z(z);
        let r_margin = r - req_r;
        min_mech_clearance = min_mech_clearance.min(r_margin);
        if r_margin < -1e-4 {
            violations.push(GeometryViolation {
                kind: "inner_keepout_fov_intrusion".into(),
                offending_id: p.patch_id.clone(),
                margin_m_or_deg: r_margin,
                detail: format!(
                    "patch {} at r={:.1} mm, z={:.1} mm intrudes into camera/housing keep-out r>={:.1} mm",
                    p.patch_id,
                    r * 1000.0,
                    z * 1000.0,
                    req_r * 1000.0
                ),
            });
            break;
        }
        let z_ceil = envelope.max_ceiling_z_at_r(r);
        let z_margin = z_ceil - z;
        min_mech_clearance = min_mech_clearance.min(z_margin);
        if z_margin < -1e-4 {
            violations.push(GeometryViolation {
                kind: "target_ceiling_collision".into(),
                offending_id: p.patch_id.clone(),
                margin_m_or_deg: z_margin,
                detail: format!(
                    "patch {} at r={:.1} mm, z={:.1} mm exceeds swept target/tool ceiling z<={:.1} mm",
                    p.patch_id,
                    r * 1000.0,
                    z * 1000.0,
                    z_ceil * 1000.0
                ),
            });
            break;
        }
    }

    // 2. Check baffle lip against inner keep-out and ceiling.
    if design.baffle.enabled {
        let z_top = design.baffle.z_bottom_m.max(design.baffle.z_top_m);
        max_z = max_z.max(z_top);
        let r_in_eff = (design.baffle.inner_radius_m - design.baffle.overhang_inner_m).max(0.0);
        let req_r = envelope.min_inner_radius_at_z(z_top);
        let r_margin = r_in_eff - req_r;
        min_mech_clearance = min_mech_clearance.min(r_margin);
        if r_margin < -1e-4 {
            violations.push(GeometryViolation {
                kind: "baffle_fov_intrusion".into(),
                offending_id: "baffle_lip".into(),
                margin_m_or_deg: r_margin,
                detail: format!(
                    "baffle inner rim r={:.1} mm at z={:.1} mm intrudes into camera keep-out r>={:.1} mm",
                    r_in_eff * 1000.0,
                    z_top * 1000.0,
                    req_r * 1000.0
                ),
            });
        }
        let z_ceil = envelope.max_ceiling_z_at_r(design.baffle.outer_radius_m);
        let z_margin = z_ceil - z_top;
        min_mech_clearance = min_mech_clearance.min(z_margin);
        if z_margin < -1e-4 {
            violations.push(GeometryViolation {
                kind: "baffle_ceiling_collision".into(),
                offending_id: "baffle_lip".into(),
                margin_m_or_deg: z_margin,
                detail: format!(
                    "baffle top z={:.1} mm exceeds target ceiling z<={:.1} mm",
                    z_top * 1000.0,
                    z_ceil * 1000.0
                ),
            });
        }
    }

    // 3. Check primary camera FOV border rays against baffle and reflector inner aperture.
    for rig_vol in &envelope.rigs {
        if rig_vol.priority != crate::work_volume::RigPriority::PrimaryHard {
            continue;
        }
        let rig_id_pose = Pose3::identity();
        for cam in &rig_vol.canonical_rig.cameras {
            let w_c = cam.world_se3_cam(&rig_id_pose);
            let o = w_c.translation.vector;
            let rays = cam.border_rays_z1(3);
            for chunk in rays.as_chunks::<3>().0 {
                let d = (w_c.rotation * Vector3::new(chunk[0], chunk[1], chunk[2])).normalize();
                if d.z <= 0.05 {
                    continue;
                }
                if design.baffle.enabled {
                    let z_top = design.baffle.z_bottom_m.max(design.baffle.z_top_m);
                    if z_top > o.z {
                        let t = (z_top - o.z) / d.z;
                        let p = o + d * t;
                        let r_ray = p.x.hypot(p.y);
                        let r_in = (design.baffle.inner_radius_m - design.baffle.overhang_inner_m)
                            .max(0.0);
                        let ang_margin = ((r_in - r_ray) / t.max(1e-3)).atan().to_degrees();
                        min_fov_clearance_deg = min_fov_clearance_deg.min(ang_margin);
                        if ang_margin < 0.0 {
                            violations.push(GeometryViolation {
                                kind: "camera_fov_clipped_by_baffle".into(),
                                offending_id: format!("{}:{}", rig_vol.rig_id, cam.id),
                                margin_m_or_deg: ang_margin,
                                detail: format!(
                                    "{} {} FOV ray hits baffle rim (r_ray={:.1} mm > r_baffle={:.1} mm at z={:.1} mm)",
                                    rig_vol.rig_id,
                                    cam.id,
                                    r_ray * 1000.0,
                                    r_in * 1000.0,
                                    z_top * 1000.0
                                ),
                            });
                            break;
                        }
                    }
                }
            }
        }
    }

    // 4. Verify LED channels lie outside central holder cylinder and below ceiling.
    for ch in &resolved.channels {
        let r = ch.position_local[0].hypot(ch.position_local[1]);
        let z = ch.position_local[2];
        max_z = max_z.max(z);
        if r < design.holder_radius_m - 1e-4 && z <= design.holder_z_max_m {
            let m = r - design.holder_radius_m;
            min_mech_clearance = min_mech_clearance.min(m);
            violations.push(GeometryViolation {
                kind: "led_inside_holder".into(),
                offending_id: ch.channel_id.clone(),
                margin_m_or_deg: m,
                detail: format!(
                    "LED {} at r={:.1} mm lies inside central holder r={:.1} mm",
                    ch.channel_id,
                    r * 1000.0,
                    design.holder_radius_m * 1000.0
                ),
            });
            break;
        }
        if !design.family.has_point_led_emitters() {
            continue;
        }
        if !matches!(
            design.family,
            StationCandidateFamily::DirectRingReference { .. }
        ) && r > design.family.outer_radius_m() + 0.005
        {
            let m = design.family.outer_radius_m() - r;
            min_mech_clearance = min_mech_clearance.min(m);
            violations.push(GeometryViolation {
                kind: "led_outside_reflector".into(),
                offending_id: ch.channel_id.clone(),
                margin_m_or_deg: m,
                detail: format!(
                    "LED {} at r={:.1} mm lies outside reflector outer radius {:.1} mm",
                    ch.channel_id,
                    r * 1000.0,
                    design.family.outer_radius_m() * 1000.0
                ),
            });
            break;
        }
    }

    if !min_mech_clearance.is_finite() {
        min_mech_clearance = 0.01;
    }
    if !min_fov_clearance_deg.is_finite() {
        min_fov_clearance_deg = 10.0;
    }

    FeasibilityReport {
        feasible: violations.is_empty(),
        min_mech_clearance_m: min_mech_clearance,
        min_fov_clearance_deg,
        outer_radius_m: outer_r,
        max_structure_z_m: max_z,
        violations,
    }
}

/// Build camera housing occluders for a rig in Station coordinates.
pub fn camera_housing_occluders(rig: &CameraRig, world_se3_rig: &Pose3) -> Vec<StationOccluder> {
    rig.cameras
        .iter()
        .map(|cam| {
            let w_c = cam.world_se3_cam(world_se3_rig);
            StationOccluder::SolidCylinder {
                id: format!("cam_housing_{}", cam.id),
                world_pose: Pose3::from_isometry(&w_c),
                z_min_m: -cam.housing_length_m.max(0.01) - 0.002,
                z_max_m: -0.002,
                radius_m: cam.housing_radius_m.max(0.005),
            }
        })
        .collect()
}

/// Build target + cobot wrist occluder in World/Station coordinates at `target_pose`.
pub fn target_and_tool_occluders(
    target_pose: &Pose3,
    target_width_m: f64,
    target_height_m: f64,
    tool: &ToolEnvelopeSpec,
) -> Vec<StationOccluder> {
    let hw = 0.5 * target_width_m.max(0.01);
    let hh = 0.5 * target_height_m.max(0.01);
    let z_back = tool.target_thickness_m.max(0.002);
    // Two triangles representing the target plate back/body at z_t = 0.001 m (slightly behind front face so endpoints on front face don't self-hit).
    let z_occ = 0.0015;
    let p0 = [-hw, -hh, z_occ];
    let p1 = [hw, -hh, z_occ];
    let p2 = [hw, hh, z_occ];
    let p3 = [-hw, hh, z_occ];

    let mut out = vec![StationOccluder::TriangleMesh {
        id: "target_plate".into(),
        world_pose: *target_pose,
        triangles: vec![
            OccluderTriangle {
                vertices: [p0, p1, p2],
                one_sided: false,
            },
            OccluderTriangle {
                vertices: [p0, p2, p3],
                one_sided: false,
            },
        ],
    }];

    if tool.wrist_radius_m > 0.002 && tool.wrist_height_m > 0.002 {
        out.push(StationOccluder::SolidCylinder {
            id: "cobot_wrist".into(),
            world_pose: *target_pose,
            z_min_m: z_back,
            z_max_m: z_back + tool.wrist_height_m,
            radius_m: tool.wrist_radius_m,
        });
    }
    out
}

/// Helper converting [`Isometry3`] to [`Pose3`] without exposing internal imports everywhere.
pub fn iso_to_pose(iso: &Isometry3<f64>) -> Pose3 {
    Pose3::from_isometry(iso)
}
