use std::f64::consts::{PI, TAU};

use nalgebra::{Isometry3, Point3, Vector3};
use serde::{Deserialize, Serialize};

use crate::camera::CameraRig;
use crate::geometry::Pose3;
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
}

fn default_facet_rings() -> usize {
    2
}
fn default_panel_trans() -> f64 {
    0.78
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
        }
    }
}

/// Configurable quadrature resolution (no hard 96-patch cap).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct QuadratureSpec {
    pub n_radial: usize,
    pub n_azimuth: usize,
}

impl Default for QuadratureSpec {
    fn default() -> Self {
        Self {
            n_radial: 6,
            n_azimuth: 32,
        }
    }
}

impl QuadratureSpec {
    pub fn coarse() -> Self {
        Self {
            n_radial: 4,
            n_azimuth: 16,
        }
    }
    pub fn medium() -> Self {
        Self {
            n_radial: 6,
            n_azimuth: 32,
        }
    }
    pub fn fine() -> Self {
        Self {
            n_radial: 10,
            n_azimuth: 48,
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

impl AnnularStationDesign {
    /// Discretize the candidate geometry, expand LED channels, and build occluders deterministically.
    pub fn resolve_geometry(
        &self,
        quad_override: Option<QuadratureSpec>,
    ) -> ResolvedStationGeometry {
        let quad = quad_override.unwrap_or(self.quadrature);
        let patches = build_station_patches(&self.family, &self.material, quad);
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
    });
}

/// Deterministic surface quadrature over the candidate geometry with selectable `(n_radial, n_azimuth)`.
pub fn build_station_patches(
    family: &StationCandidateFamily,
    material: &ReflectorMaterial,
    quad: QuadratureSpec,
) -> Vec<SurfacePatch> {
    let n_r = quad.n_radial.clamp(2, 32);
    let n_phi = quad.n_azimuth.clamp(8, 128);

    match *family {
        StationCandidateFamily::DirectRingReference { .. } => Vec::new(),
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
                            let sector_idx = (ifacet * 8) / nf;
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
                    let sector_idx = (ip * 8) / n_phi;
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
            let sector_idx = (ip * 8) / n_phi;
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

/// Expand [`AnnularLedArray`] into concrete [`LedChannel`] emitters with stable sector/bank IDs.
pub fn build_led_channels(
    family: &StationCandidateFamily,
    array: &AnnularLedArray,
) -> Vec<LedChannel> {
    let n_sec = array.n_sectors.clamp(2, 32);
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
        if let StationCandidateFamily::DirectDiffusePanels { .. } = design.family {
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
pub fn camera_housing_occluders(rig: &CameraRig, rig_se3_world: &Pose3) -> Vec<StationOccluder> {
    rig.cameras
        .iter()
        .map(|cam| {
            let w_c = cam.world_se3_cam(rig_se3_world);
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
