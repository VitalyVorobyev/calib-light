//! Specular-notch controller for a flat, flush, sectorized light table.
//!
//! # Problem
//!
//! A planar light table — an annulus in the plane `z = z_m` of the *station* frame, emitting
//! toward `+Z` — is split into `n_sectors × n_rings` independently switchable cells. A glossy
//! planar calibration target hovers above it. At every target point `q` a camera sees a mirror
//! image of whatever lies along the specular direction `r(q)`; a lit cell close to that
//! direction produces veiling glare. [`compute_sector_mask`] decides which cells must be switched
//! OFF so that no lit cell lies inside the specular cone (apex `q`, axis `r`, half-angle
//! `margin_deg`) of any visible target point of any camera.
//!
//! # Frames, units and conventions
//!
//! * **Station frame**: table plane `z = z_m`, table centre on the `Z` axis, azimuth measured
//!   from `+X` toward `+Y`. Lengths are metres, angles are degrees unless suffixed `_rad`.
//! * **Target frame**: the active area is a rectangle centred on the origin in the target `XY`
//!   plane; the front (reflective) face normal is `(0, 0, -1)`. `station_se3_target` maps target
//!   points into the station frame.
//! * **Camera frame** (only for [`MaskFov::Frustum`]): OpenCV, `+X` right, `+Y` down, `+Z` forward.
//! * **Cells**: sector `k` spans azimuth `[rot + k·Δ, rot + (k+1)·Δ)` with `Δ = 360°/n_sectors`;
//!   ring `m` spans radius `[r_m, r_{m+1})`; the cell index is `j = ring · n_sectors + sector`.
//!   For the glare decision every cell is treated as the *closed* annular sector.
//!
//! # Algorithm (exact, no ray sampling)
//!
//! For each camera and each visible target sample `q` the mirror direction is
//! `r = 2 (n·v) n − v`, with `v` the unit vector from `q` to the pupil and `n` the front normal.
//! For every cell `C` the module computes the exact minimum angle
//! `θ_min(C) = min_{p ∈ C} ∠(r, p − q)`; the cell is OFF iff `θ_min ≤ margin` for some `(camera, q)`.
//!
//! `θ_min` is found from a necessary condition rather than by sampling. Central projection from
//! `q` maps the table plane homeomorphically onto an open hemisphere of directions, and the
//! angular distance to `r` on the sphere has no local minimum other than `r` itself. Hence the
//! minimum over a closed cell is `0` if the ray `q + s·r, s > 0` hits the cell, and is otherwise
//! attained on the cell boundary. The boundary candidates are:
//!
//! * the four corners;
//! * on each radial edge, the single stationary point of `cos ∠` along the line (closed form);
//! * on each arc, the stationary points of `cos ∠` along the full circle. Their derivative is a
//!   trigonometric polynomial of degree 2 in the azimuth; after a tangent-half-angle substitution
//!   it becomes a real quartic whose real roots are isolated exactly by recursive derivative
//!   bracketing (critical points of the quartic split the line into monotone pieces) and refined
//!   with safeguarded Newton iterations.
//!
//! Stationary points depend only on the circle / boundary ray, not on the cell, so they are
//! computed once per `(camera, q)` and scattered to the cells that own them. The cost is
//! `O(cameras × points × (n_rings + 1) × n_sectors)` with small constants and no heap allocation
//! in the inner loop.
//!
//! # Fallback
//!
//! If the ON emitting *area* fraction drops below [`SectorMaskParams::min_on_fraction`], OFF cells
//! are re-enabled in order of decreasing [`SectorMask::min_angular_clearance_deg`] (ties: lower
//! cell index first) until the fraction is met.
//!
//! # Dependencies
//!
//! The controller depends only on [`Pose3`] and [`CoreError`]; [`MaskCamera::from_camera_spec`]
//! is an optional adapter for the simulator's [`CameraSpec`]. It has no dependency on transport,
//! radiometry or response models, so it can be lifted into production calibration software.

use std::f64::consts::{FRAC_1_SQRT_2, TAU};

use nalgebra::{Isometry3, Point3, Vector3};
use serde::{Deserialize, Serialize};

use crate::camera::CameraSpec;
use crate::error::CoreError;
use crate::geometry::Pose3;
use crate::target_frame::TARGET_FRONT_NORMAL;

/// Clearance reported for a cell that no specular cone constrains, in degrees.
///
/// This is the largest possible angle between two directions, so it is a natural "never
/// constrained" value that still serializes to JSON (unlike `f64::INFINITY`).
pub const UNCONSTRAINED_CLEARANCE_DEG: f64 = 180.0;

/// Largest supported number of table cells (`n_sectors × n_rings`).
pub const MAX_CELLS: usize = 65_536;

/// Largest supported number of target samples per axis in [`MaskTarget::grid`].
pub const MAX_GRID_PER_AXIS: usize = 256;

/// Largest supported [`SectorMaskParams::outline_samples`].
pub const MAX_OUTLINE_SAMPLES: usize = 4_096;

/// Footprint outline points farther than this multiple of the outer table radius from the table
/// centre are omitted (cone sections can be unbounded parabolas or hyperbolas).
pub const OUTLINE_CLIP_FACTOR: f64 = 2.0;

/// A target sample must lie at least this far above the table plane (m) to be considered; points
/// on or below the emitting plane receive no light from the table.
const MIN_APEX_HEIGHT_M: f64 = 1e-9;

/// Minimum target-point-to-pupil distance (m) for a well-defined view direction.
const MIN_PUPIL_DISTANCE_M: f64 = 1e-9;

/// Relative tolerance on the ON-area fraction used by the fallback (guards float summation).
const FRACTION_TOLERANCE: f64 = 1e-12;

/// Iteration cap for the bracketed Newton root refinement.
const MAX_ROOT_ITERATIONS: usize = 100;

/// Pixel samples per image edge used to bound the field of view in [`MaskCamera::from_camera_spec`].
const BORDER_SAMPLES_PER_EDGE: usize = 32;

// ---------------------------------------------------------------------------------------------
// Table layout
// ---------------------------------------------------------------------------------------------

/// Flat, flush, sectorized annular light table in the station frame.
///
/// The emitting annulus lies in the plane `z = z_m`, is centred on the station `Z` axis and emits
/// toward `+Z`. See the module documentation for the binding sector / ring / cell conventions.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SectorTableLayout {
    /// Inner radius of the emitting annulus (m), `≥ 0`.
    pub inner_radius_m: f64,
    /// Outer radius of the emitting annulus (m), `> inner_radius_m`.
    pub outer_radius_m: f64,
    /// Height of the emitting plane in the station frame (m).
    pub z_m: f64,
    /// Number of azimuthal sectors, `≥ 1`.
    pub n_sectors: usize,
    /// Number of concentric rings, `≥ 1`.
    pub n_rings: usize,
    /// Interior ring boundaries (m). Used only if strictly increasing, strictly inside
    /// `(inner_radius_m, outer_radius_m)` and of length `n_rings − 1`; otherwise the rings have
    /// equal radial width.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub ring_split_radii_m: Vec<f64>,
    /// Azimuth of the start boundary of sector `0` (deg), measured from `+X` toward `+Y`.
    pub rotate_rz_deg: f64,
}

impl Default for SectorTableLayout {
    /// Handoff baseline: Ø190 mm well, Ø700 mm table flush at `z = 0`, 8 sectors, 1 ring.
    fn default() -> Self {
        Self {
            inner_radius_m: 0.095,
            outer_radius_m: 0.350,
            z_m: 0.0,
            n_sectors: 8,
            n_rings: 1,
            ring_split_radii_m: Vec::new(),
            rotate_rz_deg: 0.0,
        }
    }
}

impl SectorTableLayout {
    /// Number of independently switchable cells, `n_sectors × n_rings` (saturating).
    pub fn n_cells(&self) -> usize {
        self.n_sectors.saturating_mul(self.n_rings)
    }

    /// Angular pitch `Δ = 2π / n_sectors` of one sector (rad); `2π` for a degenerate layout.
    pub fn sector_pitch_rad(&self) -> f64 {
        TAU / self.n_sectors.max(1) as f64
    }

    /// Ring boundary radii `[r_0 = inner, r_1, …, r_{n_rings} = outer]` (m).
    ///
    /// Interior boundaries come from `ring_split_radii_m` when it is valid (see the field
    /// documentation), otherwise rings have equal radial width.
    pub fn ring_boundaries_m(&self) -> Vec<f64> {
        let n = self.n_rings.max(1);
        let (inner, outer) = (self.inner_radius_m, self.outer_radius_m);
        let mut radii = Vec::with_capacity(n + 1);
        radii.push(inner);
        if self.has_valid_ring_splits() {
            radii.extend_from_slice(&self.ring_split_radii_m);
        } else {
            radii.extend((1..n).map(|i| inner + (outer - inner) * (i as f64) / (n as f64)));
        }
        radii.push(outer);
        radii
    }

    /// Whether `ring_split_radii_m` is used verbatim by [`Self::ring_boundaries_m`].
    pub fn has_valid_ring_splits(&self) -> bool {
        let splits = &self.ring_split_radii_m;
        splits.len() + 1 == self.n_rings
            && splits.iter().all(|r| r.is_finite())
            && splits.first().is_none_or(|&r| r > self.inner_radius_m)
            && splits.last().is_none_or(|&r| r < self.outer_radius_m)
            && splits.windows(2).all(|w| w[0] < w[1])
    }

    /// Cell index `ring · n_sectors + sector`, or `None` if either index is out of range.
    pub fn cell_index(&self, sector: usize, ring: usize) -> Option<usize> {
        (sector < self.n_sectors && ring < self.n_rings).then(|| ring * self.n_sectors + sector)
    }

    /// Inverse of [`Self::cell_index`]: `(sector, ring)` of `cell`, or `None` if out of range.
    pub fn cell_sector_ring(&self, cell: usize) -> Option<(usize, usize)> {
        (cell < self.n_cells()).then(|| (cell % self.n_sectors, cell / self.n_sectors))
    }

    /// Sector containing the station azimuth `azimuth_rad` (half-open, wraps around).
    pub fn sector_of_azimuth(&self, azimuth_rad: f64) -> usize {
        sector_of_azimuth(
            azimuth_rad,
            self.rotate_rz_deg.to_radians(),
            self.sector_pitch_rad(),
            self.n_sectors,
        )
    }

    /// Cell containing the table-plane point `(x, y)` (m, station frame), using half-open sector
    /// and ring intervals. `None` inside the central hole, at or beyond the outer radius, or for
    /// non-finite input.
    pub fn cell_of_point(&self, x: f64, y: f64) -> Option<usize> {
        CellGrid::new(self).cell_of_point(x, y)
    }

    /// Emitting area of `cell` (m²), or `None` if `cell` is out of range.
    pub fn cell_area_m2(&self, cell: usize) -> Option<f64> {
        let (_, ring) = self.cell_sector_ring(cell)?;
        let radii = self.ring_boundaries_m();
        Some(annular_sector_area(
            radii[ring],
            radii[ring + 1],
            self.sector_pitch_rad(),
        ))
    }

    /// Check that the layout describes a non-degenerate annulus with a supported cell count.
    ///
    /// An invalid `ring_split_radii_m` is *not* an error: it falls back to equal-width rings.
    pub fn validate(&self) -> Result<(), CoreError> {
        let (inner, outer) = (self.inner_radius_m, self.outer_radius_m);
        if !(inner.is_finite() && outer.is_finite() && inner >= 0.0 && outer > inner) {
            return Err(invalid(format!(
                "sector table radii must satisfy 0 <= inner < outer (got inner={inner}, outer={outer})"
            )));
        }
        if !self.z_m.is_finite() || !self.rotate_rz_deg.is_finite() {
            return Err(invalid("sector table z_m and rotate_rz_deg must be finite"));
        }
        if self.n_sectors == 0 || self.n_rings == 0 {
            return Err(invalid(
                "sector table needs n_sectors >= 1 and n_rings >= 1",
            ));
        }
        if self.n_cells() > MAX_CELLS {
            return Err(invalid(format!(
                "sector table has {} cells; at most {MAX_CELLS} are supported",
                self.n_cells()
            )));
        }
        Ok(())
    }
}

/// Precomputed, validated table geometry shared by every `(camera, point)` evaluation.
struct CellGrid {
    z_m: f64,
    n_sectors: usize,
    n_rings: usize,
    rot_rad: f64,
    pitch_rad: f64,
    /// Ring boundary radii `r_0 < … < r_{n_rings}` (m).
    radii: Vec<f64>,
    /// Unit vectors `(cos φ_k, sin φ_k)` of the sector start boundaries `φ_k = rot + k·Δ`.
    boundary_dirs: Vec<[f64; 2]>,
}

impl CellGrid {
    fn new(layout: &SectorTableLayout) -> Self {
        let rot_rad = layout.rotate_rz_deg.to_radians();
        let pitch_rad = layout.sector_pitch_rad();
        let boundary_dirs = (0..layout.n_sectors)
            .map(|k| {
                let (s, c) = (rot_rad + pitch_rad * k as f64).sin_cos();
                [c, s]
            })
            .collect();
        Self {
            z_m: layout.z_m,
            n_sectors: layout.n_sectors,
            n_rings: layout.n_rings,
            rot_rad,
            pitch_rad,
            radii: layout.ring_boundaries_m(),
            boundary_dirs,
        }
    }

    fn n_cells(&self) -> usize {
        self.n_sectors * self.n_rings
    }

    fn cell(&self, ring: usize, sector: usize) -> usize {
        ring * self.n_sectors + sector
    }

    fn sector_of_azimuth(&self, azimuth_rad: f64) -> usize {
        sector_of_azimuth(azimuth_rad, self.rot_rad, self.pitch_rad, self.n_sectors)
    }

    /// Ring index for `r_0 ≤ rho < r_{n_rings}` (half-open).
    fn ring_of_radius_half_open(&self, rho: f64) -> Option<usize> {
        let (first, last) = (*self.radii.first()?, *self.radii.last()?);
        if !(rho >= first && rho < last) {
            return None;
        }
        Some(self.radii.partition_point(|&r| r <= rho) - 1)
    }

    /// Ring index for `r_0 ≤ rho ≤ r_{n_rings}` (closed; the outer radius maps to the last ring).
    fn ring_of_radius_closed(&self, rho: f64) -> Option<usize> {
        let (first, last) = (*self.radii.first()?, *self.radii.last()?);
        if !(rho >= first && rho <= last) {
            return None;
        }
        Some((self.radii.partition_point(|&r| r <= rho) - 1).min(self.n_rings - 1))
    }

    fn cell_of_point(&self, x: f64, y: f64) -> Option<usize> {
        if self.n_sectors == 0 || self.n_rings == 0 {
            return None;
        }
        let ring = self.ring_of_radius_half_open(x.hypot(y))?;
        Some(self.cell(ring, self.sector_of_azimuth(y.atan2(x))))
    }

    /// Previous sector index with wraparound.
    fn prev_sector(&self, sector: usize) -> usize {
        (sector + self.n_sectors - 1) % self.n_sectors
    }

    /// Rings whose closed region contains circle `m` (`r_m`): the ring inside and the ring outside.
    fn rings_touching_circle(&self, m: usize) -> std::ops::RangeInclusive<usize> {
        m.saturating_sub(1)..=m.min(self.n_rings - 1)
    }
}

fn sector_of_azimuth(azimuth_rad: f64, rot_rad: f64, pitch_rad: f64, n_sectors: usize) -> usize {
    let relative = (azimuth_rad - rot_rad).rem_euclid(TAU);
    // `as usize` saturates (NaN → 0); the `min` absorbs `rem_euclid` rounding up to exactly 2π.
    ((relative / pitch_rad).floor() as usize).min(n_sectors.saturating_sub(1))
}

fn annular_sector_area(r0: f64, r1: f64, pitch_rad: f64) -> f64 {
    0.5 * pitch_rad * (r1 * r1 - r0 * r0)
}

// ---------------------------------------------------------------------------------------------
// Cameras and field of view
// ---------------------------------------------------------------------------------------------

/// Field of view used to decide whether a camera sees a target point.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum MaskFov {
    /// The camera sees every point (conservative: may switch off more cells than necessary).
    #[default]
    Unbounded,
    /// Pinhole frustum: a station point `p` is visible iff `p_cam = station_se3_camera⁻¹ · p`
    /// satisfies `z > 0`, `x/z ∈ tan_x_bounds` and `y/z ∈ tan_y_bounds` (closed intervals,
    /// OpenCV camera frame). Asymmetric bounds express an off-centre principal point.
    Frustum {
        /// Camera-to-station transform `T_station_from_camera` (OpenCV camera frame).
        station_se3_camera: Pose3,
        /// `[min, max]` of the normalized image coordinate `x/z`.
        tan_x_bounds: [f64; 2],
        /// `[min, max]` of the normalized image coordinate `y/z`.
        tan_y_bounds: [f64; 2],
    },
}

impl MaskFov {
    /// Symmetric pinhole frustum with horizontal / vertical half-angles in degrees (`0 < a < 90`).
    pub fn symmetric_deg(
        station_se3_camera: Pose3,
        half_angle_x_deg: f64,
        half_angle_y_deg: f64,
    ) -> Self {
        let tx = half_angle_x_deg.to_radians().tan();
        let ty = half_angle_y_deg.to_radians().tan();
        Self::Frustum {
            station_se3_camera,
            tan_x_bounds: [-tx, tx],
            tan_y_bounds: [-ty, ty],
        }
    }

    /// Whether the station point `p_station_m` (m) lies inside the field of view.
    pub fn contains(&self, p_station_m: [f64; 3]) -> bool {
        PreparedFov::new(self).contains(&Point3::from(p_station_m))
    }

    fn validate(&self, camera_id: &str) -> Result<(), CoreError> {
        let Self::Frustum {
            station_se3_camera,
            tan_x_bounds,
            tan_y_bounds,
        } = self
        else {
            return Ok(());
        };
        validate_pose(
            station_se3_camera,
            &format!("camera '{camera_id}' frustum pose"),
        )?;
        for (name, [lo, hi]) in [("x", tan_x_bounds), ("y", tan_y_bounds)] {
            if !(lo.is_finite() && hi.is_finite() && lo < hi) {
                return Err(invalid(format!(
                    "camera '{camera_id}' frustum tan_{name}_bounds must be finite with min < max \
                     (got [{lo}, {hi}])"
                )));
            }
        }
        Ok(())
    }
}

/// [`MaskFov`] with the camera inverse transform precomputed.
enum PreparedFov {
    Unbounded,
    Frustum {
        camera_se3_station: Isometry3<f64>,
        tan_x: [f64; 2],
        tan_y: [f64; 2],
    },
}

impl PreparedFov {
    fn new(fov: &MaskFov) -> Self {
        match *fov {
            MaskFov::Unbounded => Self::Unbounded,
            MaskFov::Frustum {
                station_se3_camera,
                tan_x_bounds,
                tan_y_bounds,
            } => Self::Frustum {
                camera_se3_station: station_se3_camera.to_isometry().inverse(),
                tan_x: tan_x_bounds,
                tan_y: tan_y_bounds,
            },
        }
    }

    fn contains(&self, p_station: &Point3<f64>) -> bool {
        match self {
            Self::Unbounded => true,
            Self::Frustum {
                camera_se3_station,
                tan_x,
                tan_y,
            } => {
                let p = camera_se3_station.transform_point(p_station);
                if p.z <= 0.0 {
                    return false;
                }
                // A NaN coordinate fails both range checks below.
                let (u, v) = (p.x / p.z, p.y / p.z);
                (tan_x[0]..=tan_x[1]).contains(&u) && (tan_y[0]..=tan_y[1]).contains(&v)
            }
        }
    }
}

/// One camera, reduced to what the glare decision needs: its pupil and its field of view.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MaskCamera {
    /// Identifier echoed in [`SpecularFootprint::camera_id`].
    pub id: String,
    /// Entrance-pupil centre in the station frame (m).
    pub pupil_station_m: [f64; 3],
    /// Field of view; [`MaskFov::Unbounded`] when absent.
    #[serde(default)]
    pub fov: MaskFov,
}

impl MaskCamera {
    /// Camera that sees every target point (conservative).
    pub fn new(id: impl Into<String>, pupil_station_m: [f64; 3]) -> Self {
        Self {
            id: id.into(),
            pupil_station_m,
            fov: MaskFov::Unbounded,
        }
    }

    /// Replace the field of view.
    pub fn with_fov(mut self, fov: MaskFov) -> Self {
        self.fov = fov;
        self
    }

    /// Adapter from the simulator camera model.
    ///
    /// `world_se3_rig` follows [`crate::CameraRig::world_se3_rig`] (`T_world_from_rig`), with the
    /// world frame taken as the station frame. The pupil is
    /// [`CameraSpec::entrance_pupil_world`]; the frustum is the bounding box, in normalized image
    /// coordinates, of the unprojected image border ([`CameraSpec::border_rays_z1`]), which
    /// accounts for distortion and Scheimpflug tilt. The bounding box is a superset of the true
    /// field of view, so the resulting mask is conservative.
    pub fn from_camera_spec(spec: &CameraSpec, world_se3_rig: &Pose3) -> Result<Self, CoreError> {
        let pupil = spec.entrance_pupil_world(world_se3_rig);
        let station_se3_camera = Pose3::from_isometry(&spec.world_se3_cam(world_se3_rig));
        let rays = spec.border_rays_z1(BORDER_SAMPLES_PER_EDGE);
        let mut tan_x_bounds = [f64::INFINITY, f64::NEG_INFINITY];
        let mut tan_y_bounds = [f64::INFINITY, f64::NEG_INFINITY];
        for ray in rays.as_chunks::<3>().0 {
            tan_x_bounds = [tan_x_bounds[0].min(ray[0]), tan_x_bounds[1].max(ray[0])];
            tan_y_bounds = [tan_y_bounds[0].min(ray[1]), tan_y_bounds[1].max(ray[1])];
        }
        let camera = Self {
            id: spec.id.clone(),
            pupil_station_m: [pupil.x, pupil.y, pupil.z],
            fov: MaskFov::Frustum {
                station_se3_camera,
                tan_x_bounds,
                tan_y_bounds,
            },
        };
        camera.validate()?;
        Ok(camera)
    }

    fn validate(&self) -> Result<(), CoreError> {
        if !self.pupil_station_m.iter().all(|v| v.is_finite()) {
            return Err(invalid(format!(
                "camera '{}' pupil_station_m must be finite",
                self.id
            )));
        }
        self.fov.validate(&self.id)
    }
}

// ---------------------------------------------------------------------------------------------
// Target
// ---------------------------------------------------------------------------------------------

/// Planar calibration target pose and the active area sampled for glare.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct MaskTarget {
    /// Target-to-station transform `T_station_from_target`.
    pub station_se3_target: Pose3,
    /// Active-area width along target `X` (m).
    pub width_m: f64,
    /// Active-area height along target `Y` (m).
    pub height_m: f64,
    /// Uniform sample counts `[nx, ny]` across the active area. The sampled coordinates are the
    /// union of the uniform grid with `{−½, 0, +½}·extent` on each axis, so corners, edge
    /// midpoints and the centre are always included (`[5, 5]` gives exactly 25 points).
    pub grid: [usize; 2],
}

impl Default for MaskTarget {
    /// `ED103TC2` active area (209.66 × 157.25 mm), identity pose, 5 × 5 samples.
    fn default() -> Self {
        Self {
            station_se3_target: Pose3::identity(),
            width_m: 0.20966,
            height_m: 0.15725,
            grid: [5, 5],
        }
    }
}

impl MaskTarget {
    /// Sample points in the target frame (m, `z = 0`), row-major in `y` then `x`.
    pub fn sample_points_target_m(&self) -> Vec<[f64; 3]> {
        let xs = axis_samples(self.width_m, self.grid[0]);
        let ys = axis_samples(self.height_m, self.grid[1]);
        ys.iter()
            .flat_map(|&y| xs.iter().map(move |&x| [x, y, 0.0]))
            .collect()
    }

    /// Sample points in the station frame (m), in the order of [`Self::sample_points_target_m`].
    pub fn sample_points_station_m(&self) -> Vec<[f64; 3]> {
        let iso = self.station_se3_target.to_isometry();
        self.sample_points_target_m()
            .into_iter()
            .map(|p| iso.transform_point(&Point3::from(p)).coords.into())
            .collect()
    }

    /// Unit front-face normal in the station frame (the image of [`TARGET_FRONT_NORMAL`]).
    pub fn front_normal_station(&self) -> [f64; 3] {
        self.station_se3_target
            .transform_vector(TARGET_FRONT_NORMAL)
    }

    fn validate(&self) -> Result<(), CoreError> {
        validate_pose(&self.station_se3_target, "target station_se3_target")?;
        if !(self.width_m.is_finite() && self.height_m.is_finite())
            || self.width_m <= 0.0
            || self.height_m <= 0.0
        {
            return Err(invalid(format!(
                "target width_m and height_m must be finite and positive (got {} x {})",
                self.width_m, self.height_m
            )));
        }
        if self.grid.iter().any(|&n| n > MAX_GRID_PER_AXIS) {
            return Err(invalid(format!(
                "target grid {:?} exceeds {MAX_GRID_PER_AXIS} samples per axis",
                self.grid
            )));
        }
        Ok(())
    }
}

/// Sorted, de-duplicated sample coordinates along one axis of extent `extent` (m).
fn axis_samples(extent: f64, n: usize) -> Vec<f64> {
    let half = 0.5 * extent;
    let mut values = vec![-half, 0.0, half];
    if n >= 2 {
        values.extend((0..n).map(|i| -half + extent * (i as f64) / ((n - 1) as f64)));
    }
    values.sort_by(f64::total_cmp);
    values.dedup_by(|a, b| (*a - *b).abs() <= 1e-12 * extent);
    values
}

// ---------------------------------------------------------------------------------------------
// Parameters and results
// ---------------------------------------------------------------------------------------------

/// Tuning parameters of [`compute_sector_mask`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SectorMaskParams {
    /// Half-angle of the specular exclusion cone (deg), `0 ≤ margin_deg ≤ 90`. A cell is OFF iff
    /// its exact minimum angle to some specular direction is `≤ margin_deg`.
    pub margin_deg: f64,
    /// Minimum ON fraction of the emitting *area* (`0..=1`) enforced by the fallback.
    pub min_on_fraction: f64,
    /// Number of cone generators used to draw each [`SpecularFootprint::outline_m`] (UI only;
    /// the ON/OFF decision is exact and does not sample). `0` disables outlines.
    pub outline_samples: usize,
}

impl Default for SectorMaskParams {
    fn default() -> Self {
        Self {
            margin_deg: 15.0,
            min_on_fraction: 0.25,
            outline_samples: 64,
        }
    }
}

impl SectorMaskParams {
    fn validate(&self) -> Result<(), CoreError> {
        if !(0.0..=90.0).contains(&self.margin_deg) {
            return Err(invalid(format!(
                "margin_deg must lie in [0, 90] (got {})",
                self.margin_deg
            )));
        }
        if !(0.0..=1.0).contains(&self.min_on_fraction) {
            return Err(invalid(format!(
                "min_on_fraction must lie in [0, 1] (got {})",
                self.min_on_fraction
            )));
        }
        if self.outline_samples > MAX_OUTLINE_SAMPLES {
            return Err(invalid(format!(
                "outline_samples must be at most {MAX_OUTLINE_SAMPLES} (got {})",
                self.outline_samples
            )));
        }
        Ok(())
    }
}

/// Specular cone of one `(camera, target sample)` pair and its trace on the table plane.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct SpecularFootprint {
    /// [`MaskCamera::id`] of the observing camera.
    pub camera_id: String,
    /// Index into [`MaskTarget::sample_points_station_m`].
    pub sample_index: usize,
    /// Cone apex: the target sample in the station frame (m).
    pub target_point_station_m: [f64; 3],
    /// Unit cone axis: the mirror direction from the sample toward the light it would reflect
    /// into the pupil (station frame).
    pub mirror_dir_station: [f64; 3],
    /// Intersection `(x, y)` (m) of the axis ray with the (unbounded) table plane, or `None` when
    /// the mirror direction does not point toward the plane.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub table_hit_m: Option<[f64; 2]>,
    /// Polyline `(x, y)` (m) of the cone's intersection with the table plane, for display. Closed
    /// (first point repeated) when the section is a complete ellipse; open for parabola /
    /// hyperbola branches; empty when the cone misses the plane. Points beyond
    /// [`OUTLINE_CLIP_FACTOR`] × outer radius are omitted.
    pub outline_m: Vec<[f64; 2]>,
}

/// Result of [`compute_sector_mask`]. All per-cell vectors are in cell-index order.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct SectorMask {
    /// `true` = cell lit.
    pub on: Vec<bool>,
    /// Lit fraction of the total emitting area, after the fallback.
    pub on_fraction: f64,
    /// Number of cells switched OFF, after the fallback.
    pub n_off: usize,
    /// Whether the fallback re-enabled at least one cell inside a specular cone.
    pub fallback_applied: bool,
    /// Number of `(camera, sample)` pairs that constrained the mask (front-facing, in view, above
    /// the table).
    pub n_visible_samples: usize,
    /// Per cell, the minimum over all constraining pairs of the exact minimum angle (deg) between
    /// the mirror direction and any direction into the cell; [`UNCONSTRAINED_CLEARANCE_DEG`]
    /// when no pair constrains it. A cell is OFF before the fallback iff this is `≤ margin_deg`.
    pub min_angular_clearance_deg: Vec<f64>,
    /// One footprint per constraining `(camera, sample)` pair, cameras outer, samples inner.
    pub footprints: Vec<SpecularFootprint>,
}

impl SectorMask {
    /// Pack [`Self::on`] into a bitmask (bit `j` set ⇔ cell `j` ON); `None` if there are more than
    /// 64 cells, which cannot be represented.
    pub fn as_bits(&self) -> Option<u64> {
        (self.on.len() <= 64).then(|| {
            self.on
                .iter()
                .enumerate()
                .filter(|&(_, &on)| on)
                .fold(0u64, |bits, (j, _)| bits | (1u64 << j))
        })
    }

    /// Inverse of [`Self::as_bits`]: per-cell ON flags from `bits`. `None` if `n_cells > 64` or a
    /// bit at index `≥ n_cells` is set.
    pub fn on_from_bits(bits: u64, n_cells: usize) -> Option<Vec<bool>> {
        if n_cells > 64 || (n_cells < 64 && bits >> n_cells != 0) {
            return None;
        }
        Some((0..n_cells).map(|j| bits & (1u64 << j) != 0).collect())
    }

    /// Per-cell drive vector: `level` for ON cells and `0.0` for OFF cells.
    pub fn as_drives(&self, level: f64) -> Vec<f64> {
        self.on
            .iter()
            .map(|&on| if on { level } else { 0.0 })
            .collect()
    }
}

// ---------------------------------------------------------------------------------------------
// Public entry points
// ---------------------------------------------------------------------------------------------

/// Decide which table cells to switch OFF so that no lit cell lies within `params.margin_deg`
/// of the specular direction of any visible target sample of any camera.
///
/// A `(camera, sample)` pair constrains the mask iff the sample lies above the table plane, inside
/// the camera's [`MaskFov`], and the target's front face faces the pupil. The decision per cell is
/// exact (see the module documentation); the result is deterministic.
///
/// # Errors
///
/// [`CoreError::InvalidConfig`] if the layout, target, any camera or the parameters are invalid.
pub fn compute_sector_mask(
    target: &MaskTarget,
    cameras: &[MaskCamera],
    table: &SectorTableLayout,
    params: &SectorMaskParams,
) -> Result<SectorMask, CoreError> {
    table.validate()?;
    target.validate()?;
    params.validate()?;
    for camera in cameras {
        camera.validate()?;
    }

    let grid = CellGrid::new(table);
    let samples: Vec<Vector3<f64>> = target
        .sample_points_station_m()
        .into_iter()
        .map(Vector3::from)
        .collect();
    let normal = Vector3::from(target.front_normal_station()).normalize();
    let outline = OutlineSampler::new(params, table);

    let mut best_cos = vec![-1.0; grid.n_cells()];
    let mut footprints = Vec::new();
    for camera in cameras {
        let fov = PreparedFov::new(&camera.fov);
        let pupil = Vector3::from(camera.pupil_station_m);
        for (sample_index, q) in samples.iter().enumerate() {
            if q.z - grid.z_m <= MIN_APEX_HEIGHT_M || !fov.contains(&Point3::from(*q)) {
                continue;
            }
            let Some(axis) = mirror_direction(q, &normal, &pupil) else {
                continue;
            };
            fold_cone_into_cells(&grid, q, &axis, &mut best_cos);
            footprints.push(SpecularFootprint {
                camera_id: camera.id.clone(),
                sample_index,
                target_point_station_m: (*q).into(),
                mirror_dir_station: axis.into(),
                table_hit_m: axis_table_hit(q, &axis, grid.z_m),
                outline_m: outline.trace(q, &axis, grid.z_m),
            });
        }
    }

    let clearance: Vec<f64> = best_cos.iter().copied().map(cos_to_deg).collect();
    let mut on: Vec<bool> = clearance.iter().map(|&a| a > params.margin_deg).collect();
    let areas: Vec<f64> = (0..grid.n_cells())
        .map(|j| {
            let ring = j / grid.n_sectors;
            annular_sector_area(grid.radii[ring], grid.radii[ring + 1], grid.pitch_rad)
        })
        .collect();
    let fallback_applied = apply_fallback(&areas, &clearance, params.min_on_fraction, &mut on);

    let total_area: f64 = areas.iter().sum();
    let on_area: f64 = areas
        .iter()
        .zip(&on)
        .filter(|(_, on)| **on)
        .map(|(a, _)| a)
        .sum();
    Ok(SectorMask {
        n_off: on.iter().filter(|&&on| !on).count(),
        on_fraction: on_area / total_area,
        on,
        fallback_applied,
        n_visible_samples: footprints.len(),
        min_angular_clearance_deg: clearance,
        footprints,
    })
}

/// Exact minimum angle (deg) between `axis_station` and the direction from `apex_station_m` to
/// any point of each closed cell, in cell-index order.
///
/// This is the per-cell primitive behind [`compute_sector_mask`], exposed for UI hover queries
/// and verification. `axis_station` need not be normalized.
///
/// # Errors
///
/// [`CoreError::InvalidConfig`] for an invalid layout, a non-finite or zero axis, or an apex that
/// is not strictly above the table plane.
pub fn min_angle_to_cells_deg(
    table: &SectorTableLayout,
    apex_station_m: [f64; 3],
    axis_station: [f64; 3],
) -> Result<Vec<f64>, CoreError> {
    table.validate()?;
    let apex = Vector3::from(apex_station_m);
    if !apex.iter().all(|v| v.is_finite()) || apex.z - table.z_m <= MIN_APEX_HEIGHT_M {
        return Err(invalid(format!(
            "cone apex {apex_station_m:?} must be finite and strictly above the table plane z = {}",
            table.z_m
        )));
    }
    let axis = Vector3::from(axis_station);
    let norm = axis.norm();
    if !(norm.is_finite() && norm > 0.0) {
        return Err(invalid(format!(
            "cone axis {axis_station:?} must be finite and non-zero"
        )));
    }
    let grid = CellGrid::new(table);
    let mut best_cos = vec![-1.0; grid.n_cells()];
    fold_cone_into_cells(&grid, &apex, &(axis / norm), &mut best_cos);
    Ok(best_cos.into_iter().map(cos_to_deg).collect())
}

// ---------------------------------------------------------------------------------------------
// Core geometry
// ---------------------------------------------------------------------------------------------

/// Unit specular direction at `q`: the direction from which light must arrive at `q` to be
/// mirrored into `pupil` by a surface with unit normal `normal`. Equivalent to
/// [`crate::reverse_mirror_direction`], re-implemented to keep this module self-contained.
///
/// `None` when `q` coincides with the pupil or the front face does not face it (`n·v ≤ 0`).
fn mirror_direction(
    q: &Vector3<f64>,
    normal: &Vector3<f64>,
    pupil: &Vector3<f64>,
) -> Option<Vector3<f64>> {
    let to_pupil = pupil - q;
    let dist = to_pupil.norm();
    if !(dist.is_finite() && dist > MIN_PUPIL_DISTANCE_M) {
        return None;
    }
    let v = to_pupil / dist;
    let n_dot_v = normal.dot(&v);
    if !(n_dot_v.is_finite() && n_dot_v > 0.0) {
        return None;
    }
    Some((normal * (2.0 * n_dot_v) - v).normalize())
}

/// Hit `(x, y)` of the ray `apex + s·axis, s > 0` with the plane `z = z_table`.
fn axis_table_hit(apex: &Vector3<f64>, axis: &Vector3<f64>, z_table: f64) -> Option<[f64; 2]> {
    let s = (z_table - apex.z) / axis.z;
    (s > 0.0 && s.is_finite()).then(|| [apex.x + s * axis.x, apex.y + s * axis.y])
}

fn cos_to_deg(cos_angle: f64) -> f64 {
    cos_angle.clamp(-1.0, 1.0).acos().to_degrees()
}

fn raise(best_cos: &mut [f64], cell: usize, cos_angle: f64) {
    if cos_angle > best_cos[cell] {
        best_cos[cell] = cos_angle;
    }
}

/// Raise `best_cos[cell]` to the largest cosine between the unit `axis` and any direction from
/// `apex` into each closed cell. `apex` must lie strictly above the table plane.
fn fold_cone_into_cells(
    grid: &CellGrid,
    apex: &Vector3<f64>,
    axis: &Vector3<f64>,
    best_cos: &mut [f64],
) {
    let dz = grid.z_m - apex.z;
    // Cosine of the angle between `axis` and the direction from `apex` to table point `(x, y)`.
    // `|w| ≥ |dz| > 0`, so the division is always defined.
    let cos_to = |x: f64, y: f64| {
        let w = Vector3::new(x - apex.x, y - apex.y, dz);
        axis.dot(&w) / w.norm()
    };

    // 1. The axis ray itself hits a cell: its minimum angle is exactly zero.
    if let Some([x, y]) = axis_table_hit(apex, axis, grid.z_m)
        && let Some(cell) = grid.cell_of_point(x, y)
    {
        best_cos[cell] = 1.0;
    }

    for (m, &rho) in grid.radii.iter().enumerate() {
        // 2. Corners (ρ_m, φ_k) belong to the up-to-four closed cells that share them.
        for (k, dir) in grid.boundary_dirs.iter().enumerate() {
            let c = cos_to(rho * dir[0], rho * dir[1]);
            for ring in grid.rings_touching_circle(m) {
                raise(best_cos, grid.cell(ring, k), c);
                raise(best_cos, grid.cell(ring, grid.prev_sector(k)), c);
            }
        }
        // 3. Stationary points along circle m belong to the arc of the sector they fall in.
        if rho > 0.0 {
            let candidates = circle_stationary_directions(apex, axis, dz, rho);
            for &[c, s] in candidates.as_slice() {
                let value = cos_to(rho * c, rho * s);
                let sector = grid.sector_of_azimuth(s.atan2(c));
                for ring in grid.rings_touching_circle(m) {
                    raise(best_cos, grid.cell(ring, sector), value);
                }
            }
        }
    }

    // 4. Stationary point along each radial boundary ray (absent for a single full-ring sector).
    if grid.n_sectors > 1 {
        for (k, dir) in grid.boundary_dirs.iter().enumerate() {
            let Some(t) = radial_stationary_distance(apex, axis, dz, dir) else {
                continue;
            };
            let Some(ring) = grid.ring_of_radius_closed(t) else {
                continue;
            };
            let c = cos_to(t * dir[0], t * dir[1]);
            raise(best_cos, grid.cell(ring, k), c);
            raise(best_cos, grid.cell(ring, grid.prev_sector(k)), c);
        }
    }
}

/// Distance `t` along the table-plane ray `t·(dir, 0)` (from the table centre) at which
/// `cos ∠(axis, p(t) − apex)` is stationary, if finite.
///
/// With `w(t) = w₀ + t·u`, `d/dt [axis·w / |w|] = 0` is *linear* in `t`:
/// `t* = [(a·w₀)(w₀·u) − (a·u)|w₀|²] / [(a·u)(w₀·u) − (a·w₀)]` for unit `u`. A vanishing
/// denominator means the cosine is monotone along the line, so the endpoints (cell corners)
/// suffice.
fn radial_stationary_distance(
    apex: &Vector3<f64>,
    axis: &Vector3<f64>,
    dz: f64,
    dir: &[f64; 2],
) -> Option<f64> {
    let u = Vector3::new(dir[0], dir[1], 0.0);
    let w0 = Vector3::new(-apex.x, -apex.y, dz);
    let (a_u, a_w0, w0_u) = (axis.dot(&u), axis.dot(&w0), w0.dot(&u));
    let t = (a_w0 * w0_u - a_u * w0.norm_squared()) / (a_u * w0_u - a_w0);
    t.is_finite().then_some(t)
}

/// Degree-2 trigonometric polynomial `a0 + a1 cos φ + b1 sin φ + a2 cos 2φ + b2 sin 2φ`.
#[derive(Debug, Clone, Copy, PartialEq)]
struct TrigPoly2 {
    a0: f64,
    a1: f64,
    b1: f64,
    a2: f64,
    b2: f64,
}

/// Unit vectors `(cos, sin)` of the eight azimuths `j·π/4`.
const EIGHTH_TURNS: [[f64; 2]; 8] = [
    [1.0, 0.0],
    [FRAC_1_SQRT_2, FRAC_1_SQRT_2],
    [0.0, 1.0],
    [-FRAC_1_SQRT_2, FRAC_1_SQRT_2],
    [-1.0, 0.0],
    [-FRAC_1_SQRT_2, -FRAC_1_SQRT_2],
    [0.0, -1.0],
    [FRAC_1_SQRT_2, -FRAC_1_SQRT_2],
];

impl TrigPoly2 {
    /// `P(φ)` for the unit vector `(cos φ, sin φ)`.
    fn eval_unit(&self, [c1, s1]: [f64; 2]) -> f64 {
        let (c2, s2) = (c1 * c1 - s1 * s1, 2.0 * s1 * c1);
        self.a0 + self.a1 * c1 + self.b1 * s1 + self.a2 * c2 + self.b2 * s2
    }

    /// Coefficients of `ψ ↦ P(σ + ψ)` for the unit vector `(cos σ, sin σ)`.
    fn shifted_unit(&self, [c1, s1]: [f64; 2]) -> Self {
        let (c2, s2) = (c1 * c1 - s1 * s1, 2.0 * s1 * c1);
        Self {
            a0: self.a0,
            a1: self.a1 * c1 + self.b1 * s1,
            b1: -self.a1 * s1 + self.b1 * c1,
            a2: self.a2 * c2 + self.b2 * s2,
            b2: -self.a2 * s2 + self.b2 * c2,
        }
    }

    /// Unit vectors `(cos φ, sin φ)` containing every sign change of `P` on the circle (exactly
    /// once each), plus a few harmless extra candidates. Trigonometric functions are avoided.
    ///
    /// The parametrisation is first rotated by `σ` so that `ψ = π` falls on the largest of 8
    /// equally spaced samples of `|P|` (non-zero unless `P ≡ 0`: by Parseval the samples carry
    /// the full coefficient energy). Then `t = tan(ψ/2)` maps `(1 + t²)² P` to a real quartic
    /// with leading coefficient `P(σ + π) ≠ 0` whose real roots lie in the Cauchy interval, and
    /// `(cos ψ, sin ψ) = ((1 − t²), 2t) / (1 + t²)`. The quartic's critical points are added as
    /// candidates to cover near-double roots whose sign change is lost to rounding.
    fn sign_change_directions(&self) -> SmallSet<[f64; 2], 7> {
        let mut out = SmallSet::new();
        let (best_abs, best_dir) = EIGHTH_TURNS
            .iter()
            .map(|&dir| (self.eval_unit(dir).abs(), dir))
            .fold(
                (0.0, [1.0, 0.0]),
                |acc, s| if s.0 > acc.0 { s } else { acc },
            );
        if best_abs == 0.0 {
            // P ≡ 0 (the cosine is constant on the circle) or non-finite input (NaN never wins
            // the fold above): corners already cover the circle.
            return out;
        }
        // σ = φ_best − π.
        let [cs, ss] = [-best_dir[0], -best_dir[1]];
        let p = self.shifted_unit([cs, ss]);
        let quartic = [
            p.a0 + p.a1 + p.a2,
            2.0 * p.b1 + 4.0 * p.b2,
            2.0 * p.a0 - 6.0 * p.a2,
            2.0 * p.b1 - 4.0 * p.b2,
            p.a0 - p.a1 + p.a2,
        ];
        let bound = 1.0
            + quartic[..4]
                .iter()
                .map(|c| (c / quartic[4]).abs())
                .fold(0.0, f64::max);
        let (roots, critical) = real_roots_with_critical(&quartic, -bound, bound);
        for &t in roots.as_slice().iter().chain(critical.as_slice()) {
            let d = 1.0 + t * t;
            let (cp, sp) = ((1.0 - t * t) / d, 2.0 * t / d);
            out.push([cs * cp - ss * sp, ss * cp + cs * sp]);
        }
        out
    }
}

/// Candidate directions `(cos φ, sin φ)` of the stationary points of
/// `φ ↦ cos ∠(axis, p(φ) − apex)` on the table circle `p(φ) = (ρ cos φ, ρ sin φ, z_table)`, with
/// `dz = z_table − apex_z` and `ρ > 0`.
fn circle_stationary_directions(
    apex: &Vector3<f64>,
    axis: &Vector3<f64>,
    dz: f64,
    rho: f64,
) -> SmallSet<[f64; 2], 7> {
    circle_derivative_poly(apex, axis, dz, rho).sign_change_directions()
}

/// The [`TrigPoly2`] `P` with `d/dφ cos ∠(axis, p(φ) − apex) = ρ · P(φ) / |p(φ) − apex|³`.
///
/// With `w = p − apex`, `N = axis·w = ρ(r_x cos φ + r_y sin φ) + k₀` and
/// `D = |w|² = m₀ − 2ρ(q_x cos φ + q_y sin φ)`, where `k₀ = r_z·dz − (r_x q_x + r_y q_y)` and
/// `m₀ = ρ² + q_x² + q_y² + dz²`, the derivative of `N/√D` is `(N′D − ½ N D′) / D^{3/2}`.
/// Expanding `N′D − ½ N D′` and reducing `cos²`, `sin²`, `cos·sin` to double angles gives
/// `ρ · P(φ)` with the coefficients below (checked against finite differences in the tests).
fn circle_derivative_poly(
    apex: &Vector3<f64>,
    axis: &Vector3<f64>,
    dz: f64,
    rho: f64,
) -> TrigPoly2 {
    let (qx, qy) = (apex.x, apex.y);
    let (rx, ry, rz) = (axis.x, axis.y, axis.z);
    let m0 = rho * rho + qx * qx + qy * qy + dz * dz;
    let k0 = rz * dz - (rx * qx + ry * qy);
    TrigPoly2 {
        a0: 1.5 * rho * (rx * qy - ry * qx),
        a1: ry * m0 + k0 * qy,
        b1: -(rx * m0 + k0 * qx),
        a2: -0.5 * rho * (rx * qy + ry * qx),
        b2: 0.5 * rho * (rx * qx - ry * qy),
    }
}

// ---------------------------------------------------------------------------------------------
// Polynomial root isolation (degree ≤ 4)
// ---------------------------------------------------------------------------------------------

/// Fixed-capacity inline list, so the per-sample hot loop never allocates.
#[derive(Debug, Clone, Copy)]
struct SmallSet<T, const N: usize> {
    items: [T; N],
    len: usize,
}

impl<T: Copy + Default, const N: usize> SmallSet<T, N> {
    fn new() -> Self {
        Self {
            items: [T::default(); N],
            len: 0,
        }
    }

    /// Append `x`; capacities are sized so this never overflows (checked in debug builds).
    fn push(&mut self, x: T) {
        debug_assert!(self.len < N, "SmallSet capacity {N} exceeded");
        if self.len < N {
            self.items[self.len] = x;
            self.len += 1;
        }
    }

    fn last(&self) -> Option<T> {
        self.len.checked_sub(1).map(|i| self.items[i])
    }

    fn as_slice(&self) -> &[T] {
        &self.items[..self.len]
    }
}

/// Horner evaluation of `p(x) = Σ c[i] xⁱ`, `p′(x)` and `Σ |c[i]| |x|ⁱ` (the scale of the
/// rounding error committed in evaluating `p(x)`).
fn horner_with_derivative(c: &[f64], x: f64) -> (f64, f64, f64) {
    let ax = x.abs();
    c.iter().rev().fold((0.0, 0.0, 0.0), |(p, dp, mag), &ci| {
        (p * x + ci, dp * x + p, mag * ax + ci.abs())
    })
}

fn horner(c: &[f64], x: f64) -> f64 {
    c.iter().rev().fold(0.0, |p, &ci| p * x + ci)
}

/// Real roots in `[lo, hi]` of `Σ c[i] xⁱ` (ascending, `1 ≤ c.len() ≤ 5`, non-zero leading
/// coefficient), together with the real roots of its derivative in the same interval.
///
/// The derivative's roots split `[lo, hi]` into intervals on which the polynomial is monotone,
/// so each interval contains at most one root, found by [`refine_bracketed_root`] whenever the
/// endpoint values differ in sign. Sign changes are never missed; even-multiplicity roots (no
/// sign change) may be, which is harmless for extremum search.
fn real_roots_with_critical(c: &[f64], lo: f64, hi: f64) -> (SmallSet<f64, 4>, SmallSet<f64, 4>) {
    let degree = c.len().saturating_sub(1);
    let mut roots = SmallSet::new();
    match degree {
        0 => (roots, SmallSet::new()),
        1 => {
            let x = -c[0] / c[1];
            if (lo..=hi).contains(&x) {
                roots.push(x);
            }
            (roots, SmallSet::new())
        }
        _ => {
            let mut derivative = [0.0; 4];
            for (i, &ci) in c.iter().enumerate().skip(1) {
                derivative[i - 1] = i as f64 * ci;
            }
            let (critical, _) = real_roots_with_critical(&derivative[..degree], lo, hi);
            let mut a = lo;
            let mut fa = horner(c, a);
            for &b in critical.as_slice().iter().chain(std::iter::once(&hi)) {
                let fb = horner(c, b);
                if fa == 0.0 {
                    if roots.last() != Some(a) {
                        roots.push(a);
                    }
                } else if fb != 0.0 && (fa < 0.0) != (fb < 0.0) {
                    roots.push(refine_bracketed_root(c, a, b, fa));
                }
                (a, fa) = (b, fb);
            }
            if fa == 0.0 && roots.last() != Some(a) {
                roots.push(a);
            }
            (roots, critical)
        }
    }
}

/// Root of a polynomial that is monotone on `[a, b]` with `sign p(a) = sign fa ≠ sign p(b)`:
/// Newton iterations safeguarded by bisection, so the bracket always shrinks and the iterate
/// never leaves it. Stops when `p(x)` is below its own rounding-error scale, the Newton step or
/// the bracket is at machine resolution, or after [`MAX_ROOT_ITERATIONS`].
fn refine_bracketed_root(c: &[f64], mut a: f64, mut b: f64, fa: f64) -> f64 {
    let negative_at_a = fa < 0.0;
    let mut x = 0.5 * (a + b);
    for _ in 0..MAX_ROOT_ITERATIONS {
        let (f, df, magnitude) = horner_with_derivative(c, x);
        if f.abs() <= 8.0 * f64::EPSILON * magnitude {
            return x;
        }
        if (f < 0.0) == negative_at_a {
            a = x;
        } else {
            b = x;
        }
        let tolerance = 4.0 * f64::EPSILON * x.abs().max(1.0);
        if b - a <= tolerance {
            return x;
        }
        let newton = x - f / df;
        if newton > a && newton < b {
            if (newton - x).abs() <= tolerance {
                return newton;
            }
            x = newton;
        } else {
            x = 0.5 * (a + b);
        }
    }
    x
}

// ---------------------------------------------------------------------------------------------
// Footprint outline (display only)
// ---------------------------------------------------------------------------------------------

/// Precomputed generator angles and clip radius for [`SpecularFootprint::outline_m`].
struct OutlineSampler {
    /// `(cos, sin)` of the generator angle `ψ_i = 2π i / n`.
    generators: Vec<(f64, f64)>,
    cos_margin: f64,
    sin_margin: f64,
    clip_radius_m: f64,
}

impl OutlineSampler {
    fn new(params: &SectorMaskParams, table: &SectorTableLayout) -> Self {
        let n = params.outline_samples;
        let (sin_margin, cos_margin) = params.margin_deg.to_radians().sin_cos();
        Self {
            generators: (0..n)
                .map(|i| {
                    let (s, c) = (TAU * i as f64 / n as f64).sin_cos();
                    (c, s)
                })
                .collect(),
            cos_margin,
            sin_margin,
            clip_radius_m: OUTLINE_CLIP_FACTOR * table.outer_radius_m,
        }
    }

    /// Intersect the cone generators with the plane `z = z_table`.
    ///
    /// Generator `ψ = 0` is the most upward one, so the generators that reach the plane form a
    /// single contiguous run in `ψ` and the polyline needs no re-ordering.
    fn trace(&self, apex: &Vector3<f64>, axis: &Vector3<f64>, z_table: f64) -> Vec<[f64; 2]> {
        let (e1, e2) = upward_perpendicular_basis(axis);
        let dz = z_table - apex.z;
        let mut points = Vec::with_capacity(self.generators.len() + 1);
        let mut complete = true;
        for &(c, s) in &self.generators {
            let g = axis * self.cos_margin + (e1 * c + e2 * s) * self.sin_margin;
            let t = dz / g.z;
            let (x, y) = (apex.x + t * g.x, apex.y + t * g.y);
            if t > 0.0 && x.hypot(y) <= self.clip_radius_m {
                points.push([x, y]);
            } else {
                complete = false;
            }
        }
        if complete && let Some(&first) = points.first() {
            points.push(first);
        }
        points
    }
}

/// Orthonormal `(e1, e2)` perpendicular to the unit `axis`, with `e1` the direction of steepest
/// ascent in `z` (so `e2` is horizontal). Falls back to `+X` when `axis ∥ Z`.
fn upward_perpendicular_basis(axis: &Vector3<f64>) -> (Vector3<f64>, Vector3<f64>) {
    let project = |v: Vector3<f64>| v - axis * axis.dot(&v);
    let up = project(Vector3::z());
    let e1 = if up.norm_squared() > 1e-18 {
        up.normalize()
    } else {
        project(Vector3::x()).normalize()
    };
    (e1, axis.cross(&e1))
}

// ---------------------------------------------------------------------------------------------
// Fallback and validation helpers
// ---------------------------------------------------------------------------------------------

/// Re-enable OFF cells by decreasing clearance (ties: lower index first) until the ON area
/// fraction reaches `min_on_fraction`. Returns whether any cell was re-enabled.
fn apply_fallback(
    areas: &[f64],
    clearance_deg: &[f64],
    min_on_fraction: f64,
    on: &mut [bool],
) -> bool {
    let total: f64 = areas.iter().sum();
    let required = (min_on_fraction - FRACTION_TOLERANCE) * total;
    let mut on_area: f64 = areas
        .iter()
        .zip(on.iter())
        .filter(|(_, on)| **on)
        .map(|(a, _)| a)
        .sum();
    if on_area >= required {
        return false;
    }
    let mut off: Vec<usize> = (0..on.len()).filter(|&j| !on[j]).collect();
    off.sort_by(|&i, &j| {
        clearance_deg[j]
            .total_cmp(&clearance_deg[i])
            .then(i.cmp(&j))
    });
    for cell in off {
        if on_area >= required {
            break;
        }
        on[cell] = true;
        on_area += areas[cell];
    }
    true
}

fn validate_pose(pose: &Pose3, what: &str) -> Result<(), CoreError> {
    let finite = pose
        .rotation
        .iter()
        .chain(&pose.translation)
        .all(|v| v.is_finite());
    let q_norm_sq: f64 = pose.rotation.iter().map(|v| v * v).sum();
    if !finite || q_norm_sq <= 1e-24 {
        return Err(invalid(format!(
            "{what} must have a finite translation and a finite, non-zero quaternion"
        )));
    }
    Ok(())
}

fn invalid(message: impl Into<String>) -> CoreError {
    CoreError::InvalidConfig(message.into())
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;

    /// Brute-force direction cosine for a table point.
    fn cos_angle(apex: &Vector3<f64>, axis: &Vector3<f64>, p: [f64; 3]) -> f64 {
        let w = Vector3::from(p) - apex;
        axis.dot(&w) / w.norm()
    }

    struct Lcg(u64);
    impl Lcg {
        fn next_f64(&mut self) -> f64 {
            self.0 = self
                .0
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }
        fn range(&mut self, lo: f64, hi: f64) -> f64 {
            lo + (hi - lo) * self.next_f64()
        }
    }

    #[test]
    fn real_roots_of_known_quartics() {
        // (x-1)(x+2)(x-3)(x+0.5) = x^4 - 1.5x^3 - 6x^2 + 3.5x + 3
        let c = [3.0, 3.5, -6.0, -1.5, 1.0];
        let (roots, critical) = real_roots_with_critical(&c, -10.0, 10.0);
        let expected = [-2.0, -0.5, 1.0, 3.0];
        assert_eq!(roots.as_slice().len(), 4);
        for (r, e) in roots.as_slice().iter().zip(expected) {
            assert!((r - e).abs() < 1e-12, "{r} vs {e}");
        }
        assert_eq!(critical.as_slice().len(), 3);

        // x^4 + 1 has no real roots.
        let (roots, _) = real_roots_with_critical(&[1.0, 0.0, 0.0, 0.0, 1.0], -3.0, 3.0);
        assert!(roots.as_slice().is_empty());

        // (x - 0.5)^2 (x + 1)(x - 2): double root without sign change is covered by `critical`.
        // = (x^2 - x + 0.25)(x^2 - x - 2) = x^4 - 2x^3 - 0.75x^2 + 1.75x - 0.5
        let c = [-0.5, 1.75, -0.75, -2.0, 1.0];
        let (roots, critical) = real_roots_with_critical(&c, -5.0, 5.0);
        let all: Vec<f64> = roots
            .as_slice()
            .iter()
            .chain(critical.as_slice())
            .copied()
            .collect();
        assert!(all.iter().any(|r| (r + 1.0).abs() < 1e-12));
        assert!(all.iter().any(|r| (r - 2.0).abs() < 1e-12));
        assert!(all.iter().any(|r| (r - 0.5).abs() < 1e-7));
    }

    #[test]
    fn trig_poly_matches_finite_difference_of_cosine() {
        let mut rng = Lcg(7);
        for _ in 0..200 {
            let apex = Vector3::new(
                rng.range(-0.3, 0.3),
                rng.range(-0.3, 0.3),
                rng.range(0.01, 0.4),
            );
            let axis = Vector3::new(
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
            )
            .normalize();
            let rho = rng.range(0.01, 0.5);
            let poly = circle_derivative_poly(&apex, &axis, -apex.z, rho);
            let unit = |phi: f64| [phi.cos(), phi.sin()];
            let h = |phi: f64| cos_angle(&apex, &axis, [rho * phi.cos(), rho * phi.sin(), 0.0]);
            let phi = rng.range(-PI, PI);
            let eps = 1e-6;
            let fd = (h(phi + eps) - h(phi - eps)) / (2.0 * eps);
            let w = Vector3::new(rho * phi.cos() - apex.x, rho * phi.sin() - apex.y, -apex.z);
            let analytic = rho * poly.eval_unit(unit(phi)) / w.norm().powi(3);
            assert!(
                (fd - analytic).abs() < 1e-6 * (1.0 + analytic.abs()),
                "fd={fd} analytic={analytic}"
            );
            // Shifting is a pure re-parametrisation.
            let shift = rng.range(-PI, PI);
            let shifted = poly.shifted_unit(unit(shift)).eval_unit(unit(phi - shift));
            assert!((shifted - poly.eval_unit(unit(phi))).abs() < 1e-12 * (1.0 + poly.a1.abs()));
        }
    }

    #[test]
    fn circle_candidates_contain_the_dense_maximum() {
        let mut rng = Lcg(11);
        for _ in 0..300 {
            let apex = Vector3::new(
                rng.range(-0.3, 0.3),
                rng.range(-0.3, 0.3),
                rng.range(0.001, 0.4),
            );
            let axis = Vector3::new(
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
            )
            .normalize();
            let rho = rng.range(0.01, 0.5);
            let h = |phi: f64| cos_angle(&apex, &axis, [rho * phi.cos(), rho * phi.sin(), 0.0]);
            let candidates = circle_stationary_directions(&apex, &axis, -apex.z, rho);
            for &[c, s] in candidates.as_slice() {
                assert!((c.hypot(s) - 1.0).abs() < 1e-12);
            }
            let best_candidate = candidates
                .as_slice()
                .iter()
                .map(|&[c, s]| h(s.atan2(c)))
                .fold(-2.0, f64::max);
            let dense = (0..20_000)
                .map(|i| h(TAU * i as f64 / 20_000.0))
                .fold(-2.0, f64::max);
            assert!(
                best_candidate >= dense - 1e-12,
                "{best_candidate} < {dense}"
            );
        }
    }

    #[test]
    fn radial_stationary_point_is_the_line_maximum_or_minimum() {
        let mut rng = Lcg(13);
        for _ in 0..200 {
            let apex = Vector3::new(
                rng.range(-0.3, 0.3),
                rng.range(-0.3, 0.3),
                rng.range(0.01, 0.4),
            );
            let axis = Vector3::new(
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
            )
            .normalize();
            let phi = rng.range(-PI, PI);
            let dir = [phi.cos(), phi.sin()];
            let Some(t) = radial_stationary_distance(&apex, &axis, -apex.z, &dir) else {
                continue;
            };
            let g = |t: f64| cos_angle(&apex, &axis, [t * dir[0], t * dir[1], 0.0]);
            let eps = 1e-6 * (1.0 + t.abs());
            let slope = (g(t + eps) - g(t - eps)) / (2.0 * eps);
            assert!(slope.abs() < 1e-6, "slope {slope} at t={t}");
        }
    }

    #[test]
    fn mirror_direction_matches_exclusion_reverse_mirror() {
        let mut rng = Lcg(17);
        for _ in 0..100 {
            let q = Vector3::new(
                rng.range(-0.2, 0.2),
                rng.range(-0.2, 0.2),
                rng.range(0.1, 0.4),
            );
            let n = Vector3::new(rng.range(-0.5, 0.5), rng.range(-0.5, 0.5), -1.0).normalize();
            let pupil = Vector3::new(rng.range(-0.1, 0.1), rng.range(-0.1, 0.1), 0.0);
            let ours = mirror_direction(&q, &n, &pupil);
            let theirs = crate::reverse_mirror_direction(Point3::from(q), n, Point3::from(pupil));
            match (ours, theirs) {
                (Some(a), Some((_, b, _))) => assert!((a - b).norm() < 1e-12),
                (None, None) => {}
                other => panic!("mismatch: {other:?}"),
            }
        }
    }

    #[test]
    fn fallback_reenables_by_decreasing_clearance_with_index_tiebreak() {
        let areas = [1.0; 4];
        let clearance = [5.0, 10.0, 10.0, 1.0];
        let mut on = [false; 4];
        assert!(apply_fallback(&areas, &clearance, 0.5, &mut on));
        assert_eq!(on, [false, true, true, false]);
        let mut on = [true, false, false, false];
        assert!(!apply_fallback(&areas, &clearance, 0.25, &mut on));
        assert_eq!(on, [true, false, false, false]);
    }
}
