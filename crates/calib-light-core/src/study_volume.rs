//! Working volume of a station study, deterministic stratified target-pose sampling and the
//! mechanical gate between the station structure and the swept target.
//!
//! Frames and units: everything is in the station frame (m, deg where suffixed). The station `Z`
//! axis points up, away from the upward-looking sensor whose pupils lie near `z = 0`; the target
//! front face normal is `(0, 0, −1)` in the target frame, so an untilted target looks down toward
//! the sensor.

use nalgebra::{Isometry3, Point3, Translation3, Unit, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};

use crate::annular_geom::{AnnularStationDesign, ResolvedStationGeometry, StationOccluder};
use crate::error::CoreError;
use crate::geometry::Pose3;

/// Tolerance (m) of [`WorkVolumeShape::contains`], absorbing round-off of corners placed exactly
/// on the boundary by the sampler.
const CONTAINS_TOL_M: f64 = 1e-9;

/// Bisection steps of the lateral-slack search (resolution `≈ 2^-60` of the search interval).
const SLACK_BISECTION_STEPS: usize = 60;

/// Shape of the working volume the target centre and corners must stay in (station frame, m).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum WorkVolumeShape {
    /// Axis-aligned box `[min_m, max_m]`.
    Box { min_m: [f64; 3], max_m: [f64; 3] },
    /// Upright cylinder about the station `Z` axis.
    Cylinder {
        radius_m: f64,
        z_min_m: f64,
        z_max_m: f64,
    },
    /// Upright truncated cone about the station `Z` axis, radius linear in `z`.
    Frustum {
        radius_bottom_m: f64,
        radius_top_m: f64,
        z_min_m: f64,
        z_max_m: f64,
    },
}

impl Default for WorkVolumeShape {
    /// Handoff working volume: `r ≤ 150 mm`, `50 mm ≤ z ≤ 300 mm`.
    fn default() -> Self {
        WorkVolumeShape::Cylinder {
            radius_m: 0.150,
            z_min_m: 0.050,
            z_max_m: 0.300,
        }
    }
}

impl WorkVolumeShape {
    /// Reject non-finite, empty or negative-radius shapes.
    pub fn validate(&self) -> Result<(), CoreError> {
        let finite = |v: &[f64]| v.iter().all(|x| x.is_finite());
        let ok = match *self {
            WorkVolumeShape::Box { min_m, max_m } => {
                finite(&min_m) && finite(&max_m) && (0..3).all(|i| min_m[i] < max_m[i])
            }
            WorkVolumeShape::Cylinder {
                radius_m,
                z_min_m,
                z_max_m,
            } => finite(&[radius_m, z_min_m, z_max_m]) && radius_m > 0.0 && z_min_m < z_max_m,
            WorkVolumeShape::Frustum {
                radius_bottom_m,
                radius_top_m,
                z_min_m,
                z_max_m,
            } => {
                finite(&[radius_bottom_m, radius_top_m, z_min_m, z_max_m])
                    && radius_bottom_m >= 0.0
                    && radius_top_m >= 0.0
                    && radius_bottom_m.max(radius_top_m) > 0.0
                    && z_min_m < z_max_m
            }
        };
        if ok {
            Ok(())
        } else {
            Err(CoreError::InvalidConfig(format!(
                "work volume shape is empty or not finite: {self:?}"
            )))
        }
    }

    /// Vertical extent `[z_min, z_max]` (m).
    pub fn z_range_m(&self) -> [f64; 2] {
        match *self {
            WorkVolumeShape::Box { min_m, max_m } => [min_m[2], max_m[2]],
            WorkVolumeShape::Cylinder {
                z_min_m, z_max_m, ..
            }
            | WorkVolumeShape::Frustum {
                z_min_m, z_max_m, ..
            } => [z_min_m, z_max_m],
        }
    }

    /// Radius (m) of the horizontal cross-section at height `z_m` for the axisymmetric shapes;
    /// `None` outside the vertical extent and for [`WorkVolumeShape::Box`].
    pub fn radius_at_z(&self, z_m: f64) -> Option<f64> {
        let [z_lo, z_hi] = self.z_range_m();
        if !(z_lo..=z_hi).contains(&z_m) {
            return None;
        }
        match *self {
            WorkVolumeShape::Box { .. } => None,
            WorkVolumeShape::Cylinder { radius_m, .. } => Some(radius_m),
            WorkVolumeShape::Frustum {
                radius_bottom_m,
                radius_top_m,
                ..
            } => {
                let t = (z_m - z_lo) / (z_hi - z_lo);
                Some(radius_bottom_m + t * (radius_top_m - radius_bottom_m))
            }
        }
    }

    /// Whether the station-frame point `p` (m) lies inside the shape (boundary included, with a
    /// `1e-9` m tolerance).
    pub fn contains(&self, p: [f64; 3]) -> bool {
        match *self {
            WorkVolumeShape::Box { min_m, max_m } => (0..3)
                .all(|i| p[i] >= min_m[i] - CONTAINS_TOL_M && p[i] <= max_m[i] + CONTAINS_TOL_M),
            _ => {
                let [z_lo, z_hi] = self.z_range_m();
                let z = p[2].clamp(z_lo, z_hi);
                if (p[2] - z).abs() > CONTAINS_TOL_M {
                    return false;
                }
                self.radius_at_z(z)
                    .is_some_and(|r| p[0].hypot(p[1]) <= r + CONTAINS_TOL_M)
            }
        }
    }

    /// Axis-aligned bounds `[[x_lo, x_hi], [y_lo, y_hi], [z_lo, z_hi]]` (m).
    pub fn bounds_m(&self) -> [[f64; 2]; 3] {
        match *self {
            WorkVolumeShape::Box { min_m, max_m } => [
                [min_m[0], max_m[0]],
                [min_m[1], max_m[1]],
                [min_m[2], max_m[2]],
            ],
            WorkVolumeShape::Cylinder {
                radius_m,
                z_min_m,
                z_max_m,
            } => [
                [-radius_m, radius_m],
                [-radius_m, radius_m],
                [z_min_m, z_max_m],
            ],
            WorkVolumeShape::Frustum {
                radius_bottom_m,
                radius_top_m,
                z_min_m,
                z_max_m,
            } => {
                let r = radius_bottom_m.max(radius_top_m);
                [[-r, r], [-r, r], [z_min_m, z_max_m]]
            }
        }
    }
}

/// Deterministic stratified target-pose sampler.
///
/// Every combination of the levels below is one stratum; strata that coincide (any tilt
/// azimuth at zero tilt, any offset direction at zero offset) are generated once. For each stratum
/// the target (active area `width × height` of the target variant, centred on the target origin)
/// is placed as follows:
///
/// 1. orientation `R = R_tilt · R_z(yaw)`, where `R_tilt` rotates the front normal `(0, 0, −1)` by
///    `tilt` toward azimuth `tilt_azimuth` (the normal leans toward that azimuth);
/// 2. the centre height starts at `z_level` and is shifted by the least amount that puts every
///    active-area corner inside the shape's vertical extent (`z_shift_m`); so `z_level = 50 mm`
///    with a 24° tilt places the lowest corner on the volume floor;
/// 3. the centre moves laterally along azimuth `tilt_azimuth + offset_direction` by
///    `offset_fraction × slack`, where `slack` is the largest lateral displacement keeping all four
///    corners inside the shape at that height.
///
/// A stratum is rejected (and reported) when the active area does not fit vertically or not even
/// at zero lateral offset.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PoseSamplerSpec {
    /// Nominal target-centre heights (m), before the vertical fit.
    pub z_levels_m: Vec<f64>,
    /// Tilts of the front normal away from `−Z` (deg).
    pub tilt_levels_deg: Vec<f64>,
    /// Azimuths toward which the front normal leans (deg, from `+X` toward `+Y`). The defaults hold
    /// the sector boundary `0°` and the half-sector values `30°, 22.5°, 15°, 11.25°` of 6, 8, 12
    /// and 16 sectors (which are also boundaries of the finer tables).
    pub tilt_azimuths_deg: Vec<f64>,
    /// Lateral offsets as fractions `[0, 1]` of the available slack.
    pub lateral_offset_fractions: Vec<f64>,
    /// Lateral offset directions relative to the tilt azimuth (deg).
    pub lateral_offset_directions_deg: Vec<f64>,
    /// In-plane target rotations about the target normal (deg).
    pub target_yaw_levels_deg: Vec<f64>,
    /// Vertical clearance (m) required between the station structure and the swept target.
    pub min_clearance_above_station_m: f64,
    /// Fraction of poses assigned to the held-out split, in `[0, 1]`.
    pub heldout_fraction: f64,
}

impl Default for PoseSamplerSpec {
    fn default() -> Self {
        Self {
            z_levels_m: vec![0.05, 0.10, 0.175, 0.25, 0.30],
            tilt_levels_deg: vec![0.0, 12.0, 24.0],
            tilt_azimuths_deg: vec![0.0, 11.25, 15.0, 22.5, 30.0],
            lateral_offset_fractions: vec![0.0, 1.0],
            lateral_offset_directions_deg: vec![0.0, 180.0],
            target_yaw_levels_deg: vec![0.0],
            min_clearance_above_station_m: 0.010,
            heldout_fraction: 0.25,
        }
    }
}

/// Generating parameters of one sampled pose (one stratum).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PoseStratum {
    pub z_level_m: f64,
    pub tilt_deg: f64,
    pub tilt_azimuth_deg: f64,
    pub lateral_offset_fraction: f64,
    pub lateral_offset_direction_deg: f64,
    pub yaw_deg: f64,
}

impl PoseStratum {
    /// Stable identifier `z{mm}_t{deg}_a{deg}_o{percent}_d{deg}_y{deg}`.
    pub fn id(&self) -> String {
        format!(
            "z{:03.0}_t{}_a{}_o{:03.0}_d{}_y{}",
            self.z_level_m * 1000.0,
            self.tilt_deg,
            self.tilt_azimuth_deg,
            self.lateral_offset_fraction * 100.0,
            self.lateral_offset_direction_deg,
            self.yaw_deg
        )
    }

    /// Target orientation `R_tilt · R_z(yaw)` in the station frame.
    pub fn rotation(&self) -> UnitQuaternion<f64> {
        let az = self.tilt_azimuth_deg.to_radians();
        // Rotating (0, 0, -1) about (sin az, -cos az, 0) by +tilt leans it toward azimuth `az`.
        let axis = Unit::new_normalize(Vector3::new(az.sin(), -az.cos(), 0.0));
        let tilt = UnitQuaternion::from_axis_angle(&axis, self.tilt_deg.to_radians());
        tilt * UnitQuaternion::from_axis_angle(&Vector3::z_axis(), self.yaw_deg.to_radians())
    }
}

/// Train / held-out membership of a pose.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PoseSplit {
    Train,
    Heldout,
}

/// One accepted study pose.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StudyPose {
    pub id: String,
    pub stratum: PoseStratum,
    /// Target pose in the station frame (`station_se3_target`).
    pub station_se3_target: Pose3,
    /// Vertical shift applied to fit the active area into the volume (m).
    pub z_shift_m: f64,
    /// Available lateral slack along the offset direction (m) and the applied offset (m).
    pub lateral_slack_m: f64,
    pub lateral_offset_m: f64,
    pub split: PoseSplit,
}

/// Why a stratum produced no pose.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum PoseRejectReason {
    /// The tilted active area is taller (m) than the volume.
    TooTallForVolume { span_m: f64, volume_height_m: f64 },
    /// No lateral position keeps all four corners inside the volume.
    DoesNotFitLaterally,
}

/// A rejected stratum.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PoseReject {
    pub id: String,
    pub stratum: PoseStratum,
    pub reason: PoseRejectReason,
}

/// Accepted poses (in generation order) and rejected strata.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct PoseSampleSet {
    pub poses: Vec<StudyPose>,
    pub rejects: Vec<PoseReject>,
}

/// Station-frame active-area corners (m) of a `width × height` target at `iso`.
fn target_corners(iso: &Isometry3<f64>, width_m: f64, height_m: f64) -> [Point3<f64>; 4] {
    let (hw, hh) = (0.5 * width_m, 0.5 * height_m);
    [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)].map(|(x, y)| iso * Point3::new(x, y, 0.0))
}

/// Deterministic per-pose uniform number in `[0, 1)` from the pose id and `seed` (FNV-1a +
/// SplitMix64 finaliser).
fn split_uniform(id: &str, seed: u64) -> f64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in id.bytes() {
        h = (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3);
    }
    let mut z = h ^ seed.wrapping_mul(0x9e37_79b9_7f4a_7c15);
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^= z >> 31;
    (z >> 11) as f64 / (1_u64 << 53) as f64
}

/// Enumerate the strata of `spec` in deterministic order, collapsing duplicates.
fn strata(spec: &PoseSamplerSpec) -> Vec<PoseStratum> {
    let first_or_zero = |v: &[f64]| v.first().copied().unwrap_or(0.0);
    let mut out = Vec::new();
    for &z_level_m in &spec.z_levels_m {
        for &tilt_deg in &spec.tilt_levels_deg {
            let azimuths: &[f64] = if tilt_deg == 0.0 {
                &spec.tilt_azimuths_deg[..spec.tilt_azimuths_deg.len().min(1)]
            } else {
                &spec.tilt_azimuths_deg
            };
            let azimuths = if azimuths.is_empty() {
                &[0.0][..]
            } else {
                azimuths
            };
            for &tilt_azimuth_deg in azimuths {
                for &lateral_offset_fraction in &spec.lateral_offset_fractions {
                    let directions: Vec<f64> = if lateral_offset_fraction == 0.0 {
                        vec![first_or_zero(&spec.lateral_offset_directions_deg)]
                    } else {
                        spec.lateral_offset_directions_deg.clone()
                    };
                    for lateral_offset_direction_deg in directions {
                        for &yaw_deg in &spec.target_yaw_levels_deg {
                            out.push(PoseStratum {
                                z_level_m,
                                tilt_deg,
                                tilt_azimuth_deg,
                                lateral_offset_fraction: lateral_offset_fraction.clamp(0.0, 1.0),
                                lateral_offset_direction_deg,
                                yaw_deg,
                            });
                        }
                    }
                }
            }
        }
    }
    out
}

/// Sample the study poses of a `width_m × height_m` active area inside `shape` (see
/// [`PoseSamplerSpec`]). Deterministic for a given `(spec, shape, size, seed)`; `seed` only
/// affects the train / held-out split.
pub fn sample_study_poses(
    spec: &PoseSamplerSpec,
    shape: &WorkVolumeShape,
    width_m: f64,
    height_m: f64,
    seed: u64,
) -> Result<PoseSampleSet, CoreError> {
    shape.validate()?;
    if !(width_m > 0.0 && height_m > 0.0 && width_m.is_finite() && height_m.is_finite()) {
        return Err(CoreError::InvalidConfig(format!(
            "target size must be positive and finite, got {width_m} x {height_m} m"
        )));
    }
    let [z_lo, z_hi] = shape.z_range_m();
    let bounds = shape.bounds_m();
    // Any lateral displacement beyond the bounds diagonal plus the target diagonal is infeasible.
    let search_max =
        (bounds[0][1] - bounds[0][0]).hypot(bounds[1][1] - bounds[1][0]) + width_m.hypot(height_m);
    let mut set = PoseSampleSet::default();
    for stratum in strata(spec) {
        let id = stratum.id();
        let rotation = stratum.rotation();
        let local = Isometry3::from_parts(Translation3::identity(), rotation);
        let dz: Vec<f64> = target_corners(&local, width_m, height_m)
            .iter()
            .map(|c| c.z)
            .collect();
        let (dz_lo, dz_hi) = dz
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), &z| {
                (a.min(z), b.max(z))
            });
        let (zc_lo, zc_hi) = (z_lo - dz_lo, z_hi - dz_hi);
        if zc_lo > zc_hi {
            set.rejects.push(PoseReject {
                id,
                stratum,
                reason: PoseRejectReason::TooTallForVolume {
                    span_m: dz_hi - dz_lo,
                    volume_height_m: z_hi - z_lo,
                },
            });
            continue;
        }
        let zc = stratum.z_level_m.clamp(zc_lo, zc_hi);
        let dir_rad =
            (stratum.tilt_azimuth_deg + stratum.lateral_offset_direction_deg).to_radians();
        let u = Vector3::new(dir_rad.cos(), dir_rad.sin(), 0.0);
        let iso_at = |t: f64| {
            Isometry3::from_parts(
                Translation3::from(Vector3::new(0.0, 0.0, zc) + u * t),
                rotation,
            )
        };
        let fits = |t: f64| {
            target_corners(&iso_at(t), width_m, height_m)
                .iter()
                .all(|c| shape.contains([c.x, c.y, c.z]))
        };
        if !fits(0.0) {
            set.rejects.push(PoseReject {
                id,
                stratum,
                reason: PoseRejectReason::DoesNotFitLaterally,
            });
            continue;
        }
        let slack = if fits(search_max) {
            search_max
        } else {
            let (mut lo, mut hi) = (0.0, search_max);
            for _ in 0..SLACK_BISECTION_STEPS {
                let mid = 0.5 * (lo + hi);
                if fits(mid) { lo = mid } else { hi = mid }
            }
            lo
        };
        let offset = stratum.lateral_offset_fraction * slack;
        let split = if split_uniform(&id, seed) < spec.heldout_fraction {
            PoseSplit::Heldout
        } else {
            PoseSplit::Train
        };
        set.poses.push(StudyPose {
            id,
            z_shift_m: zc - stratum.z_level_m,
            stratum,
            station_se3_target: Pose3::from_isometry(&iso_at(offset)),
            lateral_slack_m: slack,
            lateral_offset_m: offset,
            split,
        });
    }
    Ok(set)
}

/// One horizontal-extent element of the station structure: it occupies radii
/// `[r_min_m, r_max_m]` up to height `z_top_m` (station frame, m).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StructureSegment {
    pub r_min_m: f64,
    pub r_max_m: f64,
    pub z_top_m: f64,
    pub source: String,
}

/// Upper envelope `h(r)` of the station structure as a set of radial segments.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct StationHeightProfile {
    pub segments: Vec<StructureSegment>,
}

impl StationHeightProfile {
    /// Profile of `design` (its own quadrature): emitting / reflecting patches (radial range and
    /// highest vertex of each quad), static occluders (holder, baffle, shell) and, for families
    /// with LED point emitters, the LEDs (position ± emitter radius; the channels of surface
    /// emitters are cells, not bodies). Occluders are taken as axis-aligned about the station `Z`
    /// axis, which is how [`AnnularStationDesign::resolve_geometry`] builds them (only their pose
    /// translation `z` is applied).
    pub fn from_design(design: &AnnularStationDesign) -> Self {
        let resolved = design.resolve_geometry(None);
        let leds = design.direct_led_channels(resolved.channels.len());
        Self::from_resolved(&resolved, &leds)
    }

    /// Profile of resolved geometry; LED channel `j` is included iff `include_leds[j]` (missing
    /// flags exclude the channel).
    pub fn from_resolved(resolved: &ResolvedStationGeometry, include_leds: &[bool]) -> Self {
        let radius = |v: &[f64; 3]| v[0].hypot(v[1]);
        let mut segments = Vec::new();
        for p in &resolved.patches {
            let radii = p.quad_vertices_local.map(|v| radius(&v));
            let (r_min, r_max) = match p.annular_extent {
                Some(ext) => (ext.r_inner_m, ext.r_outer_m),
                None => radii
                    .iter()
                    .fold((f64::INFINITY, 0.0_f64), |(a, b), &r| (a.min(r), b.max(r))),
            };
            let z_top = p
                .quad_vertices_local
                .iter()
                .map(|v| v[2])
                .fold(f64::NEG_INFINITY, f64::max);
            segments.push(StructureSegment {
                r_min_m: r_min,
                r_max_m: r_max,
                z_top_m: z_top,
                source: p.surface_id.clone(),
            });
        }
        for occ in &resolved.local_occluders {
            match occ {
                StationOccluder::AnnularCylinder {
                    id,
                    world_pose,
                    z_max_m,
                    inner_radius_m,
                    outer_radius_m,
                    ..
                } => segments.push(StructureSegment {
                    r_min_m: *inner_radius_m,
                    r_max_m: *outer_radius_m,
                    z_top_m: z_max_m + world_pose.translation[2],
                    source: id.clone(),
                }),
                StationOccluder::SolidCylinder {
                    id,
                    world_pose,
                    z_max_m,
                    radius_m,
                    ..
                } => segments.push(StructureSegment {
                    r_min_m: 0.0,
                    r_max_m: *radius_m,
                    z_top_m: z_max_m + world_pose.translation[2],
                    source: id.clone(),
                }),
                // The shell mesh duplicates the patch quads already added above.
                StationOccluder::TriangleMesh { .. } => {}
            }
        }
        for (_, ch) in resolved
            .channels
            .iter()
            .enumerate()
            .filter(|&(j, _)| include_leds.get(j).copied().unwrap_or(false))
        {
            let r = radius(&ch.position_local);
            let er = ch.emitter_radius_mm.max(0.0) * 1e-3;
            segments.push(StructureSegment {
                r_min_m: (r - er).max(0.0),
                r_max_m: r + er,
                z_top_m: ch.position_local[2] + er,
                source: ch.channel_id.clone(),
            });
        }
        Self { segments }
    }

    /// Highest structure (m) at radius `r_m` and the segment it belongs to, `None` if nothing
    /// occupies that radius.
    pub fn height_at(&self, r_m: f64) -> Option<&StructureSegment> {
        self.segments
            .iter()
            .filter(|s| (s.r_min_m..=s.r_max_m).contains(&r_m))
            .max_by(|a, b| a.z_top_m.total_cmp(&b.z_top_m))
    }
}

/// Worst intrusion of one pose into the station keep-out.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GateIntrusion {
    pub pose_id: String,
    /// Radius (m) of the offending target point.
    pub radius_m: f64,
    /// Height of the target point and of the structure there (m).
    pub target_z_m: f64,
    pub structure_z_m: f64,
    pub structure_source: String,
    /// `structure_z + clearance − target_z` (m), `> 0` for an intrusion.
    pub penetration_m: f64,
}

/// Mechanical status of a station against a pose set.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MechanicalStatus {
    /// No pose comes closer than the clearance.
    Clear,
    /// Some poses collide; the candidate is evaluated on the reachable rest.
    ReducedVolume,
}

/// Result of [`mechanical_gate`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MechanicalGateReport {
    pub status: MechanicalStatus,
    pub clearance_m: f64,
    pub n_poses: usize,
    /// Ids of the colliding poses, in pose order.
    pub colliding_pose_ids: Vec<String>,
    /// Deepest intrusion over all poses.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub worst: Option<GateIntrusion>,
}

impl MechanicalGateReport {
    /// Whether pose `id` is reachable (does not collide).
    pub fn is_reachable(&self, id: &str) -> bool {
        !self.colliding_pose_ids.iter().any(|c| c == id)
    }
}

/// Grid resolution per side used to sweep the target face in [`mechanical_gate`].
const GATE_GRID: usize = 9;

/// Check every pose against the station height profile.
///
/// The swept target is its front face over `outline_m = [width, height]` (the housing, or the
/// active area when no housing is known), sampled on a `9 × 9` grid including the edges. A pose
/// collides when some sampled point lies below `h(r) + clearance_m` at its radius `r`. The
/// target's back (board thickness, tool) lies above its front face and cannot reach lower.
pub fn mechanical_gate(
    profile: &StationHeightProfile,
    poses: &[StudyPose],
    outline_m: [f64; 2],
    clearance_m: f64,
) -> MechanicalGateReport {
    let mut colliding_pose_ids = Vec::new();
    let mut worst: Option<GateIntrusion> = None;
    for pose in poses {
        let iso = pose.station_se3_target.to_isometry();
        let mut pose_worst: Option<GateIntrusion> = None;
        for iy in 0..GATE_GRID {
            let fy = iy as f64 / (GATE_GRID - 1) as f64 - 0.5;
            for ix in 0..GATE_GRID {
                let fx = ix as f64 / (GATE_GRID - 1) as f64 - 0.5;
                let p = iso * Point3::new(fx * outline_m[0], fy * outline_m[1], 0.0);
                let r = p.x.hypot(p.y);
                let Some(seg) = profile.height_at(r) else {
                    continue;
                };
                let penetration = seg.z_top_m + clearance_m - p.z;
                if penetration > 0.0
                    && pose_worst
                        .as_ref()
                        .is_none_or(|w| penetration > w.penetration_m)
                {
                    pose_worst = Some(GateIntrusion {
                        pose_id: pose.id.clone(),
                        radius_m: r,
                        target_z_m: p.z,
                        structure_z_m: seg.z_top_m,
                        structure_source: seg.source.clone(),
                        penetration_m: penetration,
                    });
                }
            }
        }
        if let Some(pw) = pose_worst {
            colliding_pose_ids.push(pose.id.clone());
            if worst
                .as_ref()
                .is_none_or(|w| pw.penetration_m > w.penetration_m)
            {
                worst = Some(pw);
            }
        }
    }
    MechanicalGateReport {
        status: if colliding_pose_ids.is_empty() {
            MechanicalStatus::Clear
        } else {
            MechanicalStatus::ReducedVolume
        },
        clearance_m,
        n_poses: poses.len(),
        colliding_pose_ids,
        worst,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shapes_contain_their_bounds_and_frustum_interpolates() {
        let frustum = WorkVolumeShape::Frustum {
            radius_bottom_m: 0.1,
            radius_top_m: 0.2,
            z_min_m: 0.0,
            z_max_m: 0.2,
        };
        assert!((frustum.radius_at_z(0.1).expect("inside") - 0.15).abs() < 1e-12);
        assert!(frustum.contains([0.149, 0.0, 0.1]));
        assert!(!frustum.contains([0.151, 0.0, 0.1]));
        assert!(!frustum.contains([0.0, 0.0, 0.21]));
        let b = WorkVolumeShape::Box {
            min_m: [-0.1, -0.1, 0.0],
            max_m: [0.1, 0.1, 0.3],
        };
        assert!(b.contains([0.1, -0.1, 0.3]));
        assert_eq!(b.radius_at_z(0.1), None);
        assert!(
            WorkVolumeShape::Cylinder {
                radius_m: -1.0,
                z_min_m: 0.0,
                z_max_m: 1.0
            }
            .validate()
            .is_err()
        );
    }

    #[test]
    fn untilted_target_faces_down_and_tilt_leans_toward_azimuth() {
        let s = PoseStratum {
            z_level_m: 0.1,
            tilt_deg: 24.0,
            tilt_azimuth_deg: 90.0,
            lateral_offset_fraction: 0.0,
            lateral_offset_direction_deg: 0.0,
            yaw_deg: 0.0,
        };
        let n = s.rotation() * Vector3::new(0.0, 0.0, -1.0);
        assert!(n.x.abs() < 1e-12);
        assert!((n.y - 24f64.to_radians().sin()).abs() < 1e-12);
        assert!((n.z + 24f64.to_radians().cos()).abs() < 1e-12);
    }

    #[test]
    fn split_is_deterministic_and_seed_dependent() {
        assert_eq!(split_uniform("a", 1), split_uniform("a", 1));
        assert_ne!(split_uniform("a", 1), split_uniform("a", 2));
        assert!((0.0..1.0).contains(&split_uniform("z050", 7)));
    }
}
