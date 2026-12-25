//! Interactive single-pose evaluation of one station design for the study explorer.
//!
//! The volume study ([`crate::run_station_study`]) evaluates every sampled pose of a working
//! volume; an interactive explorer instead scrubs one pose at a time. This module evaluates one
//! `(design, target variant, sensor, pose, policy)` with exactly the physics and KPIs of a study
//! job — same channel transport, unit irradiance rows, masks, global level and per-camera
//! severity model — split into three stages so that a caller can cache the expensive parts:
//!
//! 1. [`PoseEvalSetup::new`] (pose independent, cheap): the design at the target wavelength with
//!    the requested quadrature, the station-frame sensor rig, resolved geometry, emitter facts,
//!    the station height profile of the mechanical gate and the drawing geometry;
//! 2. [`PoseEvalSetup::pose_transport`] (per pose, the dominant cost): the response rows of every
//!    camera and the camera-independent irradiance rows of the pose;
//! 3. [`PoseEvalSetup::evaluate`] (per policy, milliseconds): mask, KPIs and per-sample maps.
//!
//! Frames and units follow the study: station frame (m), `+Z` up from the sensor pupils toward
//! the working volume, target front normal `(0, 0, −1)` in the target frame.

use std::sync::{Arc, OnceLock};

use nalgebra::{Isometry3, Point3, Unit, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};

use crate::annular_geom::{
    AnnularSectorExtent, AnnularStationDesign, NearFieldRefinement, QuadratureSpec,
    ResolvedStationGeometry, SpecularRefinement, StationCandidateFamily,
};
use crate::camera::CameraRig;
use crate::error::CoreError;
use crate::geometry::{NamedPose, Pose3};
use crate::scene::TargetSpec;
use crate::sector_mask::{
    MaskCamera, MaskFov, MaskTarget, SectorMaskParams, SpecularFootprint, compute_sector_mask,
};
use crate::station_study::{
    PolicyPose, StationStudySpec, StudyTargetVariant, StudyVolumeField, design_at_wavelength,
    geometric_mask, policy_kpi, study_volume_field,
};
use crate::study_camera_kpi::{ExposureMode, PoseRows};
use crate::study_candidates::StudyCandidate;
use crate::study_kpi::{
    ChannelEmitters, KpiContext, PoseKpi, StudyPolicy, StudyPowerModel, StudyThresholds, gdr,
    row_sums,
};
use crate::study_sensor::{GenericSensorSpec, StudyRig, tune_bandpass};
use crate::study_volume::{
    MechanicalGateReport, PoseSamplerSpec, PoseSplit, PoseStratum, StationHeightProfile, StudyPose,
    WorkVolumeShape, mechanical_gate, sample_study_poses,
};
use crate::target_frame::TARGET_FRONT_NORMAL;
use crate::transport::{
    LinearResponseModel, PoseFrame, PoseIrradianceRows, RadiosityConfig, StationTransport,
    TransportBuildConfig, build_station_transport, evaluate_unit_irradiance_rows,
};
use crate::volume_field::VolumeFieldSpec;
use crate::work_volume::{RigPriority, RigStationInput, ToolEnvelopeSpec};

/// Largest number of cameras of an interactively evaluated sensor.
pub const MAX_INTERACTIVE_CAMERAS: usize = 64;
/// Admissible target sample-grid size per axis (the transport's own clamp range).
pub const SAMPLE_GRID_RANGE: std::ops::RangeInclusive<usize> = 2..=21;
/// Smallest admissible explicit near-field `size / distance` threshold (bounds refinement work).
pub const MIN_NEAR_FIELD_RATIO: f64 = 0.01;
/// Smallest admissible explicit specular lobe fraction (bounds refinement work).
pub const MIN_SPECULAR_LOBE_FRACTION: f64 = 0.05;
/// Largest admissible distance (m) of an explicit target pose from the station origin.
pub const MAX_POSE_DISTANCE_M: f64 = 10.0;
/// Largest admissible outline sample count of displayed specular footprints.
pub const MAX_FOOTPRINT_OUTLINE_SAMPLES: usize = 256;
/// Largest admissible number of displayed footprint outline points (footprints × samples).
pub const MAX_FOOTPRINT_OUTLINE_POINTS: usize = 1_000_000;

/// Sensor of an interactive evaluation; filters are retuned to the target wavelength as in the
/// study (rigs use the default generic sensor's filter pass-through curve).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum StudySensorSelection {
    /// Parametric generic sensor, built at the target wavelength.
    Generic(GenericSensorSpec),
    /// Rig already expressed in the station frame.
    StudyRig(Box<StudyRig>),
    /// Imported or scene rig, moved to the station frame by [`StudyRig::from_rig_station_input`]
    /// (its recorded target poses are ignored).
    RigInput(Box<RigStationInput>),
}

impl StudySensorSelection {
    /// Sensor id and station-frame rig with the study bandpass at `wavelength_nm`.
    ///
    /// # Errors
    /// Invalid generic sensor, or a rig without cameras or with more than
    /// [`MAX_INTERACTIVE_CAMERAS`].
    pub fn rig_at(&self, wavelength_nm: f64) -> Result<(String, CameraRig), CoreError> {
        let (id, rig) = match self {
            StudySensorSelection::Generic(spec) => {
                (spec.id.clone(), spec.build_rig(wavelength_nm)?)
            }
            StudySensorSelection::StudyRig(rig) => (rig.id.clone(), rig.rig.clone()),
            StudySensorSelection::RigInput(input) => {
                let rig = StudyRig::from_rig_station_input(input);
                (rig.id, rig.rig)
            }
        };
        let n = rig.cameras.len();
        if n == 0 || n > MAX_INTERACTIVE_CAMERAS {
            return Err(invalid(format!(
                "sensor `{id}` has {n} cameras, expected 1..={MAX_INTERACTIVE_CAMERAS}"
            )));
        }
        let mut rig = rig;
        if !matches!(self, StudySensorSelection::Generic(_)) {
            tune_bandpass(
                &mut rig,
                wavelength_nm,
                &GenericSensorSpec::default().filter_peak_transmission,
            );
        }
        Ok((id, rig))
    }

    /// The sensor as a study sensor: its id, and either a generic spec or a station-frame rig.
    fn into_study_sensor(self) -> (String, Option<GenericSensorSpec>, Option<StudyRig>) {
        match self {
            StudySensorSelection::Generic(spec) => (spec.id.clone(), Some(spec), None),
            StudySensorSelection::StudyRig(rig) => (rig.id.clone(), None, Some(*rig)),
            StudySensorSelection::RigInput(input) => {
                let rig = StudyRig::from_rig_station_input(&input);
                (rig.id.clone(), None, Some(rig))
            }
        }
    }
}

/// How the evaluated target pose is given.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum StudyPoseSpec {
    /// Generating parameters of one study stratum, placed in the working volume exactly like
    /// [`sample_study_poses`] places it (vertical fit, lateral slack).
    Stratum(PoseStratum),
    /// A pose exactly as the study sampled it (its stratum, vertical shift and lateral slack
    /// are taken as recorded), e.g. a row of a finished study.
    Sampled(StudyPose),
    /// Explicit `T_station_from_target`.
    Explicit { station_se3_target: Pose3 },
}

/// A target pose resolved for evaluation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ResolvedStudyPose {
    /// Stratum id for sampled poses, `explicit` otherwise.
    pub id: String,
    /// `T_station_from_target` (unit quaternion).
    pub station_se3_target: Pose3,
    /// Decomposition `R = R_tilt(tilt_azimuth, tilt) · R_z(yaw)` of the orientation (deg), the
    /// convention of [`PoseStratum::rotation`].
    pub tilt_deg: f64,
    pub tilt_azimuth_deg: f64,
    pub yaw_deg: f64,
    /// Whether all four active-area corners lie inside the working volume (always `true` for
    /// sampled poses).
    pub inside_volume: bool,
    /// Sampler record (vertical shift, lateral slack and offset) of a stratum pose.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sampled: Option<StudyPose>,
}

/// Tilt, tilt azimuth and yaw (deg) of `rotation` (see [`ResolvedStudyPose`]).
fn decompose_rotation(rotation: &UnitQuaternion<f64>) -> [f64; 3] {
    let n = rotation * Vector3::from(TARGET_FRONT_NORMAL);
    let tilt = (-n.z).clamp(-1.0, 1.0).acos();
    let azimuth = if n.x.hypot(n.y) > 1e-12 {
        n.y.atan2(n.x)
    } else {
        0.0
    };
    let axis = Unit::new_normalize(Vector3::new(azimuth.sin(), -azimuth.cos(), 0.0));
    let r_tilt = UnitQuaternion::from_axis_angle(&axis, tilt);
    let yaw = (r_tilt.inverse() * rotation).scaled_axis().z;
    [tilt.to_degrees(), azimuth.to_degrees(), yaw.to_degrees()]
}

/// Active-area corners of a `width × height` target at `pose` (station frame, m).
fn corners(pose: &Pose3, width_m: f64, height_m: f64) -> [[f64; 3]; 4] {
    let iso = pose.to_isometry();
    let (hw, hh) = (0.5 * width_m, 0.5 * height_m);
    [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)].map(|(x, y)| {
        let p = iso * Point3::new(x, y, 0.0);
        [p.x, p.y, p.z]
    })
}

/// Resolve `spec` for `target` inside `volume`.
///
/// # Errors
/// Invalid volume or pose parameters, a non-finite or out-of-range explicit pose, or a stratum
/// that does not fit the volume (with the sampler's reason).
pub fn resolve_study_pose(
    spec: &StudyPoseSpec,
    volume: &WorkVolumeShape,
    target: &StudyTargetVariant,
) -> Result<ResolvedStudyPose, CoreError> {
    volume.validate()?;
    match spec {
        StudyPoseSpec::Stratum(stratum) => {
            validate_stratum(stratum)?;
            let sampler = PoseSamplerSpec {
                z_levels_m: vec![stratum.z_level_m],
                tilt_levels_deg: vec![stratum.tilt_deg],
                tilt_azimuths_deg: vec![stratum.tilt_azimuth_deg],
                lateral_offset_fractions: vec![stratum.lateral_offset_fraction],
                lateral_offset_directions_deg: vec![stratum.lateral_offset_direction_deg],
                target_yaw_levels_deg: vec![stratum.yaw_deg],
                ..PoseSamplerSpec::default()
            };
            let mut set = sample_study_poses(&sampler, volume, target.width_m, target.height_m, 0)?;
            if let Some(reject) = set.rejects.pop() {
                return Err(invalid(format!(
                    "pose `{}` does not fit the working volume: {:?}",
                    reject.id, reject.reason
                )));
            }
            let pose = set
                .poses
                .pop()
                .ok_or_else(|| invalid("pose sampler produced no pose".into()))?;
            Ok(ResolvedStudyPose {
                id: pose.id.clone(),
                station_se3_target: pose.station_se3_target,
                tilt_deg: stratum.tilt_deg,
                tilt_azimuth_deg: stratum.tilt_azimuth_deg,
                yaw_deg: stratum.yaw_deg,
                inside_volume: true,
                sampled: Some(pose),
            })
        }
        StudyPoseSpec::Sampled(sampled) => {
            validate_stratum(&sampled.stratum)?;
            let station_se3_target = normalized_pose(&sampled.station_se3_target)?;
            let stratum = &sampled.stratum;
            Ok(ResolvedStudyPose {
                id: sampled.id.clone(),
                station_se3_target,
                tilt_deg: stratum.tilt_deg,
                tilt_azimuth_deg: stratum.tilt_azimuth_deg,
                yaw_deg: stratum.yaw_deg,
                inside_volume: corners(&station_se3_target, target.width_m, target.height_m)
                    .iter()
                    .all(|&c| volume.contains(c)),
                sampled: Some(StudyPose {
                    station_se3_target,
                    ..sampled.clone()
                }),
            })
        }
        StudyPoseSpec::Explicit { station_se3_target } => {
            let pose = normalized_pose(station_se3_target)?;
            let [tilt_deg, tilt_azimuth_deg, yaw_deg] =
                decompose_rotation(&pose.to_isometry().rotation);
            let inside_volume = corners(&pose, target.width_m, target.height_m)
                .iter()
                .all(|&c| volume.contains(c));
            Ok(ResolvedStudyPose {
                id: "explicit".into(),
                station_se3_target: pose,
                tilt_deg,
                tilt_azimuth_deg,
                yaw_deg,
                inside_volume,
                sampled: None,
            })
        }
    }
}

fn validate_stratum(s: &PoseStratum) -> Result<(), CoreError> {
    let values = [
        s.z_level_m,
        s.tilt_deg,
        s.tilt_azimuth_deg,
        s.lateral_offset_fraction,
        s.lateral_offset_direction_deg,
        s.yaw_deg,
    ];
    if !values.iter().all(|v| v.is_finite()) {
        return Err(invalid(format!("pose stratum is not finite: {s:?}")));
    }
    if !(0.0..=90.0).contains(&s.tilt_deg) {
        return Err(invalid(format!(
            "tilt_deg must lie in [0, 90] (got {})",
            s.tilt_deg
        )));
    }
    if !(0.0..=1.0).contains(&s.lateral_offset_fraction) {
        return Err(invalid(format!(
            "lateral_offset_fraction must lie in [0, 1] (got {})",
            s.lateral_offset_fraction
        )));
    }
    Ok(())
}

/// `pose` with a unit quaternion, rejecting non-finite, degenerate or far-away poses.
fn normalized_pose(pose: &Pose3) -> Result<Pose3, CoreError> {
    let finite = pose
        .rotation
        .iter()
        .chain(&pose.translation)
        .all(|v| v.is_finite());
    let q_norm = pose.rotation.iter().map(|v| v * v).sum::<f64>().sqrt();
    let distance = pose.translation.iter().map(|v| v * v).sum::<f64>().sqrt();
    if !finite || q_norm < 1e-6 || distance > MAX_POSE_DISTANCE_M {
        return Err(invalid(format!(
            "explicit pose must be finite with a non-zero quaternion within \
             {MAX_POSE_DISTANCE_M} m of the station (got {pose:?})"
        )));
    }
    if (q_norm - 1.0).abs() <= 1e-12 {
        // Already unit: keep it bit-exact (a sampled pose must resolve to itself).
        return Ok(*pose);
    }
    Ok(Pose3::from_isometry(&pose.to_isometry()))
}

/// Reject designs whose counts or table radii lie outside the ranges the geometry builders
/// handle meaningfully (instead of silently clamping them), and refinement settings whose cost
/// is unbounded for interactive use.
///
/// # Errors
/// [`CoreError::InvalidConfig`] naming the offending parameter.
pub fn validate_interactive_design(
    design: &AnnularStationDesign,
    quadrature: &QuadratureSpec,
) -> Result<(), CoreError> {
    let count_in = |name: &str, n: usize, range: std::ops::RangeInclusive<usize>| {
        if range.contains(&n) {
            Ok(())
        } else {
            Err(invalid(format!(
                "{name} must lie in {}..={} (got {n})",
                range.start(),
                range.end()
            )))
        }
    };
    let radii_ok = |inner: f64, outer: f64| inner >= 0.0 && outer > inner && outer <= 2.0;
    match &design.family {
        StationCandidateFamily::FlatSectorTable {
            inner_radius_m,
            outer_radius_m,
            n_sectors,
            n_rings,
            fill_ring,
            ..
        } => {
            count_in("n_sectors", *n_sectors, 1..=64)?;
            count_in("n_rings", *n_rings, 1..=16)?;
            if !radii_ok(*inner_radius_m, *outer_radius_m) {
                return Err(invalid(format!(
                    "table radii must satisfy 0 <= inner < outer <= 2 m (got {inner_radius_m}, \
                     {outer_radius_m})"
                )));
            }
            if let Some(fill) = fill_ring {
                count_in("fill_ring.n_leds", fill.n_leds, 1..=64)?;
            }
        }
        StationCandidateFamily::FacetedAnnulus {
            n_facets,
            n_radial_rings,
            ..
        } => {
            count_in("n_facets", *n_facets, 1..=256)?;
            count_in("n_radial_rings", *n_radial_rings, 1..=16)?;
        }
        StationCandidateFamily::DirectDiffusePanels { n_sectors, .. } => {
            count_in("n_sectors", *n_sectors, 1..=64)?;
        }
        _ => {}
    }
    count_in("led_array.banks", design.led_array.banks.len(), 0..=8)?;
    if let NearFieldRefinement::Enabled {
        max_size_over_distance,
    } = quadrature.near_field
        && max_size_over_distance < MIN_NEAR_FIELD_RATIO
    {
        return Err(invalid(format!(
            "near_field.max_size_over_distance must be >= {MIN_NEAR_FIELD_RATIO} \
             (got {max_size_over_distance})"
        )));
    }
    if let SpecularRefinement::Enabled { lobe_fraction } = quadrature.specular
        && lobe_fraction < MIN_SPECULAR_LOBE_FRACTION
    {
        return Err(invalid(format!(
            "specular.lobe_fraction must be >= {MIN_SPECULAR_LOBE_FRACTION} (got {lobe_fraction})"
        )));
    }
    Ok(())
}

/// Reject target variants the study would evaluate meaninglessly.
///
/// # Errors
/// [`CoreError::InvalidConfig`] naming the offending field.
pub fn validate_interactive_target(target: &StudyTargetVariant) -> Result<(), CoreError> {
    let size_ok = |v: f64| v.is_finite() && v > 0.0 && v <= 2.0;
    if !size_ok(target.width_m) || !size_ok(target.height_m) {
        return Err(invalid(format!(
            "target `{}` size must lie in (0, 2] m (got {} x {})",
            target.id, target.width_m, target.height_m
        )));
    }
    if !(target.wavelength_nm.is_finite() && (200.0..=2000.0).contains(&target.wavelength_nm)) {
        return Err(invalid(format!(
            "target `{}` wavelength must lie in [200, 2000] nm (got {})",
            target.id, target.wavelength_nm
        )));
    }
    if let Some(n) = target
        .sample_grid
        .iter()
        .find(|n| !SAMPLE_GRID_RANGE.contains(n))
    {
        return Err(invalid(format!(
            "target `{}` sample grid entries must lie in {}..={} (got {n})",
            target.id,
            SAMPLE_GRID_RANGE.start(),
            SAMPLE_GRID_RANGE.end()
        )));
    }
    Ok(())
}

/// Drawing geometry of one channel (station frame).
#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ChannelShape {
    /// Flat-table cell: exact annular sector in the table plane.
    TableCell { extent: AnnularSectorExtent },
    /// Rim cell of a flat table: an inclined band from `(base_radius_m, z_bottom_m)` to
    /// `(top_radius_m, z_top_m)` over `[phi_start_rad, phi_end_rad]`.
    RimCell {
        phi_start_rad: f64,
        phi_end_rad: f64,
        base_radius_m: f64,
        top_radius_m: f64,
        z_bottom_m: f64,
        z_top_m: f64,
    },
    /// LED point emitter (LED-fed families, fill LEDs of a table).
    Led {
        position_m: [f64; 3],
        aim: [f64; 3],
        emitter_radius_mm: f64,
    },
}

/// One channel of the drawing, in channel order.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ChannelGeometry {
    pub channel_id: String,
    pub sector_idx: usize,
    pub ring_idx: usize,
    #[serde(flatten)]
    pub shape: ChannelShape,
}

/// One surface patch of a non-table family (reflector facet or diffuse panel). A reflector
/// patch is lit by every LED channel; a surface-emitting patch is fed by the channels with the
/// same `(sector_idx, ring_idx)`.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct PatchQuad {
    pub patch_id: String,
    pub sector_idx: usize,
    pub ring_idx: usize,
    /// Counter-clockwise vertices seen along `+normal` (m).
    pub vertices_m: [[f64; 3]; 4],
    pub normal: [f64; 3],
}

/// One sensor camera as evaluated (station frame), the same camera the glare masks use.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct CameraGeometry {
    pub camera_id: String,
    /// Entrance-pupil centre (m).
    pub position_m: [f64; 3],
    /// Unit optical axis (camera `+Z`).
    pub optical_axis: [f64; 3],
    /// `T_station_from_camera` (OpenCV camera frame: `+X` right, `+Y` down, `+Z` forward).
    pub station_se3_camera: Pose3,
    /// `[min, max]` of the normalized image coordinates `x/z` and `y/z` bounding the image
    /// (distortion and sensor tilt included); absent when the field of view cannot be derived.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tan_x_bounds: Option<[f64; 2]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tan_y_bounds: Option<[f64; 2]>,
    /// Largest half-angle (deg) of the frustum along the image axes.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub half_fov_deg: Option<f64>,
}

impl CameraGeometry {
    /// Cameras of `rig` placed in the station frame of `design` the way the transport places
    /// them (`T_station_from_rig = T_world_from_mount⁻¹ · T_world_from_rig`). A target-mounted
    /// design is drawn with the target at the station origin.
    fn of_rig(design: &AnnularStationDesign, rig: &CameraRig) -> Vec<Self> {
        let rig_iso = rig.world_se3_rig.to_isometry();
        let mount_iso = design
            .mount
            .to_world_isometry(&rig_iso, &rig.cameras, &Isometry3::identity())
            .unwrap_or(rig_iso);
        let station_se3_rig = Pose3::from_isometry(&(mount_iso.inverse() * rig_iso));
        rig.cameras
            .iter()
            .map(|cam| {
                let station_se3_camera = cam.world_se3_cam(&station_se3_rig);
                let axis = station_se3_camera.rotation * Vector3::z();
                let pupil = cam.entrance_pupil_world(&station_se3_rig);
                let bounds = match MaskCamera::from_camera_spec(cam, &station_se3_rig) {
                    Ok(MaskCamera {
                        fov:
                            MaskFov::Frustum {
                                tan_x_bounds,
                                tan_y_bounds,
                                ..
                            },
                        ..
                    }) => Some((tan_x_bounds, tan_y_bounds)),
                    _ => None,
                };
                let half_fov_deg = bounds.map(|(x, y)| {
                    x.iter()
                        .chain(&y)
                        .fold(0.0_f64, |m, t| m.max(t.abs()))
                        .atan()
                        .to_degrees()
                });
                Self {
                    camera_id: cam.id.clone(),
                    position_m: [pupil.x, pupil.y, pupil.z],
                    optical_axis: [axis.x, axis.y, axis.z],
                    station_se3_camera: Pose3::from_isometry(&station_se3_camera),
                    tan_x_bounds: bounds.map(|b| b.0),
                    tan_y_bounds: bounds.map(|b| b.1),
                    half_fov_deg,
                }
            })
            .collect()
    }
}

/// Pose-independent drawing geometry of a design and its sensor (station frame).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct StationDrawing {
    /// [`StationCandidateFamily::family_label`].
    pub family: String,
    pub channels: Vec<ChannelGeometry>,
    /// Patches of non-table families; empty for flat tables, whose cells are exact.
    pub patches: Vec<PatchQuad>,
    /// Sensor cameras in rig order.
    pub cameras: Vec<CameraGeometry>,
}

impl StationDrawing {
    fn of(
        design: &AnnularStationDesign,
        resolved: &ResolvedStationGeometry,
        rig: &CameraRig,
    ) -> Self {
        let layout = design.family.flat_table_layout();
        let channels = resolved
            .channels
            .iter()
            .enumerate()
            .map(|(j, ch)| {
                let led = || ChannelShape::Led {
                    position_m: ch.position_local,
                    aim: ch.aim_local,
                    emitter_radius_mm: ch.emitter_radius_mm,
                };
                let shape = match &layout {
                    Some(l) if j < l.n_channels() => {
                        match (l.cell_extent(ch.ring_idx, ch.sector_idx), l.rim) {
                            (Some(extent), _) => ChannelShape::TableCell { extent },
                            (None, Some(rim)) => ChannelShape::RimCell {
                                phi_start_rad: l.sector_start_rad(ch.sector_idx),
                                phi_end_rad: l.sector_start_rad(ch.sector_idx + 1),
                                base_radius_m: rim.base_radius_m,
                                top_radius_m: rim.top_radius_m,
                                z_bottom_m: l.z_m,
                                z_top_m: l.z_m + rim.height_m,
                            },
                            (None, None) => led(),
                        }
                    }
                    _ => led(),
                };
                ChannelGeometry {
                    channel_id: ch.channel_id.clone(),
                    sector_idx: ch.sector_idx,
                    ring_idx: ch.ring_idx,
                    shape,
                }
            })
            .collect();
        let patches = if layout.is_some() {
            Vec::new()
        } else {
            resolved
                .patches
                .iter()
                .map(|p| PatchQuad {
                    patch_id: p.patch_id.clone(),
                    sector_idx: p.sector_idx,
                    ring_idx: p.ring_idx,
                    vertices_m: p.quad_vertices_local,
                    normal: p.normal_local,
                })
                .collect()
        };
        Self {
            family: design.family.family_label().to_string(),
            channels,
            patches,
            cameras: CameraGeometry::of_rig(design, rig),
        }
    }
}

/// Pose-independent part of an interactive evaluation (see the module documentation).
#[derive(Debug, Clone)]
pub struct PoseEvalSetup {
    design: AnnularStationDesign,
    target: StudyTargetVariant,
    sensor_id: String,
    rig: CameraRig,
    radiosity: RadiosityConfig,
    emitters: ChannelEmitters,
    profile: StationHeightProfile,
    drawing: StationDrawing,
}

impl PoseEvalSetup {
    /// Prepare `design` (LEDs moved to the target wavelength, `quadrature` applied, as the study
    /// driver does) observed by `sensor` on `target`.
    ///
    /// # Errors
    /// Invalid design, target or sensor (see [`validate_interactive_design`],
    /// [`validate_interactive_target`], [`StudySensorSelection::rig_at`]).
    pub fn new(
        design: &AnnularStationDesign,
        target: &StudyTargetVariant,
        sensor: &StudySensorSelection,
        quadrature: QuadratureSpec,
        radiosity: RadiosityConfig,
    ) -> Result<Self, CoreError> {
        validate_interactive_design(design, &quadrature)?;
        validate_interactive_target(target)?;
        let (sensor_id, rig) = sensor.rig_at(target.wavelength_nm)?;
        let design = AnnularStationDesign {
            quadrature,
            ..design_at_wavelength(design, target.wavelength_nm)
        };
        let resolved = design.resolve_geometry(None);
        let leds = design.direct_led_channels(resolved.channels.len());
        Ok(Self {
            emitters: ChannelEmitters::of(&design, &resolved),
            profile: StationHeightProfile::from_resolved(&resolved, &leds),
            drawing: StationDrawing::of(&design, &resolved, &rig),
            design,
            target: target.clone(),
            sensor_id,
            rig,
            radiosity,
        })
    }

    /// The design as evaluated (target wavelength, requested quadrature).
    pub fn design(&self) -> &AnnularStationDesign {
        &self.design
    }

    pub fn target(&self) -> &StudyTargetVariant {
        &self.target
    }

    pub fn sensor_id(&self) -> &str {
        &self.sensor_id
    }

    /// Station-frame sensor rig with the study bandpass.
    pub fn rig(&self) -> &CameraRig {
        &self.rig
    }

    pub fn drawing(&self) -> &StationDrawing {
        &self.drawing
    }

    /// Channel ids in channel order.
    pub fn channel_ids(&self) -> Vec<String> {
        self.drawing
            .channels
            .iter()
            .map(|c| c.channel_id.clone())
            .collect()
    }

    /// Mechanical gate of `pose` (the target's gate outline swept against the station
    /// structure, see [`mechanical_gate`]).
    pub fn gate(&self, pose: &ResolvedStudyPose, clearance_m: f64) -> MechanicalGateReport {
        let study_pose = pose.sampled.clone().unwrap_or_else(|| StudyPose {
            id: pose.id.clone(),
            stratum: PoseStratum {
                z_level_m: pose.station_se3_target.translation[2],
                tilt_deg: pose.tilt_deg,
                tilt_azimuth_deg: pose.tilt_azimuth_deg,
                lateral_offset_fraction: 0.0,
                lateral_offset_direction_deg: 0.0,
                yaw_deg: pose.yaw_deg,
            },
            station_se3_target: pose.station_se3_target,
            z_shift_m: 0.0,
            lateral_slack_m: 0.0,
            lateral_offset_m: 0.0,
            split: PoseSplit::Train,
        });
        mechanical_gate(
            &self.profile,
            std::slice::from_ref(&study_pose),
            self.target.gate_outline_m(),
            clearance_m,
        )
    }

    /// Build the response and irradiance rows of `pose` (the expensive, per-pose stage).
    pub fn pose_transport(&self, pose: &ResolvedStudyPose) -> PoseTransport {
        let target = &self.target;
        let rig_in = RigStationInput {
            id: self.sensor_id.clone(),
            name: self.sensor_id.clone(),
            priority: RigPriority::PrimaryHard,
            weight: 1.0,
            rig: self.rig.clone(),
            target: TargetSpec {
                width_m: target.width_m,
                height_m: target.height_m,
                material: target.material.clone(),
                pattern: target.pattern(),
            },
            poses: vec![NamedPose {
                name: pose.id.clone(),
                pose: pose.station_se3_target,
            }],
            target_origin_offset_m: [0.0; 3],
            station_se3_rig_override: None,
            canonicalize_rig: false,
            tool: ToolEnvelopeSpec::default(),
        };
        let grid = target.effective_sample_grid();
        let cfg = TransportBuildConfig {
            sample_grid_nx: grid[0],
            sample_grid_ny: grid[1],
            radiosity: self.radiosity,
            ambient_w_m2: 0.0,
            ambient_wavelength_nm: target.wavelength_nm,
            use_cache: false,
        };
        let transport = build_station_transport(&self.design, None, &[(&rig_in, &[0])], &cfg);
        let irradiance = evaluate_unit_irradiance_rows(
            &self.design,
            &transport,
            &rig_in,
            &[0],
            grid[0],
            grid[1],
        )
        .pop()
        .unwrap_or_else(|| PoseIrradianceRows {
            pose_index: 0,
            pose_id: pose.id.clone(),
            sample_target_xy_m: Vec::new(),
            e_w_m2: Vec::new(),
        });
        let all_rows: Vec<usize> = (0..transport.linear_model.n_rows()).collect();
        let rows = PoseRows::new(&transport.linear_model, &all_rows, grid);
        PoseTransport {
            pose_id: pose.id.clone(),
            grid,
            transport,
            irradiance,
            rows,
        }
    }

    /// Evaluate `opts.policy` on `pt` (built by [`Self::pose_transport`] of this setup).
    ///
    /// # Errors
    /// Invalid policy inputs (e.g. a geometric mask or oracle seeds on a non-table design) or
    /// invalid mask display parameters.
    pub fn evaluate(
        &self,
        pt: &PoseTransport,
        opts: &PoseEvalOptions,
    ) -> Result<PoseEvaluation, CoreError> {
        let model = pt.model();
        let frame = model
            .pose_frame(&self.sensor_id, 0)
            .ok_or_else(|| CoreError::NotFound(format!("pose frame of `{}`", pt.pose_id)))?;
        let ctx = KpiContext {
            model,
            emitters: &self.emitters,
            power: opts.power,
            thresholds: opts.thresholds,
            wavelength_nm: self.target.wavelength_nm,
            min_c_eff: self.target.min_c_eff(),
            feature_pitch_m: self.target.feature_pitch_m(),
        };
        let kpi = self.policy_kpi(&ctx, pt, frame, opts)?;
        let mask = self.mask_view(frame, &kpi, opts)?;
        let maps = pose_maps(pt, &kpi, opts.thresholds.severity.exposure);
        Ok(PoseEvaluation {
            policy: opts.policy.label(),
            kpi,
            mask,
            maps,
        })
    }

    /// KPIs of the pose under `opts.policy`, exactly as the study driver computes them
    /// ([`policy_kpi`]); oracle masks are seeded with the geometric masks of
    /// `opts.oracle_seeds`.
    fn policy_kpi(
        &self,
        ctx: &KpiContext,
        pt: &PoseTransport,
        frame: &PoseFrame,
        opts: &PoseEvalOptions,
    ) -> Result<PoseKpi, CoreError> {
        let grid = self.target.effective_sample_grid();
        let seeds = if matches!(opts.policy, StudyPolicy::OracleMask { .. }) {
            opts.oracle_seeds
                .iter()
                .map(|params| geometric_mask(&self.design, frame, grid, params, None))
                .collect::<Result<Vec<_>, _>>()?
        } else {
            Vec::new()
        };
        let pose = PolicyPose {
            design: &self.design,
            emitters: &self.emitters,
            frame,
            grid,
            pose_id: &pt.pose_id,
            rows: &pt.rows,
            irradiance: &pt.irradiance.e_w_m2,
        };
        policy_kpi(ctx, &pose, opts.policy, &seeds)
    }

    fn mask_view(
        &self,
        frame: &PoseFrame,
        kpi: &PoseKpi,
        opts: &PoseEvalOptions,
    ) -> Result<PoseMaskView, CoreError> {
        let camera_masks = kpi
            .cameras
            .iter()
            .zip(&kpi.camera_masks)
            .map(|(cam, on)| CameraMask {
                camera_id: cam.camera_id.clone(),
                on: on.clone(),
            })
            .collect();
        let geometric = match self.design.family.sector_table_layout() {
            Some(table) => Some(self.geometric_view(frame, &table, opts)?),
            None => None,
        };
        Ok(PoseMaskView {
            on: kpi.mask.clone(),
            on_fraction: kpi.on_area_fraction.unwrap_or(kpi.on_channel_fraction),
            camera_masks,
            geometric,
        })
    }

    /// Exact geometric decision and clearances on the evaluation grid, plus outlined
    /// footprints on the display grid.
    fn geometric_view(
        &self,
        frame: &PoseFrame,
        table: &crate::sector_mask::SectorTableLayout,
        opts: &PoseEvalOptions,
    ) -> Result<GeometricMaskView, CoreError> {
        let display = &opts.mask_display;
        if display.outline_samples > MAX_FOOTPRINT_OUTLINE_SAMPLES
            || display
                .footprint_grid
                .iter()
                .any(|&n| !(1..=21).contains(&n))
        {
            return Err(invalid(format!(
                "footprint display needs grid entries in 1..=21 and at most \
                 {MAX_FOOTPRINT_OUTLINE_SAMPLES} outline samples (got {:?}, {})",
                display.footprint_grid, display.outline_samples
            )));
        }
        let eval_grid = self.target.effective_sample_grid();
        let shown_grid = match display.footprints {
            FootprintSelection::All => eval_grid,
            FootprintSelection::Center | FootprintSelection::OutlineGrid => display.footprint_grid,
        };
        let n_points = MaskTarget {
            grid: shown_grid,
            ..MaskTarget::default()
        }
        .sample_points_target_m()
        .len();
        let n_outline_points = n_points * frame.cameras.len() * display.outline_samples;
        if n_outline_points > MAX_FOOTPRINT_OUTLINE_POINTS {
            return Err(invalid(format!(
                "footprint display would draw {n_outline_points} outline points (at most \
                 {MAX_FOOTPRINT_OUTLINE_POINTS}); lower outline_samples"
            )));
        }
        let policy_params = match opts.policy {
            StudyPolicy::GeometricMask(params) => params.clone(),
            StudyPolicy::OracleMask {
                min_on_fraction, ..
            }
            | StudyPolicy::BalancedMask {
                min_on_fraction, ..
            }
            | StudyPolicy::PerCameraMask {
                min_on_fraction, ..
            } => SectorMaskParams {
                min_on_fraction: *min_on_fraction,
                ..SectorMaskParams::default()
            },
            StudyPolicy::AllOn => SectorMaskParams::default(),
        };
        let params = SectorMaskParams {
            margin_deg: display.margin_deg.unwrap_or(policy_params.margin_deg),
            outline_samples: 0,
            ..policy_params
        };
        let target_at = |grid: [usize; 2]| MaskTarget {
            station_se3_target: frame.station_se3_target,
            width_m: frame.target_width_m,
            height_m: frame.target_height_m,
            grid,
        };
        let exact = compute_sector_mask(&target_at(eval_grid), &frame.cameras, table, &params)?;
        let shown = compute_sector_mask(
            &target_at(shown_grid),
            &frame.cameras,
            table,
            &SectorMaskParams {
                outline_samples: display.outline_samples,
                ..params.clone()
            },
        )?;
        let mut footprints = shown.footprints;
        if display.footprints == FootprintSelection::Center {
            let centre = frame.station_se3_target.translation;
            let tolerance = 1e-9 * (1.0 + frame.target_width_m.max(frame.target_height_m));
            footprints.retain(|f| {
                f.target_point_station_m
                    .iter()
                    .zip(&centre)
                    .all(|(p, c)| (p - c).abs() <= tolerance)
            });
        }
        // A cell is OFF before the fallback iff its clearance is within the margin.
        let reenabled_by_fallback = exact
            .on
            .iter()
            .zip(&exact.min_angular_clearance_deg)
            .map(|(&on, &clearance)| on && clearance <= params.margin_deg)
            .collect();
        Ok(GeometricMaskView {
            margin_deg: params.margin_deg,
            reenabled_by_fallback,
            on: exact.on,
            on_fraction: exact.on_fraction,
            fallback_applied: exact.fallback_applied,
            n_visible_samples: exact.n_visible_samples,
            min_angular_clearance_deg: exact.min_angular_clearance_deg,
            footprint_grid: shown_grid,
            footprints,
        })
    }
}

/// Per-pose stage of an interactive evaluation: the pose's channel transport (response rows of
/// every camera), its camera-independent unit irradiance rows and the rows grouped by camera.
#[derive(Debug, Clone)]
pub struct PoseTransport {
    pose_id: String,
    /// Sample grid `[nx, ny]` of the rows.
    grid: [usize; 2],
    transport: Arc<StationTransport>,
    irradiance: PoseIrradianceRows,
    rows: PoseRows,
}

impl PoseTransport {
    fn model(&self) -> &LinearResponseModel {
        &self.transport.linear_model
    }

    /// Approximate heap size (bytes) of the rate matrices, for cache budgeting.
    pub fn approx_size_bytes(&self) -> usize {
        let model = self.model();
        let rate_matrices = 5 * model.n_rows() * model.n_channels();
        let irradiance = self.irradiance.e_w_m2.len() * model.n_channels();
        (rate_matrices + irradiance) * std::mem::size_of::<f64>()
            + model.rows.len() * std::mem::size_of::<crate::transport::ResponseRowId>()
    }
}

/// Display parameters of the geometric mask view (flat tables).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct MaskDisplay {
    /// Margin (deg) of the displayed geometric decision; the policy's margin (or the default
    /// `15°`) when absent.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub margin_deg: Option<f64>,
    /// Target grid of the displayed footprints; the sampled points include corners, edge
    /// midpoints and the centre (see [`MaskTarget::grid`]), so `[1, 1]` gives those 9.
    pub footprint_grid: [usize; 2],
    /// Cone generators per footprint outline (`0` = no outlines).
    pub outline_samples: usize,
    /// Which target points' footprints are returned.
    pub footprints: FootprintSelection,
}

impl Default for MaskDisplay {
    fn default() -> Self {
        Self {
            margin_deg: None,
            footprint_grid: [1, 1],
            outline_samples: 32,
            footprints: FootprintSelection::default(),
        }
    }
}

/// Target points whose specular footprints [`GeometricMaskView::footprints`] holds.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FootprintSelection {
    /// The target centre only (one footprint per camera that sees it).
    Center,
    /// The points of [`MaskDisplay::footprint_grid`].
    #[default]
    OutlineGrid,
    /// Every evaluation sample of the target.
    All,
}

/// Per-request options of [`PoseEvalSetup::evaluate`].
#[derive(Debug, Clone, Copy)]
pub struct PoseEvalOptions<'a> {
    pub policy: &'a StudyPolicy,
    /// Geometric masks seeding an oracle policy (the study seeds it with the candidate's
    /// geometric-mask policies); flat tables only.
    pub oracle_seeds: &'a [SectorMaskParams],
    pub thresholds: &'a StudyThresholds,
    pub power: &'a StudyPowerModel,
    pub mask_display: &'a MaskDisplay,
}

/// Channel mask of one camera (per-camera policies).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct CameraMask {
    pub camera_id: String,
    pub on: Vec<bool>,
}

/// Geometric sector-mask view of a flat table at one pose. `on` and
/// `min_angular_clearance_deg` are in table-cell order (equal to channel order for the table
/// cells) and exact on the evaluation sample grid; `footprints` are a display subset on
/// `footprint_grid`.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct GeometricMaskView {
    pub margin_deg: f64,
    pub on: Vec<bool>,
    /// Cells inside a specular margin that the `min_on_fraction` fallback switched back ON.
    pub reenabled_by_fallback: Vec<bool>,
    pub on_fraction: f64,
    pub fallback_applied: bool,
    pub n_visible_samples: usize,
    pub min_angular_clearance_deg: Vec<f64>,
    /// Grid of the footprint target points (the evaluation grid for
    /// [`FootprintSelection::All`]).
    pub footprint_grid: [usize; 2],
    pub footprints: Vec<SpecularFootprint>,
}

/// Channel ON/OFF state of the evaluated policy.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct PoseMaskView {
    /// ON flag per channel (union of the camera masks for per-camera policies).
    pub on: Vec<bool>,
    /// ON fraction of the emitting area (surface emitters) or of the channels.
    pub on_fraction: f64,
    /// Per-camera masks of a per-camera policy (empty otherwise).
    pub camera_masks: Vec<CameraMask>,
    /// Flat tables only.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub geometric: Option<GeometricMaskView>,
}

/// Per-sample signals of one camera at the pose's global level and the camera's exposure
/// (electrons); `None` where the camera does not see the sample.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct CameraSignalMap {
    pub camera_id: String,
    /// Exposure (ms) the electrons are computed with (per-camera or shared, as the severity
    /// model's exposure mode).
    pub exposure_ms: f64,
    pub white_diffuse_e: Vec<Option<f64>>,
    pub black_diffuse_e: Vec<Option<f64>>,
    pub specular_e: Vec<Option<f64>>,
    /// Glare-to-diffuse ratio `S / D_white`; `f64::MAX` for glare without diffuse signal.
    pub gdr: Vec<Option<f64>>,
    /// Effective contrast `(D_white + S) / (D_black + S)`.
    pub c_eff: Vec<Option<f64>>,
}

/// Per-sample maps of the pose on the target sample grid (row-major `iy * nx + ix`).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct PoseEvalMaps {
    pub nx: usize,
    pub ny: usize,
    /// Target-frame sample coordinates (m).
    pub sample_target_xy_m: Vec<[f64; 2]>,
    /// Camera-independent irradiance (W/m²) of the ON channels at the global level.
    pub irradiance_w_m2: Vec<f64>,
    /// One entry per camera that sees the target, in rig order.
    pub cameras: Vec<CameraSignalMap>,
}

/// Result of [`PoseEvalSetup::evaluate`].
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct PoseEvaluation {
    /// [`StudyPolicy::label`].
    pub policy: String,
    pub kpi: PoseKpi,
    pub mask: PoseMaskView,
    pub maps: PoseEvalMaps,
}

fn pose_maps(pt: &PoseTransport, kpi: &PoseKpi, exposure: ExposureMode) -> PoseEvalMaps {
    let model = pt.model();
    let n_samples = pt.irradiance.e_w_m2.len();
    let level = kpi.global_level;
    let irradiance_w_m2 = pt
        .irradiance
        .e_w_m2
        .iter()
        .map(|row| {
            level
                * row
                    .iter()
                    .zip(&kpi.mask)
                    .filter(|&(_, &on)| on)
                    .map(|(e, _)| e)
                    .sum::<f64>()
        })
        .collect();
    let cameras = kpi
        .cameras
        .iter()
        .enumerate()
        .map(|(k, cam)| {
            let mask = kpi.camera_masks.get(k).unwrap_or(&kpi.mask);
            let exposure_ms = match exposure {
                ExposureMode::PerCamera => cam.exposure_ms,
                ExposureMode::Shared => cam.shared_exposure_ms,
            };
            let scale = level * exposure_ms;
            let mut map = CameraSignalMap {
                camera_id: cam.camera_id.clone(),
                exposure_ms,
                white_diffuse_e: vec![None; n_samples],
                black_diffuse_e: vec![None; n_samples],
                specular_e: vec![None; n_samples],
                gdr: vec![None; n_samples],
                c_eff: vec![None; n_samples],
            };
            for &r in pt.rows.rows() {
                let row = &model.rows[r];
                let k = row.sample_index;
                if row.camera_id != cam.camera_id || k >= n_samples {
                    continue;
                }
                let (dw, db, s) = row_sums(model, r, mask);
                let g = gdr(dw, s);
                map.white_diffuse_e[k] = Some(scale * dw);
                map.black_diffuse_e[k] = Some(scale * db);
                map.specular_e[k] = Some(scale * s);
                map.gdr[k] = Some(if g.is_finite() { g } else { f64::MAX });
                map.c_eff[k] = (db + s > 0.0).then_some((dw + s) / (db + s));
            }
            map
        })
        .collect();
    PoseEvalMaps {
        nx: pt.grid[0],
        ny: pt.grid[1],
        sample_target_xy_m: pt.irradiance.sample_target_xy_m.clone(),
        irradiance_w_m2,
        cameras,
    }
}

/// Inputs of [`sensor_volume_field`].
#[derive(Debug, Clone, Copy)]
pub struct SensorVolumeFieldInputs<'a> {
    pub design: &'a AnnularStationDesign,
    /// Wavelength, material and size of the evaluated target.
    pub target: &'a StudyTargetVariant,
    pub sensor: &'a StudySensorSelection,
    /// Working volume the field is evaluated over and the poses are sampled in.
    pub volume: &'a WorkVolumeShape,
    pub quadrature: QuadratureSpec,
    pub radiosity: RadiosityConfig,
}

/// Study spec every interactive study spec is derived from (built once).
fn base_study_spec() -> &'static StationStudySpec {
    static BASE: OnceLock<StationStudySpec> = OnceLock::new();
    BASE.get_or_init(StationStudySpec::default)
}

/// Volumetric all-ON illumination field of `inputs.design` for `inputs.sensor` over
/// `inputs.volume`, exactly as the study's volume figures compute it
/// ([`study_volume_field`]: envelope of the sensor observing the target at the default sampler's
/// poses in the volume; `field_spec.shape` is replaced by the volume).
///
/// # Errors
/// Invalid design, target, sensor or volume, or a volume no target pose fits in.
pub fn sensor_volume_field(
    inputs: &SensorVolumeFieldInputs,
    field_spec: &VolumeFieldSpec,
) -> Result<StudyVolumeField, CoreError> {
    validate_interactive_design(inputs.design, &inputs.quadrature)?;
    validate_interactive_target(inputs.target)?;
    inputs.sensor.rig_at(inputs.target.wavelength_nm)?;
    inputs.volume.validate()?;
    const CANDIDATE_ID: &str = "design";
    let (sensor_id, generic_sensor, rig) = inputs.sensor.clone().into_study_sensor();
    let spec = StationStudySpec {
        volume: inputs.volume.clone(),
        generic_sensor,
        rigs: rig.into_iter().collect(),
        targets: vec![inputs.target.clone()],
        candidates: vec![StudyCandidate {
            id: CANDIDATE_ID.into(),
            group: String::new(),
            design: inputs.design.clone(),
            policies: vec![StudyPolicy::AllOn],
        }],
        quadrature: inputs.quadrature,
        radiosity: inputs.radiosity,
        ..base_study_spec().clone()
    };
    study_volume_field(
        &spec,
        CANDIDATE_ID,
        &inputs.target.id,
        &sensor_id,
        field_spec,
    )
}

fn invalid(msg: String) -> CoreError {
    CoreError::InvalidConfig(msg)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::station_study::StationStudySpec;
    use crate::station_study::evaluate_pose_maps;
    use crate::study_candidates::{StudyCandidate, flat_table_candidate};

    fn small_target() -> StudyTargetVariant {
        StudyTargetVariant {
            id: "small".into(),
            width_m: 0.04,
            height_m: 0.04,
            housing_m: None,
            sample_grid: [3, 3],
            ..StudyTargetVariant::ringgrid(525.0)
        }
    }

    fn central_pupil() -> GenericSensorSpec {
        GenericSensorSpec {
            pupil_ring_radii_m: vec![0.0],
            ..GenericSensorSpec::default()
        }
    }

    fn stratum(z: f64, tilt: f64) -> PoseStratum {
        PoseStratum {
            z_level_m: z,
            tilt_deg: tilt,
            tilt_azimuth_deg: 0.0,
            lateral_offset_fraction: 0.0,
            lateral_offset_direction_deg: 0.0,
            yaw_deg: 0.0,
        }
    }

    #[test]
    fn rotation_decomposition_inverts_stratum_rotation() {
        let s = PoseStratum {
            tilt_deg: 17.0,
            tilt_azimuth_deg: -120.0,
            yaw_deg: 33.0,
            ..stratum(0.1, 0.0)
        };
        let [tilt, az, yaw] = decompose_rotation(&s.rotation());
        assert!((tilt - 17.0).abs() < 1e-9);
        assert!((az + 120.0).abs() < 1e-9);
        assert!((yaw - 33.0).abs() < 1e-9);
    }

    #[test]
    fn stratum_pose_matches_the_sampler_and_rejects_misfits() {
        let target = small_target();
        let volume = WorkVolumeShape::default();
        let pose = resolve_study_pose(
            &StudyPoseSpec::Stratum(stratum(0.1, 12.0)),
            &volume,
            &target,
        )
        .expect("fits");
        assert!(pose.inside_volume);
        let sampled = pose.sampled.expect("stratum pose");
        assert_eq!(sampled.station_se3_target, pose.station_se3_target);
        let too_high = resolve_study_pose(
            &StudyPoseSpec::Stratum(PoseStratum {
                tilt_deg: 95.0,
                ..stratum(0.1, 0.0)
            }),
            &volume,
            &target,
        );
        assert!(too_high.is_err());
        let far = StudyPoseSpec::Explicit {
            station_se3_target: Pose3 {
                rotation: [0.0, 0.0, 0.0, 1.0],
                translation: [0.0, 0.0, 1e6],
            },
        };
        assert!(resolve_study_pose(&far, &volume, &target).is_err());
    }

    #[test]
    fn invalid_design_and_target_are_rejected() {
        let mut design = flat_table_candidate(16, 3, 0.40, false, None);
        if let StationCandidateFamily::FlatSectorTable { n_sectors, .. } = &mut design.family {
            *n_sectors = 0;
        }
        let err = validate_interactive_design(&design, &QuadratureSpec::coarse())
            .expect_err("zero sectors");
        assert!(err.to_string().contains("n_sectors"));
        let target = StudyTargetVariant {
            sample_grid: [1, 5],
            ..small_target()
        };
        assert!(validate_interactive_target(&target).is_err());
    }

    /// The interactive evaluation reproduces the study's own pose maps (same transport, masks,
    /// level and KPIs) for a sampled pose under every policy kind; the oracle is seeded with the
    /// candidate's geometric masks as the study seeds it.
    #[test]
    fn evaluation_matches_study_pose_maps_for_every_policy() {
        let target = small_target();
        let design = flat_table_candidate(8, 2, 0.35, false, None);
        let geometric = SectorMaskParams::default();
        let policies = vec![
            StudyPolicy::AllOn,
            StudyPolicy::GeometricMask(geometric.clone()),
            StudyPolicy::OracleMask {
                max_gdr: 0.05,
                min_on_fraction: 0.25,
            },
            StudyPolicy::BalancedMask {
                margins_deg: vec![5.0, 15.0],
                refine: true,
                min_on_fraction: 0.25,
            },
            StudyPolicy::PerCameraMask {
                margins_deg: vec![5.0, 15.0],
                min_on_fraction: 0.25,
            },
        ];
        let sensor = GenericSensorSpec {
            pupil_ring_radii_m: vec![0.0, 0.06],
            pupils_per_ring: 2,
            ..GenericSensorSpec::default()
        };
        let mut spec = StationStudySpec {
            targets: vec![target.clone()],
            generic_sensor: Some(sensor.clone()),
            candidates: vec![StudyCandidate {
                id: "c".into(),
                group: "T1".into(),
                design: design.clone(),
                policies: policies.clone(),
            }],
            ..StationStudySpec::default()
        };
        spec.sampler.z_levels_m = vec![0.1];
        spec.sampler.tilt_levels_deg = vec![12.0];
        spec.sampler.tilt_azimuths_deg = vec![15.0];
        spec.sampler.lateral_offset_fractions = vec![0.0];
        let pose_spec = StudyPoseSpec::Stratum(PoseStratum {
            tilt_azimuth_deg: 15.0,
            ..stratum(0.1, 12.0)
        });
        let pose = resolve_study_pose(&pose_spec, &spec.volume, &target).expect("pose");
        let setup = PoseEvalSetup::new(
            &design,
            &target,
            &StudySensorSelection::Generic(sensor.clone()),
            spec.quadrature,
            spec.radiosity,
        )
        .expect("setup");
        let pt = setup.pose_transport(&pose);
        for policy in &policies {
            let reference = evaluate_pose_maps(
                &spec,
                "c",
                &policy.label(),
                &target.id,
                &sensor.id,
                std::slice::from_ref(&pose.id),
            )
            .expect("study map");
            let eval = setup
                .evaluate(
                    &pt,
                    &PoseEvalOptions {
                        policy,
                        oracle_seeds: std::slice::from_ref(&geometric),
                        thresholds: &spec.thresholds,
                        power: &spec.power,
                        mask_display: &MaskDisplay::default(),
                    },
                )
                .expect("evaluation");
            assert_eq!(reference.len(), 1, "{}", policy.label());
            assert_eq!(eval.kpi, reference[0].kpi, "{}", policy.label());
            assert_eq!(eval.maps.irradiance_w_m2, reference[0].irradiance_w_m2);
            assert_eq!([eval.maps.nx, eval.maps.ny], [3, 3]);
            let view = eval.mask.geometric.expect("table");
            assert_eq!(view.on.len(), 16);
            assert_eq!(view.min_angular_clearance_deg.len(), 16);
            if matches!(policy, StudyPolicy::GeometricMask(_)) {
                assert_eq!(&eval.mask.on[..16], view.on.as_slice());
            }
            if policy.requires_per_camera_shots() {
                assert_eq!(eval.mask.camera_masks.len(), eval.kpi.cameras.len());
            }
        }
    }

    #[test]
    fn drawing_describes_table_cells_in_channel_order() {
        let design = flat_table_candidate(4, 2, 0.30, false, Some((45.0, 0.05)));
        let setup = PoseEvalSetup::new(
            &design,
            &small_target(),
            &StudySensorSelection::Generic(central_pupil()),
            QuadratureSpec::coarse(),
            RadiosityConfig::default(),
        )
        .expect("setup");
        let drawing = setup.drawing();
        assert_eq!(drawing.family, "flat_sector_table");
        assert!(drawing.patches.is_empty());
        assert_eq!(drawing.channels.len(), 12);
        assert!(
            drawing.channels[..8]
                .iter()
                .all(|c| matches!(c.shape, ChannelShape::TableCell { .. }))
        );
        assert!(
            drawing.channels[8..]
                .iter()
                .all(|c| matches!(c.shape, ChannelShape::RimCell { .. }))
        );
        let json = serde_json::to_value(&drawing.channels[0]).expect("json");
        assert_eq!(json["kind"], "table_cell");
        assert!(json["extent"]["r_inner_m"].is_number());
    }

    /// The drawn cameras are the cameras the evaluation's glare masks use.
    #[test]
    fn drawing_cameras_match_the_evaluated_pupils() {
        let sensor = GenericSensorSpec::default();
        let setup = PoseEvalSetup::new(
            &flat_table_candidate(8, 1, 0.30, false, None),
            &small_target(),
            &StudySensorSelection::Generic(sensor.clone()),
            QuadratureSpec::coarse(),
            RadiosityConfig::default(),
        )
        .expect("setup");
        let cameras = &setup.drawing().cameras;
        assert_eq!(cameras.len(), setup.rig().cameras.len());
        let pose = resolve_study_pose(
            &StudyPoseSpec::Stratum(stratum(0.1, 0.0)),
            &WorkVolumeShape::default(),
            setup.target(),
        )
        .expect("pose");
        let pt = setup.pose_transport(&pose);
        let frame = pt.model().pose_frame(setup.sensor_id(), 0).expect("frame");
        for (drawn, evaluated) in cameras.iter().zip(&frame.cameras) {
            assert_eq!(drawn.camera_id, evaluated.id);
            for (a, b) in drawn.position_m.iter().zip(&evaluated.pupil_station_m) {
                assert!((a - b).abs() < 1e-12, "{drawn:?} vs {evaluated:?}");
            }
            let norm = drawn.optical_axis.iter().map(|v| v * v).sum::<f64>().sqrt();
            assert!((norm - 1.0).abs() < 1e-12);
            assert!(drawn.optical_axis[2] > 0.5, "cameras look up at the target");
            let half_fov = drawn.half_fov_deg.expect("frustum");
            assert!(half_fov > 1.0 && half_fov < 89.0);
        }
        // An off-axis pupil looks toward the convergence point.
        let outer = cameras
            .iter()
            .max_by(|a, b| {
                a.position_m[0]
                    .hypot(a.position_m[1])
                    .total_cmp(&b.position_m[0].hypot(b.position_m[1]))
            })
            .expect("cameras");
        let to_axis = -(outer.position_m[0] * outer.optical_axis[0]
            + outer.position_m[1] * outer.optical_axis[1]);
        assert!(to_axis > 0.0, "converging camera {outer:?}");
    }

    #[test]
    fn sampled_pose_spec_reproduces_the_sampled_pose() {
        let target = small_target();
        let volume = WorkVolumeShape::default();
        let stratum_pose = resolve_study_pose(
            &StudyPoseSpec::Stratum(PoseStratum {
                lateral_offset_fraction: 0.5,
                lateral_offset_direction_deg: 30.0,
                ..stratum(0.1, 12.0)
            }),
            &volume,
            &target,
        )
        .expect("fits");
        let sampled = stratum_pose.sampled.clone().expect("sampled");
        let again = resolve_study_pose(&StudyPoseSpec::Sampled(sampled), &volume, &target)
            .expect("sampled spec");
        assert_eq!(again, stratum_pose);
        let json = serde_json::to_value(StudyPoseSpec::Sampled(again.sampled.expect("record")))
            .expect("json");
        assert_eq!(json["kind"], "sampled");
        assert!(json["z_shift_m"].is_number() && json["stratum"]["tilt_deg"] == 12.0);
    }

    fn evaluate_table_pose(
        tilt_deg: f64,
        min_on_fraction: f64,
        display: &MaskDisplay,
    ) -> (GeometricMaskView, PoseStratum) {
        let s = stratum(0.1, tilt_deg);
        let setup = PoseEvalSetup::new(
            &flat_table_candidate(16, 3, 0.40, false, None),
            &small_target(),
            &StudySensorSelection::Generic(GenericSensorSpec {
                pupil_ring_radii_m: vec![0.0, 0.06],
                pupils_per_ring: 2,
                ..GenericSensorSpec::default()
            }),
            QuadratureSpec::coarse(),
            RadiosityConfig::default(),
        )
        .expect("setup");
        let pose = resolve_study_pose(
            &StudyPoseSpec::Stratum(s.clone()),
            &WorkVolumeShape::default(),
            setup.target(),
        )
        .expect("pose");
        let pt = setup.pose_transport(&pose);
        let policy = StudyPolicy::GeometricMask(SectorMaskParams {
            min_on_fraction,
            ..SectorMaskParams::default()
        });
        let eval = setup
            .evaluate(
                &pt,
                &PoseEvalOptions {
                    policy: &policy,
                    oracle_seeds: &[],
                    thresholds: &StudyThresholds::default(),
                    power: &StudyPowerModel::default(),
                    mask_display: display,
                },
            )
            .expect("evaluation");
        (eval.mask.geometric.expect("table"), s)
    }

    #[test]
    fn fallback_reenabled_cells_are_reported() {
        let (strict, _) = evaluate_table_pose(24.0, 0.0, &MaskDisplay::default());
        assert!(!strict.fallback_applied);
        assert!(strict.reenabled_by_fallback.iter().all(|r| !r));
        assert!(strict.on.iter().any(|on| !on), "tilted pose masks cells");

        let (lenient, _) = evaluate_table_pose(24.0, 0.95, &MaskDisplay::default());
        assert!(lenient.fallback_applied);
        let n_reenabled = lenient.reenabled_by_fallback.iter().filter(|r| **r).count();
        assert!(n_reenabled > 0);
        for (j, &reenabled) in lenient.reenabled_by_fallback.iter().enumerate() {
            let was_off = !strict.on[j];
            assert_eq!(reenabled, was_off && lenient.on[j], "cell {j}");
        }
    }

    #[test]
    fn footprint_selection_filters_the_displayed_points() {
        let display = |footprints| MaskDisplay {
            footprints,
            ..MaskDisplay::default()
        };
        let (grid, _) = evaluate_table_pose(12.0, 0.25, &display(FootprintSelection::OutlineGrid));
        let (centre, _) = evaluate_table_pose(12.0, 0.25, &display(FootprintSelection::Center));
        let (all, _) = evaluate_table_pose(12.0, 0.25, &display(FootprintSelection::All));
        assert!(!centre.footprints.is_empty());
        assert!(centre.footprints.len() <= 3, "at most one per camera");
        assert!(
            centre.footprints.iter().all(|f| f.sample_index == 4),
            "centre of 3 x 3"
        );
        assert!(grid.footprints.len() > centre.footprints.len());
        assert_eq!(all.footprint_grid, [3, 3]);
        assert!(all.footprints.iter().all(|f| !f.outline_m.is_empty()));
        assert_eq!(
            grid.on, all.on,
            "the decision does not depend on the display"
        );
    }

    #[test]
    fn sensor_volume_field_covers_the_working_volume() {
        let target = small_target();
        let field = sensor_volume_field(
            &SensorVolumeFieldInputs {
                design: &flat_table_candidate(8, 1, 0.30, false, None),
                target: &target,
                sensor: &StudySensorSelection::Generic(central_pupil()),
                volume: &WorkVolumeShape::default(),
                quadrature: QuadratureSpec::coarse(),
                radiosity: RadiosityConfig::default(),
            },
            &VolumeFieldSpec {
                voxel_dims: [4, 4, 3],
                axial_dims: [8, 6],
                xy_slice_dims: [6, 6],
                num_xy_slices: 2,
                ..VolumeFieldSpec::default()
            },
        )
        .expect("field");
        let [nx, ny, nz] = field.field.voxel_dims;
        assert_eq!(field.field.voxel_inside_shape.len(), nx * ny * nz);
        assert!(field.field.voxel_inside_shape.iter().any(|v| *v));
        assert!(field.field.volume_max_w_m2 > 0.0);
    }
}
