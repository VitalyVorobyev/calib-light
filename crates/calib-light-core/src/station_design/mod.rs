//! Design of one static light station for several upward-looking camera rigs, each in its own
//! working range, and the display target (`docs/station_design_report.md`).
//!
//! The station is a set of emitters in the station frame (`+Z` up, table plane `z = 0`, the rig's
//! pupil centroid at the origin). For a target pose and a camera the model gives the radiance of
//! the display: the ink's diffuse image under the cover and the mirror image of the station in
//! the cover ([`light_map`]). The image renderer and the detectors turn that into the study's
//! objective (`calib-light-eval`); [`export`] writes a station as a document that an independent
//! renderer can check.

pub mod annulus_lights;
pub mod candidates;
pub mod design;
pub mod document_levels;
pub mod document_view;
pub mod emitter;
pub mod export;
pub mod gates;
pub mod laser;
pub mod light_map;
pub mod mirror;
pub mod panel;
pub mod polarization;
pub mod poses;
pub mod profile;
pub mod rigs;
pub mod sensors;

pub use annulus_lights::{AnnulusLight, annulus_lights};
pub use candidates::{HEAD_RADIUS_M, candidate_stations, panel_variants, wavelength_variants};
pub use design::{StationDesign, StationFamily, wire_grid_film};
pub use document_levels::{
    CameraLevels, LEVELS_NODE_STEP_M, PoseLevels, RigLevels, document_levels,
};
pub use document_view::{
    CameraDrawing, EmitterDrawing, camera_drawings, emitter_drawings, pattern_raster,
    validate_document,
};
pub use emitter::{LedRingEmitter, RevolvedEmitter, StationEmitter, scene_radiance_along};
pub use export::{
    FrameExposure, NamedPoseLevels, ProbeLevels, STATION_DOCUMENT_VERSION, StationDocument,
    StationFrame, StationPower, station_document,
};
pub use gates::{
    MIN_CLEARANCE_M, MIN_DIRECT_MARGIN_DEG, StationGates, direct_view_margin_deg, evaluate_gates,
    half_diagonal_fov_rad, housing_clearance_m,
};
pub use laser::{LaserFrameLevels, LaserFrameSpec, laser_frame_levels};
pub use light_map::{
    LightMapOptions, PointRadiance, StationViewMap, ViewLevels, probe_point, station_irradiance,
    station_view_map,
};
pub use mirror::{fixed_sector_pattern, mirror_hit_radii_m};
pub use panel::{
    CoverCoupling, CoverFinish, DisplayPanel, PanelCover, SpecularLayer, feature_radius_m,
    ring_grid_16x10, ring_grid_25x15, ring_grid_33x19,
};
pub use polarization::{FilmPair, SOURCE_AXIS};
pub use poses::{
    DesignPose, LATERAL_LIMIT_RADIUS_M, PoseGroup, WorkingRange, range_poses, real_envelope_rig3,
    real_envelope_rig6,
};
pub use profile::{AzimuthSectors, RadialWindow};
pub use rigs::{DesignRig, NamedPattern, RigKind, nominal_rig, prepare_imported_rig};
pub use sensors::{SensorSpec, StudySensors};
