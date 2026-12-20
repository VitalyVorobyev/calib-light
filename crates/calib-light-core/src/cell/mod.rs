//! The cell objective: a calibration station's light judged on the light field, analytically,
//! in milliseconds per view (the book's *Cell objective* chapter).
//!
//! - [`document`]: the cell (an enclosure, discs, absorbers, lights), versioned.
//! - [`solve`]: the cell's light solved once per set-up (`etendue-radiometry`'s box radiosity).
//! - [`view`]: one camera at one target pose: levels, veil, blur, and per marker what
//!   [`marker`] derives (precision, bias, decodability).
//! - [`yield_model`]: the chance a marker is found (relative blur, clipping, veil step,
//!   obliquity), refitted on rendered arms.
//! - [`score`]: the aggregate over a working volume.
//! - [`etendue`]: an etendue station (scene, scenario, photometric document) read for it.
//! - [`validate`]: the predictor against etendue's rendered arms.
//! - [`search`]: the free light search on the validated objective ([`space`], [`minimise`]),
//!   finalists written as station documents ([`export`]).
//! - [`switching`]: lights switched per pose or camera where they would be seen mirrored.
//! - [`layout`]: the target at another marker pitch.
//! - [`plan`]: a pose plan's heights and tilts, cut to a rig's working range, yield by height.

pub mod clearance;
pub mod document;
pub mod etendue;
pub mod export;
pub mod glare;
pub mod glb;
pub mod layout;
pub mod light;
pub mod marker;
pub mod minimise;
pub mod plan;
pub mod score;
pub mod search;
pub mod solve;
pub mod space;
pub mod structure;
pub mod switching;
pub mod validate;
pub mod view;
pub mod yield_model;

pub use document::{
    CELL_DOCUMENT_VERSION, CellAbsorber, CellDisc, CellDocument, CellEnclosure, CellLight,
    EdgeTaper, EnclosureFace, EnclosureFaces, LightShape,
};
pub use etendue::{EtendueStation, import_station};
pub use marker::{MarkerImage, MarkerResult, RingGeometry};
pub use score::{CellScore, DEFAULT_KAPPA, ScoredView, predict_volume, score};
pub use solve::{SeenKind, SolveOptions, SolvedCell};
pub use view::{
    CellCamera, CellTarget, Exposure, MarkerPrediction, PrintModel, ViewOptions, ViewPrediction,
    predict_view,
};
