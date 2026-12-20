//! The cell objective: a calibration station's light judged on the light field, analytically,
//! in milliseconds per view (the book's *Cell objective* chapter).
//!
//! - [`document`]: the cell (an enclosure, discs, absorbers, lights), versioned.
//! - [`solve`]: the cell's light solved once per set-up (`etendue-radiometry`'s box radiosity).
//! - [`view`]: one camera at one target pose: levels, veil, blur, and per marker what
//!   [`marker`] derives (precision, bias, decodability).
//! - [`score`]: the aggregate over a working volume.
//! - [`etendue`]: an etendue station (scene, scenario, photometric document) read for it.
//! - [`validate`]: the predictor against etendue's rendered arms.
//! - [`search`]: a free search of the lights on the score.

pub mod document;
pub mod etendue;
pub mod glb;
pub mod light;
pub mod marker;
pub mod score;
pub mod solve;
pub mod structure;
pub mod validate;
pub mod view;

pub use document::{
    CELL_DOCUMENT_VERSION, CellAbsorber, CellDisc, CellDocument, CellEnclosure, CellLight,
    EdgeTaper, EnclosureFace, EnclosureFaces, LightShape,
};
pub use etendue::{EtendueStation, import_station};
pub use marker::{MarkerImage, MarkerResult, RingGeometry};
pub use score::{CellScore, DEFAULT_KAPPA, ScoredView, predict_volume, score};
pub use solve::{SeenKind, SolveOptions, SolvedCell};
pub use view::{CellCamera, CellTarget, PrintModel, ViewOptions, ViewPrediction, predict_view};
