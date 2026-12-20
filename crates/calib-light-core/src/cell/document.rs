//! The cell document: what stands around a calibration station and lights it, in the station
//! frame (`+Z` up, origin at the rig's entrance-pupil centroid).
//!
//! The vocabulary is etendue-scene's where it has one (`enclosures`, `lights` with `power_w` and
//! an `annulus` or `area` shape, `faces` that are `open` or `matte`), so etendue can read a cell
//! later; enum tags are `kind`, as every CalibLight document's (AGENTS.md, invariant 7). What
//! etendue-scene holds as meshes (a housing, a dark disc, a robot) is here what the light model
//! can use of them: a horizontal disc (its top face) or a lumped absorber (an area and a
//! reflectance).

use serde::{Deserialize, Serialize};

use crate::error::CoreError;
use crate::geometry::Pose3;

/// Version of [`CellDocument`].
pub const CELL_DOCUMENT_VERSION: u32 = 1;

/// Mid-power LED wall-plug efficiency at 405 nm (optical / electrical), as the station design.
pub const DEFAULT_WALL_PLUG_EFFICIENCY: f64 = 0.35;

fn default_version() -> u32 {
    CELL_DOCUMENT_VERSION
}

fn default_wpe() -> f64 {
    DEFAULT_WALL_PLUG_EFFICIENCY
}

fn default_wavelength() -> f64 {
    405.0
}

fn one() -> f64 {
    1.0
}

/// A cell: an optional enclosure, discs and absorbers in it, and its lights.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CellDocument {
    #[serde(default = "default_version")]
    pub version: u32,
    #[serde(default)]
    pub id: String,
    /// The box around the station (etendue-scene's enclosure); none: an open room that returns
    /// nothing.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub enclosure: Option<CellEnclosure>,
    /// Horizontal matte discs facing up: a dark disc on the floor, the top of the sensor's
    /// housing, the lens fronts.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub discs: Vec<CellDisc>,
    /// What else stands in the enclosure (a robot, a pedestal), as an area and a reflectance.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub absorbers: Vec<CellAbsorber>,
    #[serde(default)]
    pub lights: Vec<CellLight>,
    /// LED wall-plug efficiency (optical / electrical) at the working wavelength.
    #[serde(default = "default_wpe")]
    pub wall_plug_efficiency: f64,
    /// The working wavelength (nm): the lights' power is radiometric at it.
    #[serde(default = "default_wavelength")]
    pub wavelength_nm: f64,
}

/// A rectangular box of matte faces (etendue-scene's `EnclosureSpec`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CellEnclosure {
    /// Its frame: the origin at the centre of the floor's inner surface, `+Z` to the ceiling.
    pub station_se3_enclosure: Pose3,
    /// Interior `[x, y, z]` (m).
    pub size_m: [f64; 3],
    /// Reflectance of every face not named in `faces`, in `[0, 1)`.
    pub reflectance: f64,
    #[serde(default, skip_serializing_if = "EnclosureFaces::is_default")]
    pub faces: EnclosureFaces,
}

/// Faces that differ from the enclosure's reflectance (etendue-scene's `EnclosureFaces`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct EnclosureFaces {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub x_min: Option<EnclosureFace>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub x_max: Option<EnclosureFace>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub y_min: Option<EnclosureFace>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub y_max: Option<EnclosureFace>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub floor: Option<EnclosureFace>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ceiling: Option<EnclosureFace>,
}

impl EnclosureFaces {
    fn is_default(&self) -> bool {
        *self == Self::default()
    }

    /// The six in `etendue_radiometry::BoxFace::ALL`'s order.
    pub fn in_order(&self) -> [Option<EnclosureFace>; 6] {
        [
            self.x_min,
            self.x_max,
            self.y_min,
            self.y_max,
            self.floor,
            self.ceiling,
        ]
    }
}

/// One face of an enclosure.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum EnclosureFace {
    /// No surface: light leaves through it.
    Open,
    /// A matte surface of its own reflectance.
    Matte { reflectance: f64 },
}

impl CellEnclosure {
    /// Each face's reflectance in `BoxFace::ALL`'s order; `None` for an open face.
    pub fn face_reflectances(&self) -> [Option<f64>; 6] {
        self.faces.in_order().map(|face| match face {
            None => Some(self.reflectance),
            Some(EnclosureFace::Matte { reflectance }) => Some(reflectance),
            Some(EnclosureFace::Open) => None,
        })
    }
}

/// A horizontal matte disc facing `+Z`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CellDisc {
    #[serde(default)]
    pub id: String,
    /// Its centre in the station frame (m).
    pub centre_m: [f64; 3],
    pub radius_m: f64,
    pub reflectance: f64,
}

/// A lumped absorber: surfaces that take light from the enclosure's walls and return
/// `reflectance` of it (a robot arm, a pedestal), placed nowhere in particular.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CellAbsorber {
    #[serde(default)]
    pub id: String,
    pub area_m2: f64,
    pub reflectance: f64,
}

/// A light: its pose, its radiant power and its shape (etendue-scene's `LightSpec`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CellLight {
    #[serde(default)]
    pub id: String,
    /// The light's frame: a flat light lies in its `z = 0` plane and emits toward `+Z`.
    pub station_se3_light: Pose3,
    /// Radiant power leaving the light (W) at the working wavelength.
    pub power_w: f64,
    /// Share of the LEDs' optical power that leaves the light (a diffuser's throughput), for
    /// the electrical power; `1` for bare LEDs and strips.
    #[serde(default = "one")]
    pub optical_efficiency: f64,
    pub shape: LightShape,
}

/// The raised-cosine ramps of an annulus's edges (etendue-scene's `EdgeTaper`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct EdgeTaper {
    pub inner_width_m: f64,
    pub outer_width_m: f64,
}

/// A light's shape.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum LightShape {
    /// A flat Lambertian ring about the light's `+Z` (a back-lit diffuser table).
    Annulus {
        inner_radius_m: f64,
        outer_radius_m: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        edge_taper: Option<EdgeTaper>,
    },
    /// A flat Lambertian rectangle, one-sided (a panel, an LED strip).
    Area { size_m: [f64; 2] },
    /// `count` LEDs with a cosine-power beam on a circle of `radius_m` about the light's `+Z`,
    /// in its `z = 0` plane, each aimed toward the axis `aim_elevation_deg` above that plane;
    /// LED `k` at azimuth `phase_deg + 360 k / count`. `power_w` is the ring's.
    LedRing {
        radius_m: f64,
        count: usize,
        aim_elevation_deg: f64,
        fwhm_deg: f64,
        #[serde(default)]
        phase_deg: f64,
        /// Radius of each LED's emitting disc (m), for its mirror image in a cover.
        #[serde(default = "default_led_radius")]
        emitter_radius_m: f64,
    },
}

fn default_led_radius() -> f64 {
    0.0025
}

impl CellDocument {
    /// An open room with no lights.
    pub fn empty(id: &str) -> Self {
        Self {
            version: CELL_DOCUMENT_VERSION,
            id: id.into(),
            enclosure: None,
            discs: Vec::new(),
            absorbers: Vec::new(),
            lights: Vec::new(),
            wall_plug_efficiency: DEFAULT_WALL_PLUG_EFFICIENCY,
            wavelength_nm: default_wavelength(),
        }
    }

    /// The lights' total radiant power (W).
    pub fn radiant_power_w(&self) -> f64 {
        self.lights.iter().map(|l| l.power_w).sum()
    }

    /// The electrical power (W): each light's radiant power over its optical efficiency, over
    /// the wall-plug efficiency.
    pub fn electrical_power_w(&self) -> f64 {
        let eta = self.wall_plug_efficiency.clamp(0.01, 1.0);
        self.lights
            .iter()
            .map(|l| l.power_w / l.optical_efficiency.clamp(0.01, 1.0))
            .sum::<f64>()
            / eta
    }

    /// Checks sizes, reflectances and powers.
    ///
    /// # Errors
    /// [`CoreError::InvalidConfig`] naming the first bad value.
    pub fn validate(&self) -> Result<(), CoreError> {
        let bad = |what: String| Err(CoreError::InvalidConfig(format!("cell: {what}")));
        let reflectance = |r: f64| (0.0..1.0).contains(&r);
        if self.version > CELL_DOCUMENT_VERSION {
            return bad(format!("version {} is newer than this build", self.version));
        }
        if let Some(e) = &self.enclosure {
            if !e.size_m.iter().all(|s| s.is_finite() && *s > 0.0) {
                return bad("the enclosure's size must be positive".into());
            }
            if !e
                .face_reflectances()
                .iter()
                .flatten()
                .all(|r| reflectance(*r))
            {
                return bad("an enclosure reflectance is outside [0, 1)".into());
            }
        }
        for d in &self.discs {
            if !(d.radius_m > 0.0 && reflectance(d.reflectance)) {
                return bad(format!(
                    "disc `{}` needs a radius > 0 and ρ in [0, 1)",
                    d.id
                ));
            }
        }
        for a in &self.absorbers {
            if !(a.area_m2 >= 0.0 && reflectance(a.reflectance)) {
                return bad(format!(
                    "absorber `{}` needs an area ≥ 0 and ρ in [0, 1)",
                    a.id
                ));
            }
        }
        for l in &self.lights {
            if !(l.power_w.is_finite() && l.power_w >= 0.0) {
                return bad(format!("light `{}` needs a power ≥ 0", l.id));
            }
            let ok = match &l.shape {
                LightShape::Annulus {
                    inner_radius_m,
                    outer_radius_m,
                    ..
                } => *inner_radius_m >= 0.0 && outer_radius_m > inner_radius_m,
                LightShape::Area { size_m } => size_m.iter().all(|s| *s > 0.0),
                LightShape::LedRing {
                    count, fwhm_deg, ..
                } => *count > 0 && *fwhm_deg > 0.0,
            };
            if !ok {
                return bad(format!("light `{}` has an invalid shape", l.id));
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trips_and_reads_a_minimal_document() {
        let minimal: CellDocument = serde_json::from_str(r#"{"lights": []}"#).unwrap();
        assert_eq!(minimal.version, CELL_DOCUMENT_VERSION);
        assert_eq!(minimal.wall_plug_efficiency, DEFAULT_WALL_PLUG_EFFICIENCY);
        let mut doc = CellDocument::empty("white_cell");
        doc.enclosure = Some(CellEnclosure {
            station_se3_enclosure: Pose3::identity(),
            size_m: [1.0, 1.0, 1.0],
            reflectance: 0.9,
            faces: EnclosureFaces {
                ceiling: Some(EnclosureFace::Open),
                ..EnclosureFaces::default()
            },
        });
        doc.lights.push(CellLight {
            id: "strip".into(),
            station_se3_light: Pose3::identity(),
            power_w: 2.0,
            optical_efficiency: 1.0,
            shape: LightShape::Area {
                size_m: [0.01, 0.8],
            },
        });
        let json = serde_json::to_string(&doc).unwrap();
        assert!(json.contains(r#""kind":"area""#) && json.contains(r#""kind":"open""#));
        assert_eq!(serde_json::from_str::<CellDocument>(&json).unwrap(), doc);
        doc.validate().unwrap();
        let faces = doc.enclosure.as_ref().unwrap().face_reflectances();
        assert_eq!(faces[4], Some(0.9));
        assert_eq!(faces[5], None);
        assert!((doc.electrical_power_w() - 2.0 / 0.35).abs() < 1e-12);
    }
}
