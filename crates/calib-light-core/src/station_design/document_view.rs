//! A station document read for display: checked, its emitters as drawable profiles (the radiance
//! along each meridian, from the emitter's own taper), its cameras at their projection frames,
//! and the pattern each rig is shown as a raster of the print.

use nalgebra::Isometry3;
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use super::emitter::StationEmitter;
use super::export::{STATION_DOCUMENT_VERSION, StationDocument};
use super::rigs::DesignRig;
use crate::error::CoreError;
use crate::geometry::Pose3;
use crate::pattern::TargetPattern;

/// Samples along a revolved emitter's meridian in a drawing.
const MERIDIAN_SAMPLES: usize = 97;

/// An emitter as a drawing needs it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum EmitterDrawing {
    /// A surface of revolution about `+Z`: `samples` are `[r, z, relative radiance]` along its
    /// meridian, start to end (edge tapers and radial window included; 1 is the untapered
    /// radiance).
    Revolved {
        id: String,
        start_rz_m: [f64; 2],
        end_rz_m: [f64; 2],
        edge_taper_m: [f64; 2],
        radiance_w_m2_sr: f64,
        samples: Vec<[f64; 3]>,
    },
    /// A ring of LEDs: each one's position and unit aim (station frame).
    LedRing {
        id: String,
        emitter_radius_m: f64,
        leds: Vec<[[f64; 3]; 2]>,
    },
}

/// A camera as a drawing needs it: its projection frame and its intrinsics.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraDrawing {
    pub id: String,
    /// The projection frame (entrance pupil, OpenCV axes) in the station frame.
    pub station_se3_cam: Pose3,
    pub width_px: u32,
    pub height_px: u32,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub focus_distance_m: f64,
    pub housing_radius_m: f64,
    pub housing_length_m: f64,
}

/// The emitters of `doc` as drawings.
pub fn emitter_drawings(doc: &StationDocument) -> Vec<EmitterDrawing> {
    doc.station
        .emitters
        .iter()
        .map(|e| match e {
            StationEmitter::Revolved(r) => {
                let samples = (0..MERIDIAN_SAMPLES)
                    .map(|i| {
                        let s = i as f64 / (MERIDIAN_SAMPLES - 1) as f64;
                        let at = |k: usize| r.start_rz_m[k] + s * (r.end_rz_m[k] - r.start_rz_m[k]);
                        [at(0), at(1), r.taper(s)]
                    })
                    .collect();
                EmitterDrawing::Revolved {
                    id: r.id.clone(),
                    start_rz_m: r.start_rz_m,
                    end_rz_m: r.end_rz_m,
                    edge_taper_m: r.edge_taper_m,
                    radiance_w_m2_sr: r.radiance_w_m2_sr,
                    samples,
                }
            }
            StationEmitter::LedRing(l) => EmitterDrawing::LedRing {
                id: l.id.clone(),
                emitter_radius_m: l.emitter_radius_m,
                leds: (0..l.n_leds)
                    .map(|k| {
                        let (p, aim) = l.led_frame(k);
                        [[p.x, p.y, p.z], [aim.x, aim.y, aim.z]]
                    })
                    .collect(),
            },
        })
        .collect()
}

/// The cameras of `rig` at their projection frames in the station frame.
pub fn camera_drawings(rig: &DesignRig) -> Vec<CameraDrawing> {
    let world_se3_rig: Isometry3<f64> = rig.rig.world_se3_rig.to_isometry();
    rig.rig
        .cameras
        .iter()
        .map(|c| CameraDrawing {
            id: c.id.clone(),
            station_se3_cam: Pose3::from_isometry(
                &(world_se3_rig * c.cam_se3_rig.to_isometry().inverse()),
            ),
            width_px: c.width_px,
            height_px: c.height_px,
            fx: c.fx,
            fy: c.fy,
            cx: c.cx,
            cy: c.cy,
            focus_distance_m: c.focus_distance_m,
            housing_radius_m: c.housing_radius_m,
            housing_length_m: c.housing_length_m,
        })
        .collect()
}

/// Check what a display and the levels rely on.
///
/// # Errors
/// A version newer than this build reads, no light (neither emitters nor a cell), a non-finite
/// or negative radiance, a panel whose active area is empty or larger than its housing, or a
/// rig without cameras.
pub fn validate_document(doc: &StationDocument) -> Result<(), CoreError> {
    let bad = |m: String| Err(CoreError::InvalidConfig(m));
    if doc.version == 0 || doc.version > STATION_DOCUMENT_VERSION {
        return bad(format!(
            "station document version {} (this build reads 1 to {STATION_DOCUMENT_VERSION})",
            doc.version
        ));
    }
    if doc.station.emitters.is_empty() && doc.cell.is_none() {
        return bad("the station has no emitter and no cell".into());
    }
    for e in &doc.station.emitters {
        let ok = match e {
            StationEmitter::Revolved(r) => {
                r.radiance_w_m2_sr.is_finite()
                    && r.radiance_w_m2_sr >= 0.0
                    && r.start_rz_m
                        .iter()
                        .chain(&r.end_rz_m)
                        .all(|v| v.is_finite())
            }
            StationEmitter::LedRing(l) => {
                l.optical_power_w_per_led.is_finite() && l.radius_m.is_finite()
            }
        };
        if !ok {
            return bad("an emitter with a non-finite or negative output".into());
        }
    }
    let [w, h] = doc.panel.active_m;
    let [hw, hh] = doc.panel.housing_m;
    if !(w > 0.0 && h > 0.0 && w <= hw + 1e-9 && h <= hh + 1e-9) {
        return bad(format!(
            "panel active area {w} × {h} m does not fit its housing {hw} × {hh} m"
        ));
    }
    if let Some(r) = doc.rigs.iter().find(|r| r.rig.cameras.is_empty()) {
        return bad(format!("rig `{}` has no camera", r.id));
    }
    Ok(())
}

/// A grey raster of `pattern` over the active area `active_m` (row 0 at print-top, `y = −h/2`;
/// column 0 at print-left), `px_per_m` pixels per metre, 2 × 2 samples per pixel: 255 is white.
///
/// # Errors
/// A pattern that does not compile.
pub fn pattern_raster(
    pattern: &TargetPattern,
    active_m: [f64; 2],
    px_per_m: f64,
) -> Result<(Vec<u8>, u32, u32), CoreError> {
    let compiled = pattern.compile()?;
    let width = ((active_m[0] * px_per_m).round() as u32).max(1);
    let height = ((active_m[1] * px_per_m).round() as u32).max(1);
    let (sx, sy) = (
        active_m[0] / f64::from(width),
        active_m[1] / f64::from(height),
    );
    let gray: Vec<u8> = (0..width * height)
        .into_par_iter()
        .map(|k| {
            let (i, j) = (f64::from(k % width), f64::from(k / width));
            let mut sum = 0.0;
            for (dx, dy) in [(0.25, 0.25), (0.75, 0.25), (0.25, 0.75), (0.75, 0.75)] {
                let x = -0.5 * active_m[0] + (i + dx) * sx;
                let y = -0.5 * active_m[1] + (j + dy) * sy;
                sum += compiled.sample_white_fraction(x, y);
            }
            (sum * 0.25 * 255.0).round().clamp(0.0, 255.0) as u8
        })
        .collect();
    Ok((gray, width, height))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::station_design::panel::ring_grid_33x19;
    use crate::station_design::rigs::{RigKind, nominal_rig};
    use crate::station_design::{DisplayPanel, StationDesign, station_document};

    fn soft_table_document() -> StationDocument {
        let station = StationDesign::diffuser_table_tapered(0.09, 0.35, 0.0, [0.1, 0.1]);
        let rig = nominal_rig(RigKind::SixCamera);
        station_document(
            &station,
            &DisplayPanel::inkpad_lite_nominal(),
            &[rig],
            &[],
            Vec::new(),
            Vec::new(),
        )
    }

    #[test]
    fn a_soft_table_is_drawn_with_its_raised_cosine_edges() {
        let doc = soft_table_document();
        validate_document(&doc).unwrap();
        let drawings = emitter_drawings(&doc);
        let [EmitterDrawing::Revolved { samples, .. }] = drawings.as_slice() else {
            panic!("one revolved emitter");
        };
        assert_eq!(samples.len(), MERIDIAN_SAMPLES);
        let at = |r: f64| {
            samples
                .iter()
                .min_by(|a, b| (a[0] - r).abs().total_cmp(&(b[0] - r).abs()))
                .unwrap()[2]
        };
        // Dark at both edges, full from 190 to 250 mm, half way up the ramps' middles.
        assert!(at(0.09) < 1e-9 && at(0.35) < 1e-9);
        assert!((at(0.22) - 1.0).abs() < 1e-9);
        assert!((at(0.14) - 0.5).abs() < 0.03 && (at(0.30) - 0.5).abs() < 0.03);
    }

    #[test]
    fn cameras_are_drawn_at_their_pupils_and_bad_documents_are_refused() {
        let mut doc = soft_table_document();
        let cams = camera_drawings(&doc.rigs[0]);
        assert_eq!(cams.len(), 6);
        for c in &cams {
            // The pupils lie near the station plane and look up.
            let iso = c.station_se3_cam.to_isometry();
            assert!(iso.translation.vector.z.abs() < 0.05);
            assert!((iso.rotation * nalgebra::Vector3::z()).z > 0.5);
        }
        doc.version = STATION_DOCUMENT_VERSION + 1;
        assert!(validate_document(&doc).is_err());
        doc.version = 1;
        doc.station.emitters.clear();
        assert!(validate_document(&doc).is_err());
    }

    #[test]
    fn the_pattern_raster_is_the_print() {
        let (gray, w, h) = pattern_raster(&ring_grid_33x19(), [0.139, 0.2028], 2000.0).unwrap();
        assert_eq!((w, h), (278, 406));
        let dark = gray.iter().filter(|&&g| g < 128).count() as f64 / gray.len() as f64;
        // Rings and code bands cover a good part of the print, never all of it.
        assert!((0.1..0.6).contains(&dark), "dark share {dark}");
    }
}
