//! The exposure a view is predicted at: the camera's own, scaled, or chosen for the view.

use serde::{Deserialize, Serialize};

/// How a view's exposure is set.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Exposure {
    /// The camera's own exposure.
    AsGiven,
    /// The camera's exposure times `scale`.
    Scaled { scale: f64 },
    /// Chosen for the view (stop-and-shoot: the camera is still, so time is nearly free): the
    /// median paper level of the markers in view (the white ink and the veil, above black) at
    /// `white_dn` above black, lowered until no marker's paper level times the view's headroom
    /// clips (the peak veil included), and at most `max_ms`.
    Auto { white_dn: f64, max_ms: f64 },
}

/// The exposure ceiling the auto-exposure assumes by default (ms): the arm stands still for a
/// capture and settles for longer than this anyway; ambient light is to be cut by the cameras'
/// band-pass filter at the laser line (unmeasured: one frame with the station dark at this
/// exposure tells).
pub const DEFAULT_MAX_EXPOSURE_MS: f64 = 100.0;

/// The scale of the camera's exposure `camera_ms` that `rule` sets for a view whose markers'
/// paper levels (DN above black, white ink and veil, at the camera's exposure) are `paper`;
/// `top` is the highest level above black a marker may reach (full scale over the headroom).
/// Levels above black are linear in the exposure time until they clip.
pub fn exposure_scale(rule: Exposure, paper: &mut [f64], top: f64, camera_ms: f64) -> f64 {
    match rule {
        Exposure::AsGiven => 1.0,
        Exposure::Scaled { scale } => scale,
        Exposure::Auto { white_dn, max_ms } => {
            let peak = paper.iter().copied().fold(0.0, f64::max);
            paper.sort_by(f64::total_cmp);
            let level = if paper.is_empty() {
                0.0
            } else {
                paper[paper.len() / 2]
            };
            let mut k = max_ms / camera_ms.max(1e-9);
            if level > 0.0 {
                k = k.min(white_dn / level);
            }
            if peak > 0.0 {
                k = k.min(top / peak);
            }
            k.max(1e-6)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn auto_exposure_meets_the_target_unless_a_peak_or_the_ceiling_stops_it() {
        let auto = Exposure::Auto {
            white_dn: 200.0,
            max_ms: 100.0,
        };
        // Median 50 DN at 10 ms: four times longer.
        let mut paper = vec![40.0, 50.0, 60.0];
        assert!((exposure_scale(auto, &mut paper, 3000.0, 10.0) - 4.0).abs() < 1e-12);
        // A veil peak of 1500 DN: only twice.
        let mut paper = vec![40.0, 50.0, 1500.0];
        assert!((exposure_scale(auto, &mut paper, 3000.0, 10.0) - 2.0).abs() < 1e-12);
        // A dim view: the ceiling.
        let mut paper = vec![1.0, 2.0, 3.0];
        assert!((exposure_scale(auto, &mut paper, 3000.0, 10.0) - 10.0).abs() < 1e-12);
        assert_eq!(exposure_scale(Exposure::AsGiven, &mut paper, 1.0, 1.0), 1.0);
    }
}
