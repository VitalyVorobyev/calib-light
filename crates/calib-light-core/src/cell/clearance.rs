//! How close a set-up's lights come to what the robot carries: the target plate and the
//! flange, over every capture. The predictor has no kinematics, so the arm's last links are a
//! capsule behind the flange ([`super::space::KeepOut`], which also keeps the lights out of it);
//! these distances are reported so that a light in the arm's way shows.

use nalgebra::{Isometry3, Point3};
use serde::{Deserialize, Serialize};

use super::document::CellDocument;
use super::etendue::EtendueStation;
use super::glare::emitter_points;

/// The least distances (m) from any emitter point to the target plate and to the robot
/// flange over the captures (infinite without a robot).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Clearance {
    pub plate_m: f64,
    pub flange_m: f64,
}

/// The target plate's half-extent (target frame): the markers' box widened by a pitch.
fn plate(station: &EtendueStation) -> [f64; 4] {
    let (lo, hi) =
        station
            .target
            .markers
            .iter()
            .fold(([f64::MAX; 2], [f64::MIN; 2]), |(lo, hi), m| {
                (
                    [lo[0].min(m[0]), lo[1].min(m[1])],
                    [hi[0].max(m[0]), hi[1].max(m[1])],
                )
            });
    let pad = station.target.rings.pitch_m;
    [lo[0] - pad, lo[1] - pad, hi[0] + pad, hi[1] + pad]
}

fn to_plate(p: &Point3<f64>, pose: &Isometry3<f64>, [x0, y0, x1, y1]: [f64; 4]) -> f64 {
    let q = pose.inverse_transform_point(p);
    let (dx, dy) = (q.x.clamp(x0, x1) - q.x, q.y.clamp(y0, y1) - q.y);
    (dx * dx + dy * dy + q.z * q.z).sqrt()
}

/// `cell`'s lights against `station`'s plate and flange over its captures.
pub fn clearance(cell: &CellDocument, station: &EtendueStation) -> Clearance {
    let points = emitter_points(cell);
    let extent = plate(station);
    let least =
        |f: &dyn Fn(&Point3<f64>) -> f64| points.iter().map(f).fold(f64::INFINITY, f64::min);
    Clearance {
        plate_m: least(&|p| {
            station
                .poses
                .iter()
                .map(|pose| to_plate(p, pose, extent))
                .fold(f64::INFINITY, f64::min)
        }),
        flange_m: least(&|p| {
            station
                .flanges
                .iter()
                .map(|f| (p.coords - f.translation.vector).norm())
                .fold(f64::INFINITY, f64::min)
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_point_over_the_plate_is_its_height_away() {
        let pose = Isometry3::translation(0.0, 0.0, 0.2);
        let extent = [-0.05, -0.05, 0.05, 0.05];
        assert!((to_plate(&Point3::new(0.01, 0.0, 0.3), &pose, extent) - 0.1).abs() < 1e-12);
        let off = to_plate(&Point3::new(0.08, 0.0, 0.2), &pose, extent);
        assert!((off - 0.03).abs() < 1e-12);
    }
}
