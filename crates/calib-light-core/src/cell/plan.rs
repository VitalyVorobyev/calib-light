//! A rig's pose plan as the light is judged over it: each pose's height and tilt, the working
//! range a rig's plan is cut to, and the yield by height (a far, blurred pose loses first).

use nalgebra::{Isometry3, Vector3};
use serde::{Deserialize, Serialize};

use super::etendue::EtendueStation;
use super::score::ScoredView;

/// Heights are grouped in bins of this (m) for the yield by height.
pub const HEIGHT_BIN_M: f64 = 0.025;

/// The target's height above the pupils' plane (m): its centre's station `z`.
pub fn height_m(station_se3_target: &Isometry3<f64>) -> f64 {
    station_se3_target.translation.z
}

/// The target's tilt from facing straight down (degrees).
pub fn tilt_deg(station_se3_target: &Isometry3<f64>) -> f64 {
    let n = station_se3_target.rotation * Vector3::z();
    (-n.z).clamp(-1.0, 1.0).acos().to_degrees()
}

/// Keep the poses (and their flanges) whose height lies in `[lo, hi]` (m, 5 mm of slack).
pub fn cut_to_heights(station: &mut EtendueStation, [lo, hi]: [f64; 2]) {
    let keep: Vec<bool> = station
        .poses
        .iter()
        .map(|p| (lo - 0.005..=hi + 0.005).contains(&height_m(p)))
        .collect();
    let mut k = keep.iter();
    station.poses.retain(|_| *k.next().unwrap_or(&false));
    if station.flanges.len() == keep.len() {
        let mut k = keep.iter();
        station.flanges.retain(|_| *k.next().unwrap_or(&false));
    }
}

/// The yield in one height bin.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct HeightYield {
    pub height_m: f64,
    pub whole: usize,
    pub expected_yield: f64,
}

/// The expected yield of `views` by height bin of their poses, lowest first.
pub fn yield_by_height(views: &[ScoredView], poses: &[Isometry3<f64>]) -> Vec<HeightYield> {
    let mut bins: Vec<(i64, usize, f64)> = Vec::new();
    for v in views {
        let Some(p) = poses.get(v.pose) else {
            continue;
        };
        let b = (height_m(p) / HEIGHT_BIN_M).round() as i64;
        let k = match bins.iter().position(|x| x.0 == b) {
            Some(k) => k,
            None => {
                bins.push((b, 0, 0.0));
                bins.len() - 1
            }
        };
        bins[k].1 += v.prediction.whole;
        bins[k].2 += v.prediction.expected_found;
    }
    bins.sort_by_key(|b| b.0);
    bins.into_iter()
        .filter(|b| b.1 > 0)
        .map(|(b, whole, found)| HeightYield {
            height_m: b as f64 * HEIGHT_BIN_M,
            whole,
            expected_yield: found / whole as f64,
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Translation3, UnitQuaternion};

    fn pose(z: f64, tilt_deg: f64) -> Isometry3<f64> {
        let down = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI);
        let tilt = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), tilt_deg.to_radians());
        Isometry3::from_parts(Translation3::new(0.0, 0.0, z), tilt * down)
    }

    #[test]
    fn heights_and_tilts() {
        let p = pose(0.125, 24.0);
        assert!((height_m(&p) - 0.125).abs() < 1e-12);
        assert!((tilt_deg(&p) - 24.0).abs() < 1e-9);
    }
}
