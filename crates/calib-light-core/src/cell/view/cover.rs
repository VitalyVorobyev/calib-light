//! Where a camera sees a printed point through the target's clear cover: the refracted ray from
//! the print leaves the cover's top face nearer the point's foot than the straight line does, and
//! the camera sees the point there. etendue's ground truth places every pattern point so
//! (`etendue-synth`'s `seen_through`, after calibration-rs's `TargetCover::exit_point`), and so
//! does the predictor: without it its marker pixels sat 2 px (median) off the rendered ones.

use nalgebra::Point3;

/// The point of the cover's top face (target frame: the print on `z = 0`, the top on
/// `z = thickness`) where the ray from the print point `[x, y, 0]` to `eye` leaves it, for a
/// cover of `index`. The print point itself when the eye is not above the cover.
pub fn exit_point(eye: &Point3<f64>, [x, y]: [f64; 2], index: f64, thickness: f64) -> Point3<f64> {
    let (dx, dy) = (eye.x - x, eye.y - y);
    let d = dx.hypot(dy);
    let above = eye.z - thickness;
    if above <= 0.0 || thickness <= 0.0 {
        return Point3::new(x, y, 0.0);
    }
    if d < 1e-15 {
        return Point3::new(x, y, thickness);
    }
    // s: the exit point's distance from the print point's foot toward the eye's; Snell's law
    // sin θ_air = n sin θ_glass, decreasing in s from ≥ 0 at s = 0 to ≤ 0 at s = d.
    let g = |s: f64| {
        let air = (d - s) / (d - s).hypot(above);
        let glass = s / s.hypot(thickness);
        air - index * glass
    };
    let (mut lo, mut hi) = (0.0, d);
    for _ in 0..80 {
        let mid = 0.5 * (lo + hi);
        if g(mid) > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let s = 0.5 * (lo + hi);
    Point3::new(x + dx / d * s, y + dy / d * s, thickness)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_point_straight_below_is_seen_above_itself_and_an_oblique_one_nearer_its_foot() {
        let eye = Point3::new(0.0, 0.0, 0.2);
        let q = exit_point(&eye, [0.0, 0.0], 1.5, 0.0016);
        assert!(q.x.abs() < 1e-15 && (q.z - 0.0016).abs() < 1e-15);
        // 0.1 m off: the straight line leaves the top 0.0016 · 0.1 / 0.2 = 0.8 mm along; the
        // refracted ray less, and Snell's law holds at the exit.
        let q = exit_point(&eye, [0.1, 0.0], 1.5, 0.0016);
        let s = 0.1 - q.x;
        assert!(s > 0.0 && s < 0.0008, "{s}");
        let sin_glass = s / s.hypot(0.0016);
        let sin_air = q.x / q.x.hypot(0.2 - 0.0016);
        assert!((sin_air - 1.5 * sin_glass).abs() < 1e-12);
        // No cover above the eye: the print point.
        assert_eq!(
            exit_point(&Point3::new(0.0, 0.0, 0.001), [0.1, 0.0], 1.5, 0.0016).z,
            0.0
        );
    }
}
