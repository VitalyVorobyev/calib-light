//! Glare found from the emitters' mirror images: whether the target's cover mirrors an
//! emitter into the camera over the pattern. Added here.
//!
//! The per-marker check of [`super::view`] traces a mirrored ray from each marker; a small
//! emitter (an LED, a narrow panel) can have its image fall between the markers and pass
//! unseen, and a shift of a few millimetres then puts it on one. This check is exact for points:
//! each LED, and points spread over each flat emitter, are reflected in the cover's plane, and
//! the camera's line of sight to the image is met with the plane. An image inside the pattern,
//! widened by a margin, on the side the emitter shines toward, is glare.

use nalgebra::{Isometry3, Point3, Vector3};

use super::light::Source;
use super::solve::SolvedCell;

/// Points of a flat emitter, light frame.
fn flat_points(shape: &etendue_radiometry::EmitterShape) -> Vec<Point3<f64>> {
    use etendue_radiometry::EmitterShape;
    match shape {
        EmitterShape::Rectangle { size_m } => {
            let mut pts = Vec::with_capacity(25);
            for i in 0..5 {
                for j in 0..5 {
                    let (a, b) = (i as f64 / 4.0 - 0.5, j as f64 / 4.0 - 0.5);
                    pts.push(Point3::new(a * size_m[0], b * size_m[1], 0.0));
                }
            }
            pts
        }
        EmitterShape::Annulus {
            inner_m, outer_m, ..
        } => {
            let mut pts = Vec::with_capacity(72);
            for r in [*inner_m, 0.5 * (inner_m + outer_m), *outer_m] {
                for k in 0..24 {
                    let a = std::f64::consts::TAU * k as f64 / 24.0;
                    pts.push(Point3::new(r * a.cos(), r * a.sin(), 0.0));
                }
            }
            pts
        }
        _ => Vec::new(),
    }
}

/// Whether an emitter's mirror image is seen from `eye` over the pattern: the cover's top at
/// `station_se3_target · (0, 0, thickness)` with normal `station_se3_target · z`, the pattern
/// the target-frame rectangle `extent = [x0, y0, x1, y1]` widened by `margin`.
pub fn mirrored_into_pattern(
    cell: &SolvedCell,
    eye: &Point3<f64>,
    station_se3_target: &Isometry3<f64>,
    thickness: f64,
    extent: [f64; 4],
    margin: f64,
) -> bool {
    let n = station_se3_target.rotation * Vector3::z();
    let top = station_se3_target * Point3::new(0.0, 0.0, thickness);
    let [x0, y0, x1, y1] = extent;
    let height = |p: &Point3<f64>| (p - top).dot(&n);
    if height(eye) <= 0.0 {
        return false;
    }
    // The point on the cover the camera sees `p`'s image at, if `p` shines toward it along
    // `shines` (a unit vector test on the direction from `p` to that point).
    let seen = |p: &Point3<f64>, shines: &dyn Fn(&Vector3<f64>) -> bool| {
        let h = height(p);
        if h <= 0.0 {
            return false;
        }
        let image = p - n * (2.0 * h);
        let d = image - eye;
        let denom = d.dot(&n);
        if denom.abs() < 1e-12 {
            return false;
        }
        let t = (top - eye).dot(&n) / denom;
        if !(0.0..=1.0).contains(&t) {
            return false;
        }
        let hit = eye + d * t;
        let local = station_se3_target.inverse_transform_point(&hit);
        let inside = local.x >= x0 - margin
            && local.x <= x1 + margin
            && local.y >= y0 - margin
            && local.y <= y1 + margin;
        inside && shines(&(hit - p).normalize())
    };
    cell.sources().any(|s| match s {
        Source::Leds(leds) => leds
            .iter()
            .any(|l| seen(&l.position, &|dir| l.axis.dot(dir) > 1e-6)),
        Source::Flat(e) => {
            let normal = e.world_se3_light.rotation * Vector3::z();
            flat_points(&e.shape)
                .iter()
                .any(|q| seen(&(e.world_se3_light * q), &|dir| normal.dot(dir) > 1e-6))
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cell::document::{CellDocument, CellLight, LightShape};
    use crate::cell::solve::SolveOptions;
    use crate::geometry::Pose3;

    fn cell_with_led_ring(radius_m: f64) -> SolvedCell {
        let mut doc = CellDocument::empty("ring");
        doc.lights.push(CellLight {
            id: "ring".into(),
            station_se3_light: Pose3::identity(),
            power_w: 1.0,
            optical_efficiency: 1.0,
            shape: LightShape::LedRing {
                radius_m,
                count: 12,
                aim_elevation_deg: 60.0,
                fwhm_deg: 120.0,
                phase_deg: 0.0,
                emitter_radius_m: 0.0025,
            },
        });
        SolvedCell::new(&doc, SolveOptions { divisions: 4 }).unwrap()
    }

    #[test]
    fn an_led_is_glare_where_its_image_lands_on_the_pattern() {
        // A target 0.2 m above the eye, facing down, a 0.1 m pattern: the eye sees the cover
        // mirror the plane z = 0 out to about the pattern's half-width doubled.
        let target = Isometry3::from_parts(
            nalgebra::Translation3::new(0.0, 0.0, 0.2),
            nalgebra::UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI),
        );
        let eye = Point3::origin();
        let extent = [-0.05, -0.05, 0.05, 0.05];
        assert!(mirrored_into_pattern(
            &cell_with_led_ring(0.08),
            &eye,
            &target,
            0.0,
            extent,
            0.0
        ));
        assert!(!mirrored_into_pattern(
            &cell_with_led_ring(0.3),
            &eye,
            &target,
            0.0,
            extent,
            0.0
        ));
        // The margin catches an image just outside.
        let edge = cell_with_led_ring(0.12);
        assert!(!mirrored_into_pattern(
            &edge, &eye, &target, 0.0, extent, 0.0
        ));
        assert!(mirrored_into_pattern(
            &edge, &eye, &target, 0.0, extent, 0.01
        ));
    }
}
