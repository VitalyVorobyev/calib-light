//! A station as a stack of uniform flat annular emitters: the only light-table shape etendue's
//! scene documents know (`LightShape::Annulus`, a Lambertian ring of uniform radiance given by
//! its total power).

use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

use super::design::StationDesign;
use super::emitter::StationEmitter;

/// Width (m) of the rings a tapered edge is cut into.
const TAPER_RING_M: f64 = 0.005;

/// A flat ring in the plane `z = z_m`, centred on the station axis, emitting toward `+Z` as a
/// Lambertian emitter of uniform radiance `power_w / (π · area)`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AnnulusLight {
    pub z_m: f64,
    pub inner_radius_m: f64,
    pub outer_radius_m: f64,
    /// Emitted radiant flux (W).
    pub power_w: f64,
}

/// `station` (drive included) as concentric uniform rings, a tapered edge as a staircase of
/// 5 mm rings. `None` when the station is not a set of upward-facing flat tables without
/// polarisers: a wall, a cone, discrete LEDs, sector patterns and crossed films have no such
/// form.
pub fn annulus_lights(station: &StationDesign) -> Option<Vec<AnnulusLight>> {
    if station.polarizers.is_some() {
        return None;
    }
    let mut out = Vec::new();
    for emitter in &station.emitters {
        let StationEmitter::Revolved(e) = emitter else {
            return None;
        };
        // A sector pattern is not a ring; a radial window is only written for curved surfaces.
        if e.sectors.is_some() || e.radial_window.is_some() {
            return None;
        }
        let ([r0, z0], [r1, z1]) = (e.start_rz_m, e.end_rz_m);
        // Flat, and written inside-out (which is what emits upward).
        if (z1 - z0).abs() > 1e-9 || r1 <= r0 {
            return None;
        }
        let len = r1 - r0;
        let mut cuts = vec![r0];
        let ramp = |from: f64, width: f64, cuts: &mut Vec<f64>| {
            let n = (width / TAPER_RING_M).ceil() as usize;
            for i in 1..=n {
                cuts.push(from + width * i as f64 / n as f64);
            }
        };
        let [t0, t1] = [e.edge_taper_m[0].min(len), e.edge_taper_m[1].min(len)];
        ramp(r0, t0, &mut cuts);
        if r1 - t1 > r0 + t0 + 1e-9 {
            cuts.push(r1 - t1);
            ramp(r1 - t1, t1, &mut cuts);
        } else if t0 <= 0.0 && t1 > 0.0 {
            ramp(r0, len, &mut cuts);
        }
        if *cuts.last().expect("not empty") < r1 - 1e-9 {
            cuts.push(r1);
        }
        for pair in cuts.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            // Mean radiance over the ring's area (midpoint rule on 16 sub-rings).
            let (mut flux, mut area) = (0.0, 0.0);
            for k in 0..16 {
                let r = a + (b - a) * (f64::from(k) + 0.5) / 16.0;
                let da = 2.0 * PI * r * (b - a) / 16.0;
                flux += PI * e.radiance_w_m2_sr * station.drive * e.taper((r - r0) / len) * da;
                area += da;
            }
            if area > 0.0 && flux > 0.0 {
                out.push(AnnulusLight {
                    z_m: z0,
                    inner_radius_m: a,
                    outer_radius_m: b,
                    power_w: flux,
                });
            }
        }
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::station_design::wire_grid_film;

    #[test]
    fn a_hard_edged_table_is_one_ring_of_its_flux() {
        let mut station = StationDesign::diffuser_table(0.1, 0.3, 0.0, 0.0);
        station.drive = 2.5;
        let rings = annulus_lights(&station).unwrap();
        assert_eq!(rings.len(), 1);
        let expected = PI * 2.5 * PI * (0.3_f64.powi(2) - 0.1_f64.powi(2));
        assert!((rings[0].power_w / expected - 1.0).abs() < 1e-12);
        assert_eq!(
            (rings[0].inner_radius_m, rings[0].outer_radius_m),
            (0.1, 0.3)
        );
    }

    #[test]
    fn a_soft_edged_table_is_a_staircase_that_keeps_the_flux() {
        let station = StationDesign::diffuser_table(0.09, 0.25, 0.0, 0.05);
        let rings = annulus_lights(&station).unwrap();
        // Ten 5 mm rings per edge and the flat middle.
        assert_eq!(rings.len(), 21);
        assert!(
            rings
                .windows(2)
                .all(|w| (w[0].outer_radius_m - w[1].inner_radius_m).abs() < 1e-12)
        );
        let total: f64 = rings.iter().map(|r| r.power_w).sum();
        assert!((total / station.emitted_flux_w() - 1.0).abs() < 1e-3);
        // Radiance rises from the edge to the middle.
        let radiance = |r: &AnnulusLight| {
            r.power_w / (PI * PI * (r.outer_radius_m.powi(2) - r.inner_radius_m.powi(2)))
        };
        assert!(radiance(&rings[0]) < 0.05 && (radiance(&rings[10]) - 1.0).abs() < 1e-9);
    }

    #[test]
    fn walls_rings_and_films_have_no_annulus_form() {
        assert!(annulus_lights(&StationDesign::diffuser_canopy(0.125, 0.35, 0.1)).is_none());
        assert!(annulus_lights(&StationDesign::direct_ring(0.2, 24, 0.15, 60.0)).is_none());
        let filmed =
            StationDesign::diffuser_table(0.1, 0.3, 0.0, 0.0).cross_polarized(wire_grid_film());
        assert!(annulus_lights(&filmed).is_none());
    }
}
