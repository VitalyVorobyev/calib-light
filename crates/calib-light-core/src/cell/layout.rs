//! The station's ring-grid target at another pitch: the e-reader shows any pattern, so the
//! marker pitch is a free choice. ringgrid's hex lattice (rows `1.5 p` apart, markers `√3 p`
//! apart along a row, every other row shifted by half of that, the long rows on the centre
//! line) over the same display area, the rings scaled with the pitch.

use super::view::CellTarget;

/// Marker centres of a hex lattice of pitch `pitch_m` within `|x| ≤ half[0]`, `|y| ≤ half[1]`
/// (m, target frame, centred).
pub fn hex_layout(pitch_m: f64, half: [f64; 2]) -> Vec<[f64; 2]> {
    let (dx, dy) = (3f64.sqrt() * pitch_m, 1.5 * pitch_m);
    // A margin for layouts given in single precision (the station's targets are).
    let eps = 1e-3 * pitch_m;
    let rows = ((half[1] + eps) / dy).floor() as i64;
    let mut out = Vec::new();
    for j in -rows..=rows {
        let shift = if j.rem_euclid(2) == 1 { 0.5 } else { 0.0 };
        let cols = ((half[0] + eps) / dx - shift).floor() as i64;
        for i in -cols - 1..=cols {
            let x = (i as f64 + shift) * dx;
            if x.abs() <= half[0] + eps {
                out.push([x, j as f64 * dy]);
            }
        }
    }
    out
}

/// `target` with its markers laid out again at `pitch_m` over the same area (the bounding box of
/// its markers) and its rings scaled by the ratio of the pitches.
pub fn with_pitch(target: &CellTarget, pitch_m: f64) -> CellTarget {
    let half = target.markers.iter().fold([0.0_f64; 2], |h, m| {
        [h[0].max(m[0].abs()), h[1].max(m[1].abs())]
    });
    let k = pitch_m / target.rings.pitch_m;
    let mut t = target.clone();
    t.rings.pitch_m = pitch_m;
    t.rings.inner_radius_m *= k;
    t.rings.outer_radius_m *= k;
    t.rings.ring_width_m *= k;
    t.markers = hex_layout(pitch_m, half);
    t
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_station_target_is_its_own_lattice() {
        // The station's board: pitch 3.992 mm, 33 rows, long rows of 19, 611 markers over
        // ±62.2 × ±95.8 mm.
        let p = 0.003992125984251969;
        let half = [9.0 * 3f64.sqrt() * p, 24.0 * p];
        let m = hex_layout(p, half);
        assert_eq!(m.len(), 611);
        let long = m.iter().filter(|q| q[1].abs() < 1e-12).count();
        assert_eq!(long, 19);
        // The same extent rounded to single precision, as the station's documents give it.
        let rounded = [f64::from(half[0] as f32), f64::from(half[1] as f32)];
        assert_eq!(hex_layout(p, rounded).len(), 611);
        // Twice the pitch: about a quarter of the markers.
        let n = hex_layout(2.0 * p, half).len();
        assert!((140..=170).contains(&n), "{n}");
    }
}
