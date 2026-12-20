//! The centre shift a light field's structure at the marker's scale causes.
//!
//! ringgrid refines a centre by fitting the blurred printed pattern with paper and contrast
//! levels that are affine in the image (`ring::photometric_center`): a light that changes
//! linearly across a marker is absorbed, and so is any even (symmetric) change. What moves the
//! centre is the odd part of what is left, most of all the veil's structure: the cover mirrors
//! the cell into the camera, and the mirrored edges (a housing against bright walls, the
//! cameras' own dark fronts, a cove's lip) cross the markers, blurred by the camera's defocus of
//! that virtual image.
//!
//! With a template `I = B − ΔI · T(r)` and an added field `R` (after its affine part is
//! removed), the least-squares centre moves by
//!
//! ```text
//! δ = ∫∫ ΔI T′(r) û R r dr dφ / ∫∫ ΔI² T′² (û·x̂)² r dr dφ
//!   = Σ_e s_e w_e r_e ∮ R(r_e, φ) û dφ / (π ΔI Σ_e w_e r_e / (2 √π σ)),
//! ```
//!
//! `T′` being concentrated at the four ink edges `r_e` (sign `s_e`: ink starts, ends, starts,
//! ends), each a blurred step of σ; the inner two count half (the code band's sectors are paper
//! on half the angle). `R` is sampled on each edge circle.

use nalgebra::{Matrix2, Matrix3, Vector2, Vector3};

use super::marker::RingGeometry;

/// Angles sampled on each edge circle.
const ANGLES: usize = 12;

/// The ink edges' radii (m of target), signs and weights.
fn edges(rings: &RingGeometry) -> [(f64, f64); 4] {
    let h = 0.5 * rings.ring_width_m;
    [
        (rings.inner_radius_m - h, 1.0),
        (rings.inner_radius_m + h, -0.5),
        (rings.outer_radius_m - h, 0.5),
        (rings.outer_radius_m + h, -1.0),
    ]
}

/// The target offsets (m) at which [`structure_bias`] needs the field, edge by edge.
pub fn sample_offsets(rings: &RingGeometry) -> Vec<[f64; 2]> {
    edges(rings)
        .iter()
        .flat_map(|&(r, _)| {
            (0..ANGLES).map(move |k| {
                let a = std::f64::consts::TAU * k as f64 / ANGLES as f64;
                [r * a.cos(), r * a.sin()]
            })
        })
        .collect()
}

/// The centre shift (px) of a marker of `rings` with contrast `delta_dn` and blur `sigma_px`,
/// whose target offsets map to pixel offsets by `jac` (px per m), under an added field whose
/// values (DN) at [`sample_offsets`] are `values`.
pub fn structure_bias(
    rings: &RingGeometry,
    jac: &Matrix2<f64>,
    sigma_px: f64,
    delta_dn: f64,
    values: &[f64],
) -> [f64; 2] {
    let offsets = sample_offsets(rings);
    if delta_dn <= 0.0 || values.len() != offsets.len() {
        return [0.0, 0.0];
    }
    let px: Vec<Vector2<f64>> = offsets
        .iter()
        .map(|o| jac * Vector2::new(o[0], o[1]))
        .collect();
    // The affine part, by least squares, is what the fit absorbs.
    let mut ata = Matrix3::zeros();
    let mut atb = Vector3::zeros();
    for (p, v) in px.iter().zip(values) {
        let a = Vector3::new(1.0, p.x, p.y);
        ata += a * a.transpose();
        atb += a * *v;
    }
    let Some(coef) = ata.try_inverse().map(|m| m * atb) else {
        return [0.0, 0.0];
    };
    let sigma = sigma_px.max(0.3);
    let d_phi = std::f64::consts::TAU / ANGLES as f64;
    let (mut num, mut den) = (Vector2::zeros(), 0.0);
    for (e, &(_, sw)) in edges(rings).iter().enumerate() {
        let mut r_px = 0.0;
        for k in 0..ANGLES {
            let i = e * ANGLES + k;
            let p = px[i];
            let residual = values[i] - coef.dot(&Vector3::new(1.0, p.x, p.y));
            let r = p.norm();
            r_px += r / ANGLES as f64;
            if r > 0.0 {
                num += p / r * (sw * residual * r * d_phi);
            }
        }
        den += sw.abs() * r_px / (2.0 * std::f64::consts::PI.sqrt() * sigma);
    }
    den *= std::f64::consts::PI * delta_dn;
    if den <= 0.0 {
        return [0.0, 0.0];
    }
    [num.x / den, num.y / den]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rings() -> RingGeometry {
        let p = 0.004;
        RingGeometry {
            pitch_m: p,
            inner_radius_m: 0.4 * p,
            outer_radius_m: 0.6 * p,
            ring_width_m: 0.144 * p,
        }
    }

    #[test]
    fn affine_and_even_fields_move_nothing() {
        let r = rings();
        let jac = Matrix2::new(9000.0, 500.0, -300.0, 8500.0);
        let affine: Vec<f64> = sample_offsets(&r)
            .iter()
            .map(|o| 3.0 + 800.0 * o[0] - 200.0 * o[1])
            .collect();
        let b = structure_bias(&r, &jac, 1.5, 60.0, &affine);
        assert!(b[0].abs() < 1e-9 && b[1].abs() < 1e-9, "{b:?}");
        let even: Vec<f64> = sample_offsets(&r)
            .iter()
            .map(|o| 1e6 * (o[0] * o[0] + o[1] * o[1]))
            .collect();
        let b = structure_bias(&r, &(Matrix2::identity() * 9000.0), 1.5, 60.0, &even);
        assert!(b[0].abs() < 1e-9 && b[1].abs() < 1e-9, "{b:?}");
    }

    #[test]
    fn a_step_across_one_side_pulls_the_centre_toward_it() {
        let r = rings();
        // A veil 10 DN brighter beyond x = 0.5 pitch: it covers the outer edge on the +x side.
        let step: Vec<f64> = sample_offsets(&r)
            .iter()
            .map(|o| if o[0] > 0.002 { 10.0 } else { 0.0 })
            .collect();
        let b = structure_bias(&r, &(Matrix2::identity() * 9000.0), 1.5, 60.0, &step);
        assert!(b[0].abs() > 1e-3 && b[1].abs() < 1e-9, "{b:?}");
    }
}
