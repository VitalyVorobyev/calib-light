//! Crossed linear polarisers on a station: a film on the light and an analyser on each lens.
//!
//! The source film lies in the table plane with its pass axis along station `+X`, so it absorbs
//! along `+Y`; like a wire grid, it passes the field perpendicular to its absorbing axis, so a
//! ray of direction `k` leaves polarised along `k × Y`. Each analyser lies across its camera's
//! optical axis and absorbs along the projection of `+X`. Two things limit the extinction of the
//! glare beyond the films themselves: skew rays (the two absorbing axes are not perpendicular as
//! seen along an oblique ray), and the cover, which reflects the `s` and `p` components with
//! different Fresnel amplitudes away from normal incidence and so turns the polarisation.
//!
//! The amplitudes are `etendue-radiometry`'s; the films and the field's turning stay here until
//! the leaf has polarised reflection (etendue ADR 0013, C3).

use etendue_radiometry::fresnel_amplitudes_sp;
use nalgebra::Vector3;

/// Pass axis of the source film in the station frame.
pub const SOURCE_AXIS: [f64; 3] = [1.0, 0.0, 0.0];

/// Fresnel amplitude coefficients `(r_s, r_p)` of an air–dielectric face: `etendue-radiometry`'s
/// `fresnel_amplitudes_sp` (Hecht's convention, `p` along `s × k` for each ray, so `r_s = −r_p`
/// at normal incidence and both keep the field's direction in space). Light from air on a denser
/// face is never totally reflected; the fallback only guards an index below one.
fn fresnel_amplitudes(cos_i: f64, ior: f64) -> (f64, f64) {
    let [rs, rp] = fresnel_amplitudes_sp(cos_i, ior.max(1.0)).unwrap_or([-1.0, 1.0]);
    (rs, rp)
}

/// Unit field a film absorbing along `absorbing` passes on a ray of unit direction `k`:
/// `k × absorbing` (any transverse vector when the ray runs along the absorbing axis).
fn passed_field(absorbing: &Vector3<f64>, k: &Vector3<f64>) -> Vector3<f64> {
    let t = k.cross(absorbing);
    if t.norm() > 1e-9 {
        t.normalize()
    } else {
        let alt = if k.x.abs() < 0.9 {
            Vector3::x()
        } else {
            Vector3::y()
        };
        k.cross(&alt).normalize()
    }
}

/// Field reflected by a face of normal `normal` (unit, toward the light) for an incident unit
/// field `e_in` on a ray of direction `k_in` (toward the face).
fn reflect_field(
    e_in: &Vector3<f64>,
    k_in: &Vector3<f64>,
    normal: &Vector3<f64>,
    ior: f64,
) -> Vector3<f64> {
    let cos_i = (-k_in.dot(normal)).clamp(0.0, 1.0);
    let (rs, rp) = fresnel_amplitudes(cos_i, ior);
    let k_out = k_in - normal * (2.0 * k_in.dot(normal));
    let s = k_in.cross(normal);
    if s.norm() < 1e-9 {
        // Normal incidence: every direction is `s`.
        return e_in * rs;
    }
    let s = s.normalize();
    let p_in = s.cross(k_in);
    let p_out = s.cross(&k_out);
    s * (rs * e_in.dot(&s)) + p_out * (rp * e_in.dot(&p_in))
}

/// Film transmittances along and across the pass axis: `(k₁, k₂)` of source and analyser.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FilmPair {
    pub source: (f64, f64),
    pub analyzer: (f64, f64),
}

impl FilmPair {
    /// Reflectance of a face for unpolarised source light of direction `k_in` (toward the face),
    /// seen by a camera of optical axis `camera_axis` whose analyser is crossed to the source film
    /// (it absorbs along the projection of [`SOURCE_AXIS`] onto its plane). Without films this is
    /// `(R_s + R_p) / 2`.
    pub fn specular_reflectance(
        &self,
        k_in: &Vector3<f64>,
        normal: &Vector3<f64>,
        ior: f64,
        camera_axis: &Vector3<f64>,
    ) -> f64 {
        let source_axis = Vector3::from(SOURCE_AXIS);
        let k_out = k_in - normal * (2.0 * k_in.dot(normal));
        let e_pass = passed_field(&Vector3::z().cross(&source_axis), k_in);
        let e_block = k_in.cross(&e_pass);
        let analyzer_absorbing = source_axis - camera_axis * source_axis.dot(camera_axis);
        let b_pass = passed_field(&analyzer_absorbing, &k_out);
        let b_block = k_out.cross(&b_pass);
        let through = |e: &Vector3<f64>| {
            let r = reflect_field(e, k_in, normal, ior);
            self.analyzer.0 * r.dot(&b_pass).powi(2) + self.analyzer.1 * r.dot(&b_block).powi(2)
        };
        0.5 * (self.source.0 * through(&e_pass) + self.source.1 * through(&e_block))
    }

    /// Transmission of the pair for light that a scatterer depolarises by the fraction
    /// `depolarization` (the rest keeps the source film's polarisation and meets the analyser
    /// crossed).
    pub fn diffuse_transmission(&self, depolarization: f64) -> f64 {
        let d = depolarization.clamp(0.0, 1.0);
        let (k1s, k2s) = self.source;
        let (k1c, k2c) = self.analyzer;
        let unpolarized = 0.5 * (k1s + k2s) * 0.5 * (k1c + k2c);
        let kept = 0.5 * (k1s * k2c + k2s * k1c);
        d * unpolarized + (1.0 - d) * kept
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const IDEAL: FilmPair = FilmPair {
        source: (1.0, 0.0),
        analyzer: (1.0, 0.0),
    };
    const NO_FILMS: FilmPair = FilmPair {
        source: (1.0, 1.0),
        analyzer: (1.0, 1.0),
    };

    fn ray(theta_deg: f64, azimuth_deg: f64) -> Vector3<f64> {
        let (st, ct) = theta_deg.to_radians().sin_cos();
        let (sa, ca) = azimuth_deg.to_radians().sin_cos();
        // Travelling upward onto a face whose normal points down.
        Vector3::new(st * ca, st * sa, ct)
    }

    #[test]
    fn without_films_the_reflectance_is_the_unpolarised_fresnel_value() {
        let normal = Vector3::new(0.0, 0.0, -1.0);
        for (theta, az) in [(0.0, 0.0), (30.0, 20.0), (55.0, 70.0)] {
            let k = ray(theta, az);
            let (rs, rp) = fresnel_amplitudes(k.z, 1.5);
            let r = NO_FILMS.specular_reflectance(&k, &normal, 1.5, &Vector3::z());
            assert!(
                (r - 0.5 * (rs * rs + rp * rp)).abs() < 1e-12,
                "{theta} {az}"
            );
        }
    }

    #[test]
    fn ideal_crossed_films_extinguish_the_glare_in_the_principal_planes_only() {
        let normal = Vector3::new(0.0, 0.0, -1.0);
        let axis = Vector3::z();
        // Normal incidence and incidence in the plane of the source axis or across it: pure s
        // or pure p, nothing is turned.
        for k in [ray(0.0, 0.0), ray(40.0, 0.0), ray(40.0, 90.0)] {
            assert!(IDEAL.specular_reflectance(&k, &normal, 1.5, &axis) < 1e-12);
        }
        // At 45° azimuth, camera along the mirror ray: the source passes `k × Y`, the analyser
        // `k' × X`; both have s and p components `(c, 1) / (√2 N)` with `N² = c² + s²/2`, so the
        // amplitude is `(c² |r_s| − |r_p|) / (2 N²)` per unit polarised light, and half of its
        // square per unit unpolarised light. Skew and Fresnel turning partly cancel.
        let k = ray(40.0, 45.0);
        let k_out = Vector3::new(k.x, k.y, -k.z);
        let (rs, rp) = fresnel_amplitudes(k.z, 1.5);
        let leak = IDEAL.specular_reflectance(&k, &normal, 1.5, &k_out);
        let c2 = k.z * k.z;
        let n2 = c2 + 0.5 * (1.0 - c2);
        let expected = 0.5 * ((c2 * rs.abs() - rp.abs()) / (2.0 * n2)).powi(2);
        assert!((leak / expected - 1.0).abs() < 1e-9, "{leak} vs {expected}");
        assert!(leak / (0.5 * (rs * rs + rp * rp)) < 0.12);
    }

    #[test]
    fn diffuse_transmission_of_ideal_and_absent_films() {
        assert!((IDEAL.diffuse_transmission(1.0) - 0.25).abs() < 1e-12);
        assert!(IDEAL.diffuse_transmission(0.0).abs() < 1e-12);
        assert!((NO_FILMS.diffuse_transmission(0.3) - 1.0).abs() < 1e-12);
    }
}
