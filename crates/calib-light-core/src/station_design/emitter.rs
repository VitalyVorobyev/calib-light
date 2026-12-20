//! Emitters of a static light station, in the station frame (`+Z` up, table plane `z = 0`, rig on
//! the axis).
//!
//! Two primitives cover every family of the station-design study:
//!
//! - [`RevolvedEmitter`]: a Lambertian surface of revolution about the station axis whose meridian
//!   is one straight segment (a flat annulus, a cone, a cylindrical wall). It stands for a back-lit
//!   diffuser sheet and, as an approximation, for an evenly lit diffuse reflector.
//! - [`LedRingEmitter`]: a ring of bare or lensed LEDs, each a small disc with a cosine-power beam.
//!
//! Both answer the two questions the target model asks: the irradiance they put on a surface
//! element, and the radiance seen along a ray (the mirror image in a glossy cover).
//!
//! The formulas are `etendue-radiometry`'s where it has them: a flat upward ring with raised-cosine
//! edges (its irradiance on an element of any orientation and its emitted flux, in closed form),
//! the raised-cosine ramp, and the LEDs' cosine-power beam. A cone, a wall, a radial window, a
//! sector pattern or edge ramps that overlap keep the quadrature below until the leaf has a
//! revolved emitter with a profile (etendue ADR 0013, C6).

use std::f64::consts::{PI, TAU};

use etendue_radiometry::{
    cosine_power_exponent, cosine_power_intensity, cosine_power_irradiance, raised_cosine_ramp,
    tapered_annulus_area, tapered_annulus_irradiance_at,
};
use nalgebra::{Point3, Vector3};
use serde::{Deserialize, Serialize};

use super::profile::{AzimuthSectors, RadialWindow};

/// Smallest ray parameter (m) accepted as a hit.
const RAY_EPS_M: f64 = 1e-6;
/// Meridian step (m) of the irradiance quadrature.
const QUAD_STEP_M: f64 = 0.008;
/// Azimuth nodes of the irradiance quadrature.
const QUAD_AZIMUTHS: usize = 120;

/// Lambertian surface of revolution with a straight meridian from `start_rz_m` to `end_rz_m`
/// (`[r, z]`, metres). It emits from the side on the left of the meridian direction: an annulus
/// written inside-out emits upward, a wall written bottom-up emits toward the axis.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RevolvedEmitter {
    pub id: String,
    pub start_rz_m: [f64; 2],
    pub end_rz_m: [f64; 2],
    /// Radiance of the untapered surface at unit drive (W m⁻² sr⁻¹).
    pub radiance_w_m2_sr: f64,
    /// Lengths (m) along the meridian, at its start and its end, over which the radiance rises
    /// from zero as a raised cosine. `0` is a hard edge.
    #[serde(default)]
    pub edge_taper_m: [f64; 2],
    /// Fraction of the LED optical power that leaves the surface (diffuser cavity or reflector
    /// throughput).
    #[serde(default = "default_efficiency")]
    pub optical_efficiency: f64,
    /// Window in horizontal radius multiplying the radiance (the segments of a curved surface
    /// share one).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub radial_window: Option<RadialWindow>,
    /// Fixed pattern of azimuthal sectors multiplying the radiance.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sectors: Option<AzimuthSectors>,
}

fn default_efficiency() -> f64 {
    0.5
}

impl RevolvedEmitter {
    fn delta(&self) -> (f64, f64, f64) {
        let dr = self.end_rz_m[0] - self.start_rz_m[0];
        let dz = self.end_rz_m[1] - self.start_rz_m[1];
        (dr, dz, dr.hypot(dz))
    }

    /// Meridian length (m).
    pub fn meridian_length_m(&self) -> f64 {
        self.delta().2
    }

    /// Relative radiance `0..=1` at meridian parameter `s ∈ [0, 1]`, all azimuths: the edge taper
    /// and the radial window.
    pub fn taper(&self, s: f64) -> f64 {
        let len = self.meridian_length_m();
        let window = self.radial_window.map_or(1.0, |w| {
            w.factor(self.start_rz_m[0] + s * (self.end_rz_m[0] - self.start_rz_m[0]))
        });
        window
            * raised_cosine_ramp(s * len, self.edge_taper_m[0])
            * raised_cosine_ramp((1.0 - s) * len, self.edge_taper_m[1])
    }

    /// The ring as `etendue-radiometry` takes it, `([inner, outer], z, [w_in, w_out])`: flat,
    /// written inside-out (emitting upward), no radial window or sector pattern, and edge ramps
    /// that do not overlap. `None` for every other surface.
    fn flat_ring(&self) -> Option<([f64; 2], f64, [f64; 2])> {
        let ([r0, z0], [r1, z1]) = (self.start_rz_m, self.end_rz_m);
        let taper = self.edge_taper_m.map(|t| t.max(0.0));
        let flat = z0 == z1 && r1 > r0 && r0 >= 0.0;
        let plain = self.radial_window.is_none() && self.sectors.is_none();
        (flat && plain && taper[0] + taper[1] <= r1 - r0).then_some(([r0, r1], z0, taper))
    }

    /// Relative radiance of the sector pattern at azimuth `phi` (`1` without one).
    pub fn sector_factor(&self, phi: f64) -> f64 {
        self.sectors.as_ref().map_or(1.0, |s| s.factor(phi))
    }

    /// Azimuth nodes of the irradiance quadrature: finer with a sector pattern.
    fn azimuth_nodes(&self) -> usize {
        self.sectors
            .as_ref()
            .map_or(QUAD_AZIMUTHS, |s| QUAD_AZIMUTHS.max(16 * s.on.len()))
    }

    /// Radiant flux (W) leaving the surface at unit drive: `π ∫ L dA` (a flat ring:
    /// `etendue-radiometry`'s `tapered_annulus_area`).
    pub fn emitted_flux_w(&self) -> f64 {
        if let Some(([a, b], _, taper)) = self.flat_ring() {
            return PI * self.radiance_w_m2_sr * tapered_annulus_area(a, b, taper);
        }
        let (dr, _, len) = self.delta();
        let n = ((len / 0.001).ceil() as usize).max(8);
        let area_weighted: f64 = (0..n)
            .map(|i| {
                let s = (i as f64 + 0.5) / n as f64;
                self.taper(s) * (self.start_rz_m[0] + s * dr).max(0.0)
            })
            .sum::<f64>()
            * (len / n as f64)
            * TAU;
        let sectors = self
            .sectors
            .as_ref()
            .map_or(1.0, AzimuthSectors::mean_factor);
        PI * self.radiance_w_m2_sr * area_weighted * sectors
    }

    /// Radiance (W m⁻² sr⁻¹) seen from `origin` along the unit direction `dir`, with the distance
    /// to the nearest hit (0 on the back of the surface); `None` when the ray misses it.
    pub fn radiance_along(&self, origin: &Point3<f64>, dir: &Vector3<f64>) -> Option<(f64, f64)> {
        let (dr, dz, len) = self.delta();
        if len <= 0.0 {
            return None;
        }
        let [r0, z0] = self.start_rz_m;
        let mut best: Option<(f64, f64)> = None;
        let mut consider = |t: f64| {
            if t <= RAY_EPS_M || best.is_some_and(|(_, tb)| tb <= t) {
                return;
            }
            let p = origin + dir * t;
            let r = p.x.hypot(p.y);
            let s = if dz.abs() > dr.abs() {
                (p.z - z0) / dz
            } else {
                (r - r0) / dr
            };
            if !(0.0..=1.0).contains(&s) || r < 1e-9 {
                return;
            }
            let normal = Vector3::new(-dz * p.x / r, -dz * p.y / r, dr) / len;
            // The back of the surface is opaque and dark.
            let radiance = if normal.dot(dir) < 0.0 {
                self.radiance_w_m2_sr * self.taper(s) * self.sector_factor(p.y.atan2(p.x))
            } else {
                0.0
            };
            best = Some((radiance, t));
        };
        if dz == 0.0 {
            if dir.z != 0.0 {
                consider((z0 - origin.z) / dir.z);
            }
        } else {
            // Radius of the surface at the ray's height: r = a + b t.
            let a = r0 + dr * (origin.z - z0) / dz;
            let b = dr * dir.z / dz;
            let qa = dir.x * dir.x + dir.y * dir.y - b * b;
            let qb = 2.0 * (origin.x * dir.x + origin.y * dir.y - a * b);
            let qc = origin.x * origin.x + origin.y * origin.y - a * a;
            if qa.abs() < 1e-14 {
                if qb != 0.0 {
                    let t = -qc / qb;
                    if a + b * t >= 0.0 {
                        consider(t);
                    }
                }
            } else {
                let disc = qb * qb - 4.0 * qa * qc;
                if disc >= 0.0 {
                    let sq = disc.sqrt();
                    for t in [(-qb - sq) / (2.0 * qa), (-qb + sq) / (2.0 * qa)] {
                        if a + b * t >= 0.0 {
                            consider(t);
                        }
                    }
                }
            }
        }
        best
    }

    /// Irradiance (W m⁻²) on a surface element at `p` with unit normal `n`, at unit drive (a flat
    /// ring: `etendue-radiometry`'s exact `tapered_annulus_irradiance_at`, the part below the
    /// element's horizon cut off).
    pub fn irradiance_at(&self, p: &Point3<f64>, n: &Vector3<f64>) -> f64 {
        if let Some(([a, b], z, taper)) = self.flat_ring() {
            let local = Point3::new(p.x, p.y, p.z - z);
            return tapered_annulus_irradiance_at(self.radiance_w_m2_sr, a, b, taper, &local, n);
        }
        let (dr, dz, len) = self.delta();
        if len <= 0.0 {
            return 0.0;
        }
        let ns = ((len / QUAD_STEP_M).ceil() as usize).max(6);
        let n_phi = self.azimuth_nodes();
        let mut sum = 0.0;
        for i in 0..ns {
            let s = (i as f64 + 0.5) / ns as f64;
            let r = self.start_rz_m[0] + s * dr;
            let weight = self.taper(s) * r;
            if weight <= 0.0 {
                continue;
            }
            let z = self.start_rz_m[1] + s * dz;
            for k in 0..n_phi {
                let phi = TAU * (k as f64 + 0.5) / n_phi as f64;
                let sector = self.sector_factor(phi);
                if sector <= 0.0 {
                    continue;
                }
                let (sp, cp) = phi.sin_cos();
                let q = Point3::new(r * cp, r * sp, z);
                let normal = Vector3::new(-dz * cp, -dz * sp, dr) / len;
                let v = p - q;
                let d2 = v.norm_squared();
                let cos_q = normal.dot(&v);
                let cos_p = -n.dot(&v);
                if cos_q > 0.0 && cos_p > 0.0 && d2 > 1e-12 {
                    sum += sector * weight * cos_q * cos_p / (d2 * d2);
                }
            }
        }
        self.radiance_w_m2_sr * sum * (len / ns as f64) * (TAU / n_phi as f64)
    }

    /// Smallest distance (m) from a point at radius `r` and height `z` to the surface.
    pub fn distance_to_rz(&self, r: f64, z: f64) -> f64 {
        let (dr, dz, len) = self.delta();
        let s = if len > 0.0 {
            (((r - self.start_rz_m[0]) * dr + (z - self.start_rz_m[1]) * dz) / (len * len))
                .clamp(0.0, 1.0)
        } else {
            0.0
        };
        (r - self.start_rz_m[0] - s * dr).hypot(z - self.start_rz_m[1] - s * dz)
    }
}

/// Ring of identical LEDs at radius `radius_m` and height `z_m`, LED `k` at azimuth
/// `phase_deg + 360° k / n_leds`, each aimed toward the axis at `aim_elevation_deg` above the
/// horizontal with a cosine-power beam of full width `fwhm_deg` at half maximum
/// (`etendue-radiometry`'s, the width held to 1° … 179.9°).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LedRingEmitter {
    pub id: String,
    pub radius_m: f64,
    pub z_m: f64,
    pub n_leds: usize,
    #[serde(default)]
    pub phase_deg: f64,
    pub aim_elevation_deg: f64,
    pub fwhm_deg: f64,
    /// Optical power per LED at unit drive (W).
    pub optical_power_w_per_led: f64,
    /// Radius (m) of the emitting disc (die, lens or local diffuser).
    pub emitter_radius_m: f64,
}

impl LedRingEmitter {
    fn beam_exponent(&self) -> f64 {
        cosine_power_exponent(self.fwhm_deg.to_radians())
    }

    /// Position and unit aim of LED `k`.
    pub fn led_frame(&self, k: usize) -> (Point3<f64>, Vector3<f64>) {
        let phi = self.phase_deg.to_radians() + TAU * k as f64 / self.n_leds.max(1) as f64;
        let (sp, cp) = phi.sin_cos();
        let (se, ce) = self.aim_elevation_deg.to_radians().sin_cos();
        (
            Point3::new(self.radius_m * cp, self.radius_m * sp, self.z_m),
            Vector3::new(-ce * cp, -ce * sp, se),
        )
    }

    /// Radiant intensity (W sr⁻¹) at `cos_theta` from the aim.
    fn intensity(&self, cos_theta: f64) -> f64 {
        cosine_power_intensity(
            self.optical_power_w_per_led,
            self.beam_exponent(),
            cos_theta,
        )
    }

    /// Radiant flux (W) of the whole ring at unit drive.
    pub fn emitted_flux_w(&self) -> f64 {
        self.optical_power_w_per_led * self.n_leds as f64
    }

    /// Irradiance (W m⁻²) at `p` with unit normal `n`.
    pub fn irradiance_at(&self, p: &Point3<f64>, n: &Vector3<f64>) -> f64 {
        let m = self.beam_exponent();
        (0..self.n_leds)
            .map(|k| {
                let (q, aim) = self.led_frame(k);
                cosine_power_irradiance(self.optical_power_w_per_led, m, &q, &aim, p, n)
            })
            .sum()
    }

    /// Radiance along a ray: the LED discs, each with the radiance its intensity implies.
    pub fn radiance_along(&self, origin: &Point3<f64>, dir: &Vector3<f64>) -> Option<(f64, f64)> {
        let area = PI * self.emitter_radius_m * self.emitter_radius_m;
        let mut best: Option<(f64, f64)> = None;
        for k in 0..self.n_leds {
            let (q, aim) = self.led_frame(k);
            let denom = aim.dot(dir);
            if denom >= 0.0 {
                continue;
            }
            let t = aim.dot(&(q - origin)) / denom;
            if t <= RAY_EPS_M || best.is_some_and(|(_, tb)| tb <= t) {
                continue;
            }
            if ((origin + dir * t) - q).norm() <= self.emitter_radius_m {
                let cos_theta = -denom;
                best = Some((self.intensity(cos_theta) / (area * cos_theta), t));
            }
        }
        best
    }
}

/// One emitter of a station.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum StationEmitter {
    Revolved(RevolvedEmitter),
    LedRing(LedRingEmitter),
}

impl StationEmitter {
    pub fn id(&self) -> &str {
        match self {
            Self::Revolved(e) => &e.id,
            Self::LedRing(e) => &e.id,
        }
    }

    /// See [`RevolvedEmitter::irradiance_at`].
    pub fn irradiance_at(&self, p: &Point3<f64>, n: &Vector3<f64>) -> f64 {
        match self {
            Self::Revolved(e) => e.irradiance_at(p, n),
            Self::LedRing(e) => e.irradiance_at(p, n),
        }
    }

    /// See [`RevolvedEmitter::radiance_along`].
    pub fn radiance_along(&self, origin: &Point3<f64>, dir: &Vector3<f64>) -> Option<(f64, f64)> {
        match self {
            Self::Revolved(e) => e.radiance_along(origin, dir),
            Self::LedRing(e) => e.radiance_along(origin, dir),
        }
    }

    /// Radiant flux (W) leaving the emitter at unit drive.
    pub fn emitted_flux_w(&self) -> f64 {
        match self {
            Self::Revolved(e) => e.emitted_flux_w(),
            Self::LedRing(e) => e.emitted_flux_w(),
        }
    }

    /// LED optical power (W) behind the emitter at unit drive.
    pub fn led_optical_power_w(&self) -> f64 {
        match self {
            Self::Revolved(e) => e.emitted_flux_w() / e.optical_efficiency.clamp(0.01, 1.0),
            Self::LedRing(e) => e.emitted_flux_w(),
        }
    }
}

/// Radiance of the nearest emitter along a ray (0 when the ray leaves the station).
pub fn scene_radiance_along(
    emitters: &[StationEmitter],
    origin: &Point3<f64>,
    dir: &Vector3<f64>,
) -> f64 {
    emitters
        .iter()
        .filter_map(|e| e.radiance_along(origin, dir))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map_or(0.0, |(l, _)| l)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn annulus(a: f64, b: f64) -> RevolvedEmitter {
        RevolvedEmitter {
            id: "table".into(),
            start_rz_m: [a, 0.0],
            end_rz_m: [b, 0.0],
            radiance_w_m2_sr: 2.0,
            edge_taper_m: [0.0, 0.0],
            optical_efficiency: 0.5,
            radial_window: None,
            sectors: None,
        }
    }

    #[test]
    fn annulus_on_axis_irradiance_matches_the_closed_form() {
        let (a, b) = (0.125, 0.350);
        let table = annulus(a, b);
        for h in [0.05, 0.15, 0.30] {
            let e = table.irradiance_at(&Point3::new(0.0, 0.0, h), &Vector3::new(0.0, 0.0, -1.0));
            let exact = PI * 2.0 * (b * b / (b * b + h * h) - a * a / (a * a + h * h));
            assert!((e / exact - 1.0).abs() < 2e-3, "h {h}: {e} vs {exact}");
        }
    }

    #[test]
    fn cylinder_wall_irradiance_on_axis_matches_the_closed_form() {
        // Wall of radius R from z = 0 to H seen by a downward-facing element on the axis at
        // height h > H: E = π L (sin²θ₀ − sin²θ₁), θ measured from the downward normal.
        let (r, h_wall, h) = (0.3, 0.2, 0.3);
        let wall = RevolvedEmitter {
            id: "wall".into(),
            start_rz_m: [r, 0.0],
            end_rz_m: [r, h_wall],
            radiance_w_m2_sr: 1.0,
            edge_taper_m: [0.0, 0.0],
            optical_efficiency: 0.5,
            radial_window: None,
            sectors: None,
        };
        let e = wall.irradiance_at(&Point3::new(0.0, 0.0, h), &Vector3::new(0.0, 0.0, -1.0));
        let sin2 = |dz: f64| r * r / (r * r + dz * dz);
        let exact = PI * (sin2(h - h_wall) - sin2(h));
        assert!((e / exact - 1.0).abs() < 3e-3, "{e} vs {exact}");
    }

    #[test]
    fn flux_of_a_hard_annulus_is_pi_l_area() {
        let table = annulus(0.1, 0.3);
        let exact = PI * 2.0 * PI * (0.09 - 0.01);
        assert!((table.emitted_flux_w() / exact - 1.0).abs() < 1e-6);
        let mut soft = table.clone();
        soft.edge_taper_m = [0.05, 0.05];
        assert!(soft.emitted_flux_w() < table.emitted_flux_w());
        assert!((soft.taper(0.5) - 1.0).abs() < 1e-12 && soft.taper(0.0) < 1e-12);
    }

    #[test]
    fn rays_see_only_the_emitting_side_and_the_meridian_extent() {
        let table = annulus(0.1, 0.3);
        let down = Vector3::new(0.0, 0.0, -1.0);
        let hit = table.radiance_along(&Point3::new(0.2, 0.0, 0.1), &down);
        assert_eq!(hit.map(|h| h.0), Some(2.0));
        assert!((hit.unwrap().1 - 0.1).abs() < 1e-12);
        assert!(
            table
                .radiance_along(&Point3::new(0.05, 0.0, 0.1), &down)
                .is_none()
        );
        let back = table.radiance_along(&Point3::new(0.2, 0.0, -0.1), &-down);
        assert_eq!(back.map(|h| h.0), Some(0.0));
        // A cone rising outward emits toward the axis and upward.
        let cone = RevolvedEmitter {
            start_rz_m: [0.2, 0.0],
            end_rz_m: [0.3, 0.1],
            ..annulus(0.0, 0.0)
        };
        let out = Vector3::new(1.0, 0.0, 0.0);
        let (l, t) = cone
            .radiance_along(&Point3::new(0.0, 0.0, 0.05), &out)
            .unwrap();
        assert!((t - 0.25).abs() < 1e-9 && l == 2.0);
        // From outside the back of the near wall hides the lit far wall.
        let (l, t) = cone
            .radiance_along(&Point3::new(0.5, 0.0, 0.05), &-out)
            .unwrap();
        assert!(l == 0.0 && (t - 0.25).abs() < 1e-9);
        assert!((cone.distance_to_rz(0.25, 0.05)).abs() < 1e-12);
    }

    #[test]
    fn led_ring_far_field_matches_the_point_source_law() {
        let ring = LedRingEmitter {
            id: "ring".into(),
            radius_m: 0.2,
            z_m: 0.0,
            n_leds: 1,
            phase_deg: 0.0,
            aim_elevation_deg: 90.0,
            fwhm_deg: 120.0,
            optical_power_w_per_led: 1.0,
            emitter_radius_m: 0.002,
        };
        // Lambertian LED (FWHM 120°, m = 1): I₀ = Φ/π; straight above at 0.5 m.
        let p = Point3::new(0.2, 0.0, 0.5);
        let e = ring.irradiance_at(&p, &Vector3::new(0.0, 0.0, -1.0));
        assert!((e - 1.0 / PI / 0.25).abs() < 1e-9);
        // Its disc has the radiance I₀ / area.
        let (l, _) = ring
            .radiance_along(&p, &Vector3::new(0.0, 0.0, -1.0))
            .unwrap();
        assert!((l - 1.0 / PI / (PI * 4e-6)).abs() / l < 1e-9);
    }
}
