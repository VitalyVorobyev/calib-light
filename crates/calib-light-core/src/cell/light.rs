//! A cell's lights as `etendue-radiometry` takes them: the flat ones (an annulus, a rectangle) as
//! the leaf's [`Emitter`], whose irradiance on a tilted element and relative radiance are its
//! closed forms; an LED ring as points with the leaf's cosine-power beam.

use std::f64::consts::{PI, TAU};

use etendue_radiometry::{
    Emitter, EmitterShape, cosine_power_exponent, cosine_power_intensity, cosine_power_irradiance,
    fresnel_reflectance, tapered_annulus_radiance,
};
use nalgebra::{Isometry3, Point3, Vector3};

use super::document::{CellLight, LightShape};

/// One LED of a ring.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Led {
    pub position: Point3<f64>,
    /// Unit aim.
    pub axis: Vector3<f64>,
    pub power_w: f64,
    pub exponent: f64,
    pub radius_m: f64,
}

impl Led {
    /// Radiance of its emitting disc seen along `-dir` from `p`'s side (W m⁻² sr⁻¹): its
    /// intensity toward the viewer over the disc's projected area.
    fn radiance_toward(&self, toward: &Vector3<f64>) -> f64 {
        let cos = self.axis.dot(toward);
        if cos <= 1e-6 {
            return 0.0;
        }
        let intensity = cosine_power_intensity(self.power_w, self.exponent, cos);
        intensity / (PI * self.radius_m * self.radius_m * cos)
    }
}

/// A light as the model evaluates it.
#[derive(Debug, Clone, PartialEq)]
pub enum Source {
    /// A flat Lambertian emitter (the leaf's), in the station frame.
    Flat(Emitter),
    /// The LEDs of a ring.
    Leds(Vec<Led>),
}

/// The light `light` in the station frame.
pub fn source(light: &CellLight) -> Source {
    let pose: Isometry3<f64> = light.station_se3_light.to_isometry();
    match &light.shape {
        LightShape::Annulus {
            inner_radius_m,
            outer_radius_m,
            edge_taper,
        } => {
            let taper = edge_taper.map_or([0.0, 0.0], |t| [t.inner_width_m, t.outer_width_m]);
            let radiance =
                tapered_annulus_radiance(light.power_w, *inner_radius_m, *outer_radius_m, taper);
            Source::Flat(Emitter::new(
                pose,
                radiance,
                EmitterShape::annulus(*inner_radius_m, *outer_radius_m, taper),
            ))
        }
        LightShape::Area { size_m } => Source::Flat(Emitter::new(
            pose,
            light.power_w / (PI * size_m[0] * size_m[1]),
            EmitterShape::rectangle(*size_m),
        )),
        LightShape::LedRing {
            radius_m,
            count,
            aim_elevation_deg,
            fwhm_deg,
            phase_deg,
            emitter_radius_m,
        } => {
            let n = (*count).max(1);
            let exponent = cosine_power_exponent(fwhm_deg.to_radians());
            let (se, ce) = aim_elevation_deg.to_radians().sin_cos();
            let leds = (0..n)
                .map(|k| {
                    let phi = phase_deg.to_radians() + TAU * k as f64 / n as f64;
                    let (sp, cp) = phi.sin_cos();
                    Led {
                        position: pose * Point3::new(radius_m * cp, radius_m * sp, 0.0),
                        axis: pose.rotation * Vector3::new(-ce * cp, -ce * sp, se),
                        power_w: light.power_w / n as f64,
                        exponent,
                        radius_m: emitter_radius_m.max(1e-4),
                    }
                })
                .collect();
            Source::Leds(leds)
        }
    }
}

impl Source {
    /// Irradiance (W/m²) on an element at station point `p` with unit `normal`.
    pub fn irradiance(&self, p: &Point3<f64>, normal: &Vector3<f64>) -> f64 {
        match self {
            Self::Flat(e) => {
                let inv = e.world_se3_light.inverse();
                e.shape
                    .irradiance(e.radiance, &(inv * p), &(inv.rotation * normal))
            }
            Self::Leds(leds) => leds
                .iter()
                .map(|l| {
                    cosine_power_irradiance(l.power_w, l.exponent, &l.position, &l.axis, p, normal)
                })
                .sum(),
        }
    }

    /// [`Self::irradiance`] with the cover's entry loss at the light's own incidence: each part
    /// of the light weighted by `(1 − R(θᵢ)) / t_mean`, where `R` is Fresnel's for a cover of
    /// index `index` and `t_mean` the diffuse mean the print transfer already applies (so a
    /// light near the normal gains a little and a grazing one loses up to a half). An LED is
    /// weighted at its own position, a rectangle over four pieces along its longer side, an
    /// annulus by the irradiance-weighted mean of eight points round its middle circle.
    pub fn irradiance_entry(
        &self,
        p: &Point3<f64>,
        normal: &Vector3<f64>,
        index: f64,
        t_mean: f64,
    ) -> f64 {
        let weight = |from: &Point3<f64>| {
            let d = (from - p).normalize();
            (1.0 - fresnel_reflectance(d.dot(normal).clamp(0.0, 1.0), index)) / t_mean
        };
        match self {
            Self::Flat(e) => match e.shape {
                EmitterShape::Rectangle { size_m } => {
                    let long = usize::from(size_m[1] > size_m[0]);
                    let mut piece = size_m;
                    piece[long] /= 4.0;
                    (0..4)
                        .map(|k| {
                            let mut c = Vector3::zeros();
                            c[long] = (f64::from(k) - 1.5) * piece[long];
                            let pose = e.world_se3_light * nalgebra::Translation3::from(c);
                            let inv = pose.inverse();
                            let part = EmitterShape::rectangle(piece).irradiance(
                                e.radiance,
                                &(inv * p),
                                &(inv.rotation * normal),
                            );
                            part * weight(&(pose * Point3::origin()))
                        })
                        .sum()
                }
                EmitterShape::Annulus {
                    inner_m, outer_m, ..
                } => {
                    let r = 0.5 * (inner_m + outer_m);
                    let (mut sw, mut swt) = (0.0, 0.0);
                    for k in 0..8 {
                        let a = TAU * f64::from(k) / 8.0;
                        let q = e.world_se3_light * Point3::new(r * a.cos(), r * a.sin(), 0.0);
                        let d = p - q;
                        let n_e = e.world_se3_light.rotation * Vector3::z();
                        let w = (d.dot(&n_e).max(0.0) * (-d).dot(normal).max(0.0))
                            / d.norm_squared().powi(2);
                        sw += w;
                        swt += w * weight(&q);
                    }
                    let f = if sw > 0.0 { swt / sw } else { 1.0 };
                    self.irradiance(p, normal) * f
                }
                _ => self.irradiance(p, normal),
            },
            Self::Leds(leds) => leds
                .iter()
                .map(|l| {
                    cosine_power_irradiance(l.power_w, l.exponent, &l.position, &l.axis, p, normal)
                        * weight(&l.position)
                })
                .sum(),
        }
    }

    /// What a ray from `origin` along unit `dir` meets of this light: the distance and the
    /// radiance it sees. A flat light is seen from its emitting side only, and only where it
    /// emits (an annulus's hole lets the ray through).
    pub fn hit(&self, origin: &Point3<f64>, dir: &Vector3<f64>) -> Option<(f64, f64)> {
        match self {
            Self::Flat(e) => {
                let o = e.world_se3_light.inverse_transform_point(origin);
                let d = e.world_se3_light.inverse_transform_vector(dir);
                if d.z >= 0.0 || o.z <= 0.0 {
                    return None;
                }
                let t = -o.z / d.z;
                let rel = e.shape.relative_radiance([o.x + t * d.x, o.y + t * d.y]);
                (rel > 0.0).then_some((t, e.radiance * rel))
            }
            Self::Leds(leds) => leds
                .iter()
                .filter_map(|l| {
                    let w = l.position - origin;
                    let t = w.dot(dir);
                    let miss2 = (w - dir * t).norm_squared();
                    (t > 0.0 && miss2 <= l.radius_m * l.radius_m)
                        .then(|| (t, l.radiance_toward(&(-dir))))
                        .filter(|(_, r)| *r > 0.0)
                })
                .min_by(|a, b| a.0.total_cmp(&b.0)),
        }
    }

    /// The LEDs' positions and aims (empty for a flat light).
    pub fn leds(&self) -> &[Led] {
        match self {
            Self::Leds(l) => l,
            Self::Flat(_) => &[],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cell::document::EdgeTaper;
    use crate::geometry::Pose3;

    fn table() -> CellLight {
        CellLight {
            id: "table".into(),
            station_se3_light: Pose3::identity(),
            power_w: 6.0,
            optical_efficiency: 0.5,
            shape: LightShape::Annulus {
                inner_radius_m: 0.09,
                outer_radius_m: 0.35,
                edge_taper: Some(EdgeTaper {
                    inner_width_m: 0.1,
                    outer_width_m: 0.1,
                }),
            },
        }
    }

    #[test]
    fn a_table_lights_a_level_target_above_it_and_is_seen_through_its_hole_from_above() {
        let s = source(&table());
        let down = Vector3::new(0.0, 0.0, -1.0);
        let e = s.irradiance(&Point3::new(0.0, 0.0, 0.12), &down);
        assert!(e > 1.0 && e < 100.0, "{e}");
        // Straight down through the hole: nothing; 45° down onto the ring: its radiance.
        assert!(s.hit(&Point3::new(0.0, 0.0, 0.1), &down).is_none());
        let slant = Vector3::new(1.0, 0.0, -1.0).normalize();
        let (t, l) = s.hit(&Point3::new(0.0, 0.0, 0.2), &slant).unwrap();
        assert!((t - 0.2 * 2f64.sqrt()).abs() < 1e-12 && l > 0.0);
    }

    #[test]
    fn an_led_ring_sends_its_power_toward_the_axis() {
        let ring = CellLight {
            id: "ring".into(),
            station_se3_light: Pose3::identity(),
            power_w: 1.0,
            optical_efficiency: 1.0,
            shape: LightShape::LedRing {
                radius_m: 0.2,
                count: 8,
                aim_elevation_deg: 30.0,
                fwhm_deg: 40.0,
                phase_deg: 0.0,
                emitter_radius_m: 0.003,
            },
        };
        let s = source(&ring);
        assert_eq!(s.leds().len(), 8);
        let on_axis = s.irradiance(
            &Point3::new(0.0, 0.0, 0.2 * 30f64.to_radians().tan()),
            &Vector3::new(1.0, 0.0, 0.0),
        );
        assert!(on_axis > 0.0);
        // A ray at an LED's centre, against its aim, sees its disc.
        let led = s.leds()[0];
        let origin = led.position + led.axis * 0.1;
        assert!(s.hit(&origin, &(-led.axis)).is_some());
    }

    #[test]
    fn a_tapered_table_on_a_tilted_element_matches_a_quadrature() {
        let light = table();
        let s = source(&light);
        let Source::Flat(em) = &s else { panic!() };
        let (a, b, taper) = match light.shape {
            LightShape::Annulus {
                inner_radius_m,
                outer_radius_m,
                edge_taper,
            } => (
                inner_radius_m,
                outer_radius_m,
                edge_taper.map_or([0.0, 0.0], |t| [t.inner_width_m, t.outer_width_m]),
            ),
            _ => unreachable!(),
        };
        let shape = EmitterShape::annulus(a, b, taper);
        for (p, n) in [
            (
                Point3::new(0.02, 0.01, 0.10),
                Vector3::new(0.0, 0.4, -1.0).normalize(),
            ),
            (
                Point3::new(0.05, -0.03, 0.10),
                Vector3::new(0.3, -0.2, -1.0).normalize(),
            ),
            (
                Point3::new(-0.04, 0.02, 0.17),
                Vector3::new(-0.42, 0.0, -0.9).normalize(),
            ),
        ] {
            let fast = s.irradiance(&p, &n);
            // Quadrature over the annulus (emitting +z, at z = 0).
            let (nr, nphi) = (1500, 1440);
            let r_out = b + taper[1];
            let r_in = (a - taper[0]).max(0.0);
            let mut sum = 0.0;
            for i in 0..nr {
                let r = r_in + (i as f64 + 0.5) * (r_out - r_in) / nr as f64;
                let dr = (r_out - r_in) / nr as f64;
                for j in 0..nphi {
                    let phi = (j as f64 + 0.5) * TAU / nphi as f64;
                    let q = Point3::new(r * phi.cos(), r * phi.sin(), 0.0);
                    let rel = shape.relative_radiance([q.x, q.y]);
                    if rel <= 0.0 {
                        continue;
                    }
                    let d = p - q;
                    let dist2 = d.norm_squared();
                    let cos_e = d.z / dist2.sqrt();
                    let cos_r = (-d).dot(&n) / dist2.sqrt();
                    if cos_e <= 0.0 || cos_r <= 0.0 {
                        continue;
                    }
                    sum += em.radiance * rel * cos_e * cos_r / dist2 * r * dr * TAU / nphi as f64;
                }
            }
            assert!((fast - sum).abs() < 2e-3 * sum, "{fast} vs {sum} at {p:?}");
        }
    }

    #[test]
    fn the_entry_loss_splits_a_bar_and_dims_grazing_light() {
        let bar = |z: f64| CellLight {
            id: "bar".into(),
            station_se3_light: Pose3::from_isometry(&Isometry3::from_parts(
                nalgebra::Translation3::new(0.0, 0.0, z),
                nalgebra::UnitQuaternion::identity(),
            )),
            power_w: 1.0,
            optical_efficiency: 1.0,
            shape: LightShape::Area {
                size_m: [0.3, 0.03],
            },
        };
        let n = 1.52;
        let t_mean = 1.0 - etendue_radiometry::fresnel_hemispherical_reflectance(n);
        // Straight above, the four pieces add up to the whole bar, a little above it in weight.
        let s = source(&bar(0.0));
        let p = Point3::new(0.0, 0.0, 0.3);
        let down = Vector3::new(0.0, 0.0, -1.0);
        let (plain, entry) = (
            s.irradiance(&p, &down),
            s.irradiance_entry(&p, &down, n, t_mean),
        );
        assert!(entry > plain && entry < 1.1 * plain, "{plain} {entry}");
        // Seen at grazing incidence the bar loses most of what the mean transfer gave it.
        let side = Point3::new(0.0, 0.5, 0.05);
        let normal = Vector3::new(0.0, 0.0, -1.0);
        let (plain, entry) = (
            s.irradiance(&side, &normal),
            s.irradiance_entry(&side, &normal, n, t_mean),
        );
        assert!(plain > 0.0 && entry < 0.8 * plain, "{plain} {entry}");
    }
}
