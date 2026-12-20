//! A cell's light, solved once per set-up and then read per point and per ray in microseconds.
//!
//! # What is the leaf's and what is added here
//!
//! - **The leaf's**: the box radiosity (`solve_radiosity`, `Radiosity::irradiance`,
//!   `irradiance_on`, `seen`), every emitter's irradiance on a tilted element and its relative
//!   radiance (`Emitter`, `EmitterShape`, the cosine-power LED), a disc's irradiance on a tilted
//!   element (`disc_irradiance_at`).
//! - **Added here, awaiting the leaf** (etendue ADR 0013; listed in the PR):
//!   1. *Absorbers and discs in the box.* The leaf's box has one reflectance per face and nothing
//!      inside it. A dark disc on the floor, the sensor's housing, a robot and a pedestal take
//!      light from every bounce. They enter the solve through the power balance of the box: with
//!      `A_abs = Σ A_k (1 − ρ_k) + Σ_discs A_d (ρ_floor − ρ_d)` the extra absorption, every face's
//!      reflectance is scaled by `s = 1 − A_abs / Σ_faces A_i ρ_i`, which gives the box the
//!      absorption it has with them (the integrating-sphere argument: each absorber sees the
//!      walls' mean irradiance). The walls' true radiance is then `ρ H / π`, the solve's divided
//!      by `s`. A disc's own radiance and what it hides are added to the irradiance of an element
//!      with the leaf's `disc_irradiance_at`.
//!   2. *Smooth wall radiance.* `Radiosity::seen` gives a patch's mean radiance, which steps
//!      from patch to patch; the mirror image of a wall in a cover needs it smooth. Each face's
//!      irradiance is gathered at its patch centres (`irradiance_on`, final gather) and
//!      interpolated bilinearly; a ray's radiance is `ρ H / π` at the point it meets.
//!   3. *Lights that are not rectangles* (an annulus, an LED ring) light the walls once, through
//!      the maps, but are not bounced further: the leaf's solve takes rectangles only
//!      ([`SolvedCell::unbounced`]).

use std::f64::consts::PI;
use std::time::Instant;

use etendue_radiometry::{
    BoxCavity, BoxFace, BoxSeen, Radiosity, RectEmitter, disc_irradiance_at, solve_radiosity,
};
use nalgebra::{Isometry3, Point3, Vector3};
use rayon::prelude::*;

use super::document::{CellDocument, LightShape};
use super::light::{Source, source};
use crate::error::CoreError;

/// What the mirror ray from a cover meets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SeenKind {
    /// Nothing that returns light (an open face, the open room).
    Nothing,
    /// A light's emitting surface: a mirrored emitter is glare.
    Emitter,
    /// A wall of the enclosure.
    Wall,
    /// A disc.
    Disc,
}

/// How finely to solve.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolveOptions {
    /// Patches along the longest side of the box (the others in proportion, at least 2).
    pub divisions: usize,
}

impl Default for SolveOptions {
    fn default() -> Self {
        Self { divisions: 16 }
    }
}

struct FaceMap {
    face: BoxFace,
    /// Patches along the face's `u` and `v` axes.
    n: [usize; 2],
    /// The face's range along `u` and `v` (box frame).
    lo: [f64; 2],
    hi: [f64; 2],
    /// Total irradiance at each patch centre, `u` fastest.
    h: Vec<f64>,
    /// True reflectance (0 for an open face).
    rho: f64,
}

impl FaceMap {
    fn at(&self, u: f64, v: f64) -> f64 {
        let grid = |x: f64, k: usize| {
            let step = (self.hi[k] - self.lo[k]) / self.n[k] as f64;
            ((x - self.lo[k]) / step - 0.5).clamp(0.0, (self.n[k] - 1) as f64)
        };
        let (gu, gv) = (grid(u, 0), grid(v, 1));
        let (iu, iv) = (
            (gu as usize).min(self.n[0].saturating_sub(2)),
            (gv as usize).min(self.n[1].saturating_sub(2)),
        );
        let (fu, fv) = (gu - iu as f64, gv - iv as f64);
        let e =
            |i: usize, j: usize| self.h[j.min(self.n[1] - 1) * self.n[0] + i.min(self.n[0] - 1)];
        (e(iu, iv) * (1.0 - fu) + e(iu + 1, iv) * fu) * (1.0 - fv)
            + (e(iu, iv + 1) * (1.0 - fu) + e(iu + 1, iv + 1) * fu) * fv
    }
}

struct Enclosed {
    station_se3_box: Isometry3<f64>,
    size: [f64; 3],
    radiosity: Radiosity,
    wall_scale: f64,
    maps: Vec<FaceMap>,
}

impl Enclosed {
    fn contains(&self, q: &Point3<f64>) -> bool {
        let [sx, sy, sz] = self.size;
        q.x.abs() <= 0.5 * sx && q.y.abs() <= 0.5 * sy && (0.0..=sz).contains(&q.z)
    }

    fn face_coords(&self, face: BoxFace, q: &Point3<f64>) -> [f64; 2] {
        let [a, b] = face.in_plane();
        [q[a], q[b]]
    }
}

struct SolvedDisc {
    centre: Point3<f64>,
    radius: f64,
    rho: f64,
    /// The walls' irradiance at its centre (W/m²); the lights' is evaluated per point.
    walls_h: f64,
    /// Its mean radiance and that of the floor it hides.
    radiance: f64,
    behind: f64,
    /// The disc it lies on (the highest lower disc under its centre), if any.
    support: Option<usize>,
}

/// A solved cell.
pub struct SolvedCell {
    pub id: String,
    sources: Vec<(String, Source)>,
    enclosed: Option<Enclosed>,
    discs: Vec<SolvedDisc>,
    /// Ids of lights lit into the walls once but not bounced (not rectangles).
    pub unbounced: Vec<String>,
    pub radiant_power_w: f64,
    pub electrical_power_w: f64,
    /// The scale of every face's reflectance that stands for the absorbers and discs.
    pub wall_scale: f64,
    /// Wall time of the solve (ms).
    pub solve_ms: f64,
}

fn inward(face: BoxFace) -> Vector3<f64> {
    let mut n = Vector3::zeros();
    n[face.axis()] = if face.is_max() { -1.0 } else { 1.0 };
    n
}

impl SolvedCell {
    /// Solve `doc`.
    ///
    /// # Errors
    /// An invalid document, or a box the leaf refuses.
    pub fn new(doc: &CellDocument, options: SolveOptions) -> Result<Self, CoreError> {
        doc.validate()?;
        let start = Instant::now();
        let sources: Vec<(String, Source)> = doc
            .lights
            .iter()
            .map(|l| (l.id.clone(), source(l)))
            .collect();
        let mut out = Self {
            id: doc.id.clone(),
            sources,
            enclosed: None,
            discs: Vec::new(),
            unbounced: Vec::new(),
            radiant_power_w: doc.radiant_power_w(),
            electrical_power_w: doc.electrical_power_w(),
            wall_scale: 1.0,
            solve_ms: 0.0,
        };
        if let Some(enc) = &doc.enclosure {
            out.enclosed = Some(out.solve_box(doc, enc, options)?);
        }
        // The discs: their walls' irradiance and radiance, the floor behind them.
        for d in &doc.discs {
            let centre = Point3::from(d.centre_m);
            let up = Vector3::z();
            let (walls_h, behind) = match &out.enclosed {
                Some(enc) => {
                    let q = enc.station_se3_box.inverse_transform_point(&centre);
                    if enc.contains(&q) {
                        let n = enc.station_se3_box.inverse_transform_vector(&up);
                        let on_floor = q.z <= 1e-3;
                        let gathered = if on_floor {
                            enc.radiosity.irradiance_on(BoxFace::Floor, &q, &n)
                        } else {
                            enc.radiosity.irradiance(&q, &n)
                        };
                        let floor = enc.maps.iter().find(|m| m.face == BoxFace::Floor);
                        let behind = floor.map_or(0.0, |m| m.rho * m.at(q.x, q.y) / PI);
                        (gathered.walls / enc.wall_scale, behind)
                    } else {
                        (0.0, 0.0)
                    }
                }
                None => (0.0, 0.0),
            };
            let h = walls_h + out.direct(&centre, &up);
            out.discs.push(SolvedDisc {
                centre,
                radius: d.radius_m,
                rho: d.reflectance,
                walls_h,
                radiance: d.reflectance * h / PI,
                behind,
                support: None,
            });
        }
        // A disc on another hides that one, not the floor.
        for i in 0..out.discs.len() {
            let c = out.discs[i].centre;
            let support = (0..out.discs.len())
                .filter(|&j| {
                    let d = &out.discs[j];
                    j != i && d.centre.z < c.z - 1e-4 && (c.xy() - d.centre.xy()).norm() <= d.radius
                })
                .max_by(|&a, &b| out.discs[a].centre.z.total_cmp(&out.discs[b].centre.z));
            if let Some(j) = support {
                out.discs[i].behind = out.discs[j].radiance;
                out.discs[i].support = Some(j);
            }
        }
        out.solve_ms = start.elapsed().as_secs_f64() * 1e3;
        Ok(out)
    }

    fn solve_box(
        &mut self,
        doc: &CellDocument,
        enc: &super::document::CellEnclosure,
        options: SolveOptions,
    ) -> Result<Enclosed, CoreError> {
        let station_se3_box = enc.station_se3_enclosure.to_isometry();
        let to_box = station_se3_box.inverse();
        let rho_true = enc.face_reflectances();
        let floor_rho = rho_true[BoxFace::Floor.index()].unwrap_or(0.0);
        let [sx, sy, sz] = enc.size_m;
        let face_area = [sy * sz, sy * sz, sx * sz, sx * sz, sx * sy, sx * sy];
        let reflected: f64 = (0..6)
            .map(|i| face_area[i] * rho_true[i].unwrap_or(0.0))
            .sum();
        let inside = |c: &[f64; 3]| {
            let q = to_box * Point3::from(*c);
            q.x.abs() <= 0.5 * sx && q.y.abs() <= 0.5 * sy && (0.0..=sz).contains(&q.z)
        };
        let absorbed: f64 = doc
            .absorbers
            .iter()
            .map(|a| a.area_m2 * (1.0 - a.reflectance))
            .chain(
                doc.discs
                    .iter()
                    .filter(|d| inside(&d.centre_m))
                    .map(|d| PI * d.radius_m * d.radius_m * (floor_rho - d.reflectance)),
            )
            .sum();
        let rho_max = rho_true.iter().flatten().fold(0.0_f64, |a, b| a.max(*b));
        let s = if reflected > 0.0 {
            (1.0 - absorbed / reflected)
                .clamp(0.05, if rho_max > 0.0 { 0.999 / rho_max } else { 1.0 })
        } else {
            1.0
        };
        self.wall_scale = s;
        let cavity = BoxCavity::new(enc.size_m, rho_true.map(|r| r.map(|r| r * s)));
        let mut rects = Vec::new();
        for (light, (id, _)) in doc.lights.iter().zip(&self.sources) {
            match light.shape {
                LightShape::Area { size_m } => rects.push(RectEmitter::of_power(
                    to_box * light.station_se3_light.to_isometry(),
                    size_m,
                    light.power_w,
                )),
                _ => self.unbounced.push(id.clone()),
            }
        }
        let longest = sx.max(sy).max(sz);
        let div = |len: f64| ((options.divisions as f64 * len / longest).round() as usize).max(2);
        let divisions = [div(sx), div(sy), div(sz)];
        let radiosity = solve_radiosity(&cavity, &rects, divisions)
            .map_err(|e| CoreError::InvalidConfig(format!("cell `{}`: {e}", doc.id)))?;
        let mut maps = Vec::new();
        for face in BoxFace::ALL {
            let [a, b] = face.in_plane();
            let n = [divisions[a], divisions[b]];
            let lo_of = |k: usize| if k == 2 { 0.0 } else { -0.5 * enc.size_m[k] };
            let lo = [lo_of(a), lo_of(b)];
            let hi = [lo[0] + enc.size_m[a], lo[1] + enc.size_m[b]];
            let rho = rho_true[face.index()].unwrap_or(0.0);
            let normal_box = inward(face);
            let normal = station_se3_box.rotation * normal_box;
            let h: Vec<f64> = if rho > 0.0 {
                (0..n[0] * n[1])
                    .into_par_iter()
                    .map(|k| {
                        let q = radiosity.centre(radiosity.index(face, k % n[0], k / n[0]));
                        let walls = radiosity.irradiance_on(face, &q, &normal_box).walls / s;
                        walls + self.direct(&(station_se3_box * q), &normal)
                    })
                    .collect()
            } else {
                vec![0.0; n[0] * n[1]]
            };
            maps.push(FaceMap {
                face,
                n,
                lo,
                hi,
                h,
                rho,
            });
        }
        Ok(Enclosed {
            station_se3_box,
            size: enc.size_m,
            radiosity,
            wall_scale: s,
            maps,
        })
    }

    /// The lights' direct irradiance (W/m²) on an element at `p` with unit `normal`.
    pub fn direct(&self, p: &Point3<f64>, normal: &Vector3<f64>) -> f64 {
        self.sources
            .iter()
            .map(|(_, s)| s.irradiance(p, normal))
            .sum()
    }

    /// [`Self::direct`] with the cover's entry loss at each light's incidence
    /// ([`Source::irradiance_entry`]).
    pub fn direct_entry(
        &self,
        p: &Point3<f64>,
        normal: &Vector3<f64>,
        index: f64,
        t_mean: f64,
    ) -> f64 {
        self.sources
            .iter()
            .map(|(_, s)| s.irradiance_entry(p, normal, index, t_mean))
            .sum()
    }

    /// The irradiance (W/m²) the walls and the discs return to an element at `p` with unit
    /// `normal` (station frame); 0 in an open room without discs.
    pub fn returned(&self, p: &Point3<f64>, normal: &Vector3<f64>) -> f64 {
        self.returned_shaded(p, normal, None)
    }

    /// [`Self::returned`] with each disc's walls' light scaled by `shade` (from
    /// [`Self::disc_shading`]).
    pub fn returned_shaded(
        &self,
        p: &Point3<f64>,
        normal: &Vector3<f64>,
        shade: Option<&[f64]>,
    ) -> f64 {
        let mut e = 0.0;
        if let Some(enc) = &self.enclosed {
            let q = enc.station_se3_box.inverse_transform_point(p);
            if enc.contains(&q) {
                let n = enc.station_se3_box.inverse_transform_vector(normal);
                e += enc.radiosity.irradiance(&q, &n).walls / enc.wall_scale;
            }
        }
        for (i, d) in self.discs.iter().enumerate() {
            let k = shade.map_or(1.0, |s| s[i]);
            let contrast = d.radiance * k - d.behind;
            let local = Point3::from(p - d.centre);
            e += disc_irradiance_at(contrast, d.radius, &local, normal);
            // The part of it the discs lying on it hide from `p`: each one's shadow, cast from
            // `p` onto this disc's plane, taken out by the share of it that falls on the disc.
            for u in self.discs.iter().filter(|u| u.support == Some(i)) {
                let (hp, hu) = (p.z - d.centre.z, u.centre.z - d.centre.z);
                if hp <= hu {
                    continue;
                }
                let k = hp / (hp - hu);
                let shadow_r = u.radius * k;
                let shadow_c = p + (u.centre - p) * k;
                let dist = (shadow_c.xy() - d.centre.xy()).norm();
                let share = ((d.radius + shadow_r - dist) / (2.0 * shadow_r)).clamp(0.0, 1.0);
                if share > 0.0 {
                    let rel = Point3::new(p.x - shadow_c.x, p.y - shadow_c.y, hp);
                    e -= share * disc_irradiance_at(contrast, shadow_r, &rel, normal);
                }
            }
        }
        e
    }

    /// What a ray from `p` along unit `dir` sees (station frame): its radiance and what it is.
    pub fn seen(&self, p: &Point3<f64>, dir: &Vector3<f64>) -> (f64, SeenKind) {
        self.seen_shaded(p, dir, None)
    }

    /// The share of each disc's walls' light an opaque, dark polygon (station frame; a target
    /// above the sensor) leaves it: `1 − F`, `F` the view factor from the disc's centre to the
    /// polygon. Added here (the leaf's box has nothing inside it).
    pub fn disc_shading(&self, polygon: &[Point3<f64>]) -> Vec<f64> {
        self.discs
            .iter()
            .map(|d| 1.0 - view_factor(&d.centre, &Vector3::z(), polygon).min(1.0))
            .collect()
    }

    /// [`Self::seen`] with the discs shaded (`shade` from [`Self::disc_shading`]).
    pub fn seen_shaded(
        &self,
        p: &Point3<f64>,
        dir: &Vector3<f64>,
        shade: Option<&[f64]>,
    ) -> (f64, SeenKind) {
        let mut best = (f64::INFINITY, 0.0, SeenKind::Nothing);
        for (_, s) in &self.sources {
            if let Some((t, l)) = s.hit(p, dir)
                && t < best.0
            {
                best = (t, l, SeenKind::Emitter);
            }
        }
        for (i, d) in self.discs.iter().enumerate() {
            if dir.z < 0.0 && p.z > d.centre.z {
                let t = (d.centre.z - p.z) / dir.z;
                let hit = p + dir * t;
                let r2 = (hit.x - d.centre.x).powi(2) + (hit.y - d.centre.y).powi(2);
                if t < best.0 && r2 <= d.radius * d.radius {
                    let h =
                        d.walls_h * shade.map_or(1.0, |s| s[i]) + self.direct(&hit, &Vector3::z());
                    best = (t, d.rho * h / PI, SeenKind::Disc);
                }
            }
        }
        if let Some(enc) = &self.enclosed {
            let q = enc.station_se3_box.inverse_transform_point(p);
            let d = enc.station_se3_box.inverse_transform_vector(dir);
            if enc.contains(&q)
                && let Some(BoxSeen::Wall { patch, .. }) = enc.radiosity.seen(&q, &d)
            {
                let face = enc.radiosity.patch(patch).face;
                let axis = face.axis();
                let plane = if face.is_max() {
                    if axis == 2 {
                        enc.size[2]
                    } else {
                        0.5 * enc.size[axis]
                    }
                } else if axis == 2 {
                    0.0
                } else {
                    -0.5 * enc.size[axis]
                };
                if d[axis].abs() > 1e-12 {
                    let t = (plane - q[axis]) / d[axis];
                    if t > 0.0 && t < best.0 {
                        let hit = q + d * t;
                        let map = &enc.maps[face.index()];
                        let [u, v] = enc.face_coords(face, &hit);
                        best = (t, map.rho * map.at(u, v) / PI, SeenKind::Wall);
                    }
                }
            }
        }
        (best.1, best.2)
    }

    /// The flat lights and LEDs, for the glare checks.
    pub fn sources(&self) -> impl Iterator<Item = &Source> {
        self.sources.iter().map(|(_, s)| s)
    }

    /// Whether the cell has an enclosure.
    pub fn is_enclosed(&self) -> bool {
        self.enclosed.is_some()
    }

    /// The mean radiance of the enclosure's walls (W m⁻² sr⁻¹), 0 in an open room.
    pub fn mean_wall_radiance(&self) -> f64 {
        self.enclosed
            .as_ref()
            .map_or(0.0, |e| e.radiosity.mean_radiance() / e.wall_scale)
    }
}

/// The view factor from a surface element at `p` with unit `normal` to a planar `polygon`
/// (the contour integral, exact for a polygon wholly in front of the element; vertices behind
/// its plane are pulled onto it).
pub fn view_factor(p: &Point3<f64>, normal: &Vector3<f64>, polygon: &[Point3<f64>]) -> f64 {
    let rel: Vec<Vector3<f64>> = polygon
        .iter()
        .map(|v| {
            let r = v - p;
            let h = r.dot(normal);
            if h < 1e-9 { r + normal * (1e-9 - h) } else { r }
        })
        .collect();
    let mut sum = 0.0;
    for i in 0..rel.len() {
        let (a, b) = (rel[i], rel[(i + 1) % rel.len()]);
        let c = a.cross(&b);
        let norm = c.norm();
        if norm > 0.0 {
            let angle = libm::atan2(norm, a.dot(&b));
            sum += normal.dot(&c) / norm * angle;
        }
    }
    (sum / (2.0 * PI)).abs()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cell::document::{CellAbsorber, CellDisc, CellEnclosure, CellLight};
    use crate::geometry::Pose3;

    fn white_cell(absorber: Option<f64>) -> CellDocument {
        let mut doc = CellDocument::empty("cell");
        doc.enclosure = Some(CellEnclosure {
            station_se3_enclosure: Pose3::from_xyz_deg_translation(
                0.0,
                0.0,
                0.0,
                [0.0, 0.0, -0.15],
            ),
            size_m: [1.0, 1.0, 1.0],
            reflectance: 0.9,
            faces: Default::default(),
        });
        for (k, (x, y, size)) in [
            (-0.47, 0.0, [0.01, 0.8]),
            (0.47, 0.0, [0.01, 0.8]),
            (0.0, -0.47, [0.8, 0.01]),
            (0.0, 0.47, [0.8, 0.01]),
        ]
        .into_iter()
        .enumerate()
        {
            doc.lights.push(CellLight {
                id: format!("strip{k}"),
                station_se3_light: Pose3::from_xyz_deg_translation(0.0, 0.0, 0.0, [x, y, 0.75]),
                power_w: 7.5,
                optical_efficiency: 1.0,
                shape: LightShape::Area { size_m: size },
            });
        }
        if let Some(rho) = absorber {
            doc.absorbers.push(CellAbsorber {
                id: "kit".into(),
                area_m2: 1.0,
                reflectance: rho,
            });
        }
        doc
    }

    #[test]
    fn a_square_over_an_element_has_the_handbook_view_factor() {
        // A 2 × 2 square 1 above the element's centre: F = (2/π)[a/√(1+a²) atan(a/√(1+a²))]·2
        // with a = 1 for each quarter, F_quarter = (1/2π)(2 · (1/√2) atan(1/√2)).
        let sq = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
            .map(|(x, y)| Point3::new(x, y, 1.0));
        let f = view_factor(&Point3::origin(), &Vector3::z(), &sq);
        let quarter = (2.0 * (0.5_f64).sqrt() * (0.5_f64).sqrt().atan()) / (2.0 * PI);
        assert!((f - 4.0 * quarter).abs() < 1e-12, "{f}");
    }

    #[test]
    fn the_closed_white_cell_returns_its_power_balance() {
        let cell = SolvedCell::new(&white_cell(None), SolveOptions { divisions: 8 }).unwrap();
        // Mean radiance of a closed box: Φ ρ / (π A (1 − ρ)).
        let expected = 30.0 * 0.9 / (PI * 6.0 * 0.1);
        let got = cell.mean_wall_radiance();
        assert!((got / expected - 1.0).abs() < 0.02, "{got} vs {expected}");
        // Strips face the ceiling: the target 100 mm above the pupils sees no strip directly.
        let p = Point3::new(0.0, 0.0, 0.1);
        let down = -Vector3::z();
        assert_eq!(cell.direct(&p, &down), 0.0);
        let e = cell.returned(&p, &down);
        assert!(e > 0.5 * PI * expected && e < 1.5 * PI * expected, "{e}");
        // Looking down at the floor: a smooth wall radiance close to the mean.
        let (l, kind) = cell.seen(&p, &down);
        assert_eq!(kind, SeenKind::Wall);
        assert!((l / expected - 1.0).abs() < 0.5, "{l}");
    }

    #[test]
    fn absorbers_and_a_dark_disc_take_light() {
        let opts = SolveOptions { divisions: 8 };
        let plain = SolvedCell::new(&white_cell(None), opts).unwrap();
        let dark = SolvedCell::new(&white_cell(Some(0.25)), opts).unwrap();
        let white = SolvedCell::new(&white_cell(Some(0.8)), opts).unwrap();
        let p = Point3::new(0.0, 0.0, 0.1);
        let down = -Vector3::z();
        let (e0, ed, ew) = (
            plain.returned(&p, &down),
            dark.returned(&p, &down),
            white.returned(&p, &down),
        );
        assert!(e0 > ew && ew > ed, "{e0} {ew} {ed}");
        let mut disc = white_cell(None);
        disc.discs.push(CellDisc {
            id: "dark_disc".into(),
            centre_m: [0.0, 0.0, -0.1499],
            radius_m: 0.25,
            reflectance: 0.03,
        });
        let disc = SolvedCell::new(&disc, opts).unwrap();
        let e_disc = disc.returned(&p, &down);
        assert!(e_disc < 0.85 * e0, "{e_disc} vs {e0}");
        let (l, kind) = disc.seen(&p, &down);
        assert_eq!(kind, SeenKind::Disc);
        assert!(l < 0.05 * plain.seen(&p, &down).0, "{l}");
    }
}
