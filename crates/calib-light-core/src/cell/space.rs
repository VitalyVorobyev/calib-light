//! What the light search varies, encoded on the unit cube, and what it must keep clear of.
//!
//! A point `u ∈ [0, 1]^dim` decodes onto a base cell (its enclosure, kit and robot kept as
//! given; their finishes are not variables, the predictor mis-ranks a white kit):
//!
//! - each enclosure face's reflectance, or open (walls and ceiling only);
//! - a dark disc on the floor under the rig: radius (none under 2 cm) and reflectance;
//! - 1 to `max_lights` lights, each a kind (a soft annulus table about the rig's axis, a
//!   rectangular panel anywhere in the enclosure in any orientation, an LED ring about the axis),
//!   its position, size, orientation and radiant power.

use std::f64::consts::PI;

use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};

use super::document::{
    CellDisc, CellDocument, CellLight, EdgeTaper, EnclosureFace, EnclosureFaces, LightShape,
};
use crate::geometry::Pose3;

/// A light's kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LightKind {
    Annulus,
    Panel,
    LedRing,
}

/// The bounds of the search.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SearchSpace {
    pub max_lights: usize,
    pub kinds: Vec<LightKind>,
    /// Radiant power of one light (W), searched on a log scale.
    pub power_w: [f64; 2],
    /// Face and disc reflectance.
    pub reflectance: [f64; 2],
    /// Walls and ceiling may be open.
    pub open_faces: bool,
    pub disc_radius_m: [f64; 2],
}

impl Default for SearchSpace {
    fn default() -> Self {
        Self {
            max_lights: 4,
            kinds: vec![LightKind::Annulus, LightKind::Panel, LightKind::LedRing],
            power_w: [0.2, 30.0],
            reflectance: [0.03, 0.95],
            open_faces: true,
            disc_radius_m: [0.0, 0.4],
        }
    }
}

/// The shortest throw of a panel to the enclosure face it faces (m): about one radiosity patch
/// at the search's 8 divisions of a 1 m cell.
const MIN_THROW_M: f64 = 0.12;

/// The robot wrist keep-out: a capsule this long behind the flange, of this radius (m).
pub const WRIST_LENGTH_M: f64 = 0.25;
pub const WRIST_RADIUS_M: f64 = 0.10;

/// An annulus's edge ramps (m).
const TAPER_M: [f64; 2] = [0.0, 0.15];
const ANNULUS_Z_M: [f64; 2] = [-0.03, 0.05];
const ANNULUS_INNER_M: [f64; 2] = [0.06, 0.25];
const ANNULUS_WIDTH_M: [f64; 2] = [0.05, 0.35];

/// Values per light in `u`.
const PER_LIGHT: usize = 9;
/// Global values: six faces, the disc's radius and reflectance, the light count.
const GLOBAL: usize = 9;

fn lerp(r: [f64; 2], t: f64) -> f64 {
    r[0] + (r[1] - r[0]) * t.clamp(0.0, 1.0)
}

/// The robot's base column radius (m) up to the target's height. Arm A's table, which stood in
/// the twin, passes 0.11 m from the robot's axis at the rig's height, so the base fits within
/// that.
pub const ROBOT_BASE_RADIUS_M: f64 = 0.10;

fn log_lerp(r: [f64; 2], t: f64) -> f64 {
    (r[0].ln() + (r[1].ln() - r[0].ln()) * t.clamp(0.0, 1.0)).exp()
}

/// The keep-out volumes (station frame).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct KeepOut {
    /// The cameras' views of the target: the box spanned by the target over every pose and the
    /// rig's top (radius `rig_radius_m`), padded, from 1 cm above the pupils' plane (a light in
    /// that plane, outside the rig, blocks no view).
    pub view_box: [[f64; 3]; 2],
    /// The robot: a vertical cylinder `[x, y, radius]` up to `view_box`'s top.
    pub robot: Option<[f64; 3]>,
    /// The robot's wrist at each capture: a capsule from the flange back along the tool's −z
    /// by [`WRIST_LENGTH_M`], radius [`WRIST_RADIUS_M`] (the arm's last links, roughly; the
    /// predictor has no kinematics).
    #[serde(default)]
    pub wrists: Vec<[[f64; 3]; 2]>,
    /// The rig's radius (m): an annulus's light starts outside it.
    pub rig_radius_m: f64,
}

impl KeepOut {
    /// Keep-outs from the target's corners over every pose, the rig's radius and the robot.
    pub fn new(
        corners: &[Point3<f64>],
        rig_radius_m: f64,
        robot: Option<[f64; 3]>,
        flanges: &[Isometry3<f64>],
        pad: f64,
    ) -> Self {
        let mut lo = [-rig_radius_m, -rig_radius_m, 0.0];
        let mut hi = [rig_radius_m, rig_radius_m, 0.0];
        for c in corners {
            for k in 0..3 {
                lo[k] = lo[k].min(c[k]);
                hi[k] = hi[k].max(c[k]);
            }
        }
        let mut lo = lo.map(|v| v - pad);
        lo[2] = 0.01;
        Self {
            view_box: [lo, hi.map(|v| v + pad)],
            robot: robot.map(|r| [r[0], r[1], ROBOT_BASE_RADIUS_M]),
            wrists: flanges
                .iter()
                .map(|f| {
                    let a = f.translation.vector;
                    let b = a - f.rotation * Vector3::z() * WRIST_LENGTH_M;
                    [[a.x, a.y, a.z], [b.x, b.y, b.z]]
                })
                .collect(),
            rig_radius_m,
        }
    }

    /// The least distance from `p` to a wrist's axis (m), infinite without a robot.
    pub fn wrist_distance(&self, p: &Point3<f64>) -> f64 {
        self.wrists
            .iter()
            .map(|[a, b]| {
                let (a, b) = (Vector3::from(*a), Vector3::from(*b));
                let ab = b - a;
                let t = ((p.coords - a).dot(&ab) / ab.norm_squared()).clamp(0.0, 1.0);
                (p.coords - (a + ab * t)).norm()
            })
            .fold(f64::INFINITY, f64::min)
    }

    /// The keep-out `p` is in, if any (`"view"` or `"robot"`).
    pub fn blocked_by(&self, p: &Point3<f64>) -> Option<&'static str> {
        let [lo, hi] = self.view_box;
        if (0..3).all(|k| p[k] >= lo[k] && p[k] <= hi[k]) {
            return Some("view");
        }
        if self.wrist_distance(p) < WRIST_RADIUS_M {
            return Some("robot wrist");
        }
        self.robot
            .is_some_and(|[x, y, r]| (p.x - x).hypot(p.y - y) < r && p.z <= hi[2])
            .then_some("robot")
    }
}

/// A decoded set-up and how far it breaks the geometric constraints.
#[derive(Debug, Clone, PartialEq)]
pub struct Decoded {
    pub cell: CellDocument,
    /// Share of the lights' sample points inside a keep-out or outside the enclosure.
    pub violation: f64,
    /// Which light breaks which constraint.
    pub violations: Vec<String>,
}

impl SearchSpace {
    /// The dimension of `u`.
    pub fn dim(&self) -> usize {
        GLOBAL + PER_LIGHT * self.max_lights.max(1)
    }

    /// `u` onto `base` (its lights replaced, its faces and search disc set).
    pub fn decode(&self, u: &[f64], base: &CellDocument, keep: &KeepOut) -> Decoded {
        let mut cell = base.clone();
        cell.lights.clear();
        cell.discs.retain(|d| d.id != "search_disc");
        let face = |t: f64, may_open: bool| {
            if self.open_faces && may_open && t < 0.1 {
                Some(EnclosureFace::Open)
            } else {
                Some(EnclosureFace::Matte {
                    reflectance: lerp(self.reflectance, (t - 0.1) / 0.9),
                })
            }
        };
        let mut floor_z = -0.15;
        let mut interior = ([-0.5, -0.5, -0.15], [0.5, 0.5, 0.85]);
        if let Some(enc) = cell.enclosure.as_mut() {
            enc.faces = EnclosureFaces {
                x_min: face(u[0], true),
                x_max: face(u[1], true),
                y_min: face(u[2], true),
                y_max: face(u[3], true),
                floor: face(0.1 + 0.9 * u[4], false),
                ceiling: face(u[5], true),
            };
            let origin = enc.station_se3_enclosure.to_isometry().translation.vector;
            let [sx, sy, sz] = enc.size_m;
            floor_z = origin.z;
            interior = (
                [origin.x - 0.5 * sx, origin.y - 0.5 * sy, origin.z],
                [origin.x + 0.5 * sx, origin.y + 0.5 * sy, origin.z + sz],
            );
        }
        let radius = lerp(self.disc_radius_m, u[6]);
        if radius >= 0.02 {
            cell.discs.push(CellDisc {
                id: "search_disc".into(),
                centre_m: [0.0, 0.0, floor_z + 1e-4],
                radius_m: radius,
                reflectance: lerp(self.reflectance, u[7]),
            });
        }
        let n = 1 + ((u[8] * self.max_lights as f64) as usize).min(self.max_lights - 1);
        let (mut bad, mut total) = (0usize, 0usize);
        let mut notes: Vec<String> = Vec::new();
        let mut note = |s: String| {
            if !notes.contains(&s) {
                notes.push(s);
            }
        };
        let inside = |p: &Point3<f64>| {
            (0..3).all(|k| p[k] >= interior.0[k] - 1e-9 && p[k] <= interior.1[k] + 1e-9)
        };
        for i in 0..n {
            let v = &u[GLOBAL + PER_LIGHT * i..GLOBAL + PER_LIGHT * (i + 1)];
            let kinds = &self.kinds;
            let kind = kinds[((v[0] * kinds.len() as f64) as usize).min(kinds.len() - 1)];
            let power = log_lerp(self.power_w, v[8]);
            let (pose, shape, samples): (Isometry3<f64>, LightShape, Vec<Point3<f64>>) = match kind
            {
                LightKind::Annulus => {
                    let z = lerp(ANNULUS_Z_M, v[1]);
                    let inner = lerp(ANNULUS_INNER_M, v[4]);
                    let outer = inner + lerp(ANNULUS_WIDTH_M, v[5]);
                    let pose = Isometry3::translation(0.0, 0.0, z);
                    let samples = (0..8)
                        .flat_map(|k| {
                            let a = PI * k as f64 / 4.0;
                            [inner, outer].map(|r| Point3::new(r * a.cos(), r * a.sin(), z))
                        })
                        .collect();
                    if inner < keep.rig_radius_m {
                        bad += 4;
                        total += 4;
                        note(format!("light_{i}: table over the rig"));
                    }
                    let taper = Some(EdgeTaper {
                        inner_width_m: lerp(TAPER_M, v[2]),
                        outer_width_m: lerp(TAPER_M, v[3]),
                    });
                    (
                        pose,
                        LightShape::Annulus {
                            inner_radius_m: inner,
                            outer_radius_m: outer,
                            edge_taper: taper,
                        },
                        samples,
                    )
                }
                LightKind::Panel => {
                    let pos = Point3::new(
                        lerp([interior.0[0] + 0.02, interior.1[0] - 0.02], v[1]),
                        lerp([interior.0[1] + 0.02, interior.1[1] - 0.02], v[2]),
                        lerp([interior.0[2] + 0.02, interior.1[2] - 0.02], v[3]),
                    );
                    let size = [lerp([0.02, 0.8], v[4]), lerp([0.02, 0.8], v[5])];
                    // The normal: polar angle from +Z, azimuth.
                    let (theta, phi) = (PI * v[6], 2.0 * PI * v[7]);
                    let normal = Vector3::new(
                        theta.sin() * phi.cos(),
                        theta.sin() * phi.sin(),
                        theta.cos(),
                    );
                    let rot = UnitQuaternion::rotation_between(&Vector3::z(), &normal)
                        .unwrap_or_else(|| UnitQuaternion::from_axis_angle(&Vector3::x_axis(), PI));
                    let pose = Isometry3::from_parts(Translation3::from(pos.coords), rot);
                    // Its throw: how far it shines before it meets the enclosure. A panel close
                    // to the face it faces lights a spot the radiosity grid cannot resolve.
                    if cell.enclosure.is_some() {
                        let throw = (0..3)
                            .filter(|&k| normal[k].abs() > 1e-9)
                            .map(|k| {
                                let room = if normal[k] > 0.0 {
                                    interior.1[k] - pos[k]
                                } else {
                                    pos[k] - interior.0[k]
                                };
                                room / normal[k].abs()
                            })
                            .fold(f64::INFINITY, f64::min);
                        if throw < MIN_THROW_M {
                            bad += 9;
                            total += 9;
                            note(format!(
                                "light_{i}: faces the enclosure from under {MIN_THROW_M} m"
                            ));
                        }
                    }
                    let samples = [
                        (-0.5, -0.5),
                        (0.5, -0.5),
                        (0.5, 0.5),
                        (-0.5, 0.5),
                        (0.0, 0.0),
                        (0.0, 0.5),
                        (0.0, -0.5),
                        (0.5, 0.0),
                        (-0.5, 0.0),
                    ]
                    .iter()
                    .map(|(a, b)| pose * Point3::new(a * size[0], b * size[1], 0.0))
                    .collect();
                    (pose, LightShape::Area { size_m: size }, samples)
                }
                LightKind::LedRing => {
                    let z = lerp([-0.03, 0.3], v[1]);
                    let r = lerp([0.08, 0.45], v[4]);
                    let pose = Isometry3::translation(0.0, 0.0, z);
                    let samples = (0..12)
                        .map(|k| {
                            let a = PI * k as f64 / 6.0;
                            Point3::new(r * a.cos(), r * a.sin(), z)
                        })
                        .collect();
                    let shape = LightShape::LedRing {
                        radius_m: r,
                        count: 12,
                        aim_elevation_deg: lerp([0.0, 80.0], v[6]),
                        fwhm_deg: lerp([15.0, 120.0], v[5]),
                        phase_deg: 0.0,
                        emitter_radius_m: 0.0025,
                    };
                    (pose, shape, samples)
                }
            };
            for p in &samples {
                total += 1;
                if let Some(what) = keep.blocked_by(p) {
                    bad += 1;
                    note(format!("light_{i}: in the {what} keep-out"));
                } else if cell.enclosure.is_some() && !inside(p) {
                    bad += 1;
                    note(format!("light_{i}: outside the enclosure"));
                }
            }
            cell.lights.push(CellLight {
                id: format!("light_{i}"),
                station_se3_light: Pose3::from_isometry(&pose),
                power_w: power,
                optical_efficiency: 1.0,
                shape,
            });
        }
        Decoded {
            cell,
            violation: if total > 0 {
                bad as f64 / total as f64
            } else {
                0.0
            },
            violations: notes,
        }
    }

    /// The point of the cube a table-lit cell decodes to, for a search to start from (a known
    /// arm): its faces (none, without an enclosure: walls and ceiling open, the floor darkest),
    /// its dark floor disc if centred, and its lights, which must all be annuli about the axis
    /// within the search's bounds. `None` for anything else.
    pub fn encode(&self, cell: &CellDocument) -> Option<Vec<f64>> {
        let n = cell.lights.len();
        if n == 0 || n > self.max_lights {
            return None;
        }
        let unlerp = |r: [f64; 2], v: f64| {
            let t = (v - r[0]) / (r[1] - r[0]);
            (-1e-9..=1.0 + 1e-9).contains(&t).then(|| t.clamp(0.0, 1.0))
        };
        let face_u = |f: Option<f64>| match f {
            None => Some(0.05),
            Some(rho) => unlerp(self.reflectance, rho).map(|t| 0.1 + 0.9 * t),
        };
        let mut u = vec![0.0; self.dim()];
        match &cell.enclosure {
            Some(enc) => {
                let f = enc.face_reflectances();
                for k in [0, 1, 2, 3, 5] {
                    u[k] = face_u(f[k])?;
                }
                u[4] = unlerp(self.reflectance, f[4]?)?;
            }
            None => {
                for k in [0, 1, 2, 3, 5] {
                    u[k] = 0.05;
                }
                u[4] = 0.0;
            }
        }
        if let Some(d) = cell.discs.iter().find(|d| d.id == "search_disc") {
            u[6] = unlerp(self.disc_radius_m, d.radius_m)?;
            u[7] = unlerp(self.reflectance, d.reflectance)?;
        }
        u[8] = (n as f64 - 0.5) / self.max_lights as f64;
        let kind = self.kinds.iter().position(|k| *k == LightKind::Annulus)?;
        for (i, l) in cell.lights.iter().enumerate() {
            let LightShape::Annulus {
                inner_radius_m,
                outer_radius_m,
                edge_taper,
            } = &l.shape
            else {
                return None;
            };
            let pose = l.station_se3_light.to_isometry();
            let t = pose.translation.vector;
            if t.xy().norm() > 1e-6 || (pose.rotation * Vector3::z()).z < 1.0 - 1e-9 {
                return None;
            }
            let taper = edge_taper.map_or([0.0, 0.0], |e| [e.inner_width_m, e.outer_width_m]);
            let v = &mut u[GLOBAL + PER_LIGHT * i..GLOBAL + PER_LIGHT * (i + 1)];
            v[0] = (kind as f64 + 0.5) / self.kinds.len() as f64;
            v[1] = unlerp(ANNULUS_Z_M, t.z)?;
            v[2] = unlerp(TAPER_M, taper[0])?;
            v[3] = unlerp(TAPER_M, taper[1])?;
            v[4] = unlerp(ANNULUS_INNER_M, *inner_radius_m)?;
            v[5] = unlerp(ANNULUS_WIDTH_M, outer_radius_m - inner_radius_m)?;
            v[8] = ((l.power_w.ln() - self.power_w[0].ln())
                / (self.power_w[1].ln() - self.power_w[0].ln()))
            .clamp(0.0, 1.0);
        }
        Some(u)
    }
}

/// Where a cell leaves the region the predictor was validated in (etendue's P29 arms: one soft
/// table at the pupils without an enclosure; a 1 m box of ρ 0.9 on every face lit by four
/// 0.01 × 0.8 m strips facing up 0.1 m under the ceiling; a dark floor disc of 0.25 m, ρ 0.03;
/// 6.9–40 W radiant in all).
pub fn outside_validated(cell: &CellDocument) -> Vec<String> {
    let mut out = Vec::new();
    if let Some(enc) = &cell.enclosure {
        let faces = enc.face_reflectances();
        let names = ["x_min", "x_max", "y_min", "y_max", "floor", "ceiling"];
        for (rho, name) in faces.iter().zip(names) {
            match rho {
                None => out.push(format!("{name} face open (never validated)")),
                Some(r) if (r - 0.9).abs() > 0.1 => {
                    out.push(format!("{name} face ρ {r:.2} (validated: 0.9)"))
                }
                _ => {}
            }
        }
    }
    for d in cell.discs.iter().filter(|d| d.id == "search_disc") {
        if (d.radius_m - 0.25).abs() > 0.08 || d.reflectance > 0.15 {
            out.push(format!(
                "floor disc r {:.2} m ρ {:.2} (validated: none, or 0.25 m at 0.03)",
                d.radius_m, d.reflectance
            ));
        }
    }
    for l in &cell.lights {
        let pose = l.station_se3_light.to_isometry();
        let up = (pose.rotation * Vector3::z()).z;
        match &l.shape {
            LightShape::Annulus { .. } if cell.enclosure.is_some() => out.push(format!(
                "{}: soft table inside an enclosure (validated only without)",
                l.id
            )),
            LightShape::Area { size_m } => {
                if up < 0.98 {
                    out.push(format!(
                        "{}: panel facing {:.0}° from up (validated: strips facing up)",
                        l.id,
                        up.clamp(-1.0, 1.0).acos().to_degrees()
                    ));
                }
                if size_m[0].min(size_m[1]) > 0.05 {
                    out.push(format!(
                        "{}: panel {:.2} × {:.2} m (validated: 0.01 × 0.8 m strips)",
                        l.id, size_m[0], size_m[1]
                    ));
                }
            }
            LightShape::LedRing { .. } => out.push(format!("{}: LED ring (never validated)", l.id)),
            _ => {}
        }
    }
    let p = cell.radiant_power_w();
    if !(5.0..=45.0).contains(&p) {
        out.push(format!("radiant power {p:.1} W (validated: 6.9–40 W)"));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cell::document::CellEnclosure;

    fn base() -> CellDocument {
        let mut cell = CellDocument::empty("base");
        cell.enclosure = Some(CellEnclosure {
            station_se3_enclosure: Pose3::from_isometry(&Isometry3::translation(0.0, 0.0, 0.3)),
            size_m: [1.0, 1.0, 1.0],
            reflectance: 0.9,
            faces: EnclosureFaces::default(),
        });
        cell
    }

    fn keep() -> KeepOut {
        let corners = [Point3::new(-0.1, -0.1, 0.2), Point3::new(0.1, 0.1, 0.4)];
        KeepOut::new(&corners, 0.1, Some([0.4, 0.0, 0.05]), &[], 0.02)
    }

    #[test]
    fn every_point_of_the_cube_decodes_to_a_valid_cell() {
        let space = SearchSpace::default();
        let (base, keep) = (base(), keep());
        for k in 0..64 {
            let u: Vec<f64> = (0..space.dim())
                .map(|i| ((k * 37 + i * 11) % 97) as f64 / 96.0)
                .collect();
            let d = space.decode(&u, &base, &keep);
            d.cell.validate().unwrap();
            assert!((1..=space.max_lights).contains(&d.cell.lights.len()));
            assert!((0.0..=1.0).contains(&d.violation));
            assert_eq!(d.violation > 0.0, !d.violations.is_empty());
        }
    }

    #[test]
    fn a_table_encodes_and_decodes_back() {
        let space = SearchSpace::default();
        let mut cell = base();
        cell.lights.push(CellLight {
            id: "table".into(),
            station_se3_light: Pose3::identity(),
            power_w: 6.86,
            optical_efficiency: 1.0,
            shape: LightShape::Annulus {
                inner_radius_m: 0.09,
                outer_radius_m: 0.35,
                edge_taper: Some(EdgeTaper {
                    inner_width_m: 0.1,
                    outer_width_m: 0.1,
                }),
            },
        });
        let u = space.encode(&cell).unwrap();
        let back = space.decode(&u, &base(), &keep()).cell;
        let (a, b) = (&cell.lights[0], &back.lights[0]);
        assert!((a.power_w - b.power_w).abs() < 1e-9);
        let LightShape::Annulus {
            inner_radius_m,
            outer_radius_m,
            edge_taper,
        } = &b.shape
        else {
            panic!("not a table")
        };
        assert!((inner_radius_m - 0.09).abs() < 1e-9 && (outer_radius_m - 0.35).abs() < 1e-9);
        assert!((edge_taper.unwrap().inner_width_m - 0.1).abs() < 1e-9);
    }

    #[test]
    fn the_keep_outs_block_the_view_and_the_robot_only() {
        let keep = keep();
        assert_eq!(keep.blocked_by(&Point3::new(0.0, 0.0, 0.3)), Some("view"));
        assert_eq!(keep.blocked_by(&Point3::new(0.42, 0.0, 0.1)), Some("robot"));
        assert_eq!(keep.blocked_by(&Point3::new(-0.4, 0.3, 0.1)), None);
        // In the pupils' plane outside the rig: clear.
        assert_eq!(keep.blocked_by(&Point3::new(0.3, -0.3, 0.0)), None);
    }

    #[test]
    fn the_validated_region_is_the_white_cell_with_strips() {
        let mut white = base();
        white.lights.push(CellLight {
            id: "strip".into(),
            station_se3_light: Pose3::from_isometry(&Isometry3::translation(0.3, 0.0, 0.79)),
            power_w: 10.0,
            optical_efficiency: 1.0,
            shape: LightShape::Area {
                size_m: [0.01, 0.8],
            },
        });
        let notes = outside_validated(&white);
        assert!(notes.is_empty(), "{notes:?}");
        let mut open = white;
        open.enclosure.as_mut().unwrap().faces.ceiling = Some(EnclosureFace::Open);
        assert!(outside_validated(&open).iter().any(|n| n.contains("open")));
    }
}
