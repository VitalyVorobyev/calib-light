//! Reading an etendue station: a scene (cameras, lights, enclosure, kit, target), its scenario
//! (the robot's flange poses) and a photometric document (the measured sensor, the fitted
//! lenses), as the cell predictor takes them. Only the fields the predictor uses are read;
//! files are read in place and nothing of them is written.
//!
//! The station frame is the rig's frame. A camera's pose in the scene is its mechanical frame;
//! its projection frame (the entrance pupil, ADR 0008 of etendue) comes from the scene's optics.
//! The levels use the scene's lens (the station's f-number), the blur the photometric
//! document's fitted lens when it has one, as etendue's renders do.
//!
//! The kit (etendue's `parts`, meshes) becomes what the light model can take: each connected
//! piece of a mesh whose top lies at or below the pupils' plane (`z ≤ 5 cm`) and whose footprint
//! is round or square is a disc (its top face) plus an absorber (its sides); any other piece is
//! an absorber of its area. The robot is an absorber of its links' area.

use std::path::Path;

use etendue_optics::{CameraOptics, FocusReference, Lens};
use nalgebra::{Isometry3, Point3, Translation3, UnitQuaternion, Vector3};
use serde_json::Value;

use super::document::{
    CellAbsorber, CellDisc, CellDocument, CellEnclosure, CellLight, EdgeTaper, EnclosureFace,
    EnclosureFaces, LightShape,
};
use super::glb::mesh_pieces;
use super::marker::RingGeometry;
use super::view::{CellCamera, CellTarget, PrintModel};
use crate::camera::{CameraSpec, DistortionModel, SensorTilt, imx287_with_8mm_smount};
use crate::error::CoreError;
use crate::geometry::Pose3;
use crate::pattern::{RingGridCoding, RingGridLattice, TargetPattern};
use crate::units::{SpectralCurve, Tagged};

/// An etendue station read for the cell predictor.
#[derive(Debug, Clone)]
pub struct EtendueStation {
    pub cell: CellDocument,
    pub cameras: Vec<CellCamera>,
    pub target: CellTarget,
    /// Each capture's target pose (station frame, ecosystem target frame).
    pub poses: Vec<Isometry3<f64>>,
    /// Each capture's robot flange (`tool0`, station frame), when the target hangs from a robot.
    pub flanges: Vec<Isometry3<f64>>,
    /// The robot's base (station frame), when the target hangs from a robot.
    pub robot_base_m: Option<[f64; 3]>,
    pub wavelength_nm: f64,
    /// What was approximated or left out.
    pub notes: Vec<String>,
}

fn bad(what: impl Into<String>) -> CoreError {
    CoreError::ImportError(what.into())
}

fn read(path: &Path) -> Result<Value, CoreError> {
    let text =
        std::fs::read_to_string(path).map_err(|e| bad(format!("{}: {e}", path.display())))?;
    serde_json::from_str(&text).map_err(|e| bad(format!("{}: {e}", path.display())))
}

fn num(v: &Value, what: &str) -> Result<f64, CoreError> {
    v.as_f64()
        .ok_or_else(|| bad(format!("`{what}` is not a number")))
}

fn iso(v: &Value) -> Result<Isometry3<f64>, CoreError> {
    let q = v["rotation"]
        .as_array()
        .ok_or_else(|| bad("a pose without rotation"))?;
    let t = v["translation"]
        .as_array()
        .ok_or_else(|| bad("a pose without translation"))?;
    let f = |a: &Vec<Value>, i: usize| num(&a[i], "pose");
    let quat = nalgebra::Quaternion::new(f(q, 3)?, f(q, 0)?, f(q, 1)?, f(q, 2)?);
    Ok(Isometry3::from_parts(
        Translation3::new(f(t, 0)?, f(t, 1)?, f(t, 2)?),
        UnitQuaternion::from_quaternion(quat),
    ))
}

fn lens(v: &Value) -> Result<Lens, CoreError> {
    Ok(Lens::new(
        num(&v["focal_length_m"], "focal_length_m")?,
        num(&v["f_number"], "f_number")?,
    )
    .with_principal_gap_m(v["principal_gap_m"].as_f64().unwrap_or(0.0))
    .with_entrance_pupil_m(v["entrance_pupil_m"].as_f64().unwrap_or(0.0)))
}

fn optics(v: &Value, principal_point: [f64; 2]) -> Result<CameraOptics, CoreError> {
    let tilt = v["tilt_rad"].as_array().map_or(Ok([0.0, 0.0]), |t| {
        Ok::<_, CoreError>([num(&t[0], "tilt")?, num(&t[1], "tilt")?])
    })?;
    CameraOptics::new(
        lens(&v["lens"])?,
        num(&v["sensor"]["pixel_pitch_m"], "pixel_pitch_m")?,
        num(&v["focus_distance_m"], "focus_distance_m")?,
        tilt,
        principal_point,
    )
    .map_err(|e| bad(format!("optics: {e}")))
}

/// World poses of the frames lights and parts hang from.
struct Frames {
    world_se3: Vec<(String, Isometry3<f64>)>,
}

impl Frames {
    /// The static frames of `scene` (its `frames`, rigs, enclosures and robots) in the world,
    /// each through its parent chain as etendue's frame tree composes it. A frame hanging from a
    /// robot's link moves with it and is left out.
    fn of(scene: &Value) -> Result<Self, CoreError> {
        let mut pending = Vec::new();
        for list in ["frames", "rigs", "enclosures", "robots"] {
            for f in scene[list].as_array().into_iter().flatten() {
                let id = f["id"].as_str().unwrap_or("").to_string();
                let parent = f["parent"].as_str().unwrap_or("world").to_string();
                pending.push((id, parent, iso(&f["parent_se3_self"])?));
            }
        }
        let mut frames = Self {
            world_se3: Vec::new(),
        };
        loop {
            let before = pending.len();
            pending.retain(|(id, parent, local)| match frames.get(parent) {
                Ok(world_se3_parent) => {
                    frames
                        .world_se3
                        .push((id.clone(), world_se3_parent * local));
                    false
                }
                Err(_) => true,
            });
            if pending.len() == before {
                return Ok(frames);
            }
        }
    }

    fn get(&self, id: &str) -> Result<Isometry3<f64>, CoreError> {
        if id == "world" {
            return Ok(Isometry3::identity());
        }
        self.world_se3
            .iter()
            .find(|(k, _)| k == id)
            .map(|(_, p)| *p)
            .ok_or_else(|| bad(format!("unknown frame `{id}`")))
    }
}

/// Read the station of `scene`, `scenario` and `photometric`; the robot's link meshes from
/// `robot_meshes` when given (else beside its manifest). The scene's paths (a part's `mesh`, a
/// robot's `manifest`) are relative to the scene's folder, as etendue reads them.
///
/// # Errors
/// A file that cannot be read or lacks what the predictor needs.
pub fn import_station(
    scene_path: &Path,
    scenario_path: &Path,
    photometric_path: &Path,
    robot_meshes: Option<&Path>,
) -> Result<EtendueStation, CoreError> {
    let scene = read(scene_path)?;
    let scene_dir = scene_path.parent().unwrap_or(Path::new(""));
    let scenario = read(scenario_path)?;
    let photometric = read(photometric_path)?;
    let mut notes = Vec::new();
    let rig = &scene["rigs"][0];
    let rig_id = rig["id"].as_str().unwrap_or("rig").to_string();
    let frames = Frames::of(&scene)?;
    let world_se3_rig = frames.get(&rig_id).map_err(|_| {
        bad(format!(
            "rig `{rig_id}` hangs from `{}`: the predictor takes a rig that stands still",
            rig["parent"].as_str().unwrap_or("world")
        ))
    })?;
    let station_se3_world = world_se3_rig.inverse();
    let to_station = |parent: &Value, local: &Value| -> Result<Isometry3<f64>, CoreError> {
        let world = frames.get(parent.as_str().unwrap_or("world"))? * iso(local)?;
        Ok(station_se3_world * world)
    };
    let wavelength_nm = photometric["wavelength_nm"].as_f64().unwrap_or(405.0);

    // The cell: enclosure, lights, kit.
    let mut cell = CellDocument::empty(scene["description"].as_str().unwrap_or("etendue station"));
    cell.wavelength_nm = wavelength_nm;
    if let Some(e) = scene["enclosures"].as_array().and_then(|a| a.first()) {
        let size = e["size_m"]
            .as_array()
            .ok_or_else(|| bad("an enclosure without size"))?;
        let face = |name: &str| -> Option<EnclosureFace> {
            let f = &e["faces"][name];
            match f["type"].as_str()? {
                "open" => Some(EnclosureFace::Open),
                _ => Some(EnclosureFace::Matte {
                    reflectance: f["reflectance"].as_f64()?,
                }),
            }
        };
        cell.enclosure = Some(CellEnclosure {
            station_se3_enclosure: Pose3::from_isometry(&to_station(
                &e["parent"],
                &e["parent_se3_self"],
            )?),
            size_m: [
                num(&size[0], "size")?,
                num(&size[1], "size")?,
                num(&size[2], "size")?,
            ],
            reflectance: num(&e["reflectance"], "reflectance")?,
            faces: EnclosureFaces {
                x_min: face("x_min"),
                x_max: face("x_max"),
                y_min: face("y_min"),
                y_max: face("y_max"),
                floor: face("floor"),
                ceiling: face("ceiling"),
            },
        });
    }
    for l in scene["lights"].as_array().into_iter().flatten() {
        let id = l["id"].as_str().unwrap_or("").to_string();
        let s = &l["shape"];
        let shape = match s["type"].as_str() {
            Some("annulus") => LightShape::Annulus {
                inner_radius_m: num(&s["inner_radius_m"], "inner_radius_m")?,
                outer_radius_m: num(&s["outer_radius_m"], "outer_radius_m")?,
                edge_taper: s["edge_taper"].as_object().map(|t| EdgeTaper {
                    inner_width_m: t["inner_width_m"].as_f64().unwrap_or(0.0),
                    outer_width_m: t["outer_width_m"].as_f64().unwrap_or(0.0),
                }),
            },
            Some("area") => LightShape::Area {
                size_m: [
                    num(&s["size_m"][0], "size_m")?,
                    num(&s["size_m"][1], "size_m")?,
                ],
            },
            other => {
                notes.push(format!("light `{id}` of shape {other:?} left out"));
                continue;
            }
        };
        cell.lights.push(CellLight {
            id,
            station_se3_light: Pose3::from_isometry(&to_station(
                &l["parent"],
                &l["parent_se3_self"],
            )?),
            power_w: num(&l["power_w"], "power_w")?,
            optical_efficiency: 1.0,
            shape,
        });
    }
    if cell.enclosure.is_some() {
        for part in scene["parts"].as_array().into_iter().flatten() {
            let id = part["id"].as_str().unwrap_or("").to_string();
            let rho = part["reflectance"].as_f64().unwrap_or(0.5);
            let pose = to_station(&part["parent"], &part["parent_se3_self"])?;
            let mesh = scene_dir.join(part["mesh"].as_str().unwrap_or(""));
            match mesh_pieces(&mesh) {
                Ok(pieces) => add_kit(&mut cell, &id, rho, &pose, &pieces),
                Err(e) => notes.push(format!("part `{id}` left out: {e}")),
            }
        }
        if let Some(robot) = scene["robots"].as_array().and_then(|a| a.first())
            && let Some(rho) = robot["reflectance"].as_f64()
        {
            let dir = robot_meshes.map(Path::to_path_buf).or_else(|| {
                robot["manifest"]
                    .as_str()
                    .and_then(|m| scene_dir.join(m).parent().map(|p| p.join("meshes")))
            });
            let area: f64 = dir
                .and_then(|d| std::fs::read_dir(d).ok())
                .into_iter()
                .flatten()
                .flatten()
                .filter(|e| e.path().extension().is_some_and(|x| x == "glb"))
                .filter_map(|e| mesh_pieces(&e.path()).ok())
                .flatten()
                .map(|p| p.area_m2)
                .sum();
            if area > 0.0 {
                cell.absorbers.push(CellAbsorber {
                    id: "robot".into(),
                    area_m2: area,
                    reflectance: rho,
                });
            } else {
                notes.push("the robot's link meshes were not found: robot left out".into());
            }
        }
    }

    // The cameras.
    let sensor = &photometric["sensor"];
    let qe: Vec<[f64; 2]> = sensor["qe_curve"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|p| Some([p[0].as_f64()?, p[1].as_f64()?]))
        .collect();
    let exposure_s = num(&photometric["exposure"]["exposure_s"], "exposure_s")?;
    let mut cameras = Vec::new();
    for c in scene["cameras"].as_array().into_iter().flatten() {
        let id = c["id"].as_str().unwrap_or("").to_string();
        let p = &c["params"];
        let intr = &p["intrinsics"];
        let (fx, fy, cx, cy) = (
            num(&intr["fx"], "fx")?,
            num(&intr["fy"], "fy")?,
            num(&intr["cx"], "cx")?,
            num(&intr["cy"], "cy")?,
        );
        let scene_optics = optics(&c["optics"], [cx, cy])?;
        let rig_se3_mech = iso(&c["parent_se3_self"])?;
        let station_se3_cam = rig_se3_mech * scene_optics.mech_se3_projection();
        let mut spec: CameraSpec = imx287_with_8mm_smount(id.clone(), id.clone());
        let res = &c["resolution"];
        spec.width_px = res[0].as_u64().unwrap_or(720) as u32;
        spec.height_px = res[1].as_u64().unwrap_or(540) as u32;
        fn measured<T>(v: T) -> Tagged<T> {
            Tagged::measured(v, Some("etendue photometric document".into()))
        }
        spec.pixel_pitch_um = measured(scene_optics.pixel_pitch_m() * 1e6);
        (spec.fx, spec.fy, spec.cx, spec.cy) = (fx, fy, cx, cy);
        let d = &p["distortion"];
        spec.distortion = match d["type"].as_str() {
            Some("brown_conrady5") => DistortionModel::BrownConrady5 {
                k1: d["k1"].as_f64().unwrap_or(0.0),
                k2: d["k2"].as_f64().unwrap_or(0.0),
                k3: d["k3"].as_f64().unwrap_or(0.0),
                p1: d["p1"].as_f64().unwrap_or(0.0),
                p2: d["p2"].as_f64().unwrap_or(0.0),
                iters: 12,
            },
            _ => DistortionModel::None,
        };
        spec.sensor_tilt = match p["sensor"]["type"].as_str() {
            Some("scheimpflug") => SensorTilt::Scheimpflug {
                tilt_x: p["sensor"]["tilt_x"].as_f64().unwrap_or(0.0),
                tilt_y: p["sensor"]["tilt_y"].as_f64().unwrap_or(0.0),
            },
            _ => SensorTilt::Identity,
        };
        let l = scene_optics.lens();
        spec.f_number = measured(l.f_number);
        spec.focal_length_mm = measured(l.focal_length_m * 1e3);
        spec.pupil_magnification = measured(l.pupil_magnification());
        spec.focus_distance_m = scene_optics.focus_distance_from_m(FocusReference::EntrancePupil);
        let t = photometric["lens_transmission"].as_f64().unwrap_or(0.85);
        spec.lens_transmission =
            measured(SpectralCurve::from_points(vec![[300.0, t], [1100.0, t]]));
        if !qe.is_empty() {
            spec.qe = measured(SpectralCurve::from_points(qe.clone()));
        }
        spec.exposure_ms = exposure_s * 1e3;
        spec.full_well_e = measured(sensor["well_depth_e"].as_f64().unwrap_or(33_000.0));
        spec.read_noise_e = measured(sensor["read_noise_e"].as_f64().unwrap_or(0.0));
        spec.dark_current_e_s = measured(sensor["dark_current_e_per_s"].as_f64().unwrap_or(0.0));
        spec.bit_depth = photometric["bits"].as_u64().unwrap_or(12) as u8;
        spec.gain_dn_per_e = measured(photometric["gain_dn_per_electron"].as_f64().unwrap_or(1.0));
        spec.black_level_dn = photometric["black_level_dn"].as_f64().unwrap_or(0.0);
        let fitted = &photometric["blur"][&id];
        let (blur, floor) = if fitted.is_object() {
            (
                optics(&fitted["optics"], [cx, cy])?,
                fitted["floor_sigma_px"].as_f64().unwrap_or(0.0),
            )
        } else {
            notes.push(format!(
                "camera `{id}`: no fitted lens, the scene's blurs it"
            ));
            (scene_optics.clone(), 0.0)
        };
        cameras.push(CellCamera {
            id,
            spec,
            station_se3_cam,
            blur,
            floor_sigma_px: floor,
        });
    }

    // The target and its poses.
    let t = &scene["targets"][0];
    let board = &t["geometry"]["board"];
    if board["kind"].as_str() != Some("ringgrid") {
        return Err(bad("the predictor takes a ring-grid target"));
    }
    let rings = RingGeometry {
        pitch_m: num(&board["pitch_m"], "pitch_m")?,
        inner_radius_m: num(&board["marker_inner_radius_m"], "marker_inner_radius_m")?,
        outer_radius_m: num(&board["marker_outer_radius_m"], "marker_outer_radius_m")?,
        ring_width_m: num(&board["marker_ring_width_m"], "marker_ring_width_m")?,
    };
    let pattern = TargetPattern::RingGrid {
        lattice: RingGridLattice::Hex,
        coding: RingGridCoding::Coded,
        rows: board["rows"].as_u64().unwrap_or(1) as u32,
        long_row_cols: board["long_row_cols"].as_u64().unwrap_or(1) as u32,
        pitch_m: rings.pitch_m,
        outer_radius_m: rings.outer_radius_m,
        inner_radius_m: rings.inner_radius_m,
        ring_width_m: Some(rings.ring_width_m),
    };
    let markers: Vec<[f64; 2]> = pattern
        .compile()?
        .ground_truth_features()
        .iter()
        .map(|f| [f.position_target_m[0], -f.position_target_m[1]])
        .collect();
    let s = &t["surface"];
    let cover = s["cover"].as_object().map(|c| {
        if c.get("finish").and_then(|f| f["type"].as_str()) != Some("clear") {
            notes.push("the cover is not clear: modelled as clear".into());
        }
        [
            c.get("refractive_index")
                .and_then(Value::as_f64)
                .unwrap_or(1.5),
            c.get("thickness_m")
                .and_then(Value::as_f64)
                .unwrap_or(0.0015),
        ]
    });
    let target = CellTarget {
        rings,
        markers,
        print: PrintModel {
            white: s["white_reflectance"].as_f64().unwrap_or(0.8),
            black: s["black_reflectance"].as_f64().unwrap_or(0.04),
            cover,
        },
    };
    let tool_se3_target = iso(&t["parent_se3_self"])?;
    let robot_id = t["parent"]
        .as_str()
        .unwrap_or("")
        .split('/')
        .next()
        .unwrap_or("")
        .to_string();
    let world_se3_base = frames.get(&robot_id)?;
    let base = (station_se3_world * world_se3_base).translation.vector;
    let robot_base_m = (!robot_id.is_empty()).then(|| [base.x, base.y, base.z]);
    let mut poses = Vec::new();
    let mut flanges = Vec::new();
    let mut last: Option<Isometry3<f64>> = None;
    for step in scenario["steps"].as_array().into_iter().flatten() {
        if step["base_se3_tool"].is_object() {
            last = Some(iso(&step["base_se3_tool"])?);
        }
        if step["type"].as_str() == Some("capture")
            && let Some(base_se3_tool) = last
        {
            let flange = station_se3_world * world_se3_base * base_se3_tool;
            poses.push(flange * tool_se3_target);
            flanges.push(flange);
        }
    }
    Ok(EtendueStation {
        cell,
        cameras,
        target,
        poses,
        flanges,
        robot_base_m,
        wavelength_nm,
        notes,
    })
}

/// A part's mesh pieces as discs and absorbers (module docs).
fn add_kit(
    cell: &mut CellDocument,
    id: &str,
    rho: f64,
    pose: &Isometry3<f64>,
    pieces: &[super::glb::MeshPiece],
) {
    for (k, piece) in pieces.iter().enumerate() {
        let corners = (0..8).map(|c| {
            let pick = |axis: usize| {
                if c >> axis & 1 == 0 {
                    piece.min[axis]
                } else {
                    piece.max[axis]
                }
            };
            pose * Point3::new(pick(0), pick(1), pick(2))
        });
        let (lo, hi) = corners.fold(([f64::MAX; 3], [f64::MIN; 3]), |(lo, hi), p| {
            (
                [lo[0].min(p.x), lo[1].min(p.y), lo[2].min(p.z)],
                [hi[0].max(p.x), hi[1].max(p.y), hi[2].max(p.z)],
            )
        });
        let (wx, wy) = (hi[0] - lo[0], hi[1] - lo[1]);
        let round = wx.max(wy) <= 1.5 * wx.min(wy).max(1e-9);
        let upright = (pose.rotation * Vector3::z()).z > 0.999;
        if round && upright && hi[2] <= 0.05 {
            let radius = 0.25 * (wx + wy);
            let top = std::f64::consts::PI * radius * radius;
            cell.discs.push(CellDisc {
                id: format!("{id}#{k}"),
                centre_m: [0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1]), hi[2]],
                radius_m: radius,
                reflectance: rho,
            });
            let sides = (piece.area_m2 - 2.0 * top).max(0.0);
            if sides > 0.0 {
                cell.absorbers.push(CellAbsorber {
                    id: format!("{id}#{k}"),
                    area_m2: sides,
                    reflectance: rho,
                });
            }
        } else {
            cell.absorbers.push(CellAbsorber {
                id: format!("{id}#{k}"),
                area_m2: piece.area_m2,
                reflectance: rho,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn at(x: f64, y: f64, z: f64) -> Value {
        json!({"rotation": [0.0, 0.0, 0.0, 1.0], "translation": [x, y, z]})
    }

    #[test]
    fn frames_compose_through_their_parents_and_skip_robot_links() {
        // A rig on a stand that stands on the floor frame, listed before its parents.
        let scene = json!({
            "rigs": [{"id": "rig", "parent": "stand", "parent_se3_self": at(0.0, 0.0, 0.55)}],
            "frames": [
                {"id": "stand", "parent": "floor", "parent_se3_self": at(0.45, -0.75, 0.0)},
                {"id": "floor", "parent_se3_self": at(0.0, 0.0, -0.1)},
                {"id": "tool", "parent": "ur5e/tool0", "parent_se3_self": at(0.0, 0.0, 0.1)}
            ],
            "robots": [{"id": "ur5e", "parent": "world", "parent_se3_self": at(1.0, 0.0, 0.0)}]
        });
        let frames = Frames::of(&scene).unwrap();
        let rig = frames.get("rig").unwrap().translation.vector;
        assert!(
            (rig - Vector3::new(0.45, -0.75, 0.45)).norm() < 1e-12,
            "{rig}"
        );
        assert!((frames.get("ur5e").unwrap().translation.vector.x - 1.0).abs() < 1e-12);
        assert!(frames.get("tool").is_err());
        assert!(frames.get("world").is_ok());
    }
}
