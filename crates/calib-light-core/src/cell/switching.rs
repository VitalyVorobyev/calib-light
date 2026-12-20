//! Lights switched per pose or per camera: a light is off for a view when the camera would see
//! it mirrored over the pattern (the exact mirror-image check of [`super::glare`], with a margin),
//! and each view is predicted with the lights left on (every set of lights solved once).
//!
//! Per pose, a light any camera at the pose would see is off for all of them; per camera, it is
//! off only for the camera that sees it (the cameras then take turns).

use std::collections::HashMap;

use nalgebra::Point3;
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use super::document::CellDocument;
use super::etendue::EtendueStation;
use super::glare::source_images;
use super::light::source;
use super::score::ScoredView;
use super::solve::{SolveOptions, SolvedCell};
use super::view::{Exposure, ViewOptions, predict_view};

/// How the lights are switched.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Switching {
    /// All on, always.
    Static,
    /// A bar any camera would see mirrored at a pose is off for that pose.
    PerPose,
    /// A bar is off only for the camera that would see it (the cameras take turns).
    PerCamera,
}

/// Which lights of `doc` are on, `[pose of poses][camera][light]`.
pub type OnPlan = Vec<Vec<Vec<bool>>>;

/// The switching plan of `doc` over `poses` (indices into `station.poses`).
pub fn switch_plan(
    doc: &CellDocument,
    station: &EtendueStation,
    poses: &[usize],
    switching: Switching,
    margin_m: f64,
) -> OnPlan {
    let n = doc.lights.len();
    let cams = station.cameras.len();
    if switching == Switching::Static {
        return vec![vec![vec![true; n]; cams]; poses.len()];
    }
    let sources: Vec<_> = doc.lights.iter().map(source).collect();
    let t = &station.target;
    let r = t.rings.outer_radius_m;
    let (lo, hi) = t
        .markers
        .iter()
        .fold(([f64::MAX; 2], [f64::MIN; 2]), |(lo, hi), m| {
            (
                [lo[0].min(m[0]), lo[1].min(m[1])],
                [hi[0].max(m[0]), hi[1].max(m[1])],
            )
        });
    let extent = [lo[0] - r, lo[1] - r, hi[0] + r, hi[1] + r];
    let thickness = t.print.cover.map_or(0.0, |c| c[1]);
    poses
        .par_iter()
        .map(|&i| {
            let pose = &station.poses[i];
            let seen: Vec<Vec<bool>> = station
                .cameras
                .iter()
                .map(|c| {
                    let eye = Point3::from(c.station_se3_cam.translation.vector);
                    sources
                        .iter()
                        .map(|s| {
                            !source_images([s], &eye, pose, thickness, extent, margin_m).is_empty()
                        })
                        .collect()
                })
                .collect();
            match switching {
                Switching::PerCamera => seen
                    .iter()
                    .map(|v| v.iter().map(|s| !s).collect())
                    .collect(),
                _ => {
                    let on: Vec<bool> = (0..n).map(|k| !seen.iter().any(|v| v[k])).collect();
                    vec![on; cams]
                }
            }
        })
        .collect()
}

/// Every camera at every pose of `poses` with the lights `on` says, in parallel (each set of
/// lights solved once at `divisions`); with `pose_exposure_ms` (one per entry of `poses`) every
/// camera at a pose takes that exposure.
pub fn predict_switched(
    doc: &CellDocument,
    station: &EtendueStation,
    poses: &[usize],
    on: &OnPlan,
    options: &ViewOptions,
    divisions: usize,
    pose_exposure_ms: Option<&[f64]>,
) -> Vec<ScoredView> {
    let mut sets: Vec<Vec<bool>> = on.iter().flatten().cloned().collect();
    sets.sort();
    sets.dedup();
    let cells: HashMap<Vec<bool>, Option<SolvedCell>> = sets
        .into_par_iter()
        .map(|set| {
            let mut d = doc.clone();
            let mut k = set.iter();
            d.lights.retain(|_| *k.next().unwrap_or(&true));
            let cell = SolvedCell::new(&d, SolveOptions { divisions }).ok();
            (set, cell)
        })
        .collect();
    let jobs: Vec<(usize, usize)> = (0..poses.len())
        .flat_map(|p| (0..station.cameras.len()).map(move |c| (p, c)))
        .collect();
    jobs.par_iter()
        .filter_map(|&(p, c)| {
            let set = &on[p][c];
            let cell = cells.get(set)?.as_ref()?;
            let i = poses[p];
            let camera = &station.cameras[c];
            let mut opts = *options;
            if let Some(ms) = pose_exposure_ms {
                opts.exposure = Exposure::Scaled {
                    scale: ms[p] / camera.spec.exposure_ms.max(1e-9),
                };
            }
            predict_view(
                cell,
                camera,
                &station.target,
                &station.poses[i],
                station.wavelength_nm,
                &opts,
            )
            .map(|prediction| ScoredView {
                pose: i,
                prediction,
                lights: doc
                    .lights
                    .iter()
                    .zip(set)
                    .filter(|(_, on)| **on)
                    .map(|(l, _)| l.id.clone())
                    .collect(),
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::imx287_with_8mm_smount;
    use crate::cell::document::{CellLight, LightShape};
    use crate::cell::marker::RingGeometry;
    use crate::cell::view::{CellCamera, CellTarget, PrintModel, ViewPrediction};
    use crate::geometry::Pose3;
    use etendue_optics::{CameraOptics, Lens};
    use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
    use nalgebra::{Matrix3, Point3, Rotation3};

    /// One camera at the origin looking up, a 7 × 7 ring grid 0.15 m above it facing down, a
    /// dark room.
    fn station() -> EtendueStation {
        let mut spec = imx287_with_8mm_smount("cam", "cam");
        spec.exposure_ms = 10.0;
        let (cx, cy) = (spec.cx, spec.cy);
        let blur = CameraOptics::new(
            Lens::new(0.008, 4.0),
            spec.pixel_pitch_um.value * 1e-6,
            0.15,
            [0.0, 0.0],
            [cx, cy],
        )
        .unwrap();
        let flip = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::PI);
        let pitch = 0.006;
        let markers = (-3..=3)
            .flat_map(|i| (-3..=3).map(move |j| [f64::from(i) * pitch, f64::from(j) * pitch]))
            .collect();
        let pose = |tilt: f64| {
            let t = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), tilt.to_radians());
            Isometry3::from_parts(Translation3::new(0.0, 0.0, 0.15), t * flip)
        };
        EtendueStation {
            cell: CellDocument::empty("test"),
            cameras: vec![CellCamera {
                id: "cam".into(),
                spec,
                station_se3_cam: Isometry3::identity(),
                blur,
                floor_sigma_px: 0.3,
            }],
            target: CellTarget {
                rings: RingGeometry {
                    pitch_m: pitch,
                    inner_radius_m: 0.0012,
                    outer_radius_m: 0.0024,
                    ring_width_m: 0.0006,
                },
                markers,
                print: PrintModel {
                    white: 0.8,
                    black: 0.05,
                    cover: Some([1.5, 0.001]),
                },
            },
            poses: vec![pose(0.0), pose(20.0)],
            flanges: Vec::new(),
            robot_base_m: None,
            wavelength_nm: 850.0,
            notes: Vec::new(),
        }
    }

    /// A pose at `at` whose `+Z` points toward `toward`, `+X` horizontal.
    fn aimed(at: Point3<f64>, toward: Point3<f64>) -> Pose3 {
        let z = (toward - at).normalize();
        let x = Vector3::z()
            .cross(&z)
            .try_normalize(1e-9)
            .unwrap_or_else(Vector3::x);
        let y = z.cross(&x);
        let rot = Rotation3::from_matrix_unchecked(Matrix3::from_columns(&[x, y, z]));
        Pose3::from_isometry(&Isometry3::from_parts(
            Translation3::from(at.coords),
            UnitQuaternion::from_rotation_matrix(&rot),
        ))
    }

    /// Four 0.2 × 0.02 m bars round the axis, aimed at 0.15 m on it, 1 W each, a dark room.
    fn four(radius_m: f64, height_m: f64) -> CellDocument {
        let mut d = CellDocument::empty("bars");
        d.lights = (0..4)
            .map(|k| {
                let a = std::f64::consts::FRAC_PI_2 * f64::from(k);
                let at = Point3::new(radius_m * a.cos(), radius_m * a.sin(), height_m);
                CellLight {
                    id: format!("bar{k}"),
                    station_se3_light: aimed(at, Point3::new(0.0, 0.0, 0.15)),
                    power_w: 1.0,
                    optical_efficiency: 1.0,
                    shape: LightShape::Area {
                        size_m: [0.2, 0.02],
                    },
                }
            })
            .collect();
        d
    }

    #[test]
    fn a_bar_the_camera_sees_mirrored_is_switched_off_and_the_rest_stay_on() {
        let st = station();
        // Bars at 0.05 m round a camera 0.15 m under a level target: all mirrored into view.
        let near = four(0.05, 0.0);
        let on = switch_plan(&near, &st, &[0], Switching::PerPose, 0.03);
        assert_eq!(on[0][0], vec![false; 4]);
        // At 0.15 m none is, level; tilted 20° about y one is.
        let far = four(0.15, 0.0);
        let on = switch_plan(&far, &st, &[0, 1], Switching::PerPose, 0.03);
        assert_eq!(on[0][0], vec![true; 4]);
        assert_eq!(
            on[1][0].iter().filter(|b| !**b).count(),
            1,
            "{:?}",
            on[1][0]
        );
        let views = predict_switched(&far, &st, &[0, 1], &on, &ViewOptions::default(), 8, None);
        assert_eq!(views.len(), 2);
        assert_eq!(views[0].lights.len(), 4);
        assert_eq!(views[1].lights.len(), 3);
    }

    #[test]
    fn auto_exposure_brings_the_paper_to_its_level_and_reports_every_marker() {
        let st = station();
        let doc = four(0.45, -0.05);
        let cell = SolvedCell::new(&doc, SolveOptions { divisions: 8 }).unwrap();
        let base = ViewOptions {
            per_marker: true,
            ..ViewOptions::default()
        };
        let given = predict_view(
            &cell,
            &st.cameras[0],
            &st.target,
            &st.poses[0],
            850.0,
            &base,
        )
        .unwrap();
        assert_eq!(given.exposure_ms, 10.0);
        assert_eq!(given.markers.len(), given.visible);
        let auto = predict_view(
            &cell,
            &st.cameras[0],
            &st.target,
            &st.poses[0],
            850.0,
            &ViewOptions {
                exposure: Exposure::Auto {
                    white_dn: 200.0,
                    max_ms: 1000.0,
                },
                ..base
            },
        )
        .unwrap();
        let black = st.cameras[0].spec.black_level_dn;
        let median = |v: &ViewPrediction| {
            let mut paper: Vec<f64> = v.markers.iter().map(|m| m.white_dn - black).collect();
            paper.sort_by(f64::total_cmp);
            paper[paper.len() / 2]
        };
        // The paper at its level, the exposure scaled by as much (levels are linear in it).
        assert!((median(&auto) - 200.0).abs() < 1.0, "{}", median(&auto));
        let scale = auto.exposure_ms / given.exposure_ms;
        assert!(
            (scale * median(&given) / median(&auto) - 1.0).abs() < 0.01,
            "{scale}"
        );
        assert!(auto.markers.iter().all(|m| !m.saturated));
        // A ceiling below that stops it there.
        let capped = predict_view(
            &cell,
            &st.cameras[0],
            &st.target,
            &st.poses[0],
            850.0,
            &ViewOptions {
                exposure: Exposure::Auto {
                    white_dn: 200.0,
                    max_ms: 0.5 * auto.exposure_ms,
                },
                ..base
            },
        )
        .unwrap();
        assert!((capped.exposure_ms - 0.5 * auto.exposure_ms).abs() < 1e-9);
    }

    #[test]
    fn the_entry_loss_dims_grazing_bars_more_than_steep_ones() {
        let st = station();
        let level = |doc: &CellDocument, entry: bool| {
            let cell = SolvedCell::new(doc, SolveOptions { divisions: 8 }).unwrap();
            predict_view(
                &cell,
                &st.cameras[0],
                &st.target,
                &st.poses[0],
                850.0,
                &ViewOptions {
                    entry_fresnel: entry,
                    ..ViewOptions::default()
                },
            )
            .unwrap()
            .white_dn
        };
        let ratio = |doc: &CellDocument| level(doc, true) / level(doc, false);
        // Bars level with the target light it at about 80° from its normal; bars far below, at
        // about 45°.
        let grazing = ratio(&four(0.45, 0.10));
        let steep = ratio(&four(0.2, -0.05));
        assert!(grazing < 0.8 && steep > 0.95, "{grazing} {steep}");
    }
}
