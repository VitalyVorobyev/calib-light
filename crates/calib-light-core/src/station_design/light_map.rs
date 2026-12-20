//! Radiance of the display toward one camera under a station: the diffuse image of the ink and
//! the mirror image of the station in the cover.
//!
//! The diffuse part follows the irradiance, which is smooth, so it is computed on a coarse grid
//! and interpolated. The mirror image has the station's edges in it and is traced per node of a
//! fine grid: the camera ray is reflected by the cover and looked up in the station, averaged
//! over the lobe of the face and over the camera's pupil (the image of the station is out of
//! focus when the camera is focused on the target).
//!
//! The cover mirrors at its outer face, `thickness` in front of the ink (etendue's mirror plane,
//! `etendue-radiometry`'s `Plane`): the camera ray to an ink point is reflected where it meets
//! that face. The ink's diffuse light comes through `etendue-radiometry`'s print transfer and the
//! faces reflect by its Fresnel reflectance.

use std::f64::consts::PI;

use etendue_radiometry::{Plane, PrintTransfer, fresnel_reflectance};
use nalgebra::{Isometry3, Point3, Vector3};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use super::design::StationDesign;
use super::emitter::scene_radiance_along;
use super::panel::{DisplayPanel, SpecularLayer};
use super::polarization::FilmPair;
use crate::camera::{CameraRig, CameraSpec};
use crate::geometry::Pose3;
use crate::illumination_map::{IlluminationLayer, TargetIlluminationMap};
use crate::photometry::CameraPhotometry;

/// Front normal of the target in its own frame.
const FRONT_NORMAL: [f64; 3] = [0.0, 0.0, -1.0];
/// Golden angle (rad) of the lobe sample spiral.
const GOLDEN_ANGLE: f64 = 2.399_963_229_728_653;

/// Resolution of a light map.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LightMapOptions {
    /// Nodes `[nx, ny]` of the irradiance grid.
    pub irradiance_nodes: [usize; 2],
    /// Node spacing (m) of the radiance map.
    pub node_step_m: f64,
    /// Lobe samples of a mirror-like face (lobe below 1°) and of a wider lobe.
    pub narrow_lobe_samples: usize,
    pub wide_lobe_samples: usize,
    /// Fraction of the ink's diffuse light that loses the source polarisation.
    pub depolarization: f64,
}

impl Default for LightMapOptions {
    fn default() -> Self {
        Self {
            irradiance_nodes: [11, 15],
            node_step_m: 0.0006,
            narrow_lobe_samples: 7,
            wide_lobe_samples: 48,
            depolarization: 0.9,
        }
    }
}

/// Radiance (W m⁻² sr⁻¹) of one target point toward a camera.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct PointRadiance {
    /// Irradiance of the front face (W m⁻²).
    pub irradiance_w_m2: f64,
    pub white: f64,
    pub black: f64,
    pub specular: f64,
}

/// What a light map needs to know about one camera.
struct Viewer<'a> {
    camera: &'a CameraSpec,
    /// The camera equation at 1 ms of exposure.
    unit: CameraPhotometry,
    world_se3_rig: &'a Pose3,
    pupil: Point3<f64>,
    axis: Vector3<f64>,
    pupil_radius_m: f64,
}

impl<'a> Viewer<'a> {
    fn new(rig: &'a CameraRig, camera: &'a CameraSpec) -> Self {
        let world_se3_cam = camera.world_se3_cam(&rig.world_se3_rig);
        let mut unit_cam = camera.clone();
        unit_cam.exposure_ms = 1.0;
        let unit = unit_cam.photometry();
        Self {
            camera,
            unit,
            world_se3_rig: &rig.world_se3_rig,
            pupil: Point3::from(world_se3_cam.translation.vector),
            axis: world_se3_cam.rotation * Vector3::z(),
            pupil_radius_m: 0.5e-3 * camera.focal_length_mm.value / camera.f_number.value.max(0.5),
        }
    }

    /// Electrons per unit radiance and millisecond at world point `p`; 0 outside the image.
    fn gain_e_per_ms(&self, p: &Point3<f64>, wavelength_nm: f64) -> f64 {
        let Some([u, v]) = self
            .camera
            .project_world([p.x, p.y, p.z], self.world_se3_rig)
        else {
            return 0.0;
        };
        let (w, h) = (
            f64::from(self.camera.width_px),
            f64::from(self.camera.height_px),
        );
        if !(-0.5..w - 0.5).contains(&u) || !(-0.5..h - 0.5).contains(&v) {
            return 0.0;
        }
        self.unit
            .electrons_per_unit_radiance_at([u, v], wavelength_nm)
    }
}

/// What is constant over the points of one panel at one pose under one station.
struct Surface<'a> {
    station: &'a StationDesign,
    diffuse: PrintTransfer,
    layers: Vec<SpecularLayer>,
    films: Option<FilmPair>,
    white: f64,
    black: f64,
    /// The face that mirrors the station: the cover's outer face, or the ink's front without a
    /// cover.
    mirror_plane: Plane,
}

impl<'a> Surface<'a> {
    fn new(
        station: &'a StationDesign,
        panel: &DisplayPanel,
        world_se3_target: &Isometry3<f64>,
    ) -> Self {
        let wl = station.wavelength_nm;
        let thickness = panel.cover.as_ref().map_or(0.0, |c| c.thickness_m.value);
        Self {
            station,
            diffuse: panel.diffuse_optics(),
            layers: panel.specular_layers(),
            films: station.film_pair(),
            white: panel.ink_white.value.sample(wl),
            black: panel.ink_black.value.sample(wl),
            // The front faces the target frame's −Z: the cover's face lies at z = −thickness.
            mirror_plane: Plane::of_frame(world_se3_target, -thickness),
        }
    }
}

/// Mirror-image radiance of the station at `p` for a viewer direction `to_viewer` (unit).
fn specular_radiance(
    surface: &Surface<'_>,
    p: &Point3<f64>,
    normal: &Vector3<f64>,
    to_viewer: &Vector3<f64>,
    viewer: &Viewer<'_>,
    opts: &LightMapOptions,
) -> f64 {
    let cos_v = normal.dot(to_viewer);
    if cos_v <= 0.0 {
        return 0.0;
    }
    let mirror = normal * (2.0 * cos_v) - to_viewer;
    // Where the camera ray to the ink point `p` meets the mirroring face.
    let origin = surface
        .mirror_plane
        .hit(&viewer.pupil, &(p - viewer.pupil))
        .unwrap_or(*p);
    let t1 = mirror.cross(normal);
    let t1 = if t1.norm() > 1e-9 {
        t1.normalize()
    } else {
        mirror.cross(&Vector3::x()).normalize()
    };
    let t2 = mirror.cross(&t1);
    let sigma_pupil = 0.5 * viewer.pupil_radius_m / (viewer.pupil - p).norm().max(1e-6);
    let station = surface.station;
    let mut total = 0.0;
    for layer in &surface.layers {
        let sigma = layer.lobe_sigma_rad.hypot(sigma_pupil);
        let n = if sigma < 1.0_f64.to_radians() {
            opts.narrow_lobe_samples
        } else {
            opts.wide_lobe_samples
        }
        .max(1);
        let mut sum = 0.0;
        for i in 0..n {
            let u = (i as f64 + 0.5) / n as f64;
            let rho = sigma * (-2.0 * (1.0 - u).ln()).sqrt();
            let (s, c) = (i as f64 * GOLDEN_ANGLE).sin_cos();
            let dir = (mirror + (t1 * c + t2 * s) * rho).normalize();
            if dir.dot(normal) > 0.0 {
                sum += scene_radiance_along(&station.emitters, &origin, &dir);
            }
        }
        let reflectance = match &surface.films {
            Some(pair) => pair.specular_reflectance(&(-mirror), normal, layer.ior, &viewer.axis),
            None => fresnel_reflectance(cos_v, layer.ior),
        };
        total += layer.scale * reflectance * sum / n as f64;
    }
    station.drive * total
}

/// Radiance of target point `p` (irradiance `e` given) toward the viewer.
fn point_radiance(
    surface: &Surface<'_>,
    p: &Point3<f64>,
    normal: &Vector3<f64>,
    e: f64,
    viewer: &Viewer<'_>,
    opts: &LightMapOptions,
) -> PointRadiance {
    let to_viewer = (viewer.pupil - p).normalize();
    let cos_v = normal.dot(&to_viewer);
    if cos_v <= 0.0 {
        return PointRadiance::default();
    }
    let films = surface
        .films
        .map_or(1.0, |pair| pair.diffuse_transmission(opts.depolarization));
    let diffuse = |rho: f64| rho * surface.diffuse.factor(rho, cos_v) * e / PI * films;
    PointRadiance {
        irradiance_w_m2: e,
        white: diffuse(surface.white),
        black: diffuse(surface.black),
        specular: specular_radiance(surface, p, normal, &to_viewer, viewer, opts),
    }
}

/// Irradiance (W m⁻²) of the station on a front-face point.
pub fn station_irradiance(station: &StationDesign, p: &Point3<f64>, normal: &Vector3<f64>) -> f64 {
    station.drive
        * station
            .emitters
            .iter()
            .map(|e| e.irradiance_at(p, normal))
            .sum::<f64>()
}

/// Radiance of the target point `xy_m` (target frame) toward `camera`, evaluated directly.
pub fn probe_point(
    station: &StationDesign,
    panel: &DisplayPanel,
    world_se3_target: &Pose3,
    rig: &CameraRig,
    camera: &CameraSpec,
    xy_m: [f64; 2],
    opts: &LightMapOptions,
) -> (PointRadiance, f64) {
    let iso = world_se3_target.to_isometry();
    let normal = iso.rotation * Vector3::from(FRONT_NORMAL);
    let p = iso * Point3::new(xy_m[0], xy_m[1], 0.0);
    let viewer = Viewer::new(rig, camera);
    let e = station_irradiance(station, &p, &normal);
    (
        point_radiance(
            &Surface::new(station, panel, &iso),
            &p,
            &normal,
            e,
            &viewer,
            opts,
        ),
        viewer.gain_e_per_ms(&p, station.wavelength_nm),
    )
}

/// Light map of one view with the camera's response at every node.
#[derive(Debug, Clone, PartialEq)]
pub struct StationViewMap {
    pub map: TargetIlluminationMap,
    /// Electrons per unit radiance and millisecond at every node (0 outside the image).
    pub gain_e_per_ms: Vec<f64>,
}

/// Light map of `panel` at `world_se3_target` toward `camera` under `station`.
pub fn station_view_map(
    station: &StationDesign,
    panel: &DisplayPanel,
    world_se3_target: &Pose3,
    rig: &CameraRig,
    camera: &CameraSpec,
    opts: &LightMapOptions,
) -> StationViewMap {
    let iso = world_se3_target.to_isometry();
    let normal = iso.rotation * Vector3::from(FRONT_NORMAL);
    let [width, height] = panel.active_m;
    let viewer = Viewer::new(rig, camera);
    let surface = Surface::new(station, panel, &iso);
    let at = |i: usize, n: usize, extent: f64| (i as f64 / (n - 1) as f64 - 0.5) * extent;

    let [ex, ey] = opts.irradiance_nodes.map(|n| n.max(2));
    let coarse: Vec<f64> = (0..ex * ey)
        .into_par_iter()
        .map(|k| {
            let p = iso * Point3::new(at(k % ex, ex, width), at(k / ex, ey, height), 0.0);
            station_irradiance(station, &p, &normal)
        })
        .collect();
    let irradiance = |x: f64, y: f64| {
        let cell = |v: f64, extent: f64, n: usize| {
            let t = ((v / extent + 0.5) * (n - 1) as f64).clamp(0.0, (n - 1) as f64);
            let i = (t.floor() as usize).min(n - 2);
            (i, t - i as f64)
        };
        let ((i, fx), (j, fy)) = (cell(x, width, ex), cell(y, height, ey));
        let c = |a: usize, b: usize| coarse[b * ex + a];
        (1.0 - fy) * ((1.0 - fx) * c(i, j) + fx * c(i + 1, j))
            + fy * ((1.0 - fx) * c(i, j + 1) + fx * c(i + 1, j + 1))
    };

    let step = opts.node_step_m.max(1e-4);
    let nx = (width / step).ceil() as usize + 1;
    let ny = (height / step).ceil() as usize + 1;
    let wl = station.wavelength_nm;
    let nodes: Vec<(PointRadiance, f64)> = (0..nx * ny)
        .into_par_iter()
        .map(|k| {
            let (x, y) = (at(k % nx, nx, width), at(k / nx, ny, height));
            let p = iso * Point3::new(x, y, 0.0);
            let gain = viewer.gain_e_per_ms(&p, wl);
            if gain <= 0.0 {
                return (PointRadiance::default(), 0.0);
            }
            let radiance = point_radiance(&surface, &p, &normal, irradiance(x, y), &viewer, opts);
            (radiance, gain)
        })
        .collect();
    StationViewMap {
        map: TargetIlluminationMap {
            nx,
            ny,
            width_m: width,
            height_m: height,
            layers: vec![IlluminationLayer {
                wavelength_nm: wl,
                white_diffuse: nodes.iter().map(|n| n.0.white).collect(),
                black_diffuse: nodes.iter().map(|n| n.0.black).collect(),
                specular: nodes.iter().map(|n| n.0.specular).collect(),
            }],
        },
        gain_e_per_ms: nodes.iter().map(|n| n.1).collect(),
    }
}

/// Levels of one view, in electrons per millisecond of exposure, over the nodes the camera sees.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct ViewLevels {
    /// Nodes inside the image.
    pub n_nodes: usize,
    /// 99.5th percentile of white ink plus glare.
    pub peak_e_per_ms: f64,
    /// 90th percentile of white ink plus glare: what a fixed exposure keeps below full well.
    /// Brighter spots (the mirror image of an LED) are left to saturate.
    pub bright_e_per_ms: f64,
    /// Median, 5th and 95th percentile of the white ink's diffuse level.
    pub white_median_e_per_ms: f64,
    pub white_p05_e_per_ms: f64,
    pub white_p95_e_per_ms: f64,
    /// Median of the black ink's diffuse level.
    pub black_median_e_per_ms: f64,
    /// Median and 95th percentile of glare over white diffuse level.
    pub veil_ratio_median: f64,
    pub veil_ratio_p95: f64,
    /// Change of the glare across one feature diameter over the local white − black modulation:
    /// its 99th percentile, and the share of nodes where it exceeds 0.25 (a mirror edge on the
    /// pattern).
    pub mirror_step_p99: f64,
    pub mirror_edge_share: f64,
}

fn percentile(sorted: &[f64], q: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    sorted[((sorted.len() - 1) as f64 * q).round() as usize]
}

impl StationViewMap {
    /// Levels of the view for features of radius `feature_radius_m`.
    pub fn levels(&self, feature_radius_m: f64) -> ViewLevels {
        let layer = &self.map.layers[0];
        let (nx, ny) = (self.map.nx, self.map.ny);
        let step = self.map.width_m / (nx - 1) as f64;
        let d = ((feature_radius_m / step).round() as usize).max(1);
        let (mut peak, mut white, mut black, mut veil, mut steps) =
            (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
        let seen = |i: usize, j: usize| self.gain_e_per_ms[j * nx + i] > 0.0;
        for j in 0..ny {
            for i in 0..nx {
                let k = j * nx + i;
                let g = self.gain_e_per_ms[k];
                if g <= 0.0 {
                    continue;
                }
                let (w, b, s) = (
                    layer.white_diffuse[k],
                    layer.black_diffuse[k],
                    layer.specular[k],
                );
                peak.push(g * (w + s));
                white.push(g * w);
                black.push(g * b);
                if w > 0.0 {
                    veil.push(s / w);
                }
                let mut change: f64 = 0.0;
                let mut complete = w > b;
                if i >= d && i + d < nx && seen(i - d, j) && seen(i + d, j) {
                    change = change.max((layer.specular[k + d] - layer.specular[k - d]).abs());
                } else {
                    complete = false;
                }
                if j >= d && j + d < ny && seen(i, j - d) && seen(i, j + d) {
                    change =
                        change.max((layer.specular[k + d * nx] - layer.specular[k - d * nx]).abs());
                } else {
                    complete = false;
                }
                if complete {
                    steps.push(change / (w - b));
                }
            }
        }
        for v in [&mut peak, &mut white, &mut black, &mut veil, &mut steps] {
            v.sort_by(f64::total_cmp);
        }
        ViewLevels {
            n_nodes: white.len(),
            peak_e_per_ms: percentile(&peak, 0.995),
            bright_e_per_ms: percentile(&peak, 0.90),
            white_median_e_per_ms: percentile(&white, 0.5),
            white_p05_e_per_ms: percentile(&white, 0.05),
            white_p95_e_per_ms: percentile(&white, 0.95),
            black_median_e_per_ms: percentile(&black, 0.5),
            veil_ratio_median: percentile(&veil, 0.5),
            veil_ratio_p95: percentile(&veil, 0.95),
            mirror_step_p99: percentile(&steps, 0.99),
            mirror_edge_share: if steps.is_empty() {
                0.0
            } else {
                steps.iter().filter(|&&s| s > 0.25).count() as f64 / steps.len() as f64
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::station_design::{RigKind, nominal_rig};

    /// A level target at height `h` mirrors the table plane as seen from the pupil `C` in its
    /// cover's face, `t` below the ink: the target point `p` shows the table point
    /// `C_xy + (p − C)_xy (2(h − t) − C_z) / (h − C_z)` (the mirror was at the ink, `t = 0`, before
    /// the face moved to the cover's top). Inside the annulus' image the glare is the Fresnel
    /// reflectance times the table's radiance, outside it is nothing.
    #[test]
    fn a_level_target_mirrors_the_annulus_at_the_closed_form_radii() {
        let rig = nominal_rig(RigKind::SixCamera);
        let camera = &rig.rig.cameras[0];
        let station = StationDesign::diffuser_table(0.125, 0.350, 0.0, 0.0);
        let panel = DisplayPanel::inkpad_lite_nominal();
        let h = 0.150;
        // Front normal (0, 0, −1) in the target frame: no rotation needed to face down.
        let pose = Pose3 {
            rotation: [0.0, 0.0, 0.0, 1.0],
            translation: [0.0, 0.0, h],
        };
        let opts = LightMapOptions::default();
        let viewer = Viewer::new(&rig.rig, camera);
        let c = viewer.pupil;
        let t = panel.cover.as_ref().unwrap().thickness_m.value;
        let scale = (2.0 * (h - t) - c.z) / (h - c.z);
        let (mut inside, mut outside) = (0, 0);
        for i in 0..=40 {
            for j in 0..=40 {
                let xy = [-0.06 + 0.003 * f64::from(i), -0.09 + 0.0045 * f64::from(j)];
                let (radiance, _) =
                    probe_point(&station, &panel, &pose, &rig.rig, camera, xy, &opts);
                let r = (c.x + (xy[0] - c.x) * scale).hypot(c.y + (xy[1] - c.y) * scale);
                let d = (Point3::new(xy[0], xy[1], h) - c).normalize();
                let fresnel = fresnel_reflectance(-d.dot(&Vector3::new(0.0, 0.0, -1.0)), 1.5);
                if r > 0.135 && r < 0.340 {
                    inside += 1;
                    assert!(
                        (radiance.specular / fresnel - 1.0).abs() < 0.02,
                        "{xy:?}: {} vs {fresnel}",
                        radiance.specular
                    );
                } else if !(0.115..=0.360).contains(&r) {
                    outside += 1;
                    assert!(radiance.specular < 0.02 * fresnel, "{xy:?}");
                }
            }
        }
        assert!(inside > 100 && outside > 100, "{inside} {outside}");
    }
}
