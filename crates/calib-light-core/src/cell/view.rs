//! The per-view predictor: one camera, one target pose, a solved cell; milliseconds.
//!
//! For every marker the camera sees: the target's irradiance there (the lights' closed forms,
//! the walls' and discs' return interpolated over a lattice on the pattern), the print's white
//! and black radiance through the cover (`PrintTransfer`), the veil (the radiance the cover's top
//! face mirrors into the camera: what the mirrored ray meets, times Fresnel's `R(θ)`), each
//! turned into electrons by the camera equation and into DN with the measured sensor (the leaf's
//! `readout`), the blur σ of the tilted lens (`etendue-optics`' budget), and from those the
//! marker's precision, bias and decodability ([`super::marker`]).

use etendue_optics::{BlurSettings, CameraOptics};
use etendue_radiometry::{PrintTransfer, Readout, fresnel_reflectance, readout};
use nalgebra::{Isometry3, Matrix2, Point2, Point3, Vector3};
use serde::{Deserialize, Serialize};

use super::marker::{MarkerImage, RingGeometry, analyse};
use super::solve::{SeenKind, SolvedCell};
use super::structure::{sample_offsets, structure_bias};
use crate::camera::CameraSpec;
use crate::photometry::CameraPhotometry;

/// A camera as the predictor needs it.
#[derive(Debug, Clone)]
pub struct CellCamera {
    pub id: String,
    /// Projection (intrinsics, distortion, sensor tilt), photometry (lens, f-number, exposure,
    /// QE, transmission) and readout (gain, black level, bits, full well, read noise).
    pub spec: CameraSpec,
    /// The projection frame (origin at the entrance pupil, OpenCV axes) in the station frame.
    pub station_se3_cam: Isometry3<f64>,
    /// The lens as `etendue-optics` has it, for the blur budget. Its projection frame is taken to
    /// be the calibrated model's (its entrance pupil at `station_se3_cam`), as etendue's renders
    /// blur (`etendue-synth`'s `BlurCamera`): a point goes to its mechanical frame through this
    /// lens's own `mech_se3_projection`.
    pub blur: CameraOptics,
    /// The blur floor σ (px).
    pub floor_sigma_px: f64,
}

/// The print and its cover.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PrintModel {
    pub white: f64,
    pub black: f64,
    /// A clear cover bonded to the print: its index and thickness (m).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cover: Option<[f64; 2]>,
}

/// A planar coded ring-grid target in the ecosystem target frame (front `+Z`).
#[derive(Debug, Clone)]
pub struct CellTarget {
    pub rings: RingGeometry,
    /// Marker centres (m), target frame.
    pub markers: Vec<[f64; 2]>,
    pub print: PrintModel,
}

/// How finely a view is sampled.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ViewOptions {
    /// Lattice points per side over the pattern for the walls' return.
    pub lattice: usize,
    /// Use every `stride`-th marker (1: all).
    pub stride: usize,
    /// Compute the light's structure at the marker scale (the costliest part; a diagnostic,
    /// off inside the light search).
    pub structure: bool,
    /// A marker counts as saturated when its white level times this reaches full scale: `1.1`
    /// leaves the drive a 10 % margin (the light search judges saturation so).
    pub headroom: f64,
    /// The view sees glare when an emitter's mirror image falls within this (m) of the pattern
    /// ([`super::glare`]); the light search keeps its set-ups this far from glare.
    pub glare_margin_m: f64,
}

impl Default for ViewOptions {
    fn default() -> Self {
        Self {
            lattice: 5,
            stride: 1,
            structure: true,
            headroom: 1.0,
            glare_margin_m: 0.0,
        }
    }
}

/// One view's prediction.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ViewPrediction {
    pub camera: String,
    /// Markers whose centre is in the image, and those wholly in it.
    pub visible: usize,
    pub whole: usize,
    /// Expected markers found among the whole ones.
    pub expected_found: f64,
    /// Medians over the markers in view (DN): the 90th and 10th percentiles within 0.6 pitch, the
    /// veil, and the white level without blur.
    pub white_dn: f64,
    pub black_dn: f64,
    pub veil_dn: f64,
    pub veil_max_dn: f64,
    pub ink_white_dn: f64,
    pub ink_black_dn: f64,
    /// `(white − black)/(white + black)` of the medians.
    pub michelson: f64,
    /// Share of markers whose white is at the top code.
    pub saturated: f64,
    /// Highest over lowest ink white across the view.
    pub nonuniformity: f64,
    /// Median blur σ (px).
    pub blur_sigma_px: f64,
    /// RMS over the whole markers (px): the Cramér–Rao bound, and the light's bias after the
    /// per-view affine part is removed (what a calibration cannot absorb).
    pub crb_rms_px: f64,
    pub bias_rms_px: f64,
    pub bias_after_affine_px: f64,
    /// A light's emitting surface is mirrored into the camera over the pattern.
    pub glare: bool,
    /// Its share of the markers in view.
    pub glare_share: f64,
}

fn median(v: &mut [f64]) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

impl CellCamera {
    fn project(&self, p_cam: &Point3<f64>) -> Option<[f64; 2]> {
        if p_cam.z <= 1e-6 {
            return None;
        }
        let n = Point2::new(p_cam.x / p_cam.z, p_cam.y / p_cam.z);
        let d = self.spec.distortion.distort(n);
        let s = self.spec.sensor_tilt.normalized_to_sensor(d).ok()?;
        Some([
            self.spec.fx * s.x + self.spec.cx,
            self.spec.fy * s.y + self.spec.cy,
        ])
    }

    fn inside(&self, px: &[f64; 2]) -> bool {
        (-0.5..=f64::from(self.spec.width_px) - 0.5).contains(&px[0])
            && (-0.5..=f64::from(self.spec.height_px) - 0.5).contains(&px[1])
    }
}

/// The light at one target point toward one camera.
struct PointLight {
    /// Electrons over the exposure of the white and black ink and of the veil.
    white_e: f64,
    black_e: f64,
    veil_e: f64,
    glare: bool,
}

struct Context<'a> {
    cell: &'a SolvedCell,
    photometry: CameraPhotometry,
    readout: Readout,
    exposure_s: f64,
    wavelength_nm: f64,
    transfer: PrintTransfer,
    print: PrintModel,
    eye: Point3<f64>,
    normal: Vector3<f64>,
    station_se3_target: Isometry3<f64>,
    /// The walls' return on the lattice, row by row, and its rectangle.
    lattice: Vec<f64>,
    shade: Vec<f64>,
    n: usize,
    rect: [f64; 4],
}

impl Context<'_> {
    fn returned(&self, x: f64, y: f64) -> f64 {
        let [x0, y0, x1, y1] = self.rect;
        let last = (self.n - 1) as f64;
        let g = |v: f64, a: f64, b: f64| ((v - a) / (b - a)).clamp(0.0, 1.0) * last;
        let (gx, gy) = (g(x, x0, x1), g(y, y0, y1));
        let (i, j) = ((gx as usize).min(self.n - 2), (gy as usize).min(self.n - 2));
        let (fx, fy) = (gx - i as f64, gy - j as f64);
        let e = |i: usize, j: usize| self.lattice[j * self.n + i];
        (e(i, j) * (1.0 - fx) + e(i + 1, j) * fx) * (1.0 - fy)
            + (e(i, j + 1) * (1.0 - fx) + e(i + 1, j + 1) * fx) * fy
    }

    /// The light at target point `(x, y)` toward the camera; with `pupil` (the entrance pupil's
    /// two half-axes in the station frame) the veil is the mean over four points of its rim.
    fn light(
        &self,
        x: f64,
        y: f64,
        pixel: [f64; 2],
        pupil: Option<[Vector3<f64>; 2]>,
    ) -> PointLight {
        let p = self.station_se3_target * Point3::new(x, y, 0.0);
        let e = self.cell.direct(&p, &self.normal) + self.returned(x, y);
        let to_eye = self.eye - p;
        let cos_v = (to_eye.dot(&self.normal) / to_eye.norm()).clamp(0.0, 1.0);
        let lw = self.print.white * e / std::f64::consts::PI
            * self.transfer.factor(self.print.white, cos_v);
        let lb = self.print.black * e / std::f64::consts::PI
            * self.transfer.factor(self.print.black, cos_v);
        let (mut veil, mut glare) = (0.0, false);
        if let Some([index, thickness]) = self.print.cover {
            let top = p + self.normal * thickness;
            let eyes: Vec<Point3<f64>> = match pupil {
                None => vec![self.eye],
                Some([a, b]) => vec![self.eye + a, self.eye - a, self.eye + b, self.eye - b],
            };
            let mut sum = 0.0;
            for eye in &eyes {
                let d = (top - eye).normalize();
                let r = d - self.normal * (2.0 * d.dot(&self.normal));
                let (radiance, kind) = self.cell.seen_shaded(&top, &r, Some(&self.shade));
                sum += radiance;
                glare |= kind == SeenKind::Emitter && radiance > 0.0;
            }
            veil = fresnel_reflectance(cos_v, index) * sum / eyes.len() as f64;
        }
        let k = self
            .photometry
            .electrons_per_unit_radiance_at(pixel, self.wavelength_nm);
        PointLight {
            white_e: lw * k,
            black_e: lb * k,
            veil_e: veil * k,
            glare,
        }
    }

    fn dn(&self, electrons: f64) -> f64 {
        readout(electrons, self.exposure_s, &self.readout).mean_dn
    }

    fn variance(&self, level_dn: f64) -> f64 {
        let k = self.readout.gain_dn_per_e;
        let dark = self.readout.dark_current_e_per_s * self.exposure_s;
        let signal = ((level_dn - self.readout.black_level_dn) / k - dark).max(0.0);
        readout(signal, self.exposure_s, &self.readout).variance_dn2
    }
}

/// The prediction for `camera` looking at `target` at `station_se3_target` (ecosystem target
/// frame) in `cell`; `None` when the camera sees no marker.
pub fn predict_view(
    cell: &SolvedCell,
    camera: &CellCamera,
    target: &CellTarget,
    station_se3_target: &Isometry3<f64>,
    wavelength_nm: f64,
    options: &ViewOptions,
) -> Option<ViewPrediction> {
    let normal = station_se3_target.rotation * Vector3::z();
    let eye = Point3::from(camera.station_se3_cam.translation.vector);
    let cam_se3_station = camera.station_se3_cam.inverse();
    let (min, max) = target
        .markers
        .iter()
        .fold(([f64::MAX; 2], [f64::MIN; 2]), |(lo, hi), m| {
            (
                [lo[0].min(m[0]), lo[1].min(m[1])],
                [hi[0].max(m[0]), hi[1].max(m[1])],
            )
        });
    let pad = target.rings.outer_ink_m();
    let rect = [min[0] - pad, min[1] - pad, max[0] + pad, max[1] + pad];
    // The target plate (the pattern and a pitch around it) shades the discs below it.
    let plate = {
        let m = target.rings.pitch_m;
        [
            [rect[0] - m, rect[1] - m],
            [rect[2] + m, rect[1] - m],
            [rect[2] + m, rect[3] + m],
            [rect[0] - m, rect[3] + m],
        ]
        .map(|[x, y]| station_se3_target * Point3::new(x, y, 0.0))
    };
    let shade = cell.disc_shading(&plate);
    let n = options.lattice.max(2);
    let lattice: Vec<f64> = (0..n * n)
        .map(|k| {
            let f = |m: usize| m as f64 / (n - 1) as f64;
            let local = Point3::new(
                rect[0] + f(k % n) * (rect[2] - rect[0]),
                rect[1] + f(k / n) * (rect[3] - rect[1]),
                0.0,
            );
            cell.returned_shaded(&(station_se3_target * local), &normal, Some(&shade))
        })
        .collect();
    let transfer = match target.print.cover {
        Some([index, _]) => PrintTransfer::covered(index),
        None => PrintTransfer::bare(),
    };
    let ctx = Context {
        cell,
        photometry: camera.spec.photometry(),
        readout: camera.spec.readout(),
        exposure_s: camera.spec.exposure_ms * 1e-3,
        wavelength_nm,
        transfer,
        print: target.print,
        eye,
        normal,
        station_se3_target: *station_se3_target,
        lattice,
        shade,
        n,
        rect,
    };
    let max_dn = ctx.readout.max_dn();
    let settings =
        BlurSettings::new(wavelength_nm * 1e-9).with_floor_sigma_px(camera.floor_sigma_px);
    let project_target = |x: f64, y: f64| {
        camera.project(&(cam_se3_station * (station_se3_target * Point3::new(x, y, 0.0))))
    };
    let pupil = {
        let radius = 0.5e-3 * camera.spec.focal_length_mm.value / camera.spec.f_number.value;
        let rot = camera.station_se3_cam.rotation;
        [rot * Vector3::x() * radius, rot * Vector3::y() * radius]
    };
    let mut out = ViewPrediction {
        camera: camera.id.clone(),
        ..ViewPrediction::default()
    };
    let (mut whites, mut blacks, mut veils, mut inks_w, mut inks_b, mut sigmas) = (
        Vec::new(),
        Vec::new(),
        Vec::new(),
        Vec::new(),
        Vec::new(),
        Vec::new(),
    );
    let (mut crb2, mut bias2, mut weight) = (0.0, 0.0, 0.0);
    let mut affine_rows: Vec<([f64; 2], [f64; 2], f64)> = Vec::new();
    let (mut saturated, mut glare_n) = (0usize, 0usize);
    for m in target.markers.iter().step_by(options.stride.max(1)) {
        let p = station_se3_target * Point3::new(m[0], m[1], 0.0);
        if (eye - p).dot(&normal) <= 0.0 {
            continue;
        }
        let p_cam = cam_se3_station * p;
        let Some(px) = camera.project(&p_cam).filter(|px| camera.inside(px)) else {
            continue;
        };
        out.visible += 1;
        // The projection's Jacobian (px per m of target), by central differences.
        let d = 2e-4;
        let (Some(xp), Some(xm), Some(yp), Some(ym)) = (
            project_target(m[0] + d, m[1]),
            project_target(m[0] - d, m[1]),
            project_target(m[0], m[1] + d),
            project_target(m[0], m[1] - d),
        ) else {
            continue;
        };
        let jac = Matrix2::new(
            (xp[0] - xm[0]) / (2.0 * d),
            (yp[0] - ym[0]) / (2.0 * d),
            (xp[1] - xm[1]) / (2.0 * d),
            (yp[1] - ym[1]) / (2.0 * d),
        );
        let scale = jac.determinant().abs().sqrt();
        // Whole, as etendue's analysis counts it: the centre at least 0.6 of the nearest
        // neighbour's distance and 2 px inside the image.
        let nearest = jac.svd(false, false).singular_values.min() * target.rings.pitch_m;
        let margin = 0.6 * nearest + 2.0;
        let (w, h_px) = (
            f64::from(camera.spec.width_px),
            f64::from(camera.spec.height_px),
        );
        let whole = (margin..=w - 1.0 - margin).contains(&px[0])
            && (margin..=h_px - 1.0 - margin).contains(&px[1]);
        let p_mech = camera.blur.mech_se3_projection() * p_cam;
        let sigma = camera
            .blur
            .blur_budget(&p_mech, &settings)
            .map_or(4.0, |b| b.sigma_px());
        let c = ctx.light(m[0], m[1], px, None);
        let black_level = ctx.readout.black_level_dn;
        let (w0, b0, v0) = (
            ctx.dn(c.white_e) - black_level,
            ctx.dn(c.black_e) - black_level,
            ctx.dn(c.veil_e) - black_level,
        );
        let white_dn = ctx.dn(c.white_e + c.veil_e);
        let black_dn = ctx.dn(c.black_e + c.veil_e);
        let image = MarkerImage {
            scale_px_per_m: scale,
            sigma_px: sigma,
            white_dn,
            black_dn,
        };
        let res = analyse(&target.rings, &image, &|l| ctx.variance(l), max_dn);
        if whole {
            out.whole += 1;
            out.expected_found += res.p_detect;
        }
        whites.push(res.p90_dn);
        blacks.push(res.p10_dn);
        veils.push(v0);
        inks_w.push(w0 + v0);
        inks_b.push(b0 + v0);
        sigmas.push(sigma);
        if white_dn * options.headroom >= max_dn {
            saturated += 1;
        }
        if c.glare {
            glare_n += 1;
        }
        // Precision over the whole markers, each alike: the same set under every light, so that
        // set-ups compare on the light and not on which markers they lose.
        // A clipped marker is counted in the saturation share, not in the precision (its bound
        // says nothing about a clipped fit); one without contrast is lost.
        let measurable = whole && res.crb_px.is_finite() && white_dn < max_dn;
        if measurable && !options.structure {
            crb2 += res.crb_px * res.crb_px;
            weight += 1.0;
        } else if measurable {
            // The paper level (the white ink and the veil) on the edge circles, the veil seen
            // through the pupil's extent (the camera's defocus of the mirrored cell).
            let values: Vec<f64> = sample_offsets(&target.rings)
                .iter()
                .map(|o| {
                    let l = ctx.light(m[0] + o[0], m[1] + o[1], px, Some(pupil));
                    ctx.dn(l.white_e + l.veil_e)
                })
                .collect();
            let bias = structure_bias(&target.rings, &jac, sigma, white_dn - black_dn, &values);
            crb2 += res.crb_px * res.crb_px;
            bias2 += (bias[0].powi(2) + bias[1].powi(2)) / 2.0;
            weight += 1.0;
            affine_rows.push((px, bias, 1.0));
        }
    }
    if out.visible == 0 {
        return None;
    }
    let count = out.visible as f64;
    out.veil_max_dn = veils.iter().copied().fold(0.0, f64::max);
    let (lo, hi) = inks_w
        .iter()
        .fold((f64::MAX, 0.0_f64), |(lo, hi), v| (lo.min(*v), hi.max(*v)));
    out.nonuniformity = if lo > 0.0 { hi / lo } else { f64::INFINITY };
    out.white_dn = median(&mut whites);
    out.black_dn = median(&mut blacks);
    out.veil_dn = median(&mut veils);
    out.ink_white_dn = median(&mut inks_w);
    out.ink_black_dn = median(&mut inks_b);
    out.blur_sigma_px = median(&mut sigmas);
    out.michelson = if out.white_dn + out.black_dn > 0.0 {
        (out.white_dn - out.black_dn) / (out.white_dn + out.black_dn)
    } else {
        0.0
    };
    out.saturated = saturated as f64 / count;
    // An emitter's image between the markers is glare too.
    if glare_n == 0
        && let Some([_, thickness]) = target.print.cover
    {
        let (lo, hi) = target
            .markers
            .iter()
            .fold(([f64::MAX; 2], [f64::MIN; 2]), |(lo, hi), m| {
                (
                    [lo[0].min(m[0]), lo[1].min(m[1])],
                    [hi[0].max(m[0]), hi[1].max(m[1])],
                )
            });
        let r = target.rings.outer_radius_m;
        let extent = [lo[0] - r, lo[1] - r, hi[0] + r, hi[1] + r];
        if super::glare::mirrored_into_pattern(
            cell,
            &eye,
            station_se3_target,
            thickness,
            extent,
            options.glare_margin_m,
        ) {
            glare_n = 1;
        }
    }
    out.glare = glare_n > 0;
    out.glare_share = glare_n as f64 / count;
    if weight > 0.0 {
        out.crb_rms_px = (crb2 / weight).sqrt();
        out.bias_rms_px = (bias2 / weight).sqrt();
        out.bias_after_affine_px = affine_residual(&affine_rows);
    }
    Some(out)
}

/// RMS per axis of `bias` after a weighted least-squares affine fit in the image position.
fn affine_residual(rows: &[([f64; 2], [f64; 2], f64)]) -> f64 {
    let wsum: f64 = rows.iter().map(|r| r.2).sum();
    if rows.len() < 4 || wsum <= 0.0 {
        return 0.0;
    }
    let mut ata = nalgebra::Matrix3::<f64>::zeros();
    let mut atb = [nalgebra::Vector3::<f64>::zeros(); 2];
    for (px, b, w) in rows {
        let a = nalgebra::Vector3::new(1.0, px[0], px[1]);
        ata += a * a.transpose() * *w;
        for k in 0..2 {
            atb[k] += a * (b[k] * w);
        }
    }
    let Some(inv) = ata.try_inverse() else {
        return 0.0;
    };
    let coef = [inv * atb[0], inv * atb[1]];
    let mut ss = 0.0;
    for (px, b, w) in rows {
        let a = nalgebra::Vector3::new(1.0, px[0], px[1]);
        for k in 0..2 {
            ss += w * (b[k] - a.dot(&coef[k])).powi(2);
        }
    }
    (ss / (2.0 * wsum)).sqrt()
}
