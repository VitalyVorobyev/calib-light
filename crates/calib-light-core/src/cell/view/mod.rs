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
use etendue_radiometry::PrintTransfer;
use nalgebra::{Isometry3, Matrix2, Point2, Point3, Vector3};
use serde::{Deserialize, Serialize};

mod context;
mod cover;
mod exposure;

pub use exposure::{DEFAULT_MAX_EXPOSURE_MS, Exposure, exposure_scale};

use context::{Context, PointLight};

use super::marker::{MarkerImage, RingGeometry, analyse};
use super::solve::SolvedCell;
use super::structure::{sample_offsets, structure_bias};
use super::yield_model::{MarkerFeatures, found_probability};
use crate::camera::CameraSpec;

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

/// The steepest veil step within one marker's footprint (over a quarter of its radius) that is
/// not a glare, as a share of the marker's white–black difference there. A hard panel edge, an
/// LED or a small bright source mirrored onto the pattern steps the veil by about the marker's
/// contrast or many times it; arm A's soft table, best in the renders on both rigs, by at most
/// [`VALIDATED_STEP_SHARE`]. (Its spread over a whole footprint is larger, up to 1.5 of the
/// contrast where its outer taper is seen at grazing incidence, as much as a hard edge's, so the
/// spread cannot tell the two apart.)
pub const VEIL_STEP_MAX_SHARE: f64 = 0.5;

/// The largest veil step share among the validated arms (arm A, rig 6): a set-up above it is
/// outside the validated region.
pub const VALIDATED_STEP_SHARE: f64 = 0.37;

/// Emitter images checked for a veil step per view, at most.
const STEP_POINTS: usize = 96;

/// One marker's figures (with [`ViewOptions::per_marker`]).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct MarkerPrediction {
    /// Its index in the target's marker list.
    pub index: usize,
    pub pixel: [f64; 2],
    pub whole: bool,
    /// Paper and ink levels with the veil (DN, unblurred), and the veil (DN above black).
    pub white_dn: f64,
    pub black_dn: f64,
    pub veil_dn: f64,
    pub saturated: bool,
    /// Its centre's Cramér–Rao bound (px, per axis; infinite when unmeasurable) and the chance
    /// it is decoded.
    pub crb_px: f64,
    pub p_detect: f64,
    /// Its blur σ (px, the lens's budget with the floor and the pixel).
    #[serde(default)]
    pub sigma_px: f64,
    /// Its scale (px per m of target, the root of the projection's determinant) and its
    /// foreshortening (the projection's least over largest singular value).
    #[serde(default)]
    pub scale_px_per_m: f64,
    #[serde(default)]
    pub aspect: f64,
    /// The angle between its line of sight and the target's normal (degrees).
    #[serde(default)]
    pub obliquity_deg: f64,
    /// The veil's steepest step across its footprint (DN, over a quarter radius), that step's
    /// share of its white–black difference, and the veil's spread over the footprint (DN).
    #[serde(default)]
    pub veil_step_dn: f64,
    #[serde(default)]
    pub veil_step_share: f64,
    #[serde(default)]
    pub veil_spread_dn: f64,
    /// Its distance (m, target frame) to the nearest point of an emitter's mirror image within
    /// 50 mm of the pattern (infinite when there is none).
    #[serde(default)]
    pub mirror_distance_m: f64,
}

/// How far beyond the pattern the per-marker mirror-image distance looks (m).
const MARKER_MIRROR_MARGIN_M: f64 = 0.05;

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
    /// Emitter images are looked for within this (m) of the pattern ([`super::glare`]); the
    /// light search keeps its set-ups this far from a veil step.
    pub glare_margin_m: f64,
    /// A veil step within one marker's footprint larger than this share of the marker's
    /// white–black difference makes the view a veil-step view ([`VEIL_STEP_MAX_SHARE`]).
    pub veil_step_max_share: f64,
    /// The exposure rule.
    pub exposure: Exposure,
    /// Weight each light's direct irradiance by the cover's entry loss at its own incidence
    /// instead of the diffuse mean ([`SolvedCell::direct_entry`]); off by default, which is how
    /// the predictor was validated.
    pub entry_fresnel: bool,
    /// Return every marker's figures.
    pub per_marker: bool,
    /// The precision of the markers expected to be found: each marker's Cramér–Rao bound
    /// weighted by its chance of being decoded (off by default, as validated: every measurable
    /// whole marker alike).
    pub noise_of_found: bool,
}

impl Default for ViewOptions {
    fn default() -> Self {
        Self {
            lattice: 5,
            stride: 1,
            structure: true,
            headroom: 1.0,
            glare_margin_m: 0.0,
            veil_step_max_share: VEIL_STEP_MAX_SHARE,
            exposure: Exposure::AsGiven,
            entry_fresnel: false,
            per_marker: false,
            noise_of_found: false,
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
    /// A light's emitting surface is mirrored into the camera over the pattern (a diagnostic: a
    /// mirrored emitter is judged by its veil, its saturation and [`Self::veil_step`]).
    pub glare: bool,
    /// Its share of the markers in view.
    pub glare_share: f64,
    /// The steepest veil step within one marker's footprint (DN, over a quarter of its radius)
    /// at the emitters' mirror images (the veil through the pupil; the check stops at the first
    /// step over the limit).
    #[serde(default)]
    pub veil_step_dn: f64,
    /// The largest such step as a share of the marker's white–black difference there.
    #[serde(default)]
    pub veil_step_share: f64,
    /// The veil's largest spread over one marker's whole footprint there (DN, a diagnostic: a
    /// soft table seen at grazing incidence spreads as much as a hard edge, but without a step).
    #[serde(default)]
    pub veil_spread_dn: f64,
    /// `veil_step_share` above [`ViewOptions::veil_step_max_share`]: a glint, a hard edge, a
    /// small bright source on the pattern.
    #[serde(default)]
    pub veil_step: bool,
    /// The exposure the view was predicted at (ms).
    #[serde(default)]
    pub exposure_ms: f64,
    /// Every marker in view (with [`ViewOptions::per_marker`]).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub markers: Vec<MarkerPrediction>,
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
    let entry = match (options.entry_fresnel, target.print.cover) {
        (true, Some([index, _])) => Some([
            index,
            1.0 - etendue_radiometry::fresnel_hemispherical_reflectance(index),
        ]),
        _ => None,
    };
    let mut ctx = Context {
        cell,
        photometry: camera.spec.photometry(),
        readout: camera.spec.readout(),
        exposure_s: camera.spec.exposure_ms * 1e-3,
        e_scale: 1.0,
        entry,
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
    // A point on the cover's top (target frame `(x, y)`), and a printed point where the camera
    // sees it through the cover (as etendue's ground truth places it).
    let thickness = target.print.cover.map_or(0.0, |c| c[1]);
    let project_target = |x: f64, y: f64| {
        camera.project(&(cam_se3_station * (station_se3_target * Point3::new(x, y, thickness))))
    };
    let eye_target = station_se3_target.inverse_transform_point(&eye);
    let through_cover = |x: f64, y: f64| match target.print.cover {
        Some([index, t]) => cover::exit_point(&eye_target, [x, y], index, t),
        None => Point3::new(x, y, 0.0),
    };
    let project_print = |x: f64, y: f64| {
        camera.project(&(cam_se3_station * (station_se3_target * through_cover(x, y))))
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
    // The geometry and the light of every marker in view, at the camera's own exposure.
    struct Seen {
        index: usize,
        m: [f64; 2],
        px: [f64; 2],
        jac: Matrix2<f64>,
        scale: f64,
        whole: bool,
        sigma: f64,
        light: PointLight,
    }
    let mut seen: Vec<Seen> = Vec::new();
    let step = options.stride.max(1);
    for (index, m) in target.markers.iter().enumerate().step_by(step) {
        let m = *m;
        let p = station_se3_target * Point3::new(m[0], m[1], 0.0);
        if (eye - p).dot(&normal) <= 0.0 {
            continue;
        }
        let p_cam = cam_se3_station * p;
        let Some(px) = project_print(m[0], m[1]).filter(|px| camera.inside(px)) else {
            continue;
        };
        out.visible += 1;
        // The projection's Jacobian (px per m of target), by central differences.
        let d = 2e-4;
        let (Some(xp), Some(xm), Some(yp), Some(ym)) = (
            project_print(m[0] + d, m[1]),
            project_print(m[0] - d, m[1]),
            project_print(m[0], m[1] + d),
            project_print(m[0], m[1] - d),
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
        let light = ctx.light(m[0], m[1], px, None);
        seen.push(Seen {
            index,
            m,
            px,
            jac,
            scale,
            whole,
            sigma,
            light,
        });
    }
    // The exposure: DN above black are linear in the exposure time (signal and dark current
    // alike) until they clip.
    let e_scale = {
        let gain = ctx.readout.gain_dn_per_e;
        let dark = ctx.readout.dark_current_e_per_s * ctx.exposure_s;
        let mut paper: Vec<f64> = seen
            .iter()
            .map(|s| gain * (s.light.white_e + s.light.veil_e + dark))
            .collect();
        let top =
            (ctx.readout.max_dn() - 1.0) / options.headroom.max(1.0) - ctx.readout.black_level_dn;
        exposure_scale(options.exposure, &mut paper, top, camera.spec.exposure_ms)
    };
    ctx.e_scale = e_scale;
    ctx.exposure_s = camera.spec.exposure_ms * 1e-3 * e_scale;
    out.exposure_ms = camera.spec.exposure_ms * e_scale;
    for s in &seen {
        let c = PointLight {
            white_e: s.light.white_e * e_scale,
            black_e: s.light.black_e * e_scale,
            veil_e: s.light.veil_e * e_scale,
            glare: s.light.glare,
        };
        let (m, px, jac, sigma, whole) = (s.m, s.px, s.jac, s.sigma, s.whole);
        let black_level = ctx.readout.black_level_dn;
        let (w0, b0, v0) = (
            ctx.dn(c.white_e) - black_level,
            ctx.dn(c.black_e) - black_level,
            ctx.dn(c.veil_e) - black_level,
        );
        let white_dn = ctx.dn(c.white_e + c.veil_e);
        let black_dn = ctx.dn(c.black_e + c.veil_e);
        let image = MarkerImage {
            scale_px_per_m: s.scale,
            sigma_px: sigma,
            white_dn,
            black_dn,
        };
        let res = analyse(&target.rings, &image, &|l| ctx.variance(l), max_dn);
        // The chance it is found (`yield_model`): its blur against its own size, clipping, the
        // veil's step across it and the obliquity; not its level.
        let step = ctx.veil_step(m, target.rings.outer_ink_m(), px, pupil);
        let point = station_se3_target * Point3::new(m[0], m[1], 0.0);
        let obliquity_deg = (eye - point)
            .normalize()
            .dot(&normal)
            .clamp(-1.0, 1.0)
            .acos()
            .to_degrees();
        let sv = jac.svd(false, false).singular_values;
        let p_found = found_probability(&MarkerFeatures {
            relative_blur: sigma / (sv.min() * target.rings.outer_radius_m).max(1e-12),
            clipped: white_dn >= max_dn,
            veil_step_share: step.share,
            obliquity_deg,
            contrast_share: (white_dn - black_dn) / max_dn,
        });
        if whole {
            out.whole += 1;
            out.expected_found += p_found;
        }
        whites.push(res.p90_dn);
        blacks.push(res.p10_dn);
        veils.push(v0);
        inks_w.push(w0 + v0);
        inks_b.push(b0 + v0);
        sigmas.push(sigma);
        let clipped = white_dn * options.headroom >= max_dn;
        if clipped {
            saturated += 1;
        }
        if c.glare {
            glare_n += 1;
        }
        if options.per_marker {
            out.markers.push(MarkerPrediction {
                sigma_px: sigma,
                scale_px_per_m: s.scale,
                aspect: sv.min() / sv.max().max(1e-12),
                obliquity_deg,
                veil_step_dn: step.step_dn,
                veil_step_share: step.share,
                veil_spread_dn: step.spread_dn,
                mirror_distance_m: f64::INFINITY,
                index: s.index,
                pixel: px,
                whole,
                white_dn,
                black_dn,
                veil_dn: v0,
                saturated: clipped,
                crb_px: res.crb_px,
                p_detect: if whole { p_found } else { 0.0 },
            });
        }
        // Precision over the whole markers, each alike: the same set under every light, so that
        // set-ups compare on the light and not on which markers they lose.
        // A clipped marker is counted in the saturation share, not in the precision (its bound
        // says nothing about a clipped fit); one without contrast is lost.
        let measurable = whole && res.crb_px.is_finite() && white_dn < max_dn;
        // With `noise_of_found`, each marker weighs by its chance of being decoded: a marker
        // that is lost adds to the lost yield, not to the noise.
        let w = if options.noise_of_found { p_found } else { 1.0 };
        if measurable && !options.structure {
            crb2 += w * res.crb_px * res.crb_px;
            weight += w;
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
            crb2 += w * res.crb_px * res.crb_px;
            bias2 += w * (bias[0].powi(2) + bias[1].powi(2)) / 2.0;
            weight += w;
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
    // The emitters' mirror images over the pattern: a glare as such is judged by the veil it
    // adds (above) and by the step it puts across a marker.
    if let Some([_, thickness]) = target.print.cover {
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
        let images = super::glare::mirror_images(
            cell,
            &eye,
            station_se3_target,
            thickness,
            extent,
            options.glare_margin_m,
        );
        if !images.is_empty() {
            glare_n = glare_n.max(1);
        }
        if options.per_marker {
            let near = super::glare::mirror_images(
                cell,
                &eye,
                station_se3_target,
                thickness,
                extent,
                MARKER_MIRROR_MARGIN_M,
            );
            for mk in &mut out.markers {
                let m = target.markers[mk.index];
                mk.mirror_distance_m = near
                    .iter()
                    .map(|q| (q[0] - m[0]).hypot(q[1] - m[1]))
                    .fold(f64::INFINITY, f64::min);
            }
        }
        let footprint = target.rings.outer_ink_m();
        let stride = images.len().div_ceil(STEP_POINTS).max(1);
        for q in images.iter().step_by(stride) {
            let Some(px) = project_target(q[0], q[1]) else {
                continue;
            };
            let v = ctx.veil_step(*q, footprint, px, pupil);
            out.veil_step_dn = out.veil_step_dn.max(v.step_dn);
            out.veil_step_share = out.veil_step_share.max(v.share);
            out.veil_spread_dn = out.veil_spread_dn.max(v.spread_dn);
            if v.share > options.veil_step_max_share {
                out.veil_step = true;
                break;
            }
        }
    }
    out.glare = glare_n > 0;
    out.glare_share = glare_n as f64 / count;
    if weight > 1e-9 {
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
