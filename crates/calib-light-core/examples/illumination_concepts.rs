//! The numbers of `docs/illumination_concepts.md`: the ceiling a perfect light allows, the map of
//! what the target's glossy cover mirrors into the cameras, what a uniform veil costs, and one
//! hand-made instance per illumination concept on the cell predictor. Analytic only; seconds.
//!
//! ```bash
//! CALIB_LIGHT_P29_MANIFEST=<p29_manifest.json> \
//!   cargo run --release -p calib-light-core --example illumination_concepts
//! ```
//!
//! The manifest and the station documents it names are private: the output holds aggregates.

use std::f64::consts::PI;

use calib_light_core::cell::marker::{MarkerImage, analyse};
use calib_light_core::cell::validate::{ArmEntry, ValidationManifest};
use calib_light_core::cell::{
    CellCamera, CellDocument, CellEnclosure, CellLight, CellTarget, EtendueStation, LightShape,
    ScoredView, SolveOptions, SolvedCell, ViewOptions, import_station, predict_volume,
};
use calib_light_core::geometry::Pose3;
use nalgebra::{
    Isometry3, Matrix3, Point2, Point3, Rotation3, Translation3, UnitQuaternion, Vector3,
};

/// The detector's efficiency against the Cramér–Rao bound (`docs/measurements/cell_objective_p29.md`).
const KAPPA: f64 = 1.18;
/// Where an exposure is set: the unblurred white of the brightest view (DN of 255).
const WHITE_DN: f64 = 200.0;
/// A mirrored light counts when its image falls within this of the pattern (m): the size of a
/// source, the cover's lobe and a placement tolerance.
const MIRROR_MARGIN_M: f64 = 0.015;

struct Rig {
    name: &'static str,
    station: EtendueStation,
    /// The pattern's rectangle in the target frame.
    rect: [f64; 4],
}

fn load(manifest: &ValidationManifest, rig: &str, arm: &str) -> EtendueStation {
    let e: &ArmEntry = manifest
        .arms
        .iter()
        .find(|a| a.rig == rig && a.arm == arm)
        .expect("arm in manifest");
    import_station(
        &e.scene,
        &e.scenario,
        &e.photometric,
        e.robot_meshes.as_deref(),
    )
    .expect("station")
}

fn pattern_rect(t: &CellTarget) -> [f64; 4] {
    let pad = t.rings.outer_ink_m();
    let mut r = [f64::MAX, f64::MAX, f64::MIN, f64::MIN];
    for m in &t.markers {
        r = [
            r[0].min(m[0] - pad),
            r[1].min(m[1] - pad),
            r[2].max(m[0] + pad),
            r[3].max(m[1] + pad),
        ];
    }
    r
}

fn height_mm(pose: &Isometry3<f64>) -> f64 {
    (pose.translation.vector.z * 1e3 / 25.0).round() * 25.0
}

fn tilt_deg(pose: &Isometry3<f64>) -> f64 {
    let n = pose.rotation * Vector3::z();
    (-n.z).clamp(-1.0, 1.0).acos().to_degrees()
}

fn project(cam: &CellCamera, p_station: &Point3<f64>) -> Option<[f64; 2]> {
    let p = cam.station_se3_cam.inverse() * p_station;
    if p.z <= 1e-6 {
        return None;
    }
    let d = cam
        .spec
        .distortion
        .distort(Point2::new(p.x / p.z, p.y / p.z));
    let s = cam.spec.sensor_tilt.normalized_to_sensor(d).ok()?;
    let px = [
        cam.spec.fx * s.x + cam.spec.cx,
        cam.spec.fy * s.y + cam.spec.cy,
    ];
    ((0.0..f64::from(cam.spec.width_px)).contains(&px[0])
        && (0.0..f64::from(cam.spec.height_px)).contains(&px[1]))
    .then_some(px)
}

/// Whether `cam` sees the point `q` mirrored in the cover over the pattern (within `margin`).
fn mirrored(
    cam: &CellCamera,
    pose: &Isometry3<f64>,
    rig: &Rig,
    q: &Point3<f64>,
    margin: f64,
) -> bool {
    let n = pose.rotation * Vector3::z();
    let thickness = rig.station.target.print.cover.map_or(0.0, |c| c[1]);
    let p0 = pose * Point3::new(0.0, 0.0, thickness);
    let eye = Point3::from(cam.station_se3_cam.translation.vector);
    let (dq, de) = ((q - p0).dot(&n), (eye - p0).dot(&n));
    if dq <= 0.0 || de <= 0.0 {
        return false;
    }
    let image = q - n * (2.0 * dq);
    let x = eye + (image - eye) * (de / (de + dq));
    let t = pose.inverse() * x;
    let r = rig.rect;
    (r[0] - margin..=r[2] + margin).contains(&t.x)
        && (r[1] - margin..=r[3] + margin).contains(&t.y)
        && project(cam, &x).is_some()
}

/// Views (camera × pose) in which `q` is mirrored, among the poses `keep` selects.
fn mirrored_views(rig: &Rig, q: &Point3<f64>, keep: &dyn Fn(&Isometry3<f64>) -> bool) -> usize {
    rig.station
        .poses
        .iter()
        .filter(|p| keep(p))
        .map(|p| {
            rig.station
                .cameras
                .iter()
                .filter(|c| mirrored(c, p, rig, q, MIRROR_MARGIN_M))
                .count()
        })
        .sum()
}

const AZIMUTHS: usize = 72;

fn ring_point(r: f64, z: f64, k: usize) -> Point3<f64> {
    let a = 2.0 * PI * k as f64 / AZIMUTHS as f64;
    Point3::new(r * a.cos(), r * a.sin(), z)
}

/// The mirror map: for a small source at radius `r` and height `z` (station frame: the pupils at
/// `z = 0`, the target above), the share of azimuths at which some camera sees it mirrored at some
/// pose.
fn mirror_map(rigs: &[&Rig], label: &str, keep: &dyn Fn(&Isometry3<f64>) -> bool) {
    println!(
        "\nmirror map, {label}: % of azimuths mirrored into some view (rows z mm, columns r mm)"
    );
    let radii: Vec<f64> = (0..=16).map(|i| 0.05 * i as f64).collect();
    print!("{:>6}", "z\\r");
    for r in &radii {
        print!("{:>5.0}", r * 1e3);
    }
    println!();
    for iz in (-8..=3).rev() {
        let z = 0.05 * iz as f64;
        print!("{:>6.0}", z * 1e3);
        for r in &radii {
            let blocked = (0..AZIMUTHS)
                .filter(|k| {
                    rigs.iter()
                        .any(|rig| mirrored_views(rig, &ring_point(*r, z, *k), keep) > 0)
                })
                .count();
            print!("{:>5.0}", 100.0 * blocked as f64 / AZIMUTHS as f64);
        }
        println!();
    }
}

/// The mirrored directions (a source far away): the share of the hemisphere below the target
/// that some view mirrors, and the largest angle from straight down.
fn mirror_directions(rigs: &[&Rig], label: &str, keep: &dyn Fn(&Isometry3<f64>) -> bool) {
    let (mut solid, mut total, mut max_angle) = (0.0, 0.0, 0.0_f64);
    let mut free_from = 0.0_f64;
    for i in 0..90 {
        let theta = (i as f64 + 0.5).to_radians();
        let w = theta.sin();
        let mut any = 0usize;
        for k in 0..AZIMUTHS {
            let a = 2.0 * PI * k as f64 / AZIMUTHS as f64;
            let q = Point3::new(
                50.0 * theta.sin() * a.cos(),
                50.0 * theta.sin() * a.sin(),
                -50.0 * theta.cos(),
            );
            if rigs.iter().any(|rig| mirrored_views(rig, &q, keep) > 0) {
                any += 1;
            }
        }
        solid += w * any as f64;
        total += w * AZIMUTHS as f64;
        if any > 0 {
            max_angle = max_angle.max(i as f64 + 1.0);
        }
        if any == AZIMUTHS {
            free_from = i as f64 + 1.0;
        }
    }
    println!(
        "mirrored directions, {label}: {:.0} % of the lower hemisphere; every azimuth mirrored up to {free_from:.0}° from straight down, some up to {max_angle:.0}°",
        100.0 * solid / total
    );
}

/// A pose whose `+Z` points from `at` toward `toward`, `+X` horizontal.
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

fn bar(id: &str, at: Point3<f64>, toward: Point3<f64>, size: [f64; 2]) -> CellLight {
    CellLight {
        id: id.into(),
        station_se3_light: aimed(at, toward),
        power_w: 1.0,
        optical_efficiency: 1.0,
        shape: LightShape::Area { size_m: size },
    }
}

fn led_ring(id: &str, radius: f64, z: f64, count: usize, aim_deg: f64, fwhm_deg: f64) -> CellLight {
    CellLight {
        id: id.into(),
        station_se3_light: Pose3::from_isometry(&Isometry3::translation(0.0, 0.0, z)),
        power_w: 1.0,
        optical_efficiency: 1.0,
        shape: LightShape::LedRing {
            radius_m: radius,
            count,
            aim_elevation_deg: aim_deg,
            fwhm_deg,
            phase_deg: 0.0,
            emitter_radius_m: 0.0025,
        },
    }
}

fn open_room(id: &str, lights: Vec<CellLight>) -> CellDocument {
    let mut doc = CellDocument::empty(id);
    doc.lights = lights;
    doc
}

/// The lights that are on at a pose (a time-multiplexed station).
type LightsFor<'a> = &'a dyn Fn(&Isometry3<f64>) -> CellDocument;

/// How a concept's exposure is set.
#[derive(Clone, Copy, PartialEq)]
enum Exposure {
    /// The station's fixed exposure and the document's power, as rendered.
    AsIs,
    /// One exposure for all views: the brightest view's white at `white_dn`.
    Fixed,
    /// Each pose its own exposure (all cameras alike).
    PerPose,
    /// Each camera at each pose its own exposure.
    PerView,
}

#[derive(Default, Clone)]
struct Summary {
    yield_all: f64,
    by_height: Vec<(f64, f64)>,
    noise_px: f64,
    structure_px: f64,
    white: f64,
    black: f64,
    veil: f64,
    veil_max: f64,
    glare_views: usize,
    views: usize,
    views_lost: usize,
    /// Exposure × power against the station's (the photons asked for), least and most.
    drive: [f64; 2],
    saturated: f64,
    /// Views with a marker lost under a saturated mirror image (left out of the noise).
    blinded: usize,
}

fn median(v: &mut [f64]) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

fn summarise(
    rig: &Rig,
    views: &[ScoredView],
    drive: [f64; 2],
    lights: &dyn Fn(usize) -> CellDocument,
) -> Summary {
    let mut s = Summary {
        views: views.len(),
        drive,
        ..Summary::default()
    };
    let (mut whole, mut found, mut crb2, mut crb_n, mut b2) = (0.0, 0.0, 0.0, 0.0, 0.0);
    let mut heights: Vec<(f64, f64, f64)> = Vec::new();
    let (mut w, mut b, mut v) = (Vec::new(), Vec::new(), Vec::new());
    for sv in views {
        let p = &sv.prediction;
        let n = p.whole as f64;
        whole += n;
        found += p.expected_found;
        if p.crb_rms_px.is_finite() {
            crb2 += n * p.crb_rms_px.powi(2);
            crb_n += n;
        } else {
            s.blinded += 1;
        }
        b2 += n * p.bias_after_affine_px.powi(2);
        let h = height_mm(&rig.station.poses[sv.pose]);
        match heights.iter_mut().find(|r| r.0 == h) {
            Some(r) => {
                r.1 += p.expected_found;
                r.2 += n;
            }
            None => heights.push((h, p.expected_found, n)),
        }
        w.push(p.white_dn);
        b.push(p.black_dn);
        v.push(p.veil_dn);
        s.veil_max = s.veil_max.max(p.veil_max_dn);
        s.saturated += p.saturated / views.len() as f64;
        if p.whole >= 20 && p.expected_found < 0.8 * n {
            s.views_lost += 1;
        }
    }
    // Glare by the exact mirror image of each light's centre and corners, with the margin.
    for (i, pose) in rig.station.poses.iter().enumerate() {
        for cam in &rig.station.cameras {
            if !views
                .iter()
                .any(|sv| sv.pose == i && sv.prediction.camera == cam.id)
            {
                continue;
            }
            if light_points(&lights(i))
                .iter()
                .any(|q| mirrored(cam, pose, rig, q, MIRROR_MARGIN_M))
            {
                s.glare_views += 1;
            }
        }
    }
    heights.sort_by(|a, b| a.0.total_cmp(&b.0));
    s.by_height = heights
        .into_iter()
        .map(|(h, f, n)| (h, if n > 0.0 { f / n } else { 0.0 }))
        .collect();
    s.yield_all = found / whole.max(1.0);
    s.noise_px = KAPPA * (crb2 / crb_n.max(1.0)).sqrt();
    s.structure_px = (b2 / whole.max(1.0)).sqrt();
    s.white = median(&mut w);
    s.black = median(&mut b);
    s.veil = median(&mut v);
    s
}

/// Points on the lights' emitting surfaces (centre, corners, LEDs; an annulus on three circles).
fn light_points(doc: &CellDocument) -> Vec<Point3<f64>> {
    let mut out = Vec::new();
    for l in &doc.lights {
        if l.power_w <= 0.0 {
            continue;
        }
        let pose = l.station_se3_light.to_isometry();
        match &l.shape {
            LightShape::Area { size_m } => {
                for (u, v) in [
                    (0.0, 0.0),
                    (0.5, 0.5),
                    (-0.5, 0.5),
                    (0.5, -0.5),
                    (-0.5, -0.5),
                    (0.5, 0.0),
                    (-0.5, 0.0),
                ] {
                    out.push(pose * Point3::new(u * size_m[0], v * size_m[1], 0.0));
                }
            }
            LightShape::LedRing {
                radius_m,
                count,
                phase_deg,
                ..
            } => {
                for k in 0..*count {
                    let a = phase_deg.to_radians() + 2.0 * PI * k as f64 / *count as f64;
                    out.push(pose * Point3::new(radius_m * a.cos(), radius_m * a.sin(), 0.0));
                }
            }
            LightShape::Annulus {
                inner_radius_m,
                outer_radius_m,
                ..
            } => {
                for f in [0.25, 0.5, 0.75] {
                    let r = inner_radius_m + f * (outer_radius_m - inner_radius_m);
                    for k in 0..36 {
                        let a = 2.0 * PI * f64::from(k) / 36.0;
                        out.push(pose * Point3::new(r * a.cos(), r * a.sin(), 0.0));
                    }
                }
            }
        }
    }
    out
}

fn with_exposure(cams: &[CellCamera], scale: f64) -> Vec<CellCamera> {
    cams.iter()
        .map(|c| {
            let mut c = c.clone();
            c.spec.exposure_ms *= scale;
            c
        })
        .collect()
}

/// The predictor on `doc` for `rig`, with the exposure rule `exposure`. `lights_for`, when given,
/// switches lights per pose (a time-multiplexed station): it returns the document for a pose.
fn evaluate(
    rig: &Rig,
    doc: &CellDocument,
    exposure: Exposure,
    white_dn: f64,
    cameras: &[CellCamera],
    lights_for: Option<LightsFor<'_>>,
) -> Summary {
    let st = &rig.station;
    let opts = ViewOptions::default();
    let solve = |d: &CellDocument| SolvedCell::new(d, SolveOptions { divisions: 8 }).expect("cell");
    let base = solve(doc);
    let predict = |cell: &SolvedCell, cams: &[CellCamera], pose: usize| -> Vec<ScoredView> {
        predict_volume(
            cell,
            cams,
            &st.target,
            &st.poses[pose..=pose],
            st.wavelength_nm,
            &opts,
        )
        .into_iter()
        .map(|mut v| {
            v.pose = pose;
            v
        })
        .collect()
    };
    let doc_for = |i: usize| lights_for.map_or_else(|| doc.clone(), |f| f(&st.poses[i]));
    let mut first: Vec<Vec<ScoredView>> = Vec::new();
    let mut cells: Vec<Option<SolvedCell>> = Vec::new();
    for (i, pose) in st.poses.iter().enumerate() {
        let cell = lights_for.map(|f| solve(&f(pose)));
        first.push(predict(cell.as_ref().unwrap_or(&base), cameras, i));
        cells.push(cell);
    }
    if exposure == Exposure::AsIs {
        let all: Vec<ScoredView> = first.into_iter().flatten().collect();
        return summarise(rig, &all, [1.0, 1.0], &doc_for);
    }
    // An exposure: the median unblurred white of the group's brightest view at `white_dn`, backed
    // off in steps of 0.8 while more than 2 % of a view's markers clip (an auto-exposure).
    let white = |v: &ScoredView| v.prediction.ink_white_dn.max(1e-9);
    let brightest = first.iter().flatten().map(white).fold(1e-9, f64::max);
    let mut all = Vec::new();
    let mut drive = [f64::MAX, 0.0_f64];
    let mut settle = |cell: &SolvedCell, cams: &[CellCamera], pose: usize, start: f64| {
        let mut scale = start;
        let mut views = predict(cell, &with_exposure(cams, scale), pose);
        for _ in 0..8 {
            if views.iter().all(|v| v.prediction.saturated <= 0.02) {
                break;
            }
            scale *= 0.8;
            views = predict(cell, &with_exposure(cams, scale), pose);
        }
        if !views.is_empty() {
            drive = [drive[0].min(scale), drive[1].max(scale)];
        }
        all.extend(views);
    };
    match exposure {
        Exposure::Fixed => {
            // One exposure for the whole volume: back off on the worst pose.
            let mut scale = white_dn / brightest;
            for _ in 0..8 {
                let clip = (0..st.poses.len()).any(|i| {
                    let cell = cells[i].as_ref().unwrap_or(&base);
                    predict(cell, &with_exposure(cameras, scale), i)
                        .iter()
                        .any(|v| v.prediction.saturated > 0.02)
                });
                if !clip {
                    break;
                }
                scale *= 0.8;
            }
            for (i, cell) in cells.iter().enumerate() {
                let cell = cell.as_ref().unwrap_or(&base);
                all.extend(predict(cell, &with_exposure(cameras, scale), i));
            }
            drive = [scale, scale];
        }
        Exposure::PerPose => {
            for (i, views) in first.iter().enumerate() {
                let cell = cells[i].as_ref().unwrap_or(&base);
                let peak = views.iter().map(white).fold(1e-9, f64::max);
                settle(cell, cameras, i, white_dn / peak);
            }
        }
        _ => {
            for (i, views) in first.iter().enumerate() {
                let cell = cells[i].as_ref().unwrap_or(&base);
                for cam in cameras {
                    if let Some(v) = views.iter().find(|v| v.prediction.camera == cam.id) {
                        settle(cell, std::slice::from_ref(cam), i, white_dn / white(v));
                    }
                }
            }
        }
    }
    summarise(rig, &all, drive, &doc_for)
}

fn row(label: &str, s: &Summary) {
    let by: Vec<String> = s
        .by_height
        .iter()
        .map(|(_, y)| format!("{:.0}", 100.0 * y))
        .collect();
    println!(
        "{label:<44} yield {:>5.1} % [{}]  lost {:>2}/{:<2} noise {:.4} struct {:.3}  W/B {:>3.0}/{:<3.0} veil {:>4.1} (max {:>5.1})  glare {:>2} blinded {:>2}  sat {:.2}  drive ×{:.1}–{:.1}",
        100.0 * s.yield_all,
        by.join("/"),
        s.views_lost,
        s.views,
        s.noise_px,
        s.structure_px,
        s.white,
        s.black,
        s.veil,
        s.veil_max,
        s.glare_views,
        s.blinded,
        s.saturated,
        s.drive[0],
        s.drive[1],
    );
}

/// What a uniform veil costs one marker: the centre bound and the decoding probability.
fn veil_cost(rig: &Rig) {
    let cam = &rig.station.cameras[0];
    let g = cam.spec.gain_dn_per_e.value;
    let rn = cam.spec.read_noise_e.value;
    let variance = move |dn: f64| g * dn.max(0.0) + (g * rn).powi(2) + 1.0 / 12.0;
    let focus = cam.spec.focus_distance_m;
    println!(
        "\nuniform veil, {} (gain {g} DN/e): centre bound κ·CRB px / decode probability",
        rig.name
    );
    println!("  ink white 70 DN kept (fixed exposure) | exposure re-set so white + veil = 200 DN");
    for (what, scale_m, sigma) in [
        ("in focus", focus, 1.0),
        ("far end, blurred", 1.25 * focus, 2.6),
        ("far corner", 1.25 * focus, 3.4),
    ] {
        let px_per_m = cam.spec.fx / scale_m;
        for veil_share in [0.0, 0.1, 0.25, 0.5, 1.0] {
            // The black ink's level through the cover over the white's, as the predictor has it.
            let ratio = 0.16;
            let fixed = MarkerImage {
                scale_px_per_m: px_per_m,
                sigma_px: sigma,
                white_dn: 70.0 * (1.0 + veil_share),
                black_dn: 70.0 * (ratio + veil_share),
            };
            let w = 200.0 / (1.0 + veil_share);
            let reset = MarkerImage {
                scale_px_per_m: px_per_m,
                sigma_px: sigma,
                white_dn: 200.0,
                black_dn: w * (ratio + veil_share),
            };
            let a = analyse(&rig.station.target.rings, &fixed, &variance, 255.0);
            let b = analyse(&rig.station.target.rings, &reset, &variance, 255.0);
            println!(
                "  {what:<18} σ {sigma} px, veil {:>3.0} % of white: {:.4} / {:.2}  |  {:.4} / {:.2}",
                100.0 * veil_share,
                KAPPA * a.crb_px,
                a.p_detect,
                KAPPA * b.crb_px,
                b.p_detect
            );
        }
    }
}

fn describe(rig: &Rig) {
    let st = &rig.station;
    let mut classes: Vec<(f64, f64)> = st
        .poses
        .iter()
        .map(|p| (height_mm(p), (tilt_deg(p) / 2.0).round() * 2.0))
        .collect();
    classes.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let r = rig.rect;
    println!(
        "\n{}: {} cameras, {} poses (height mm, tilt °): {:?}; pattern {:.0} × {:.0} mm, {} markers",
        rig.name,
        st.cameras.len(),
        st.poses.len(),
        classes,
        (r[2] - r[0]) * 1e3,
        (r[3] - r[1]) * 1e3,
        st.target.markers.len()
    );
    for c in &st.cameras {
        let t = c.station_se3_cam.translation.vector;
        let axis = c.station_se3_cam.rotation * Vector3::z();
        let half = [
            (0.5 * f64::from(c.spec.width_px) / c.spec.fx)
                .atan()
                .to_degrees(),
            (0.5 * f64::from(c.spec.height_px) / c.spec.fy)
                .atan()
                .to_degrees(),
        ];
        println!(
            "  pupil at r {:.0} mm, axis {:.0}° from vertical, half field {:.0}° × {:.0}°, exposure {:.2} ms, 255 DN = {:.0} e of {:.0}",
            t.xy().norm() * 1e3,
            axis.z.clamp(-1.0, 1.0).acos().to_degrees(),
            half[0],
            half[1],
            c.spec.exposure_ms,
            255.0 / c.spec.gain_dn_per_e.value,
            c.spec.full_well_e.value
        );
    }
}

fn main() {
    let Ok(path) = std::env::var("CALIB_LIGHT_P29_MANIFEST") else {
        eprintln!("set CALIB_LIGHT_P29_MANIFEST to the private manifest; nothing to do without it");
        return;
    };
    let manifest: ValidationManifest =
        serde_json::from_str(&std::fs::read_to_string(&path).expect("manifest"))
            .expect("manifest JSON");
    let rigs: Vec<Rig> = [("six-camera", "rig6"), ("three-camera", "rig3")]
        .into_iter()
        .map(|(name, key)| {
            let station = load(&manifest, key, "A");
            let rect = pattern_rect(&station.target);
            Rig {
                name,
                station,
                rect,
            }
        })
        .collect();
    let keys = ["rig6", "rig3"];
    for rig in &rigs {
        describe(rig);
    }

    // 1. The mirror map.
    let level = |p: &Isometry3<f64>| tilt_deg(p) < 1.0;
    let mild = |p: &Isometry3<f64>| tilt_deg(p) < 13.0;
    let all = |_: &Isometry3<f64>| true;
    for rig in &rigs {
        mirror_map(&[rig], &format!("{}, level poses", rig.name), &level);
        mirror_map(&[rig], &format!("{}, tilts to 10–12°", rig.name), &mild);
        mirror_map(&[rig], &format!("{}, all poses", rig.name), &all);
        mirror_directions(&[rig], &format!("{}, level", rig.name), &level);
        mirror_directions(&[rig], &format!("{}, tilts to 10–12°", rig.name), &mild);
        mirror_directions(&[rig], &format!("{}, all poses", rig.name), &all);
    }
    let both: Vec<&Rig> = rigs.iter().collect();
    mirror_map(&both, "both rigs, all poses", &all);
    mirror_directions(&both, "both rigs, all poses", &all);

    // 2. What a uniform veil costs.
    for rig in &rigs {
        veil_cost(rig);
    }

    // 3. The ceiling and the concepts. One hand-made instance each, the same for both rigs.
    let centre = Point3::new(0.0, 0.0, 0.125);
    let four = |r: f64, z: f64, size: [f64; 2]| -> Vec<CellLight> {
        (0..4)
            .map(|k| {
                let a = PI / 2.0 * f64::from(k);
                bar(
                    &format!("bar{k}"),
                    Point3::new(r * a.cos(), r * a.sin(), z),
                    centre,
                    size,
                )
            })
            .collect()
    };
    let boxed = |doc: &CellDocument, rho: f64| -> CellDocument {
        let mut d = doc.clone();
        d.enclosure = Some(CellEnclosure {
            station_se3_enclosure: Pose3::from_isometry(&Isometry3::translation(0.0, 0.0, -0.3)),
            size_m: [1.2, 1.2, 1.0],
            reflectance: rho,
            faces: Default::default(),
        });
        d
    };
    for (rig, key) in rigs.iter().zip(keys) {
        let st = &rig.station;
        let cams = &st.cameras;
        println!("\n=== {} ===", rig.name);
        let run = |label: &str, doc: &CellDocument, e: Exposure| {
            row(label, &evaluate(rig, doc, e, WHITE_DN, cams, None))
        };
        // The ceiling: a far ring no view mirrors, every view exposed alike.
        let far = open_room("ceiling", vec![led_ring("far", 3.0, 0.02, 48, 2.0, 60.0)]);
        row(
            "perfect light at the rendered level (70 DN)",
            &evaluate(rig, &far, Exposure::PerView, 70.0, cams, None),
        );
        run(
            "ceiling: perfect light, white 200 DN",
            &far,
            Exposure::PerView,
        );
        let deep: Vec<CellCamera> = cams
            .iter()
            .map(|c| {
                let mut c = c.clone();
                c.spec.gain_dn_per_e.value = 250.0 / c.spec.full_well_e.value;
                c
            })
            .collect();
        row(
            "ceiling, gain lowered to the full well",
            &evaluate(rig, &far, Exposure::PerView, WHITE_DN, &deep, None),
        );

        // (a) the soft table.
        let table = load(&manifest, key, "A").cell;
        run("(a) soft table, as rendered", &table, Exposure::AsIs);
        run("(a) soft table, one exposure", &table, Exposure::Fixed);
        run(
            "(a) soft table, exposure per pose",
            &table,
            Exposure::PerPose,
        );
        run(
            "(a) soft table, exposure per view",
            &table,
            Exposure::PerView,
        );
        // (b) the white cell, with and without the dark disc.
        for arm in ["B90", "B90d"] {
            let cell = load(&manifest, key, arm).cell;
            run(
                &format!("(b) white cell {arm}, as rendered"),
                &cell,
                Exposure::AsIs,
            );
            run(
                &format!("(b) white cell {arm}, exposure per pose"),
                &cell,
                Exposure::PerPose,
            );
        }
        // (c) dark field: a black room, four bars in the pupils' plane, outside the level poses'
        // mirrored zone.
        let dark = open_room("dark field", four(0.45, 0.0, [0.30, 0.03]));
        run("(c) dark-field bars, one exposure", &dark, Exposure::Fixed);
        run(
            "(c) dark-field bars, exposure per pose",
            &dark,
            Exposure::PerPose,
        );
        run(
            "(c) the same in a black box (rho 0.05)",
            &boxed(&dark, 0.05),
            Exposure::PerPose,
        );
        run(
            "(c) the same in a grey box (rho 0.2)",
            &boxed(&dark, 0.2),
            Exposure::PerPose,
        );
        run(
            "(c) the same in a light box (rho 0.5)",
            &boxed(&dark, 0.5),
            Exposure::PerPose,
        );
        // (d) copy stand: bars 45 degrees below the target's plane.
        let copy4 = open_room("copy stand", four(0.30, -0.175, [0.30, 0.03]));
        let mut copy2 = copy4.clone();
        copy2.lights.retain(|l| l.id == "bar0" || l.id == "bar2");
        run(
            "(d) copy stand, four bars at 45 deg",
            &copy4,
            Exposure::PerPose,
        );
        run(
            "(d) copy stand, two bars at 45 deg",
            &copy2,
            Exposure::PerPose,
        );
        // (e) grazing ring just under the lowest target.
        let graze = open_room(
            "grazing",
            vec![led_ring("ring", 0.30, 0.05, 24, 15.0, 60.0)],
        );
        run("(e) grazing LED ring", &graze, Exposure::PerPose);
        // (f) lights on the rig: LEDs between the cameras.
        let on_rig = open_room("on rig", vec![led_ring("rig", 0.06, 0.0, 6, 90.0, 120.0)]);
        run("(f) LEDs on the rig", &on_rig, Exposure::PerPose);
        // (g) time-multiplexed: each pose lit only by the bars no camera sees mirrored.
        let seen = |l: &CellLight, pose: &Isometry3<f64>| {
            let one = open_room("one", vec![l.clone()]);
            light_points(&one).iter().any(|q| {
                cams.iter()
                    .any(|c| mirrored(c, pose, rig, q, MIRROR_MARGIN_M))
            })
        };
        let switched = |base: &CellDocument, pose: &Isometry3<f64>| -> CellDocument {
            let mut doc = base.clone();
            for l in &mut doc.lights {
                if seen(l, pose) {
                    l.power_w = 0.0;
                }
            }
            doc
        };
        for (label, base) in [
            ("(g) switched dark-field bars", &dark),
            ("(g) switched copy-stand bars", &copy4),
        ] {
            let f = |pose: &Isometry3<f64>| switched(base, pose);
            row(
                label,
                &evaluate(rig, base, Exposure::PerPose, WHITE_DN, cams, Some(&f)),
            );
            let on: Vec<usize> = st
                .poses
                .iter()
                .map(|p| f(p).lights.iter().filter(|l| l.power_w > 0.0).count())
                .collect();
            println!("    bars on per pose: {on:?}");
        }
        // (h) the pose plan and the lights designed together: only the bars no planned pose mirrors.
        let mut planned = dark.clone();
        planned
            .lights
            .retain(|l| !st.poses.iter().any(|p| seen(l, p)));
        println!(
            "    (h) bars no planned pose mirrors: {} of 4",
            planned.lights.len()
        );
        if !planned.lights.is_empty() {
            run(
                "(h) static bars the plan never mirrors",
                &planned,
                Exposure::PerPose,
            );
        }
    }
}
