//! Per-camera KPIs of a station study and the severity model that classifies them.
//!
//! The camera is the unit of exposure: each camera of a pose sees its own subset of target
//! samples (FOV-culled, front-facing, unoccluded response rows) and has its own exposure. With
//! the exposure set so that the camera's brightest visible white sample (`D_white + S`) sits at
//! the well-fill target, the KPIs below measure what a feature detector needs at the camera's
//! worst sample: modulation against shot and read noise (CNR), glare that varies across one
//! feature (glare-gradient bias proxy), veiling contrast, and the dynamic range of the white
//! signal. Dark current and ambient light are neglected (millisecond exposures, dark enclosure).

use std::cmp::Ordering;

use serde::{Deserialize, Serialize};

use crate::transport::LinearResponseModel;

/// How the exposures of the cameras of one pose are chosen.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ExposureMode {
    /// Every camera has its own exposure (brightest visible white sample at the well fill).
    #[default]
    PerCamera,
    /// One exposure for all cameras: the brightest white sample over every camera (relative to
    /// its full well) sits at the well fill.
    Shared,
}

/// Severity class of one `(pose, camera)` pair, ordered from best to worst.
#[derive(
    Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize,
)]
#[serde(rename_all = "snake_case")]
pub enum Severity {
    /// Detector performance indistinguishable from clean (uniform, glare-free) light.
    #[default]
    Ok,
    /// Measurably worse than clean light but usable.
    Degraded,
    /// The detector would fail (features lost) or be clearly biased.
    Severe,
}

impl Severity {
    /// Stable label used in tables.
    pub fn label(self) -> &'static str {
        match self {
            Severity::Ok => "ok",
            Severity::Degraded => "degraded",
            Severity::Severe => "severe",
        }
    }
}

/// Limits on the per-camera illumination proxies that bound one severity class. A camera
/// violating any binding limit is in the class (or worse); `0` (lower bounds) and `f64::MAX`
/// (upper bounds) are non-binding.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ProxyLimits {
    /// Minimum contrast-to-noise ratio over the camera's visible samples.
    pub min_cnr: f64,
    /// Maximum glare-gradient bias proxy (glare change over one feature pitch per local
    /// modulation).
    pub max_glare_gradient: f64,
    /// Maximum worst-sample glare-to-diffuse ratio `S / D_white`.
    pub max_gdr: f64,
    /// Minimum worst-sample effective Michelson contrast `(D_w − D_b) / (D_w + D_b + 2S)`.
    pub min_michelson: f64,
    /// Minimum white-signal uniformity `min / max` over the camera's samples (dynamic-range
    /// guard).
    pub min_camera_uniformity: f64,
}

impl ProxyLimits {
    /// No binding limit.
    pub const NONE: ProxyLimits = ProxyLimits {
        min_cnr: 0.0,
        max_glare_gradient: f64::MAX,
        max_gdr: f64::MAX,
        min_michelson: 0.0,
        min_camera_uniformity: 0.0,
    };
}

impl Default for ProxyLimits {
    fn default() -> Self {
        Self::NONE
    }
}

/// Severity model of the study: per `(pose, camera)`, `severe` iff a `severe` limit is violated,
/// else `degraded` iff a `degraded` limit is violated, else `ok`.
///
/// The defaults are fitted on the detector-verification experiment of the study
/// (`calib-light-eval::verify_study_poses` / `calibrate_severity_thresholds`): rendered views
/// whose real-detector outcome, relative to the same view under clean light, is severe /
/// degraded concentrate beyond these proxy values.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SeverityThresholds {
    /// Exposure control the CNR is evaluated with.
    pub exposure: ExposureMode,
    pub severe: ProxyLimits,
    pub degraded: ProxyLimits,
}

impl Default for SeverityThresholds {
    /// Fitted on the nominal calibration experiment (11 520 rendered views, 8 160 informative;
    /// detector severe in 1.9 %, degraded-or-worse in 10.4 % of them): severe limits mark proxy
    /// tails with ≥ 15 % detector failures, degraded limits tails with ≥ 30 % degraded-or-worse
    /// outcomes. Together the severe limits flag 53 % of the severe views at 14 % precision
    /// (7× the base rate); CNR and camera uniformity carry almost all of it, glare (GDR,
    /// gradient, Michelson) adds only the few views where glare exceeds the white diffuse
    /// signal.
    fn default() -> Self {
        Self {
            exposure: ExposureMode::PerCamera,
            severe: ProxyLimits {
                min_cnr: 31.6,
                max_glare_gradient: 1.21,
                max_gdr: 1.77,
                min_michelson: 0.19,
                min_camera_uniformity: 0.056,
            },
            degraded: ProxyLimits {
                min_cnr: 41.2,
                max_glare_gradient: 0.725,
                max_gdr: 1.51,
                min_michelson: 0.221,
                min_camera_uniformity: 0.10,
            },
        }
    }
}

impl SeverityThresholds {
    /// Classify `cam` (also stores its class, margins and limiting criterion in it).
    pub fn classify(&self, cam: &mut CameraKpi) -> Severity {
        let (severe_margin, severe_by) = cam.margin(&self.severe, self.exposure);
        let (degraded_margin, degraded_by) = cam.margin(&self.degraded, self.exposure);
        cam.severe_margin = severe_margin;
        cam.degraded_margin = degraded_margin;
        (cam.severity, cam.limiting) = if severe_margin < 1.0 {
            (Severity::Severe, severe_by.to_string())
        } else if degraded_margin < 1.0 {
            (Severity::Degraded, degraded_by.to_string())
        } else {
            (Severity::Ok, degraded_by.to_string())
        };
        cam.severity
    }

    /// Classify every camera of a pose and summarise (worst camera).
    pub fn classify_pose(&self, cameras: &mut [CameraKpi]) -> PoseSeverity {
        let mut out = PoseSeverity {
            n_cameras: cameras.len(),
            severe_margin: MARGIN_CAP,
            degraded_margin: MARGIN_CAP,
            ..PoseSeverity::default()
        };
        for cam in cameras.iter_mut() {
            match self.classify(cam) {
                Severity::Severe => out.n_severe += 1,
                Severity::Degraded => out.n_degraded += 1,
                Severity::Ok => {}
            }
            out.degraded_margin = out.degraded_margin.min(cam.degraded_margin);
            if cam.severe_margin < out.severe_margin {
                out.severe_margin = cam.severe_margin;
                if out.n_severe > 0 {
                    out.limiting = format!("{}:{}", cam.camera_id, cam.limiting);
                }
            }
        }
        if out.n_severe == 0
            && let Some(cam) = cameras
                .iter()
                .min_by(|a, b| a.degraded_margin.total_cmp(&b.degraded_margin))
        {
            out.limiting = format!("{}:{}", cam.camera_id, cam.limiting);
        }
        out
    }
}

/// Worst-camera severity of one pose under one mask.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PoseSeverity {
    /// Cameras seeing the target, and how many of them are severe / degraded.
    pub n_cameras: usize,
    pub n_severe: usize,
    pub n_degraded: usize,
    /// Worst-camera normalised margin to the severe / degraded limits (`< 1` iff some camera is
    /// in that class or worse), capped at [`MARGIN_CAP`].
    pub severe_margin: f64,
    pub degraded_margin: f64,
    /// `camera:criterion` of the worst camera.
    pub limiting: String,
}

impl PoseSeverity {
    /// Worst class over the cameras.
    pub fn worst(&self) -> Severity {
        if self.n_severe > 0 {
            Severity::Severe
        } else if self.n_degraded > 0 {
            Severity::Degraded
        } else {
            Severity::Ok
        }
    }

    /// Objective order (`Greater` = better): fewer severe cameras; then — only while some camera
    /// is severe — the larger severe margin; then fewer degraded cameras; then the larger
    /// degraded margin.
    pub fn objective_cmp(&self, other: &PoseSeverity) -> Ordering {
        other
            .n_severe
            .cmp(&self.n_severe)
            .then(
                self.severe_margin
                    .min(1.0)
                    .total_cmp(&other.severe_margin.min(1.0)),
            )
            .then(other.n_degraded.cmp(&self.n_degraded))
            .then(self.degraded_margin.total_cmp(&other.degraded_margin))
    }

    /// Fold the severity of another shot of the same pose (per-camera policies).
    pub fn merge(&mut self, other: &PoseSeverity) {
        // The limiting camera is the worst one: lowest severe margin if any camera is severe,
        // else lowest degraded margin.
        let worst_margin = |p: &PoseSeverity| {
            if p.n_severe > 0 {
                p.severe_margin
            } else {
                MARGIN_CAP + p.degraded_margin
            }
        };
        if worst_margin(other) < worst_margin(self) {
            self.limiting = other.limiting.clone();
        }
        self.n_cameras += other.n_cameras;
        self.n_severe += other.n_severe;
        self.n_degraded += other.n_degraded;
        self.severe_margin = self.severe_margin.min(other.severe_margin);
        self.degraded_margin = self.degraded_margin.min(other.degraded_margin);
    }
}

/// Upper cap of a margin whose criteria are all non-binding.
pub const MARGIN_CAP: f64 = 1.0e3;

/// KPIs of one camera at one pose under one mask.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct CameraKpi {
    pub camera_id: String,
    /// Visible target samples and their fraction of the sample grid.
    pub n_visible: usize,
    pub visible_fraction: f64,
    /// White signal uniformity `min / max` of `D_white + S` over the visible samples.
    pub uniformity: f64,
    /// Worst-sample glare-to-diffuse ratio `S / D_white`.
    pub max_gdr: f64,
    /// Worst-sample effective contrast `(D_w + S) / (D_b + S)` and Michelson contrast.
    pub min_c_eff: f64,
    pub min_michelson: f64,
    /// Minimum over the visible samples of `(e_w − e_b) / √(e_w + σ_read²)` (electrons) with the
    /// per-camera exposure, and with the exposure shared by every camera of the pose.
    pub min_cnr: f64,
    pub min_cnr_shared_exposure: f64,
    /// White electrons of the darkest visible white sample (per-camera exposure).
    pub darkest_white_e: f64,
    /// Glare-gradient bias proxy: max over neighbouring sample pairs of
    /// `|ΔS| / distance · pitch / (D_w − D_b)` (dimensionless).
    pub glare_gradient: f64,
    /// Exposure (ms) at the pose's global drive level, per camera and shared.
    pub exposure_ms: f64,
    pub shared_exposure_ms: f64,
    /// Severity class and the normalised margins to the severe / degraded limits (set by
    /// [`SeverityThresholds::classify`]).
    #[serde(default)]
    pub severity: Severity,
    #[serde(default)]
    pub severe_margin: f64,
    #[serde(default)]
    pub degraded_margin: f64,
    /// Criterion attaining the margin of the camera's class.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub limiting: String,
}

impl CameraKpi {
    /// Minimum CNR under exposure `mode`.
    pub fn cnr(&self, mode: ExposureMode) -> f64 {
        match mode {
            ExposureMode::PerCamera => self.min_cnr,
            ExposureMode::Shared => self.min_cnr_shared_exposure,
        }
    }

    /// Value of the proxy `name` (one of [`PROXY_NAMES`]) under exposure `mode`.
    pub fn proxy(&self, name: &str, mode: ExposureMode) -> Option<f64> {
        Some(match name {
            "cnr" => self.cnr(mode),
            "glare_gradient" => self.glare_gradient,
            "gdr" => self.max_gdr,
            "michelson" => self.min_michelson,
            "camera_uniformity" => self.uniformity,
            _ => return None,
        })
    }

    /// Most violated normalised criterion `value / limit` (lower bounds) or `limit / value`
    /// (upper bounds) under `limits` (`≥ 1` iff none is violated), capped at [`MARGIN_CAP`],
    /// with its name (empty when no limit binds).
    pub fn margin(&self, limits: &ProxyLimits, mode: ExposureMode) -> (f64, &'static str) {
        let at_least = |v: f64, lo: f64| (lo > 0.0).then_some(if v > 0.0 { v / lo } else { 0.0 });
        let at_most = |v: f64, hi: f64| {
            (hi < f64::MAX).then_some(if v > 0.0 { hi / v } else { f64::INFINITY })
        };
        [
            ("cnr", at_least(self.cnr(mode), limits.min_cnr)),
            (
                "glare_gradient",
                at_most(self.glare_gradient, limits.max_glare_gradient),
            ),
            ("gdr", at_most(self.max_gdr, limits.max_gdr)),
            (
                "michelson",
                at_least(self.min_michelson, limits.min_michelson),
            ),
            (
                "camera_uniformity",
                at_least(self.uniformity, limits.min_camera_uniformity),
            ),
        ]
        .into_iter()
        .filter_map(|(name, r)| r.map(|r| (r.min(MARGIN_CAP), name)))
        .fold(
            (MARGIN_CAP, ""),
            |best, c| if c.0 < best.0 { c } else { best },
        )
    }
}

/// Names of the per-camera proxies, in report order.
pub const PROXY_NAMES: [&str; 5] = [
    "cnr",
    "glare_gradient",
    "gdr",
    "michelson",
    "camera_uniformity",
];

/// Whether larger values of proxy `name` are better.
pub fn proxy_higher_is_better(name: &str) -> bool {
    !matches!(name, "glare_gradient" | "gdr")
}

/// Set the limit of proxy `name` in `limits` (`None`: non-binding).
pub fn set_proxy_limit(limits: &mut ProxyLimits, name: &str, value: Option<f64>) {
    let lower = value.unwrap_or(0.0);
    let upper = value.unwrap_or(f64::MAX);
    match name {
        "cnr" => limits.min_cnr = lower,
        "glare_gradient" => limits.max_glare_gradient = upper,
        "gdr" => limits.max_gdr = upper,
        "michelson" => limits.min_michelson = lower,
        "camera_uniformity" => limits.min_camera_uniformity = lower,
        _ => {}
    }
}

/// Visible rows of one camera at one pose.
#[derive(Debug, Clone)]
struct CameraRows {
    camera_id: String,
    /// Positions in [`PoseRows::rows`].
    members: Vec<usize>,
    /// Neighbouring sample pairs `(position a, position b, distance m)` on the sample grid.
    pairs: Vec<(usize, usize, f64)>,
    full_well_e: f64,
    read_noise_e: f64,
}

/// Response rows of one pose grouped by camera (first-appearance order), with the neighbour
/// structure of the target sample grid.
#[derive(Debug, Clone)]
pub struct PoseRows {
    rows: Vec<usize>,
    cameras: Vec<CameraRows>,
    n_grid_samples: usize,
}

impl PoseRows {
    /// Group `rows` of `model` (one pose) by camera; `grid = [nx, ny]` is the sample grid the
    /// rows' `sample_index = iy · nx + ix` refers to.
    pub fn new(model: &LinearResponseModel, rows: &[usize], grid: [usize; 2]) -> Self {
        let [nx, ny] = grid;
        let mut cameras: Vec<CameraRows> = Vec::new();
        for (pos, &r) in rows.iter().enumerate() {
            let id = &model.rows[r].camera_id;
            let idx = match cameras.iter().position(|c| &c.camera_id == id) {
                Some(idx) => idx,
                None => {
                    cameras.push(CameraRows {
                        camera_id: id.clone(),
                        members: Vec::new(),
                        pairs: Vec::new(),
                        full_well_e: model.camera_full_well_e[r],
                        read_noise_e: model.camera_read_noise_e.get(r).copied().unwrap_or(0.0),
                    });
                    cameras.len() - 1
                }
            };
            cameras[idx].members.push(pos);
        }
        for cam in &mut cameras {
            let mut by_sample = vec![usize::MAX; nx * ny];
            for &pos in &cam.members {
                if let Some(slot) = by_sample.get_mut(model.rows[rows[pos]].sample_index) {
                    *slot = pos;
                }
            }
            let xy = |pos: usize| model.rows[rows[pos]].sample_target_xy_m;
            for iy in 0..ny {
                for ix in 0..nx {
                    let a = by_sample[iy * nx + ix];
                    if a == usize::MAX {
                        continue;
                    }
                    let right = (ix + 1 < nx).then(|| by_sample[iy * nx + ix + 1]);
                    let down = (iy + 1 < ny).then(|| by_sample[(iy + 1) * nx + ix]);
                    for b in [right, down].into_iter().flatten() {
                        if b != usize::MAX {
                            let (pa, pb) = (xy(a), xy(b));
                            cam.pairs.push((a, b, (pa[0] - pb[0]).hypot(pa[1] - pb[1])));
                        }
                    }
                }
            }
        }
        Self {
            rows: rows.to_vec(),
            cameras,
            n_grid_samples: nx * ny,
        }
    }

    /// Response rows of the pose.
    pub fn rows(&self) -> &[usize] {
        &self.rows
    }

    /// Camera ids in grouping order.
    pub fn camera_ids(&self) -> impl Iterator<Item = &str> {
        self.cameras.iter().map(|c| c.camera_id.as_str())
    }

    /// The same pose restricted to camera `camera_id` (empty if it sees nothing).
    pub fn only_camera(&self, camera_id: &str) -> Self {
        let Some(cam) = self.cameras.iter().find(|c| c.camera_id == camera_id) else {
            return Self {
                rows: Vec::new(),
                cameras: Vec::new(),
                n_grid_samples: self.n_grid_samples,
            };
        };
        let remap: std::collections::HashMap<usize, usize> = cam
            .members
            .iter()
            .enumerate()
            .map(|(new, &old)| (old, new))
            .collect();
        Self {
            rows: cam.members.iter().map(|&pos| self.rows[pos]).collect(),
            cameras: vec![CameraRows {
                members: (0..cam.members.len()).collect(),
                pairs: cam
                    .pairs
                    .iter()
                    .map(|&(a, b, d)| (remap[&a], remap[&b], d))
                    .collect(),
                ..cam.clone()
            }],
            n_grid_samples: self.n_grid_samples,
        }
    }

    /// Per-row sums `(D_white, D_black, S)` (row order) over the ON channels of `mask`.
    pub fn sums(&self, model: &LinearResponseModel, mask: &[bool]) -> Vec<(f64, f64, f64)> {
        self.rows
            .iter()
            .map(|&r| crate::study_kpi::row_sums(model, r, mask))
            .collect()
    }
}

/// Exposure factor of each camera (order of [`PoseRows::camera_ids`]): the product
/// `drive level × exposure (ms)` placing its brightest white sample (`D_white + S`, rates per unit
/// drive) at `fill × full well`; `0` for a dark camera.
pub fn exposure_factors(rows: &PoseRows, sums: &[(f64, f64, f64)], fill: f64) -> Vec<f64> {
    rows.cameras
        .iter()
        .map(|cam| {
            let peak = cam
                .members
                .iter()
                .map(|&p| sums[p].0 + sums[p].2)
                .fold(0.0, f64::max);
            if peak > 0.0 {
                fill * cam.full_well_e / peak
            } else {
                0.0
            }
        })
        .collect()
}

/// Per-camera KPIs of one pose from its per-row sums `sums` (unit-drive `e⁻/ms`, row order of
/// `rows`) at global drive level `global_level`, with the brightest sample at `fill` of full
/// well and features of pitch `feature_pitch_m`.
pub fn camera_kpis(
    rows: &PoseRows,
    sums: &[(f64, f64, f64)],
    fill: f64,
    feature_pitch_m: f64,
    global_level: f64,
) -> Vec<CameraKpi> {
    camera_kpis_limited(
        rows,
        sums,
        fill,
        feature_pitch_m,
        global_level,
        f64::INFINITY,
    )
}

/// [`camera_kpis`] when the light is limited: no camera's `drive level × exposure` product may
/// exceed `max_product` (the operating drive level times the longest admissible exposure), so a
/// camera whose [`exposure_factors`] entry is larger stays below the well-fill target and its CNR
/// drops. `f64::INFINITY` reproduces [`camera_kpis`]. Ratio KPIs are unaffected.
pub fn camera_kpis_limited(
    rows: &PoseRows,
    sums: &[(f64, f64, f64)],
    fill: f64,
    feature_pitch_m: f64,
    global_level: f64,
    max_product: f64,
) -> Vec<CameraKpi> {
    let factors: Vec<f64> = exposure_factors(rows, sums, fill)
        .into_iter()
        .map(|k| k.min(max_product))
        .collect();
    let shared = factors
        .iter()
        .copied()
        .filter(|&k| k > 0.0)
        .fold(f64::INFINITY, f64::min);
    let shared = if shared.is_finite() { shared } else { 0.0 };
    let exposure = |k: f64| {
        if global_level > 0.0 {
            k / global_level
        } else {
            0.0
        }
    };
    rows.cameras
        .iter()
        .zip(&factors)
        .map(|(cam, &k)| {
            let rn2 = cam.read_noise_e * cam.read_noise_e;
            let cnr = |scale: f64, (dw, db, s): (f64, f64, f64)| {
                let e_w = scale * (dw + s);
                let denom = (e_w + rn2).sqrt();
                if denom > 0.0 {
                    scale * (dw - db) / denom
                } else {
                    0.0
                }
            };
            let mut kpi = CameraKpi {
                camera_id: cam.camera_id.clone(),
                n_visible: cam.members.len(),
                visible_fraction: cam.members.len() as f64 / rows.n_grid_samples.max(1) as f64,
                min_c_eff: f64::INFINITY,
                min_michelson: f64::INFINITY,
                min_cnr: f64::INFINITY,
                min_cnr_shared_exposure: f64::INFINITY,
                exposure_ms: exposure(k),
                shared_exposure_ms: exposure(shared),
                ..CameraKpi::default()
            };
            let (mut w_min, mut w_max) = (f64::INFINITY, 0.0_f64);
            for &p in &cam.members {
                let (dw, db, s) = sums[p];
                let (g, c, c_shared) = (
                    crate::study_kpi::gdr(dw, s),
                    cnr(k, sums[p]),
                    cnr(shared, sums[p]),
                );
                w_min = w_min.min(dw + s);
                w_max = w_max.max(dw + s);
                kpi.max_gdr = kpi.max_gdr.max(g);
                if db + s > 0.0 {
                    kpi.min_c_eff = kpi.min_c_eff.min((dw + s) / (db + s));
                }
                if dw + db + 2.0 * s > 0.0 {
                    kpi.min_michelson = kpi.min_michelson.min((dw - db) / (dw + db + 2.0 * s));
                }
                kpi.min_cnr = kpi.min_cnr.min(c);
                kpi.min_cnr_shared_exposure = kpi.min_cnr_shared_exposure.min(c_shared);
            }
            kpi.uniformity = if w_max > 0.0 { w_min / w_max } else { 0.0 };
            kpi.darkest_white_e = if w_min.is_finite() { k * w_min } else { 0.0 };
            for &(a, b, dist) in &cam.pairs {
                let modulation = 0.5 * ((sums[a].0 - sums[a].1) + (sums[b].0 - sums[b].1));
                if modulation > 0.0 && dist > 0.0 {
                    let g = (sums[a].2 - sums[b].2).abs() / dist * feature_pitch_m / modulation;
                    kpi.glare_gradient = kpi.glare_gradient.max(g);
                }
            }
            for v in [
                &mut kpi.min_c_eff,
                &mut kpi.min_michelson,
                &mut kpi.min_cnr,
                &mut kpi.min_cnr_shared_exposure,
            ] {
                if !v.is_finite() {
                    *v = 0.0;
                }
            }
            kpi
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::transport::{ChannelSpillSummary, ResponseRowId};
    use crate::work_volume::RigPriority;

    /// One channel, one camera, a 3 × 1 sample grid (10 mm pitch) with samples 0..2 visible.
    fn model(d_white: [f64; 3], d_black: [f64; 3], s: [f64; 3]) -> LinearResponseModel {
        let row = |k: usize| ResponseRowId {
            rig_id: "r".into(),
            rig_priority: RigPriority::PrimaryHard,
            pose_id: "p".into(),
            pose_index: 0,
            camera_id: "c".into(),
            sample_index: k,
            sample_target_xy_m: [0.01 * k as f64, 0.0],
            is_feature_roi: true,
        };
        LinearResponseModel {
            design_id: "d".into(),
            cache_key: 0,
            channel_ids: vec!["a".into()],
            channel_wavelengths_nm: vec![525.0],
            channel_opt_w_per_unit: vec![1.0],
            channel_elec_w_per_unit: vec![3.0],
            rows: (0..3).map(row).collect(),
            d_white_rate: d_white.iter().map(|&v| vec![v]).collect(),
            d_black_rate: d_black.iter().map(|&v| vec![v]).collect(),
            s_rate: s.iter().map(|&v| vec![v]).collect(),
            d_white_direct_rate: vec![vec![0.0]; 3],
            s_direct_rate: vec![vec![0.0]; 3],
            ambient_white_rate: vec![0.0; 3],
            ambient_black_rate: vec![0.0; 3],
            dark_rate: vec![0.0; 3],
            camera_full_well_e: vec![10_000.0; 3],
            camera_gain_dn_per_e: vec![0.1; 3],
            camera_read_noise_e: vec![10.0; 3],
            patch_flux_per_unit_drive_w: Vec::new(),
            radiosity_stats: None,
            spill_summary: ChannelSpillSummary {
                channel_ids: vec!["a".into()],
                sector_to_channel_flux: Vec::new(),
                effective_rank: 1.0,
                condition_number: 1.0,
            },
            occluded_target_samples: 0,
            mean_optical_throughput: 1.0,
            pose_frames: Vec::new(),
        }
    }

    #[test]
    fn camera_kpi_arithmetic_on_hand_built_rows() {
        let m = model([100.0, 80.0, 50.0], [10.0, 8.0, 5.0], [0.0, 20.0, 0.0]);
        let rows = PoseRows::new(&m, &[0, 1, 2], [3, 1]);
        let sums = rows.sums(&m, &[true]);
        let k = &camera_kpis(&rows, &sums, 0.7, 0.005, 2.0)[0];
        assert_eq!(k.n_visible, 3);
        assert!((k.visible_fraction - 1.0).abs() < 1e-12);
        // White signal 100, 100, 50: U = 0.5; worst GDR 20/80; C_eff = 100/28.
        assert!((k.uniformity - 0.5).abs() < 1e-12);
        assert!((k.max_gdr - 0.25).abs() < 1e-12);
        assert!((k.min_c_eff - 100.0 / 28.0).abs() < 1e-12);
        assert!((k.min_michelson - 72.0 / 128.0).abs() < 1e-12);
        // Exposure factor 0.7 * 10000 / 100 = 70 e- per (e-/ms); darkest white 70 * 50.
        let scale = 70.0;
        assert!((k.darkest_white_e - scale * 50.0).abs() < 1e-9);
        let cnr = |dw: f64, db: f64, s: f64| scale * (dw - db) / (scale * (dw + s) + 100.0).sqrt();
        let expected = cnr(100.0, 10.0, 0.0)
            .min(cnr(80.0, 8.0, 20.0))
            .min(cnr(50.0, 5.0, 0.0));
        assert!((k.min_cnr - expected).abs() < 1e-9);
        // Only one camera: shared exposure equals per-camera exposure.
        assert!((k.min_cnr_shared_exposure - k.min_cnr).abs() < 1e-12);
        assert!((k.exposure_ms - scale / 2.0).abs() < 1e-12);
        // Glare gradient: pairs (0,1) and (1,2), |ΔS| = 20 over 10 mm, pitch 5 mm.
        let g01: f64 = 20.0 / 0.01 * 0.005 / (0.5 * (90.0 + 72.0));
        let g12 = 20.0 / 0.01 * 0.005 / (0.5 * (72.0 + 45.0));
        assert!((k.glare_gradient - g01.max(g12)).abs() < 1e-12);
    }

    #[test]
    fn shared_exposure_is_set_by_the_brightest_camera() {
        let mut m = model([100.0, 50.0, 25.0], [0.0; 3], [0.0; 3]);
        m.rows[2].camera_id = "c2".into();
        let rows = PoseRows::new(&m, &[0, 1, 2], [3, 1]);
        let sums = rows.sums(&m, &[true]);
        let k = camera_kpis(&rows, &sums, 0.5, 0.005, 1.0);
        assert_eq!(k.len(), 2);
        // Camera c2 alone would get factor 0.5e4 / 25 = 200; shared factor is 0.5e4 / 100 = 50.
        assert!((k[1].exposure_ms - 200.0).abs() < 1e-12);
        assert!((k[1].shared_exposure_ms - 50.0).abs() < 1e-12);
        let cnr = |scale: f64| scale * 25.0 / (scale * 25.0 + 100.0).sqrt();
        assert!((k[1].min_cnr - cnr(200.0)).abs() < 1e-9);
        assert!((k[1].min_cnr_shared_exposure - cnr(50.0)).abs() < 1e-9);
        // c2 has no neighbour pairs within its own rows.
        assert_eq!(k[1].glare_gradient, 0.0);
    }

    #[test]
    fn severity_classes_take_the_worst_camera_and_ignore_non_binding_limits() {
        let cam = |id: &str, gdr: f64, michelson: f64| CameraKpi {
            camera_id: id.into(),
            max_gdr: gdr,
            min_michelson: michelson,
            ..CameraKpi::default()
        };
        let th = SeverityThresholds {
            exposure: ExposureMode::PerCamera,
            severe: ProxyLimits {
                max_gdr: 0.25,
                ..ProxyLimits::NONE
            },
            degraded: ProxyLimits {
                max_gdr: 0.1,
                min_michelson: 0.5,
                ..ProxyLimits::NONE
            },
        };
        let mut cams = [cam("a", 0.05, 0.8), cam("b", 0.2, 0.8), cam("c", 0.5, 0.8)];
        let pose = th.classify_pose(&mut cams);
        assert_eq!(
            cams.iter().map(|c| c.severity).collect::<Vec<_>>(),
            [Severity::Ok, Severity::Degraded, Severity::Severe]
        );
        assert_eq!((pose.n_cameras, pose.n_severe, pose.n_degraded), (3, 1, 1));
        assert!((pose.severe_margin - 0.5).abs() < 1e-12);
        assert!((pose.degraded_margin - 0.2).abs() < 1e-12);
        assert_eq!(pose.limiting, "c:gdr");
        assert_eq!(pose.worst(), Severity::Severe);
        // Michelson binds the degraded class of a glare-free camera.
        let mut low = [cam("a", 0.0, 0.25)];
        let pose = th.classify_pose(&mut low);
        assert_eq!(pose.worst(), Severity::Degraded);
        assert!((pose.degraded_margin - 0.5).abs() < 1e-12);
        assert_eq!(pose.limiting, "a:michelson");
        // Nothing binding: capped margin, ok.
        let none = SeverityThresholds {
            severe: ProxyLimits::NONE,
            degraded: ProxyLimits::NONE,
            ..th
        };
        let pose = none.classify_pose(&mut [cam("a", 9.0, 0.0)]);
        assert_eq!(
            (pose.worst(), pose.severe_margin),
            (Severity::Ok, MARGIN_CAP)
        );
    }

    #[test]
    fn severity_objective_orders_severe_then_degraded() {
        let p = |n_severe, severe_margin, n_degraded, degraded_margin| PoseSeverity {
            n_cameras: 3,
            n_severe,
            n_degraded,
            severe_margin,
            degraded_margin,
            limiting: String::new(),
        };
        use Ordering::*;
        // Fewer severe cameras wins over any margin.
        assert_eq!(
            p(0, 1.0, 3, 0.1).objective_cmp(&p(1, 0.99, 0, 5.0)),
            Greater
        );
        // Among poses with severe cameras, the larger severe margin wins.
        assert_eq!(p(1, 0.8, 2, 0.1).objective_cmp(&p(1, 0.5, 0, 0.9)), Greater);
        // Without severe cameras the severe margin is irrelevant: degraded count decides.
        assert_eq!(
            p(0, 1.2, 0, 0.9).objective_cmp(&p(0, 50.0, 1, 0.9)),
            Greater
        );
        assert_eq!(
            p(0, 1.2, 1, 0.9).objective_cmp(&p(0, 50.0, 1, 0.8)),
            Greater
        );
        let mut merged = p(0, 2.0, 1, 0.9);
        merged.merge(&p(1, 0.7, 0, 0.3));
        assert_eq!(
            (merged.n_cameras, merged.n_severe, merged.n_degraded),
            (6, 1, 1)
        );
        assert_eq!((merged.severe_margin, merged.degraded_margin), (0.7, 0.3));
    }
}
