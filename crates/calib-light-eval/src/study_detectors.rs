//! Detector ground truth for the volume study: real detectors on rendered images of selected
//! `(candidate, policy, target, sensor, pose, camera)` combinations, classified as ok / degraded /
//! severe relative to the same view under clean light, and the calibration of the study's
//! severity model ([`SeverityThresholds`]) from the observed relation between the per-camera KPIs
//! (proxies) and these detector outcomes.
//!
//! Images are rendered from the study's own illumination ([`PreparedStudyJob`]: same transport,
//! masks, global level and per-camera exposure), so detector results and KPIs describe the same
//! light. Noise seeds depend on `(target, sensor, pose, camera, trial)` only, so every policy and
//! candidate of one view sees the same noise realisation (paired comparison).

use calib_light_core::{
    CameraKpi, CameraSpec, CompiledPattern, ExposureMode, IlluminationLayer, PROXY_NAMES, PoseKpi,
    PreparedStudyJob, RenderOptions, Severity, SeverityThresholds, StationStudySpec,
    TargetIlluminationMap, proxy_higher_is_better, render_camera_image_with_illumination,
    set_proxy_limit,
};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::{EvalError, evaluate_synthetic_image};

/// Limits of one detector-outcome class, relative to the same view rendered under clean
/// reference light (uniform, glare-free, well exposed; same noise seeds), so that pattern,
/// resolution and perspective limits of the detector are not charged to the illumination.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OutcomeLimits {
    /// Minimum completeness as a fraction of the reference completeness.
    pub min_completeness_ratio: f64,
    /// Maximum RMS localisation error (px) above the reference RMS.
    pub max_excess_rms_px: f64,
    /// Maximum shift (px) of the mean signed error from the reference's (systematic bias).
    pub max_excess_bias_px: f64,
}

impl OutcomeLimits {
    fn violated_by(&self, o: &DetectorObservation) -> bool {
        o.completeness < self.min_completeness_ratio * o.reference_completeness
            || o.excess_rms_px > self.max_excess_rms_px
            || o.excess_bias_px > self.max_excess_bias_px
    }
}

/// Detector-outcome classes of a view: `severe` iff a severe limit is violated or nothing is
/// matched while the reference matches (the detector fails or is clearly biased), else
/// `degraded` iff a degraded limit is violated (measurably worse than clean light), else `ok`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct DetectorOutcomeClasses {
    pub severe: OutcomeLimits,
    pub degraded: OutcomeLimits,
}

impl Default for DetectorOutcomeClasses {
    /// Severe: more than 20 % of the reference's features lost, or the RMS error up by more
    /// than 0.1 px, or the mean error shifted by more than 0.05 px (a bias that does not average
    /// out over a calibration). Degraded: more than 5 % lost, or RMS up by more than 0.03 px, or
    /// the mean shifted by more than 0.03 px. The degraded limits sit above the noise floor of
    /// paired renders: on views with clean proxies (CNR ≥ 80, camera U ≥ 0.3, GDR < 0.5) they
    /// flag 3 % of views (10 % at 2 % / 0.02 px).
    fn default() -> Self {
        Self {
            severe: OutcomeLimits {
                min_completeness_ratio: 0.80,
                max_excess_rms_px: 0.10,
                max_excess_bias_px: 0.05,
            },
            degraded: OutcomeLimits {
                min_completeness_ratio: 0.95,
                max_excess_rms_px: 0.03,
                max_excess_bias_px: 0.03,
            },
        }
    }
}

impl DetectorOutcomeClasses {
    /// Outcome class of observation `o`.
    pub fn classify(&self, o: &DetectorObservation) -> Severity {
        let lost = o.rms_px == 0.0 && o.reference_completeness > 0.0;
        if lost || self.severe.violated_by(o) {
            Severity::Severe
        } else if self.degraded.violated_by(o) {
            Severity::Degraded
        } else {
            Severity::Ok
        }
    }
}

/// How the severity model is fitted from the detector observations
/// ([`calibrate_severity_thresholds`]).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SeverityFit {
    /// Views whose reference render matches fewer features say nothing about the illumination
    /// (the detector fails there under clean light too) and are left out of the fit and the
    /// confusions.
    pub min_reference_matches: f64,
    /// A limit's bad tail must contain at least this rate of severe (degraded-or-worse) views
    /// ...
    pub severe_min_rate: f64,
    pub degraded_min_rate: f64,
    /// ... over at least this many views.
    pub min_tail_views: usize,
}

impl Default for SeverityFit {
    /// Severe tails at ≥ 15 % detector failures (about 8× the base rate of the calibration
    /// experiment), degraded tails at ≥ 30 % (about 3× the base rate), at least 20 views; views
    /// whose reference matches fewer than 20 features are uninformative.
    fn default() -> Self {
        Self {
            min_reference_matches: 20.0,
            severe_min_rate: 0.15,
            degraded_min_rate: 0.30,
            min_tail_views: 20,
        }
    }
}

/// Which study views to verify. Empty id lists select everything; candidates match by id or
/// group.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct StudyDetectorSelection {
    pub candidates: Vec<String>,
    /// Policy labels (policies a candidate lacks are skipped).
    pub policies: Vec<String>,
    pub targets: Vec<String>,
    pub rigs: Vec<String>,
    /// Pose strata: height levels (m) and tilts (deg).
    pub z_levels_m: Vec<f64>,
    pub tilts_deg: Vec<f64>,
    /// Keep only centred poses (no lateral offset) and at most this many per `(z, tilt)`.
    pub max_poses_per_stratum: usize,
    pub noise_trials: usize,
    pub seed: u64,
    /// Node grid of the illumination maps.
    pub map_nodes: [usize; 2],
    pub supersample: u8,
    pub classes: DetectorOutcomeClasses,
    pub fit: SeverityFit,
}

impl Default for StudyDetectorSelection {
    /// The calibration experiment: all-ON, geometric masks at 5/10/15/20° and the oracle on the
    /// nominal `T1` tables and `R1b`, z = 50/100/175/300 mm, tilt 0/24°, one centred pose each,
    /// every target and sensor, two noise trials.
    fn default() -> Self {
        Self {
            candidates: vec![
                "T1_table_n8_m1_o350".into(),
                "T1_table_n12_m2_o350".into(),
                "T1_table_n16_m3_o400".into(),
                "R1b".into(),
            ],
            policies: [
                "all_on",
                "geo_m5",
                "geo_m10",
                "geo_m15",
                "geo_m20",
                "oracle_g0.05",
            ]
            .map(String::from)
            .to_vec(),
            targets: Vec::new(),
            rigs: Vec::new(),
            z_levels_m: vec![0.05, 0.10, 0.175, 0.30],
            tilts_deg: vec![0.0, 24.0],
            max_poses_per_stratum: 1,
            noise_trials: 2,
            seed: 7,
            map_nodes: [41, 31],
            supersample: 2,
            classes: DetectorOutcomeClasses::default(),
            fit: SeverityFit::default(),
        }
    }
}

/// Detector result of one `(candidate, policy, target, sensor, pose, camera)` view.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DetectorObservation {
    pub candidate_id: String,
    pub policy: String,
    pub target_id: String,
    pub rig_id: String,
    pub pose_id: String,
    pub z_level_m: f64,
    pub tilt_deg: f64,
    pub camera_id: String,
    /// The camera's study KPIs (the proxies).
    pub proxies: CameraKpi,
    /// Exposure (ms) the image was rendered with.
    pub exposure_ms: f64,
    pub expected: usize,
    /// Mean completeness over trials, and that of the reference render.
    pub completeness: f64,
    pub reference_completeness: f64,
    /// Mean signed error `(du, dv)` (px), RMS, 95th percentile and maximum of the radial error
    /// (px), pooled over trials; zero when nothing matched.
    pub mean_bias_px: [f64; 2],
    pub rms_px: f64,
    pub p95_px: f64,
    pub max_px: f64,
    /// RMS error (px) of the reference render and the excess `rms_px − reference_rms_px`.
    pub reference_rms_px: f64,
    pub excess_rms_px: f64,
    /// Mean signed error of the reference render and the shift `|mean − reference mean|` (px).
    pub reference_bias_px: [f64; 2],
    pub excess_bias_px: f64,
    pub saturated_fraction: f64,
    /// Detector outcome class ([`DetectorOutcomeClasses`]).
    pub outcome: Severity,
}

impl DetectorObservation {
    /// Whether the reference render matches at least `min_reference_matches` features.
    pub fn informative(&self, min_reference_matches: f64) -> bool {
        self.reference_completeness * self.expected as f64 >= min_reference_matches
            && self.reference_completeness > 0.0
    }
}

/// Fit of one proxy limit for one outcome class (and worse); see [`calibrate_severity_thresholds`].
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ClassFit {
    /// Informative views in the class or worse, and their share.
    pub n_positive: usize,
    pub base_rate: f64,
    /// Fitted limit, the views of its bad tail, their class rate and the share of class views
    /// they contain (recall).
    pub threshold: Option<f64>,
    pub n_tail: usize,
    pub tail_rate: f64,
    pub recall: f64,
    /// Whether the limit enters the calibrated model.
    pub kept: bool,
}

/// Relation between one proxy and detector outcome.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProxyRelation {
    pub proxy: String,
    pub higher_is_better: bool,
    pub n: usize,
    /// Spearman rank correlation with the excess RMS error (views with matches) and with the
    /// completeness change relative to the reference render.
    pub spearman_rms: f64,
    pub spearman_completeness: f64,
    /// Whether a rank correlation has the expected sign.
    pub correlated: bool,
    pub severe: ClassFit,
    pub degraded: ClassFit,
    pub note: String,
}

/// Detector outcome (rows: ok / degraded / severe) against the class predicted by a severity
/// model from the proxies (columns, same order).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct SeverityConfusion {
    pub counts: [[usize; 3]; 3],
}

impl SeverityConfusion {
    /// Views whose predicted class equals the detector outcome.
    pub fn agreement(&self) -> f64 {
        let total: usize = self.counts.iter().flatten().sum();
        let diag: usize = (0..3).map(|i| self.counts[i][i]).sum();
        if total > 0 {
            diag as f64 / total as f64
        } else {
            0.0
        }
    }

    /// Severe views predicted not severe, and non-severe views predicted severe.
    pub fn severe_misses(&self) -> (usize, usize) {
        (
            self.counts[2][0] + self.counts[2][1],
            self.counts[0][2] + self.counts[1][2],
        )
    }
}

/// Result of [`verify_study_poses`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StudyDetectorReport {
    pub selection: StudyDetectorSelection,
    pub observations: Vec<DetectorObservation>,
    pub relations: Vec<ProxyRelation>,
    /// Severity model fitted from the relations (unkept limits non-binding).
    pub calibrated: SeverityThresholds,
    pub calibrated_confusion: SeverityConfusion,
    /// Confusion of the spec's severity model.
    pub current_confusion: SeverityConfusion,
}

/// One view to render: job, pose and camera indices plus stratum.
struct ViewTask {
    job: usize,
    pose: usize,
    camera: usize,
}

/// Render and run the real detectors on the selected study views, then relate the per-camera
/// KPIs to detector outcome and fit the severity model ([`calibrate_severity_thresholds`]).
///
/// # Errors
/// Invalid spec or selection ids, or a render / detector failure.
pub fn verify_study_poses(
    spec: &StationStudySpec,
    selection: &StudyDetectorSelection,
) -> Result<StudyDetectorReport, EvalError> {
    let pose_sets = spec.pose_sets()?;
    let sensor_ids = spec.sensor_ids();
    let mut jobs: Vec<(String, String, String, Vec<String>)> = Vec::new();
    for candidate in &spec.candidates {
        let wanted = selection.candidates.is_empty()
            || selection
                .candidates
                .iter()
                .any(|s| *s == candidate.id || *s == candidate.group);
        if !wanted {
            continue;
        }
        for (target, poses) in spec.targets.iter().zip(&pose_sets) {
            if !selection.targets.is_empty() && !selection.targets.contains(&target.id) {
                continue;
            }
            let pose_ids = select_poses(&poses.poses, selection);
            for rig_id in &sensor_ids {
                if selection.rigs.is_empty() || selection.rigs.contains(rig_id) {
                    jobs.push((
                        candidate.id.clone(),
                        target.id.clone(),
                        rig_id.clone(),
                        pose_ids.clone(),
                    ));
                }
            }
        }
    }
    let prepared: Vec<PreparedStudyJob> = jobs
        .par_iter()
        .map(|(c, t, r, poses)| PreparedStudyJob::prepare(spec, c, t, r, poses))
        .collect::<Result<_, _>>()?;
    let kpis: Vec<Vec<Vec<PoseKpi>>> = prepared
        .iter()
        .map(|job| {
            (0..job.poses.len())
                .map(|i| job.pose_kpis(spec, i))
                .collect::<Result<Vec<_>, _>>()
        })
        .collect::<Result<_, _>>()?;
    let tasks: Vec<ViewTask> = prepared
        .iter()
        .enumerate()
        .flat_map(|(j, job)| {
            let n_cams = job.rig_input().rig.cameras.len();
            (0..job.poses.len()).flat_map(move |pose| {
                (0..n_cams).map(move |camera| ViewTask {
                    job: j,
                    pose,
                    camera,
                })
            })
        })
        .collect();
    let exposure = spec.thresholds.severity.exposure;
    let observations: Vec<Vec<DetectorObservation>> = tasks
        .par_iter()
        .map(|task| {
            verify_view(
                &prepared[task.job],
                &kpis[task.job][task.pose],
                task,
                selection,
                exposure,
                spec.power.well_fill_fraction,
            )
        })
        .collect::<Result<_, _>>()?;
    let observations: Vec<DetectorObservation> = observations.into_iter().flatten().collect();
    let current = &spec.thresholds.severity;
    let fit = &selection.fit;
    let (relations, calibrated) = calibrate_severity_thresholds(&observations, current, fit);
    Ok(StudyDetectorReport {
        calibrated_confusion: severity_confusion(
            &observations,
            &calibrated,
            fit.min_reference_matches,
        ),
        current_confusion: severity_confusion(&observations, current, fit.min_reference_matches),
        selection: selection.clone(),
        observations,
        relations,
        calibrated,
    })
}

/// Pose ids of `poses` in the selected strata (centred, at most `max_poses_per_stratum` each).
fn select_poses(
    poses: &[calib_light_core::StudyPose],
    selection: &StudyDetectorSelection,
) -> Vec<String> {
    let near = |levels: &[f64], v: f64, tol: f64| {
        levels.is_empty() || levels.iter().any(|&l| (l - v).abs() < tol)
    };
    let mut counts: Vec<((i64, i64), usize)> = Vec::new();
    let mut out = Vec::new();
    for pose in poses {
        let s = &pose.stratum;
        if s.lateral_offset_fraction != 0.0
            || !near(&selection.z_levels_m, s.z_level_m, 1e-6)
            || !near(&selection.tilts_deg, s.tilt_deg, 1e-6)
        {
            continue;
        }
        let key = (
            (s.z_level_m * 1e6).round() as i64,
            (s.tilt_deg * 1e3).round() as i64,
        );
        let count = match counts.iter_mut().find(|(k, _)| *k == key) {
            Some((_, c)) => c,
            None => {
                counts.push((key, 0));
                &mut counts.last_mut().expect("just pushed").1
            }
        };
        if *count < selection.max_poses_per_stratum.max(1) {
            *count += 1;
            out.push(pose.id.clone());
        }
    }
    out
}

/// Deterministic seed of one view and trial (independent of candidate and policy).
fn view_seed(base: u64, parts: &[&str], trial: usize) -> u64 {
    // FNV-1a over the view identity.
    let mut h = 0xcbf2_9ce4_8422_2325_u64 ^ base;
    for part in parts {
        for b in part.bytes().chain(std::iter::once(0xff)) {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
    }
    h ^ (trial as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15)
}

/// Detector result of one image set (pooled over trials).
struct Detection {
    expected: usize,
    completeness: f64,
    errors: Vec<[f64; 2]>,
    saturated: f64,
}

/// Render `map` through `camera` for every trial and run the detector.
fn detect_trials(
    job: &PreparedStudyJob,
    task: &ViewTask,
    selection: &StudyDetectorSelection,
    camera: &CameraSpec,
    map: &TargetIlluminationMap,
    compiled: &CompiledPattern,
) -> Result<Detection, EvalError> {
    let rig_in = job.rig_input();
    let scene = job.scene();
    let pose = rig_in.poses[task.pose].pose;
    let trials = selection.noise_trials.max(1);
    let mut out = Detection {
        expected: 0,
        completeness: 0.0,
        errors: Vec::new(),
        saturated: 0.0,
    };
    for trial in 0..trials {
        let opts = RenderOptions {
            supersample: selection.supersample.clamp(1, 4),
            add_noise: true,
            seed: view_seed(
                selection.seed,
                &[
                    &job.target.id,
                    &rig_in.id,
                    &job.poses[task.pose].id,
                    &camera.id,
                ],
                trial,
            ),
            apply_psf: true,
            apply_cover_parallax: false,
        };
        let image =
            render_camera_image_with_illumination(&scene, compiled, camera, &pose, &opts, map)?;
        let report = evaluate_synthetic_image(&image, &rig_in.target.pattern)?;
        out.expected = report.expected_visible_count;
        if report.expected_visible_count > 0 {
            out.completeness += report.matched_count as f64 / report.expected_visible_count as f64;
        }
        out.saturated = out.saturated.max(image.metrics.saturated_fraction);
        out.errors.extend(report.matches.iter().map(|m| m.error_px));
    }
    out.completeness /= trials as f64;
    Ok(out)
}

/// Uniform, glare-free reference light of the job's target (white radiance 1 W m⁻² sr⁻¹, black
/// in the material's diffuse ratio) and the exposure (ms) placing its white level at `fill` of
/// full well at the target centre.
fn reference_light(
    job: &PreparedStudyJob,
    task: &ViewTask,
    camera: &CameraSpec,
    fill: f64,
) -> (TargetIlluminationMap, f64) {
    let rig_in = job.rig_input();
    let wl = job.target.wavelength_nm;
    let material = &rig_in.target.material;
    let white = material.white_diffuse.value.sample(wl).max(1e-6);
    let black = material.black_diffuse.value.sample(wl).max(0.0);
    let map = TargetIlluminationMap {
        nx: 2,
        ny: 2,
        width_m: rig_in.target.width_m,
        height_m: rig_in.target.height_m,
        layers: vec![IlluminationLayer {
            wavelength_nm: wl,
            white_diffuse: vec![1.0; 4],
            black_diffuse: vec![black / white; 4],
            specular: vec![0.0; 4],
        }],
    };
    let centre = rig_in.poses[task.pose]
        .pose
        .to_isometry()
        .translation
        .vector;
    let cam_iso = camera.world_se3_cam(&rig_in.rig.world_se3_rig);
    let p_cam = cam_iso.inverse_transform_point(&nalgebra::Point3::from(centre));
    let mut unit = camera.clone();
    unit.exposure_ms = 1.0;
    let dist = p_cam.coords.norm().max(1e-3);
    let per_ms = unit
        .photometry()
        .electrons_per_unit_radiance((p_cam.z / dist).clamp(0.0, 1.0), wl);
    let exposure = if per_ms > 0.0 {
        fill * camera.full_well_e.value / per_ms
    } else {
        0.0
    };
    (map, exposure)
}

/// Render and detect one `(job, pose, camera)` view under every selected policy and under the
/// reference light.
fn verify_view(
    job: &PreparedStudyJob,
    pose_kpis: &[PoseKpi],
    task: &ViewTask,
    selection: &StudyDetectorSelection,
    exposure: ExposureMode,
    fill: f64,
) -> Result<Vec<DetectorObservation>, EvalError> {
    let rig_in = job.rig_input();
    let camera = &rig_in.rig.cameras[task.camera];
    let pose = &job.poses[task.pose];
    let selected: Vec<(String, &PoseKpi, &CameraKpi)> = job
        .candidate
        .policies
        .iter()
        .zip(pose_kpis)
        .filter(|(p, _)| selection.policies.is_empty() || selection.policies.contains(&p.label()))
        .filter_map(|(p, k)| {
            k.cameras
                .iter()
                .find(|c| c.camera_id == camera.id)
                .map(|c| (p.label(), k, c))
        })
        .collect();
    if selected.is_empty() {
        return Ok(Vec::new());
    }
    let channel_map = job.channel_illumination_map(task.pose, task.camera, selection.map_nodes)?;
    let compiled = rig_in.target.pattern.compile()?;
    let (reference_map, reference_exposure) = reference_light(job, task, camera, fill);
    let mut reference_cam = camera.clone();
    reference_cam.exposure_ms = reference_exposure;
    let reference = detect_trials(
        job,
        task,
        selection,
        &reference_cam,
        &reference_map,
        &compiled,
    )?;
    let reference_stats = ErrorStats::of(&reference.errors);
    let mut out = Vec::with_capacity(selected.len());
    for (label, kpi, cam_kpi) in selected {
        let exposure_ms = match exposure {
            ExposureMode::PerCamera => cam_kpi.exposure_ms,
            ExposureMode::Shared => cam_kpi.shared_exposure_ms,
        };
        if exposure_ms <= 0.0 {
            continue;
        }
        let map = channel_map.driven(&PreparedStudyJob::drives(kpi, &camera.id));
        let mut cam = camera.clone();
        cam.exposure_ms = exposure_ms;
        let det = detect_trials(job, task, selection, &cam, &map, &compiled)?;
        let stats = ErrorStats::of(&det.errors);
        let mut observation = DetectorObservation {
            candidate_id: job.candidate.id.clone(),
            policy: label,
            target_id: job.target.id.clone(),
            rig_id: rig_in.id.clone(),
            pose_id: pose.id.clone(),
            z_level_m: pose.stratum.z_level_m,
            tilt_deg: pose.stratum.tilt_deg,
            camera_id: camera.id.clone(),
            proxies: cam_kpi.clone(),
            exposure_ms,
            expected: det.expected,
            completeness: det.completeness,
            reference_completeness: reference.completeness,
            mean_bias_px: stats.mean,
            rms_px: stats.rms,
            p95_px: stats.p95,
            max_px: stats.max,
            reference_rms_px: reference_stats.rms,
            excess_rms_px: stats.rms - reference_stats.rms,
            reference_bias_px: reference_stats.mean,
            excess_bias_px: (stats.mean[0] - reference_stats.mean[0])
                .hypot(stats.mean[1] - reference_stats.mean[1]),
            saturated_fraction: det.saturated,
            outcome: Severity::Ok,
        };
        observation.outcome = selection.classes.classify(&observation);
        out.push(observation);
    }
    Ok(out)
}

/// Pooled localisation error statistics.
struct ErrorStats {
    mean: [f64; 2],
    rms: f64,
    p95: f64,
    max: f64,
}

impl ErrorStats {
    fn of(errors: &[[f64; 2]]) -> Self {
        if errors.is_empty() {
            return Self {
                mean: [0.0; 2],
                rms: 0.0,
                p95: 0.0,
                max: 0.0,
            };
        }
        let n = errors.len() as f64;
        let mean = [
            errors.iter().map(|e| e[0]).sum::<f64>() / n,
            errors.iter().map(|e| e[1]).sum::<f64>() / n,
        ];
        let mut radial: Vec<f64> = errors.iter().map(|e| e[0].hypot(e[1])).collect();
        radial.sort_by(f64::total_cmp);
        let rms = (radial.iter().map(|r| r * r).sum::<f64>() / n).sqrt();
        let p95 = radial[((radial.len() - 1) as f64 * 0.95).round() as usize];
        Self {
            mean,
            rms,
            p95,
            max: radial[radial.len() - 1],
        }
    }
}

/// Relate every proxy to detector outcome and fit the severity model on the informative views
/// ([`SeverityFit::min_reference_matches`]). Per proxy and class (`severe`: severe views;
/// `degraded`: degraded or severe views) the limit is the most permissive proxy value whose bad
/// tail — the views at or beyond it — has at least `severe_min_rate` (`degraded_min_rate`) of
/// class views over at least `min_tail_views` views ([`tail_limit`]): a pair is called severe
/// only where the detector fails at that rate. A limit is kept iff such a tail exists and the
/// proxy's rank correlation with the excess RMS error or with the completeness change has the
/// expected sign; other limits become non-binding. A class without informative views on both
/// sides keeps `current`'s limits.
pub fn calibrate_severity_thresholds(
    observations: &[DetectorObservation],
    current: &SeverityThresholds,
    fit: &SeverityFit,
) -> (Vec<ProxyRelation>, SeverityThresholds) {
    let informative: Vec<&DetectorObservation> = observations
        .iter()
        .filter(|o| o.informative(fit.min_reference_matches))
        .collect();
    let mut out = current.clone();
    let is_severe: Vec<bool> = informative
        .iter()
        .map(|o| o.outcome == Severity::Severe)
        .collect();
    let is_not_ok: Vec<bool> = informative
        .iter()
        .map(|o| o.outcome != Severity::Ok)
        .collect();
    let separable = |labels: &[bool]| {
        let n = labels.iter().filter(|&&l| l).count();
        n > 0 && n < labels.len()
    };
    let (fit_severe, fit_degraded) = (separable(&is_severe), separable(&is_not_ok));
    let with_matches: Vec<usize> = (0..informative.len())
        .filter(|&i| informative[i].rms_px > 0.0)
        .collect();
    let mut relations = Vec::new();
    for name in PROXY_NAMES {
        let higher = proxy_higher_is_better(name);
        let values: Vec<f64> = informative
            .iter()
            .map(|o| o.proxies.proxy(name, current.exposure).unwrap_or(0.0))
            .collect();
        let spearman_rms = spearman(
            &with_matches.iter().map(|&i| values[i]).collect::<Vec<_>>(),
            &with_matches
                .iter()
                .map(|&i| informative[i].excess_rms_px)
                .collect::<Vec<_>>(),
        );
        let spearman_completeness = spearman(
            &values,
            &informative
                .iter()
                .map(|o| o.completeness - o.reference_completeness)
                .collect::<Vec<_>>(),
        );
        // Better proxy values should mean lower error and higher completeness.
        let sign = if higher { 1.0 } else { -1.0 };
        let correlated = -sign * spearman_rms > 0.0 || sign * spearman_completeness > 0.0;
        let class_fit = |in_class: &[bool], enabled: bool, min_rate: f64| {
            let n_positive = in_class.iter().filter(|&&l| l).count();
            let mut f: ClassFit = enabled
                .then(|| tail_limit(&values, in_class, higher, min_rate, fit.min_tail_views))
                .flatten()
                .unwrap_or_default();
            f.n_positive = n_positive;
            f.base_rate = n_positive as f64 / in_class.len().max(1) as f64;
            f.kept = correlated && f.threshold.is_some();
            f
        };
        let severe = class_fit(&is_severe, fit_severe, fit.severe_min_rate);
        let degraded = class_fit(&is_not_ok, fit_degraded, fit.degraded_min_rate);
        if fit_severe {
            set_proxy_limit(
                &mut out.severe,
                name,
                severe.threshold.filter(|_| severe.kept),
            );
        }
        if fit_degraded {
            set_proxy_limit(
                &mut out.degraded,
                name,
                degraded.threshold.filter(|_| degraded.kept),
            );
        }
        let note = match (correlated, severe.kept, degraded.kept) {
            (false, ..) => "rank correlation with detector error has the wrong sign: dropped",
            (true, false, false) => "no bad tail reaches the class rates: dropped",
            (true, true, true) => "kept (severe and degraded)",
            (true, true, false) => "kept (severe)",
            (true, false, true) => "kept (degraded)",
        };
        relations.push(ProxyRelation {
            proxy: name.to_string(),
            higher_is_better: higher,
            n: informative.len(),
            spearman_rms,
            spearman_completeness,
            correlated,
            severe,
            degraded,
            note: note.to_string(),
        });
    }
    (relations, out)
}

/// Detector outcome against the class predicted by `th` from each informative view's proxies.
pub fn severity_confusion(
    observations: &[DetectorObservation],
    th: &SeverityThresholds,
    min_reference_matches: f64,
) -> SeverityConfusion {
    let mut c = SeverityConfusion::default();
    for o in observations
        .iter()
        .filter(|o| o.informative(min_reference_matches))
    {
        let predicted = th.classify(&mut o.proxies.clone());
        c.counts[o.outcome as usize][predicted as usize] += 1;
    }
    c
}

/// Most permissive limit whose bad tail has a class rate `≥ min_rate` over `≥ min_views`
/// views. Views are walked from the worst proxy value (lowest for `higher`-is-better proxies);
/// cuts fall only between distinct values, and the limit is the midpoint between the last value
/// in the tail and the next one, so that exactly the tail violates it (or the last value itself
/// when the tail is everything).
fn tail_limit(
    values: &[f64],
    in_class: &[bool],
    higher: bool,
    min_rate: f64,
    min_views: usize,
) -> Option<ClassFit> {
    let mut order: Vec<usize> = (0..values.len())
        .filter(|&i| values[i].is_finite())
        .collect();
    order.sort_by(|&a, &b| {
        let ord = values[a].total_cmp(&values[b]);
        if higher { ord } else { ord.reverse() }
    });
    let n_class = order.iter().filter(|&&i| in_class[i]).count();
    let mut best = None;
    let mut positives = 0;
    for (k, &i) in order.iter().enumerate() {
        positives += usize::from(in_class[i]);
        let next = order.get(k + 1).map(|&j| values[j]);
        if next == Some(values[i]) {
            continue;
        }
        let n_tail = k + 1;
        let rate = positives as f64 / n_tail as f64;
        if n_tail >= min_views.max(1) && rate >= min_rate {
            best = Some(ClassFit {
                threshold: Some(next.map_or(values[i], |v| 0.5 * (values[i] + v))),
                n_tail,
                tail_rate: rate,
                recall: positives as f64 / n_class.max(1) as f64,
                ..ClassFit::default()
            });
        }
    }
    best
}

/// Spearman rank correlation (average ranks for ties); `0` for fewer than three points or a
/// constant series.
pub fn spearman(a: &[f64], b: &[f64]) -> f64 {
    if a.len() != b.len() || a.len() < 3 {
        return 0.0;
    }
    let (ra, rb) = (ranks(a), ranks(b));
    let n = ra.len() as f64;
    let (ma, mb) = (ra.iter().sum::<f64>() / n, rb.iter().sum::<f64>() / n);
    let cov: f64 = ra.iter().zip(&rb).map(|(x, y)| (x - ma) * (y - mb)).sum();
    let va: f64 = ra.iter().map(|x| (x - ma).powi(2)).sum();
    let vb: f64 = rb.iter().map(|y| (y - mb).powi(2)).sum();
    if va > 0.0 && vb > 0.0 {
        cov / (va * vb).sqrt()
    } else {
        0.0
    }
}

/// Average ranks (1-based) of `v`.
fn ranks(v: &[f64]) -> Vec<f64> {
    let mut idx: Vec<usize> = (0..v.len()).collect();
    idx.sort_by(|&i, &j| v[i].total_cmp(&v[j]));
    let mut out = vec![0.0; v.len()];
    let mut start = 0;
    while start < idx.len() {
        let mut end = start + 1;
        while end < idx.len() && v[idx[end]] == v[idx[start]] {
            end += 1;
        }
        let rank = 0.5 * ((start + 1) + end) as f64;
        for &i in &idx[start..end] {
            out[i] = rank;
        }
        start = end;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spearman_handles_monotone_and_tied_series() {
        assert!((spearman(&[1.0, 2.0, 3.0, 4.0], &[10.0, 20.0, 25.0, 100.0]) - 1.0).abs() < 1e-12);
        assert!((spearman(&[1.0, 2.0, 3.0], &[3.0, 2.0, 1.0]) + 1.0).abs() < 1e-12);
        assert_eq!(spearman(&[1.0, 1.0, 1.0], &[1.0, 2.0, 3.0]), 0.0);
        assert_eq!(ranks(&[5.0, 1.0, 5.0]), vec![2.5, 1.0, 2.5]);
    }

    #[test]
    fn tail_limit_takes_the_most_permissive_cut_reaching_the_rate() {
        // Worst first: 1, 2 (class), 3, 4 (not), 10, 11, 12 (not).
        let values = [1.0, 2.0, 3.0, 4.0, 10.0, 11.0, 12.0];
        let in_class = [true, true, false, false, false, false, false];
        let f = tail_limit(&values, &in_class, true, 0.5, 2).expect("tail");
        // Tails {1,2} (rate 1), {1,2,3} (0.67), {1..4} (0.5): the last one reaching 0.5 wins.
        assert_eq!(
            (f.threshold, f.n_tail, f.tail_rate, f.recall),
            (Some(7.0), 4, 0.5, 1.0)
        );
        // Lower-is-better proxies walk from the largest values.
        let f = tail_limit(&values, &in_class.map(|l| !l), false, 1.0, 1).expect("tail");
        assert_eq!((f.threshold, f.n_tail), (Some(2.5), 5));
        // No tail of the required size reaches the rate.
        assert!(tail_limit(&values, &in_class, true, 0.9, 3).is_none());
    }

    fn observation(cnr: f64, gdr: f64, outcome: Severity) -> DetectorObservation {
        let pass = outcome == Severity::Ok;
        DetectorObservation {
            candidate_id: "c".into(),
            policy: "p".into(),
            target_id: "t".into(),
            rig_id: "r".into(),
            pose_id: "z".into(),
            z_level_m: 0.1,
            tilt_deg: 0.0,
            camera_id: "cam".into(),
            proxies: CameraKpi {
                camera_id: "cam".into(),
                min_cnr: cnr,
                max_gdr: gdr,
                min_michelson: 0.8,
                uniformity: 0.5,
                ..CameraKpi::default()
            },
            exposure_ms: 1.0,
            expected: 10,
            completeness: if pass { 1.0 } else { 0.5 },
            reference_completeness: 1.0,
            mean_bias_px: [0.0; 2],
            rms_px: if pass { 0.05 } else { 0.5 },
            p95_px: 0.0,
            max_px: 0.0,
            reference_rms_px: 0.04,
            excess_rms_px: if pass { 0.01 } else { 0.46 },
            reference_bias_px: [0.0; 2],
            excess_bias_px: 0.0,
            saturated_fraction: 0.0,
            outcome,
        }
    }

    #[test]
    fn calibration_keeps_predictive_proxies_and_drops_the_rest() {
        // CNR orders the outcome (severe < degraded < ok); GDR is unrelated (same values in
        // every class).
        let outcome = |i: usize| match i / 6 {
            0 => Severity::Severe,
            1 => Severity::Degraded,
            _ => Severity::Ok,
        };
        let mut obs: Vec<DetectorObservation> = (0..18)
            .map(|i| {
                observation(
                    5.0 + 10.0 * (i / 6) as f64 + i as f64,
                    0.1 * (i % 3) as f64,
                    outcome(i),
                )
            })
            .collect();
        // An uninformative view (the reference finds nothing) is ignored.
        let mut blind = observation(1.0, 9.0, Severity::Ok);
        blind.reference_completeness = 0.0;
        obs.push(blind);
        let fit = SeverityFit {
            min_reference_matches: 5.0,
            severe_min_rate: 0.95,
            degraded_min_rate: 0.95,
            min_tail_views: 3,
        };
        let (relations, th) =
            calibrate_severity_thresholds(&obs, &SeverityThresholds::default(), &fit);
        let rel = |n: &str| relations.iter().find(|r| r.proxy == n).expect(n);
        assert_eq!(rel("cnr").n, 18);
        assert!(rel("cnr").severe.kept && rel("cnr").degraded.kept);
        // Severe views have CNR 5..10, degraded 21..26, ok 37..42: limits fall in the gaps.
        assert_eq!((th.severe.min_cnr, th.degraded.min_cnr), (15.5, 31.5));
        assert_eq!(rel("cnr").severe.recall, 1.0);
        // GDR has no informative tail and is non-binding; Michelson is constant.
        assert!(!rel("gdr").severe.kept);
        assert_eq!(
            (th.severe.max_gdr, th.degraded.max_gdr),
            (f64::MAX, f64::MAX)
        );
        assert!(!rel("michelson").severe.kept && th.degraded.min_michelson == 0.0);
        let confusion = severity_confusion(&obs, &th, fit.min_reference_matches);
        assert_eq!(confusion.agreement(), 1.0);
        assert_eq!(confusion.severe_misses(), (0, 0));
    }

    #[test]
    fn outcome_classes_follow_the_reference_relative_limits() {
        let classes = DetectorOutcomeClasses::default();
        let mut o = observation(50.0, 0.0, Severity::Ok);
        assert_eq!(classes.classify(&o), Severity::Ok);
        o.excess_rms_px = 0.05;
        assert_eq!(classes.classify(&o), Severity::Degraded);
        o.completeness = 0.7;
        assert_eq!(classes.classify(&o), Severity::Severe);
        let mut o = observation(50.0, 0.0, Severity::Ok);
        o.excess_bias_px = 0.06;
        assert_eq!(classes.classify(&o), Severity::Severe);
        // Nothing matched while the reference matches: severe.
        let mut o = observation(50.0, 0.0, Severity::Ok);
        (o.rms_px, o.completeness) = (0.0, 0.0);
        assert_eq!(classes.classify(&o), Severity::Severe);
    }
}
