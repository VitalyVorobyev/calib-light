//! HTTP API of the interactive station explorer: study defaults, single-pose evaluation, and the
//! asynchronous volume study and flat-table search jobs.
//!
//! Routes (all JSON, `snake_case` field names):
//! - `GET  /api/station/study/defaults` → [`StudyDefaultsResponse`]
//! - `POST /api/station/pose-eval` ([`PoseEvalRequest`]) → [`PoseEvalResponse`]
//! - `POST /api/station/study/start` ([`StudyStartRequest`]) → [`JobStatus`]
//! - `GET  /api/station/study/{job_id}` → [`StudyStatusResponse`]
//! - `GET  /api/station/study/{job_id}/poses?candidate=&policy=&target=&rig=` →
//!   [`StudyPoseRowsResponse`]
//! - `POST /api/station/study/{job_id}/cancel` → [`JobStatus`]
//! - `POST /api/station/flat-table-search/start` ([`FlatTableSearchStartRequest`]) → [`JobStatus`]
//! - `GET  /api/station/flat-table-search/{job_id}` → [`FlatTableSearchStatusResponse`]
//! - `POST /api/station/flat-table-search/{job_id}/cancel` → [`JobStatus`]
//!
//! CPU work runs on the blocking pool. Pose evaluation caches its pose-independent setup and the
//! per-pose transport in small LRUs (see [`StudyApiState`]); no lock is held while computing, so
//! a newer request never waits for an older one (two identical concurrent misses both compute).

use std::collections::{BTreeSet, HashMap};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::Instant;

use axum::Json;
use axum::Router;
use axum::body::Bytes;
use axum::extract::{FromRequest, Path, Query, Request, State};
use axum::http::header::HeaderName;
use axum::http::{HeaderValue, header};
use axum::response::{IntoResponse, Response};
use axum::routing::{get, post};
use calib_light_core::{
    AnnularStationDesign, CandidateRanking, CandidateSet, FlatTableSearchResult,
    FlatTableSearchSpec, MASK_MARGINS_DEG, MaskDisplay, MechanicalGateReport, PROXY_NAMES,
    PoseEvalOptions, PoseEvalSetup, PoseEvaluation, PoseKpi, PoseTransport, QuadratureSpec,
    RadiosityConfig, ResolvedStudyPose, RigStationInput, SectorMaskParams, SeverityThresholds,
    StationDrawing, StationStudyReport, StationStudySpec, StudyAggregate, StudyCandidate,
    StudyPolicy, StudyPose, StudyPoseSpec, StudyPowerModel, StudyProgress, StudyRig,
    StudySensorSelection, StudyTargetVariant, StudyThresholds, WorkVolumeShape, nominal_targets,
    optimize_flat_table_with_progress, resolve_study_pose, run_station_study, sensitivity_targets,
};
use serde::{Deserialize, Serialize, Serializer};

use crate::jobs::{JobContext, JobOutcome, JobProgress, JobStatus, JobStore, lock};
use crate::lru::WeightedLru;
use crate::{ApiError, AppState};

/// Pose-independent setups kept by the pose-evaluation cache.
const SETUP_CACHE_ENTRIES: usize = 32;
/// Byte budget of the per-pose transports kept by the pose-evaluation cache.
const POSE_CACHE_BYTES: usize = 256 * 1024 * 1024;
/// Volume-study jobs kept (running or finished).
const STUDY_JOBS: usize = 8;
/// Flat-table search jobs kept (running or finished).
const SEARCH_JOBS: usize = 4;
/// Response header reporting the pose-evaluation cache outcome (`setup=hit|miss, pose=...`).
const CACHE_HEADER: HeaderName = HeaderName::from_static("x-calib-light-cache");
/// Mechanical clearance (m) of a pose evaluation without an explicit value (the sampler's).
const DEFAULT_CLEARANCE_M: f64 = 0.010;

/// Caches and job stores of the study endpoints (part of the router state).
pub(crate) struct StudyApiState {
    setups: Mutex<WeightedLru<String, Arc<CachedSetup>>>,
    poses: Mutex<WeightedLru<(u64, String), Arc<PoseTransport>>>,
    next_setup_uid: AtomicU64,
    studies: JobStore<StudyRecord>,
    searches: JobStore<FlatTableSearchResult>,
    /// Serialized [`StudyDefaultsResponse`], built on first use.
    defaults: OnceLock<Bytes>,
}

impl Default for StudyApiState {
    fn default() -> Self {
        Self {
            setups: Mutex::new(WeightedLru::new(SETUP_CACHE_ENTRIES)),
            poses: Mutex::new(WeightedLru::new(POSE_CACHE_BYTES)),
            next_setup_uid: AtomicU64::new(0),
            studies: JobStore::new("study", STUDY_JOBS),
            searches: JobStore::new("search", SEARCH_JOBS),
            defaults: OnceLock::new(),
        }
    }
}

/// A cached setup and the id its per-pose transports are keyed by.
struct CachedSetup {
    uid: u64,
    setup: PoseEvalSetup,
}

/// Routes of this module.
pub(crate) fn routes() -> Router<AppState> {
    Router::new()
        .route("/api/station/study/defaults", get(study_defaults))
        .route("/api/station/pose-eval", post(pose_eval))
        .route("/api/station/study/start", post(study_start))
        .route("/api/station/study/{job_id}", get(study_status))
        .route("/api/station/study/{job_id}/poses", get(study_poses))
        .route("/api/station/study/{job_id}/cancel", post(study_cancel))
        .route(
            "/api/station/flat-table-search/start",
            post(flat_table_search_start),
        )
        .route(
            "/api/station/flat-table-search/{job_id}",
            get(flat_table_search_status),
        )
        .route(
            "/api/station/flat-table-search/{job_id}/cancel",
            post(flat_table_search_cancel),
        )
}

/// Run `f` on the blocking pool; a panic becomes a `500`.
async fn blocking<T, F>(f: F) -> Result<T, ApiError>
where
    T: Send + 'static,
    F: FnOnce() -> Result<T, ApiError> + Send + 'static,
{
    tokio::task::spawn_blocking(f)
        .await
        .map_err(|e| ApiError::internal(format!("task failed: {e}")))?
}

/// JSON body extractor whose rejections are [`ApiError`]s (a JSON `{ "error": ... }` body with
/// the rejection's status) instead of axum's plain-text bodies.
pub(crate) struct ApiJson<T>(pub T);

impl<S: Send + Sync, T: serde::de::DeserializeOwned> FromRequest<S> for ApiJson<T> {
    type Rejection = ApiError;

    async fn from_request(req: Request, state: &S) -> Result<Self, Self::Rejection> {
        Json::<T>::from_request(req, state)
            .await
            .map(|Json(value)| Self(value))
            .map_err(|rejection| ApiError::with_status(rejection.status(), rejection.body_text()))
    }
}

/// Deserialize a request body (on the blocking pool: some specs have expensive defaults).
fn parse_body<T: serde::de::DeserializeOwned>(body: &[u8], what: &str) -> Result<T, ApiError> {
    serde_json::from_slice(body).map_err(|e| ApiError::bad_request(format!("invalid {what}: {e}")))
}

// ============================================================================
// Defaults
// ============================================================================

/// One illumination policy with its default parameters.
#[derive(Debug, Clone, Serialize)]
pub struct PolicyPreset {
    /// Canonical label ([`StudyPolicy::label`]): the key of the policy in study results.
    pub label: String,
    pub policy: StudyPolicy,
    /// Whether the policy needs one shot per camera (an upper bound, not a single-shot policy).
    pub requires_per_camera_shots: bool,
    /// Whether one shot of the table implements the policy from the pose and the geometry
    /// (all-ON, geometric and balanced masks); oracle-refined and per-camera policies are upper
    /// bounds.
    pub implementable_single_shot: bool,
}

impl PolicyPreset {
    fn of(policy: StudyPolicy) -> Self {
        Self {
            label: policy.label(),
            requires_per_camera_shots: policy.requires_per_camera_shots(),
            implementable_single_shot: matches!(
                policy,
                StudyPolicy::AllOn
                    | StudyPolicy::GeometricMask(_)
                    | StudyPolicy::BalancedMask { refine: false, .. }
            ),
            policy,
        }
    }
}

/// A predefined candidate with the canonical labels of its policies (in policy order).
#[derive(Debug, Clone, Serialize)]
pub struct DefaultCandidate {
    #[serde(flatten)]
    pub candidate: StudyCandidate,
    pub policy_labels: Vec<String>,
}

impl DefaultCandidate {
    fn of(candidate: StudyCandidate) -> Self {
        Self {
            policy_labels: candidate.policies.iter().map(StudyPolicy::label).collect(),
            candidate,
        }
    }
}

/// Candidate ids of one predefined candidate set.
#[derive(Debug, Clone, Serialize)]
pub struct CandidateSetMembers {
    pub set: CandidateSet,
    pub candidate_ids: Vec<String>,
}

/// Defaults of a single-pose evaluation.
#[derive(Debug, Clone, Serialize)]
pub struct PoseEvalDefaults {
    pub quadrature: QuadratureSpec,
    pub radiosity: RadiosityConfig,
    pub clearance_m: f64,
    pub mask_display: MaskDisplay,
    /// Admissible sample-grid entries `[min, max]`.
    pub sample_grid_range: [usize; 2],
}

/// Everything the explorer UI populates itself from.
#[derive(Debug, Clone, Serialize)]
pub struct StudyDefaultsResponse {
    /// Nominal study on the generic sensor (nominal targets and candidates).
    pub spec: StationStudySpec,
    /// The default spec's candidates in order, then every predefined candidate set, deduplicated
    /// by id, in set order.
    pub candidates: Vec<DefaultCandidate>,
    /// Ids of `spec.candidates` in order (the first is the recommended design when the core
    /// default lists one first).
    pub default_candidate_ids: Vec<String>,
    pub candidate_sets: Vec<CandidateSetMembers>,
    pub policies: Vec<PolicyPreset>,
    /// Nominal targets followed by the sensitivity targets.
    pub targets: Vec<StudyTargetVariant>,
    pub nominal_target_ids: Vec<String>,
    pub severity_thresholds: SeverityThresholds,
    /// Per-camera proxy names in report order.
    pub proxy_names: Vec<String>,
    /// Mask margins (deg) of the geometric sweep and of the balanced policies.
    pub mask_margins_deg: Vec<f64>,
    pub flat_table_search: FlatTableSearchSpec,
    pub pose_eval: PoseEvalDefaults,
}

/// Every policy kind with the study's default parameters.
fn policy_presets(max_gdr: f64) -> Vec<PolicyPreset> {
    let min_on_fraction = SectorMaskParams::default().min_on_fraction;
    let margins_deg = MASK_MARGINS_DEG.to_vec();
    [
        StudyPolicy::AllOn,
        StudyPolicy::GeometricMask(SectorMaskParams::default()),
        StudyPolicy::OracleMask {
            max_gdr,
            min_on_fraction,
        },
        StudyPolicy::BalancedMask {
            margins_deg: margins_deg.clone(),
            refine: false,
            min_on_fraction,
        },
        StudyPolicy::BalancedMask {
            margins_deg: margins_deg.clone(),
            refine: true,
            min_on_fraction,
        },
        StudyPolicy::PerCameraMask {
            margins_deg,
            min_on_fraction,
        },
    ]
    .into_iter()
    .map(PolicyPreset::of)
    .collect()
}

fn build_defaults() -> Result<StudyDefaultsResponse, ApiError> {
    let spec = StationStudySpec::default();
    let default_candidate_ids = spec.candidates.iter().map(|c| c.id.clone()).collect();
    let mut seen = BTreeSet::new();
    let mut candidates: Vec<DefaultCandidate> = spec
        .candidates
        .iter()
        .filter(|c| seen.insert(c.id.clone()))
        .cloned()
        .map(DefaultCandidate::of)
        .collect();
    let mut candidate_sets = Vec::new();
    for set in [
        CandidateSet::Nominal,
        CandidateSet::Sweep,
        CandidateSet::All,
        CandidateSet::Extended,
    ] {
        let built = spec.build_candidates(set)?;
        let candidate_ids = built.iter().map(|c| c.id.clone()).collect();
        candidates.extend(
            built
                .into_iter()
                .filter(|c| seen.insert(c.id.clone()))
                .map(DefaultCandidate::of),
        );
        candidate_sets.push(CandidateSetMembers { set, candidate_ids });
    }
    let nominal = nominal_targets();
    Ok(StudyDefaultsResponse {
        nominal_target_ids: nominal.iter().map(|t| t.id.clone()).collect(),
        targets: nominal.into_iter().chain(sensitivity_targets()).collect(),
        policies: policy_presets(spec.thresholds.max_gdr),
        severity_thresholds: spec.thresholds.severity.clone(),
        proxy_names: PROXY_NAMES.iter().map(|s| s.to_string()).collect(),
        mask_margins_deg: MASK_MARGINS_DEG.to_vec(),
        flat_table_search: FlatTableSearchSpec::default(),
        pose_eval: PoseEvalDefaults {
            quadrature: spec.quadrature,
            radiosity: spec.radiosity,
            clearance_m: spec.sampler.min_clearance_above_station_m,
            mask_display: MaskDisplay::default(),
            sample_grid_range: [2, 21],
        },
        candidates,
        default_candidate_ids,
        candidate_sets,
        spec,
    })
}

/// `GET /api/station/study/defaults` (computed once, then served from memory).
async fn study_defaults(State(state): State<AppState>) -> Result<Response, ApiError> {
    let json = match state.study.defaults.get() {
        Some(json) => json.clone(),
        None => {
            let built = blocking(|| {
                let defaults = build_defaults()?;
                serde_json::to_vec(&defaults)
                    .map(Bytes::from)
                    .map_err(|e| ApiError::internal(format!("defaults: {e}")))
            })
            .await?;
            state.study.defaults.get_or_init(|| built).clone()
        }
    };
    Ok(([(header::CONTENT_TYPE, "application/json")], json).into_response())
}

// ============================================================================
// Single-pose evaluation
// ============================================================================

fn default_policy() -> StudyPolicy {
    StudyPolicy::AllOn
}
fn default_quadrature() -> QuadratureSpec {
    QuadratureSpec::coarse()
}
fn study_radiosity() -> RadiosityConfig {
    RadiosityConfig {
        enabled: true,
        ..RadiosityConfig::default()
    }
}
fn default_clearance_m() -> f64 {
    DEFAULT_CLEARANCE_M
}
fn default_true() -> bool {
    true
}

/// `POST /api/station/pose-eval` request: one design, target, sensor, pose and policy. Defaults
/// follow [`StationStudySpec::default`].
#[derive(Debug, Clone, Deserialize)]
pub struct PoseEvalRequest {
    pub design: AnnularStationDesign,
    #[serde(default = "default_policy")]
    pub policy: StudyPolicy,
    /// Geometric masks seeding an oracle policy (the study seeds it with the candidate's
    /// geometric-mask policies); flat tables only.
    #[serde(default)]
    pub oracle_seeds: Vec<SectorMaskParams>,
    pub target: StudyTargetVariant,
    /// Overrides `target.sample_grid`.
    #[serde(default)]
    pub sample_grid: Option<[usize; 2]>,
    pub sensor: StudySensorSelection,
    #[serde(default)]
    pub volume: WorkVolumeShape,
    pub pose: StudyPoseSpec,
    /// Handoff thresholds and the per-camera severity model.
    #[serde(default)]
    pub thresholds: StudyThresholds,
    #[serde(default)]
    pub power: StudyPowerModel,
    #[serde(default = "default_quadrature")]
    pub quadrature: QuadratureSpec,
    #[serde(default = "study_radiosity")]
    pub radiosity: RadiosityConfig,
    /// Vertical clearance (m) of the mechanical gate.
    #[serde(default = "default_clearance_m")]
    pub clearance_m: f64,
    #[serde(default)]
    pub mask_display: MaskDisplay,
    /// Include the pose-independent drawing geometry (skip it while scrubbing).
    #[serde(default = "default_true")]
    pub include_drawing: bool,
}

/// `POST /api/station/pose-eval` response. Identical for cached and fresh evaluations; the
/// cache outcome is reported in the `x-calib-light-cache` header and stage timings in
/// `server-timing`.
#[derive(Debug, Clone, Serialize)]
pub struct PoseEvalResponse {
    /// Design id, target id and sensor id as evaluated.
    pub design_id: String,
    pub target_id: String,
    pub sensor_id: String,
    pub pose: ResolvedStudyPose,
    /// Mechanical gate of the pose; the pose is evaluated even when it collides.
    pub gate: MechanicalGateReport,
    /// Channel ids in channel order (the order of every per-channel vector).
    pub channel_ids: Vec<String>,
    /// Policy label, KPIs (per camera with severity and limiting criterion, and the pose
    /// aggregate), mask and per-sample maps.
    #[serde(flatten)]
    pub evaluation: PoseEvaluation,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub drawing: Option<StationDrawing>,
}

/// Cache outcome and stage timings of one pose evaluation.
struct PoseEvalTrace {
    setup_hit: bool,
    pose_hit: bool,
    setup_ms: f64,
    transport_ms: f64,
    evaluate_ms: f64,
}

impl PoseEvalTrace {
    fn headers(&self) -> [(HeaderName, HeaderValue); 2] {
        let hit = |h: bool| if h { "hit" } else { "miss" };
        let cache = format!("setup={}, pose={}", hit(self.setup_hit), hit(self.pose_hit));
        let timing = format!(
            "setup;dur={:.2}, transport;dur={:.2}, evaluate;dur={:.2}",
            self.setup_ms, self.transport_ms, self.evaluate_ms
        );
        let value = |s: String| {
            HeaderValue::from_str(&s).unwrap_or_else(|_| HeaderValue::from_static("invalid"))
        };
        [
            (CACHE_HEADER, value(cache)),
            (HeaderName::from_static("server-timing"), value(timing)),
        ]
    }
}

fn elapsed_ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1e3
}

impl StudyApiState {
    /// Cached setup for `key`, built by `build` on a miss (without holding the lock).
    fn setup(
        &self,
        key: String,
        build: impl FnOnce() -> Result<PoseEvalSetup, ApiError>,
    ) -> Result<(Arc<CachedSetup>, bool), ApiError> {
        if let Some(hit) = lock(&self.setups).get(&key) {
            return Ok((hit, true));
        }
        let cached = Arc::new(CachedSetup {
            uid: self.next_setup_uid.fetch_add(1, Ordering::Relaxed),
            setup: build()?,
        });
        lock(&self.setups).insert(key, Arc::clone(&cached), 1);
        Ok((cached, false))
    }

    /// Cached per-pose transport of `setup` for `pose`, built on a miss (without the lock).
    fn pose_transport(
        &self,
        setup: &CachedSetup,
        pose: &ResolvedStudyPose,
    ) -> Result<(Arc<PoseTransport>, bool), ApiError> {
        let pose_json = serde_json::to_string(&(&pose.id, &pose.station_se3_target))
            .map_err(|e| ApiError::internal(format!("pose key: {e}")))?;
        let key = (setup.uid, pose_json);
        if let Some(hit) = lock(&self.poses).get(&key) {
            return Ok((hit, true));
        }
        let transport = Arc::new(setup.setup.pose_transport(pose));
        let weight = transport.approx_size_bytes();
        lock(&self.poses).insert(key, Arc::clone(&transport), weight);
        Ok((transport, false))
    }
}

/// Sensor selection as cached: imported rigs are moved to the station frame first, so the cache
/// key does not carry their recorded poses.
fn canonical_sensor(sensor: StudySensorSelection) -> StudySensorSelection {
    match sensor {
        StudySensorSelection::RigInput(input) => {
            StudySensorSelection::StudyRig(Box::new(StudyRig::from_rig_station_input(&input)))
        }
        other => other,
    }
}

/// Evaluate one pose request (blocking).
fn evaluate_pose_request(
    state: &StudyApiState,
    req: PoseEvalRequest,
) -> Result<(PoseEvalResponse, PoseEvalTrace), ApiError> {
    if !(req.clearance_m.is_finite() && (0.0..=0.5).contains(&req.clearance_m)) {
        return Err(ApiError::bad_request(format!(
            "clearance_m must lie in [0, 0.5] m (got {})",
            req.clearance_m
        )));
    }
    let mut target = req.target;
    if let Some(grid) = req.sample_grid {
        target.sample_grid = grid;
    }
    let sensor = canonical_sensor(req.sensor);
    let t0 = Instant::now();
    let key = serde_json::to_string(&(
        &req.design,
        &target,
        &sensor,
        &req.quadrature,
        &req.radiosity,
    ))
    .map_err(|e| ApiError::internal(format!("setup key: {e}")))?;
    let (cached, setup_hit) = state.setup(key, || {
        Ok(PoseEvalSetup::new(
            &req.design,
            &target,
            &sensor,
            req.quadrature,
            req.radiosity,
        )?)
    })?;
    let setup = &cached.setup;
    let pose = resolve_study_pose(&req.pose, &req.volume, setup.target())?;
    let gate = setup.gate(&pose, req.clearance_m);
    let setup_ms = elapsed_ms(t0);
    let t1 = Instant::now();
    let (transport, pose_hit) = state.pose_transport(&cached, &pose)?;
    let transport_ms = elapsed_ms(t1);
    let t2 = Instant::now();
    let evaluation = setup.evaluate(
        &transport,
        &PoseEvalOptions {
            policy: &req.policy,
            oracle_seeds: &req.oracle_seeds,
            thresholds: &req.thresholds,
            power: &req.power,
            mask_display: &req.mask_display,
        },
    )?;
    let response = PoseEvalResponse {
        design_id: setup.design().id.clone(),
        target_id: setup.target().id.clone(),
        sensor_id: setup.sensor_id().to_string(),
        pose,
        gate,
        channel_ids: setup.channel_ids(),
        evaluation,
        drawing: req.include_drawing.then(|| setup.drawing().clone()),
    };
    let trace = PoseEvalTrace {
        setup_hit,
        pose_hit,
        setup_ms,
        transport_ms,
        evaluate_ms: elapsed_ms(t2),
    };
    Ok((response, trace))
}

/// `POST /api/station/pose-eval`.
async fn pose_eval(
    State(state): State<AppState>,
    ApiJson(req): ApiJson<PoseEvalRequest>,
) -> Result<Response, ApiError> {
    let study = Arc::clone(&state.study);
    let (response, trace) = blocking(move || evaluate_pose_request(&study, req)).await?;
    Ok((trace.headers(), Json(response)).into_response())
}

// ============================================================================
// Volume study jobs
// ============================================================================

/// `POST /api/station/study/start` request.
#[derive(Debug, Clone, Deserialize)]
pub struct StudyStartRequest {
    /// Study specification ([`StationStudySpec::default`] when absent).
    #[serde(default)]
    pub spec: StationStudySpec,
    /// Rebuild `spec.candidates` from a predefined set (after the rigs are added).
    #[serde(default)]
    pub candidate_set: Option<CandidateSet>,
    /// Imported or scene rigs, moved to the station frame and appended to `spec.rigs`.
    #[serde(default)]
    pub rig_inputs: Vec<RigStationInput>,
    /// Must be `false`: detector verification is CLI-only.
    #[serde(default)]
    pub verify_detectors: bool,
}

/// Target variant of a finished study.
#[derive(Debug, Clone, Serialize)]
pub struct StudyTargetSummary {
    pub target_id: String,
    pub wavelength_nm: f64,
    /// Sampled poses and strata rejected by the volume.
    pub n_poses: usize,
    pub n_rejected: usize,
}

/// Candidate of a finished study.
#[derive(Debug, Clone, Serialize)]
pub struct StudyCandidateSummary {
    pub id: String,
    pub group: String,
    pub design_id: String,
    /// [`calib_light_core::StationCandidateFamily::family_label`].
    pub family: String,
    pub outer_radius_m: f64,
    /// Policy labels in evaluation order.
    pub policies: Vec<String>,
}

/// Aggregate of one policy in one job.
#[derive(Debug, Clone, Serialize)]
pub struct PolicyAggregate {
    pub label: String,
    pub policy: StudyPolicy,
    /// Includes the severity summary with its `(z, tilt)` stratum table.
    pub aggregate: StudyAggregate,
}

/// Aggregates of one `(candidate, target, sensor)` job.
#[derive(Debug, Clone, Serialize)]
pub struct StudyJobAggregates {
    pub candidate_id: String,
    pub target_id: String,
    pub rig_id: String,
    pub gate: MechanicalGateReport,
    pub n_rows: usize,
    pub policies: Vec<PolicyAggregate>,
}

/// Bounded summary of a study report (per-pose rows are served by the poses endpoint).
#[derive(Debug, Clone, Serialize)]
pub struct StudySummary {
    pub sensor_ids: Vec<String>,
    pub targets: Vec<StudyTargetSummary>,
    pub candidates: Vec<StudyCandidateSummary>,
    pub ranking: Vec<CandidateRanking>,
    pub jobs: Vec<StudyJobAggregates>,
    /// Whether the study stopped early (only the completed jobs are present).
    pub cancelled: bool,
}

impl StudySummary {
    fn of(report: &StationStudyReport) -> Self {
        let wavelength = |id: &str| {
            report
                .spec
                .targets
                .iter()
                .find(|t| t.id == id)
                .map_or(0.0, |t| t.wavelength_nm)
        };
        Self {
            sensor_ids: report.sensor_ids.clone(),
            targets: report
                .poses
                .iter()
                .map(|t| StudyTargetSummary {
                    wavelength_nm: wavelength(&t.target_id),
                    target_id: t.target_id.clone(),
                    n_poses: t.poses.poses.len(),
                    n_rejected: t.poses.rejects.len(),
                })
                .collect(),
            candidates: report
                .spec
                .candidates
                .iter()
                .map(|c| StudyCandidateSummary {
                    id: c.id.clone(),
                    group: c.group.clone(),
                    design_id: c.design.id.clone(),
                    family: c.design.family.family_label().to_string(),
                    outer_radius_m: c.design.family.outer_radius_m(),
                    policies: c.policies.iter().map(StudyPolicy::label).collect(),
                })
                .collect(),
            ranking: report.ranking.clone(),
            jobs: report
                .jobs
                .iter()
                .map(|j| StudyJobAggregates {
                    candidate_id: j.candidate_id.clone(),
                    target_id: j.target_id.clone(),
                    rig_id: j.rig_id.clone(),
                    gate: j.gate.clone(),
                    n_rows: j.n_rows,
                    policies: j
                        .policies
                        .iter()
                        .map(|p| PolicyAggregate {
                            label: p.label.clone(),
                            policy: p.policy.clone(),
                            aggregate: p.aggregate.clone(),
                        })
                        .collect(),
                })
                .collect(),
            cancelled: report.cancelled,
        }
    }
}

/// Finished study: the full report and its precomputed summary.
pub(crate) struct StudyRecord {
    report: StationStudyReport,
    summary: StudySummary,
}

/// Serializes the summary of a shared study record without cloning it.
#[derive(Clone)]
pub struct SharedSummary(Arc<StudyRecord>);

impl Serialize for SharedSummary {
    fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        self.0.summary.serialize(s)
    }
}

/// Serializes a shared job result without cloning it.
#[derive(Clone)]
pub struct Shared<T>(pub Arc<T>);

impl<T: Serialize> Serialize for Shared<T> {
    fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        self.0.serialize(s)
    }
}

/// `GET /api/station/study/{job_id}` response.
#[derive(Clone, Serialize)]
pub struct StudyStatusResponse {
    #[serde(flatten)]
    pub status: JobStatus,
    /// Present once the job has finished (also for a cancelled study: its completed jobs).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub result: Option<SharedSummary>,
}

/// Spec of a study request, with rigs and the candidate set applied, checked for the errors a
/// client should see immediately.
fn prepare_study(body: &[u8]) -> Result<StationStudySpec, ApiError> {
    let req: StudyStartRequest = parse_body(body, "study request")?;
    if req.verify_detectors {
        return Err(ApiError::bad_request(
            "detector verification is CLI-only (`calib-light volume-study --verify-detectors`)",
        ));
    }
    let mut spec = req.spec;
    spec.rigs
        .extend(req.rig_inputs.iter().map(StudyRig::from_rig_station_input));
    if let Some(set) = req.candidate_set {
        spec.candidates = spec.build_candidates(set)?;
    }
    check_study_spec(&spec)?;
    Ok(spec)
}

/// Reject specs without anything to evaluate (the study driver re-validates the rest).
fn check_study_spec(spec: &StationStudySpec) -> Result<(), ApiError> {
    spec.volume.validate()?;
    if let Some(generic) = &spec.generic_sensor {
        generic.validate()?;
    }
    let empty = [
        (spec.targets.is_empty(), "targets"),
        (
            spec.generic_sensor.is_none() && spec.rigs.is_empty(),
            "sensors",
        ),
        (spec.candidates.is_empty(), "candidates"),
    ];
    if let Some((_, what)) = empty.iter().find(|(is_empty, _)| *is_empty) {
        return Err(ApiError::bad_request(format!("study has no {what}")));
    }
    // Results are keyed by (candidate id, policy label): labels must identify the policies.
    for candidate in &spec.candidates {
        let mut labels = BTreeSet::new();
        if let Some(policy) = candidate
            .policies
            .iter()
            .find(|p| !labels.insert(p.label()))
        {
            return Err(ApiError::bad_request(format!(
                "candidate `{}` has two policies labelled `{}`",
                candidate.id,
                policy.label()
            )));
        }
    }
    spec.pose_sets()?;
    Ok(())
}

fn job_progress(p: &StudyProgress) -> JobProgress {
    JobProgress {
        completed: p.completed_jobs,
        total: p.total_jobs,
        label: p.label.clone(),
    }
}

/// Run a study as a job.
fn run_study_job(
    spec: &StationStudySpec,
    ctx: &JobContext,
) -> Result<JobOutcome<StudyRecord>, String> {
    let n_sensors = usize::from(spec.generic_sensor.is_some()) + spec.rigs.len();
    ctx.report(JobProgress {
        completed: 0,
        total: spec.candidates.len() * spec.targets.len() * n_sensors,
        label: "starting".into(),
    });
    let progress = |p: &StudyProgress| ctx.report(job_progress(p));
    let report = run_station_study(spec, Some(ctx.cancel_flag()), Some(&progress))
        .map_err(|e| e.to_string())?;
    let cancelled = report.cancelled;
    Ok(JobOutcome {
        result: StudyRecord {
            summary: StudySummary::of(&report),
            report,
        },
        cancelled,
    })
}

/// `POST /api/station/study/start`.
async fn study_start(
    State(state): State<AppState>,
    body: Bytes,
) -> Result<Json<JobStatus>, ApiError> {
    let spec = blocking(move || prepare_study(&body)).await?;
    let status = state
        .study
        .studies
        .start(move |ctx| run_study_job(&spec, ctx))?;
    Ok(Json(status))
}

/// `GET /api/station/study/{job_id}`.
async fn study_status(
    State(state): State<AppState>,
    Path(job_id): Path<String>,
) -> Result<Json<StudyStatusResponse>, ApiError> {
    let (status, record) = state.study.studies.get(&job_id)?;
    Ok(Json(StudyStatusResponse {
        status,
        result: record.map(SharedSummary),
    }))
}

/// `POST /api/station/study/{job_id}/cancel`.
async fn study_cancel(
    State(state): State<AppState>,
    Path(job_id): Path<String>,
) -> Result<Json<JobStatus>, ApiError> {
    Ok(Json(state.study.studies.cancel(&job_id)?))
}

/// Selector of `GET /api/station/study/{job_id}/poses`.
#[derive(Debug, Clone, Deserialize)]
pub struct StudyPosesQuery {
    pub candidate: String,
    /// Policy label.
    pub policy: String,
    pub target: String,
    pub rig: String,
}

/// KPIs of one reachable pose.
#[derive(Debug, Clone, Serialize)]
pub struct StudyPoseRow {
    pub pose: StudyPose,
    /// Pose of a `/api/station/pose-eval` request that evaluates exactly this pose.
    pub pose_spec: StudyPoseSpec,
    pub kpi: PoseKpi,
}

/// `GET /api/station/study/{job_id}/poses` response.
#[derive(Debug, Clone, Serialize)]
pub struct StudyPoseRowsResponse {
    pub candidate_id: String,
    /// Policy label.
    pub policy: String,
    /// The policy itself, for a `/api/station/pose-eval` request.
    pub policy_spec: StudyPolicy,
    /// Oracle seeds of a `/api/station/pose-eval` request (the candidate's geometric-mask
    /// policies, as the study seeds its oracle).
    pub oracle_seeds: Vec<SectorMaskParams>,
    pub target_id: String,
    pub rig_id: String,
    /// Reachable poses in sampling order.
    pub rows: Vec<StudyPoseRow>,
    /// Poses the mechanical gate rejected (not evaluated).
    pub unreachable: Vec<StudyPose>,
}

fn study_pose_rows(
    report: &StationStudyReport,
    q: StudyPosesQuery,
) -> Result<StudyPoseRowsResponse, ApiError> {
    let job = report
        .jobs
        .iter()
        .find(|j| j.candidate_id == q.candidate && j.target_id == q.target && j.rig_id == q.rig)
        .ok_or_else(|| {
            ApiError::not_found(format!(
                "no job for candidate `{}`, target `{}`, sensor `{}`",
                q.candidate, q.target, q.rig
            ))
        })?;
    let evaluation = job
        .policies
        .iter()
        .find(|p| p.label == q.policy)
        .ok_or_else(|| ApiError::not_found(format!("policy `{}`", q.policy)))?;
    let poses = report
        .poses
        .iter()
        .find(|t| t.target_id == q.target)
        .map(|t| t.poses.poses.as_slice())
        .unwrap_or_default();
    let by_id: HashMap<&str, &StudyPose> = poses.iter().map(|p| (p.id.as_str(), p)).collect();
    let oracle_seeds = report
        .spec
        .candidates
        .iter()
        .find(|c| c.id == q.candidate)
        .map(|c| {
            c.policies
                .iter()
                .filter_map(|p| match p {
                    StudyPolicy::GeometricMask(params) => Some(params.clone()),
                    _ => None,
                })
                .collect()
        })
        .unwrap_or_default();
    Ok(StudyPoseRowsResponse {
        rows: evaluation
            .poses
            .iter()
            .filter_map(|kpi| {
                by_id.get(kpi.pose_id.as_str()).map(|&pose| StudyPoseRow {
                    pose: pose.clone(),
                    pose_spec: StudyPoseSpec::Sampled(pose.clone()),
                    kpi: kpi.clone(),
                })
            })
            .collect(),
        unreachable: poses
            .iter()
            .filter(|p| !job.gate.is_reachable(&p.id))
            .cloned()
            .collect(),
        policy_spec: evaluation.policy.clone(),
        oracle_seeds,
        candidate_id: q.candidate,
        policy: q.policy,
        target_id: q.target,
        rig_id: q.rig,
    })
}

/// `GET /api/station/study/{job_id}/poses`.
async fn study_poses(
    State(state): State<AppState>,
    Path(job_id): Path<String>,
    Query(query): Query<StudyPosesQuery>,
) -> Result<Json<StudyPoseRowsResponse>, ApiError> {
    let record = state.study.studies.result(&job_id)?;
    blocking(move || study_pose_rows(&record.report, query))
        .await
        .map(Json)
}

// ============================================================================
// Flat-table search jobs
// ============================================================================

/// `POST /api/station/flat-table-search/start` request.
#[derive(Debug, Clone, Deserialize)]
pub struct FlatTableSearchStartRequest {
    /// Targets, sensors, volume and thresholds of the search (its candidates are ignored).
    #[serde(default)]
    pub spec: StationStudySpec,
    #[serde(default)]
    pub search: FlatTableSearchSpec,
    /// Imported or scene rigs, moved to the station frame and appended to `spec.rigs`.
    #[serde(default)]
    pub rig_inputs: Vec<RigStationInput>,
}

/// `GET /api/station/flat-table-search/{job_id}` response.
#[derive(Clone, Serialize)]
pub struct FlatTableSearchStatusResponse {
    #[serde(flatten)]
    pub status: JobStatus,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub result: Option<Shared<FlatTableSearchResult>>,
}

fn prepare_search(body: &[u8]) -> Result<(StationStudySpec, FlatTableSearchSpec), ApiError> {
    let req: FlatTableSearchStartRequest = parse_body(body, "flat-table search request")?;
    let mut spec = req.spec;
    spec.rigs
        .extend(req.rig_inputs.iter().map(StudyRig::from_rig_station_input));
    spec.volume.validate()?;
    if spec.targets.is_empty() || (spec.generic_sensor.is_none() && spec.rigs.is_empty()) {
        return Err(ApiError::bad_request(
            "flat-table search needs at least one target and one sensor",
        ));
    }
    check_search_spec(&req.search)?;
    Ok((spec, req.search))
}

/// Reject search spaces the search cannot evaluate (design-level limits are re-checked by the
/// study driver).
fn check_search_spec(search: &FlatTableSearchSpec) -> Result<(), ApiError> {
    let grids = [search.search_sample_grid, search.finalist_sample_grid];
    if grids.iter().any(|n| !(2..=21).contains(n)) {
        return Err(ApiError::bad_request(format!(
            "search and finalist sample grids must lie in [2, 21] (got {grids:?})"
        )));
    }
    let empty = [
        (search.n_sectors.is_empty(), "n_sectors"),
        (search.n_rings.is_empty(), "n_rings"),
        (search.outer_radii_m.is_empty(), "outer_radii_m"),
    ];
    if let Some((_, what)) = empty.iter().find(|(is_empty, _)| *is_empty) {
        return Err(ApiError::bad_request(format!("search has no {what}")));
    }
    let mut radii = search
        .outer_radii_m
        .iter()
        .chain(&search.outer_radius_bounds_m)
        .chain([&search.inner_radius_m]);
    if radii.any(|r| !(r.is_finite() && (0.0..=2.0).contains(r))) {
        return Err(ApiError::bad_request("search radii must lie in [0, 2] m"));
    }
    if search.n_sectors.iter().any(|n| !(1..=64).contains(n))
        || search.n_rings.iter().any(|m| !(1..=16).contains(m))
    {
        return Err(ApiError::bad_request(
            "n_sectors must lie in [1, 64] and n_rings in [1, 16]",
        ));
    }
    Ok(())
}

/// `POST /api/station/flat-table-search/start`.
async fn flat_table_search_start(
    State(state): State<AppState>,
    body: Bytes,
) -> Result<Json<JobStatus>, ApiError> {
    let (spec, search) = blocking(move || prepare_search(&body)).await?;
    let status = state.study.searches.start(move |ctx| {
        let progress = |p: &StudyProgress| ctx.report(job_progress(p));
        let result = optimize_flat_table_with_progress(
            &spec,
            &search,
            Some(ctx.cancel_flag()),
            Some(&progress),
        )
        .map_err(|e| e.to_string())?;
        let cancelled = result.cancelled;
        Ok(JobOutcome { result, cancelled })
    })?;
    Ok(Json(status))
}

/// `GET /api/station/flat-table-search/{job_id}`.
async fn flat_table_search_status(
    State(state): State<AppState>,
    Path(job_id): Path<String>,
) -> Result<Json<FlatTableSearchStatusResponse>, ApiError> {
    let (status, result) = state.study.searches.get(&job_id)?;
    Ok(Json(FlatTableSearchStatusResponse {
        status,
        result: result.map(Shared),
    }))
}

/// `POST /api/station/flat-table-search/{job_id}/cancel`.
async fn flat_table_search_cancel(
    State(state): State<AppState>,
    Path(job_id): Path<String>,
) -> Result<Json<JobStatus>, ApiError> {
    Ok(Json(state.study.searches.cancel(&job_id)?))
}

#[cfg(test)]
mod tests {
    use axum::body::Body;
    use axum::http::{HeaderMap, StatusCode};
    use calib_light_core::{
        GenericSensorSpec, PoseStratum, StationEnvelopeConstraints, StudyCandidate, TargetMaterial,
        TransportBuildConfig, VolumeFieldSpec, build_station_transport, combine_station_envelopes,
        evaluate_volume_illumination_field, flat_table_candidate, get_preset,
    };
    use serde_json::{Value, json};
    use tower::ServiceExt;

    use super::*;
    use crate::build_router;
    use crate::jobs::JobState;

    async fn send(app: &Router, req: axum::http::Request<Body>) -> (StatusCode, HeaderMap, Bytes) {
        let resp = app.clone().oneshot(req).await.expect("infallible");
        let (parts, body) = resp.into_parts();
        let bytes = axum::body::to_bytes(body, 64 * 1024 * 1024)
            .await
            .expect("body");
        (parts.status, parts.headers, bytes)
    }

    async fn post_raw(app: &Router, uri: &str, body: String) -> (StatusCode, HeaderMap, Bytes) {
        let req = axum::http::Request::post(uri)
            .header("content-type", "application/json")
            .body(Body::from(body))
            .expect("request");
        send(app, req).await
    }

    async fn post(app: &Router, uri: &str, body: &Value) -> (StatusCode, Value) {
        let (status, _, bytes) = post_raw(app, uri, body.to_string()).await;
        (status, serde_json::from_slice(&bytes).expect("JSON body"))
    }

    async fn get_json(app: &Router, uri: &str) -> (StatusCode, Value) {
        let req = axum::http::Request::get(uri)
            .body(Body::empty())
            .expect("request");
        let (status, _, bytes) = send(app, req).await;
        (status, serde_json::from_slice(&bytes).expect("JSON body"))
    }

    /// 40 mm square target: its specular footprints from a central pupil stay inside the table's
    /// inner radius when untilted.
    fn small_target() -> StudyTargetVariant {
        StudyTargetVariant {
            id: "small".into(),
            width_m: 0.04,
            height_m: 0.04,
            housing_m: None,
            sample_grid: [3, 3],
            ..StudyTargetVariant::ringgrid(525.0)
        }
    }

    fn central_pupil() -> GenericSensorSpec {
        GenericSensorSpec {
            pupil_ring_radii_m: vec![0.0],
            ..GenericSensorSpec::default()
        }
    }

    fn stratum(z_level_m: f64, tilt_deg: f64) -> PoseStratum {
        PoseStratum {
            z_level_m,
            tilt_deg,
            tilt_azimuth_deg: 0.0,
            lateral_offset_fraction: 0.0,
            lateral_offset_direction_deg: 0.0,
            yaw_deg: 0.0,
        }
    }

    fn pose_request(tilt_deg: f64) -> Value {
        json!({
            "design": flat_table_candidate(16, 3, 0.40, false, None),
            "policy": StudyPolicy::GeometricMask(SectorMaskParams::default()),
            "target": small_target(),
            "sensor": StudySensorSelection::Generic(central_pupil()),
            "pose": StudyPoseSpec::Stratum(stratum(0.1, tilt_deg)),
        })
    }

    #[tokio::test]
    async fn defaults_round_trip() {
        let app = build_router(None);
        let (status, body) = get_json(&app, "/api/station/study/defaults").await;
        assert_eq!(status, StatusCode::OK);
        let spec: StationStudySpec =
            serde_json::from_value(body["spec"].clone()).expect("spec deserializes");
        assert_eq!(spec, StationStudySpec::default());
        let candidates: Vec<StudyCandidate> =
            serde_json::from_value(body["candidates"].clone()).expect("candidates");
        let sets = body["candidate_sets"].as_array().expect("sets");
        assert_eq!(sets.len(), 4);
        for set in sets {
            for id in set["candidate_ids"].as_array().expect("ids") {
                assert!(candidates.iter().any(|c| c.id == id.as_str().expect("id")));
            }
        }
        let labels: Vec<&str> = body["policies"]
            .as_array()
            .expect("policies")
            .iter()
            .map(|p| p["label"].as_str().expect("label"))
            .collect();
        assert_eq!(
            labels,
            [
                "all_on",
                "geo_m15",
                "oracle_g0.05",
                "balanced",
                "balanced_oracle",
                "per_camera_ub"
            ]
        );
        let thresholds: SeverityThresholds =
            serde_json::from_value(body["severity_thresholds"].clone()).expect("thresholds");
        assert_eq!(thresholds, SeverityThresholds::default());
        assert_eq!(body["pose_eval"]["quadrature"], json!(spec.quadrature));
        assert_eq!(body["pose_eval"]["radiosity"], json!(study_radiosity()));
        assert_eq!(body["pose_eval"]["clearance_m"], json!(DEFAULT_CLEARANCE_M));
        let (_, again) = get_json(&app, "/api/station/study/defaults").await;
        assert_eq!(again, body, "served from memory");
    }

    #[tokio::test]
    async fn pose_eval_masks_follow_the_specular_geometry() {
        let app = build_router(None);
        let (status, flat) = post(&app, "/api/station/pose-eval", &pose_request(0.0)).await;
        assert_eq!(status, StatusCode::OK, "{flat}");
        let n_channels = 48;
        assert_eq!(
            flat["channel_ids"].as_array().expect("ids").len(),
            n_channels
        );
        assert_eq!(flat["policy"], "geo_m15");
        assert_eq!(flat["gate"]["status"], "clear");
        let geometric = &flat["mask"]["geometric"];
        assert!(
            geometric["on"]
                .as_array()
                .expect("cells")
                .iter()
                .all(|on| on == true),
            "untilted centred pose, central pupil: every cell ON"
        );
        assert!(
            flat["mask"]["on"]
                .as_array()
                .expect("on")
                .iter()
                .all(|on| on == true)
        );
        assert_eq!(
            flat["drawing"]["channels"].as_array().expect("cells").len(),
            n_channels
        );

        let (status, tilted) = post(&app, "/api/station/pose-eval", &pose_request(24.0)).await;
        assert_eq!(status, StatusCode::OK, "{tilted}");
        let on = tilted["mask"]["on"].as_array().expect("on");
        assert_eq!(on.len(), n_channels);
        assert!(
            on.iter().any(|on| on == false),
            "tilted pose switches cells OFF"
        );
        let geometric = &tilted["mask"]["geometric"];
        assert!(!geometric["footprints"].as_array().expect("fp").is_empty());
        assert!(geometric["footprints"][0]["camera_id"].is_string());
        assert_eq!(
            geometric["min_angular_clearance_deg"]
                .as_array()
                .expect("clearance")
                .len(),
            n_channels
        );
        let maps = &tilted["maps"];
        let n = (maps["nx"].as_u64().expect("nx") * maps["ny"].as_u64().expect("ny")) as usize;
        assert_eq!(n, 9);
        assert_eq!(maps["irradiance_w_m2"].as_array().expect("e").len(), n);
        let camera = &maps["cameras"][0];
        for key in [
            "white_diffuse_e",
            "black_diffuse_e",
            "specular_e",
            "gdr",
            "c_eff",
        ] {
            assert_eq!(camera[key].as_array().expect(key).len(), n, "{key}");
        }
        let kpi = &tilted["kpi"];
        assert_eq!(kpi["cameras"].as_array().expect("cameras").len(), 1);
        assert!(kpi["cameras"][0]["severity"].is_string());
        assert!(kpi["severity"]["limiting"].is_string());
        assert!(kpi["global_level"].as_f64().expect("level") > 0.0);
    }

    #[tokio::test]
    async fn pose_eval_cache_hit_is_identical_to_a_cold_call() {
        let app = build_router(None);
        let mut req = pose_request(12.0);
        req["policy"] = json!(StudyPolicy::BalancedMask {
            margins_deg: vec![10.0, 15.0],
            refine: true,
            min_on_fraction: 0.25,
        });
        let body = req.to_string();
        let (status, cold_headers, cold) =
            post_raw(&app, "/api/station/pose-eval", body.clone()).await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(cold_headers[&CACHE_HEADER], "setup=miss, pose=miss");
        assert!(cold_headers.contains_key("server-timing"));
        let (_, warm_headers, warm) = post_raw(&app, "/api/station/pose-eval", body).await;
        assert_eq!(warm_headers[&CACHE_HEADER], "setup=hit, pose=hit");
        assert_eq!(cold, warm);

        // A fresh server computes the same body from scratch.
        let (_, _, fresh) = post_raw(
            &build_router(None),
            "/api/station/pose-eval",
            req.to_string(),
        )
        .await;
        assert_eq!(cold, fresh);

        // Another policy at the same pose reuses the transport.
        req["policy"] = json!(StudyPolicy::AllOn);
        let (_, headers, _) = post_raw(&app, "/api/station/pose-eval", req.to_string()).await;
        assert_eq!(headers[&CACHE_HEADER], "setup=hit, pose=hit");
        req["pose"] = json!(StudyPoseSpec::Stratum(stratum(0.15, 12.0)));
        let (_, headers, _) = post_raw(&app, "/api/station/pose-eval", req.to_string()).await;
        assert_eq!(headers[&CACHE_HEADER], "setup=hit, pose=miss");
    }

    #[tokio::test]
    async fn pose_eval_rejects_bad_input_with_a_message() {
        let app = build_router(None);
        let mut zero_sectors = pose_request(0.0);
        zero_sectors["design"]["family"]["n_sectors"] = json!(0);
        let (status, body) = post(&app, "/api/station/pose-eval", &zero_sectors).await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
        assert!(
            body["error"]
                .as_str()
                .expect("message")
                .contains("n_sectors")
        );

        let nan_pose = pose_request(0.0)
            .to_string()
            .replace("\"tilt_deg\":0.0", "\"tilt_deg\":NaN");
        assert!(nan_pose.contains("NaN"));
        let (status, _, bytes) = post_raw(&app, "/api/station/pose-eval", nan_pose).await;
        assert!(status.is_client_error(), "{status}");
        let body: Value = serde_json::from_slice(&bytes).expect("JSON error body");
        assert!(body["error"].is_string());

        let mut far = pose_request(0.0);
        far["pose"] = json!({
            "kind": "explicit",
            "station_se3_target": { "rotation": [0.0, 0.0, 0.0, 0.0], "translation": [0.0, 0.0, 0.1] }
        });
        let (status, body) = post(&app, "/api/station/pose-eval", &far).await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
        assert!(
            body["error"]
                .as_str()
                .expect("message")
                .contains("quaternion")
        );

        let mut misfit = pose_request(0.0);
        misfit["pose"]["z_level_m"] = json!(5.0);
        misfit["volume"] =
            json!({ "kind": "cylinder", "radius_m": 0.01, "z_min_m": 0.0, "z_max_m": 0.1 });
        let (status, body) = post(&app, "/api/station/pose-eval", &misfit).await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
        assert!(
            body["error"]
                .as_str()
                .expect("message")
                .contains("does not fit")
        );

        let mut geometric_on_ring = pose_request(0.0);
        geometric_on_ring["design"] = json!(AnnularStationDesign::default());
        let (status, body) = post(&app, "/api/station/pose-eval", &geometric_on_ring).await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
        assert!(
            body["error"]
                .as_str()
                .expect("message")
                .contains("flat sector table")
        );

        let (status, body) = post(&app, "/api/station/pose-eval", &json!({ "design": 1 })).await;
        assert!(status.is_client_error());
        assert!(body["error"].is_string());
    }

    /// One small table per sector count on a single pose, target and one-camera sensor.
    fn tiny_study(n_candidates: usize) -> StationStudySpec {
        let mut spec = StationStudySpec {
            targets: vec![small_target()],
            generic_sensor: Some(central_pupil()),
            candidates: (0..n_candidates)
                .map(|k| StudyCandidate {
                    id: format!("t{k}"),
                    group: "T1".into(),
                    design: flat_table_candidate(4 + k % 8, 1, 0.30, false, None),
                    policies: vec![
                        StudyPolicy::AllOn,
                        StudyPolicy::GeometricMask(SectorMaskParams::default()),
                    ],
                })
                .collect(),
            ..StationStudySpec::default()
        };
        spec.sampler.z_levels_m = vec![0.1];
        spec.sampler.tilt_levels_deg = vec![0.0, 12.0];
        spec.sampler.tilt_azimuths_deg = vec![0.0];
        spec.sampler.lateral_offset_fractions = vec![0.0];
        spec
    }

    async fn wait_finished(app: &Router, uri: &str) -> Value {
        for _ in 0..3000 {
            let (status, body) = get_json(app, uri).await;
            assert_eq!(status, StatusCode::OK, "{body}");
            if !matches!(body["state"].as_str(), Some("running" | "cancelling")) {
                return body;
            }
            tokio::time::sleep(std::time::Duration::from_millis(20)).await;
        }
        panic!("{uri} did not finish");
    }

    #[tokio::test]
    async fn study_job_runs_serves_pose_rows_and_cancels() {
        let app = build_router(None);
        let (status, body) = post(
            &app,
            "/api/station/study/start",
            &json!({ "spec": tiny_study(1), "verify_detectors": true }),
        )
        .await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
        assert!(
            body["error"]
                .as_str()
                .expect("message")
                .contains("CLI-only")
        );

        let (status, started) = post(
            &app,
            "/api/station/study/start",
            &json!({ "spec": tiny_study(1) }),
        )
        .await;
        assert_eq!(status, StatusCode::OK, "{started}");
        let job_id = started["job_id"].as_str().expect("id").to_string();
        let done = wait_finished(&app, &format!("/api/station/study/{job_id}")).await;
        assert_eq!(done["state"], "completed", "{done}");
        assert_eq!(done["progress"]["completed"], 1);
        let result = &done["result"];
        assert_eq!(result["ranking"].as_array().expect("ranking").len(), 2);
        let aggregate = &result["jobs"][0]["policies"][1]["aggregate"];
        assert!(
            !aggregate["severity"]["by_stratum"]
                .as_array()
                .expect("strata")
                .is_empty()
        );

        let uri = format!(
            "/api/station/study/{job_id}/poses?candidate=t0&policy=geo_m15&target=small&rig=generic"
        );
        let (status, rows) = get_json(&app, &uri).await;
        assert_eq!(status, StatusCode::OK, "{rows}");
        assert_eq!(rows["rows"].as_array().expect("rows").len(), 2);
        assert!(rows["rows"][0]["pose"]["stratum"]["z_level_m"].is_number());
        assert!(rows["rows"][0]["kpi"]["cameras"].is_array());

        let unknown = uri.replace("candidate=t0", "candidate=nope");
        let (status, body) = get_json(&app, &unknown).await;
        assert_eq!(status, StatusCode::NOT_FOUND);
        assert!(body["error"].as_str().expect("message").contains("nope"));
        let (status, _) = get_json(&app, "/api/station/study/study_999").await;
        assert_eq!(status, StatusCode::NOT_FOUND);

        let (_, started) = post(
            &app,
            "/api/station/study/start",
            &json!({ "spec": tiny_study(400) }),
        )
        .await;
        let job_id = started["job_id"].as_str().expect("id").to_string();
        let (status, cancel) = post(
            &app,
            &format!("/api/station/study/{job_id}/cancel"),
            &json!({}),
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        assert!(matches!(
            cancel["state"].as_str(),
            Some("cancelling" | "completed")
        ));
        let done = wait_finished(&app, &format!("/api/station/study/{job_id}")).await;
        if done["state"] == "cancelled" {
            assert_eq!(done["result"]["cancelled"], true);
        } else {
            assert_eq!(done["state"], "completed", "{done}");
        }
    }

    #[tokio::test]
    async fn flat_table_search_job_runs_and_rejects_bad_specs() {
        let app = build_router(None);
        let search = FlatTableSearchSpec {
            n_sectors: vec![4],
            n_rings: vec![1],
            outer_radii_m: vec![0.30],
            top_k: 1,
            max_evals: 2,
            search_sample_grid: 3,
            finalist_sample_grid: 3,
            n_finalists: 1,
            ..FlatTableSearchSpec::default()
        };
        let mut bad = search.clone();
        bad.search_sample_grid = 0;
        let (status, body) = post(
            &app,
            "/api/station/flat-table-search/start",
            &json!({ "spec": tiny_study(1), "search": bad }),
        )
        .await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
        assert!(
            body["error"]
                .as_str()
                .expect("message")
                .contains("sample grids")
        );

        let (status, started) = post(
            &app,
            "/api/station/flat-table-search/start",
            &json!({ "spec": tiny_study(1), "search": search }),
        )
        .await;
        assert_eq!(status, StatusCode::OK, "{started}");
        let job_id = started["job_id"].as_str().expect("id");
        let done = wait_finished(&app, &format!("/api/station/flat-table-search/{job_id}")).await;
        assert_eq!(done["state"], "completed", "{done}");
        assert!(!done["result"]["log"].as_array().expect("log").is_empty());
        let (status, cancel) = post(
            &app,
            &format!("/api/station/flat-table-search/{job_id}/cancel"),
            &json!({}),
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(
            cancel["state"], "completed",
            "cancelling a finished job is a no-op"
        );
    }

    #[tokio::test]
    async fn defaults_label_policies_and_keep_the_core_candidate_order() {
        let app = build_router(None);
        let (_, body) = get_json(&app, "/api/station/study/defaults").await;
        let spec: StationStudySpec =
            serde_json::from_value(body["spec"].clone()).expect("spec deserializes");
        let spec_ids: Vec<&str> = spec.candidates.iter().map(|c| c.id.as_str()).collect();
        assert_eq!(body["default_candidate_ids"], json!(spec_ids));
        let candidates = body["candidates"].as_array().expect("candidates");
        let listed: Vec<&str> = candidates
            .iter()
            .map(|c| c["id"].as_str().expect("id"))
            .collect();
        assert_eq!(&listed[..spec_ids.len()], spec_ids.as_slice());
        for c in candidates {
            let policies: Vec<StudyPolicy> =
                serde_json::from_value(c["policies"].clone()).expect("policies");
            let labels: Vec<String> = policies.iter().map(StudyPolicy::label).collect();
            assert_eq!(c["policy_labels"], json!(labels));
        }
        let implementable: Vec<(&str, bool)> = body["policies"]
            .as_array()
            .expect("policies")
            .iter()
            .map(|p| {
                (
                    p["label"].as_str().expect("label"),
                    p["implementable_single_shot"].as_bool().expect("flag"),
                )
            })
            .collect();
        assert_eq!(
            implementable,
            [
                ("all_on", true),
                ("geo_m15", true),
                ("oracle_g0.05", false),
                ("balanced", true),
                ("balanced_oracle", false),
                ("per_camera_ub", false)
            ]
        );
    }

    #[tokio::test]
    async fn pose_eval_drawing_places_the_cameras_of_every_sensor_kind() {
        let app = build_router(None);
        let tricam = get_preset("tricam_compact_rig").expect("preset");
        let rig_input = RigStationInput::from_scene(
            "tricam",
            &tricam,
            calib_light_core::RigPriority::PrimaryHard,
        );
        let study_rig = StudyRig::from_rig_station_input(&rig_input);
        for (sensor, n_cameras) in [
            (
                StudySensorSelection::Generic(GenericSensorSpec::default()),
                9,
            ),
            (
                StudySensorSelection::StudyRig(Box::new(study_rig.clone())),
                3,
            ),
            (
                StudySensorSelection::RigInput(Box::new(rig_input.clone())),
                3,
            ),
        ] {
            let mut req = pose_request(0.0);
            req["sensor"] = json!(sensor);
            let (status, body) = post(&app, "/api/station/pose-eval", &req).await;
            assert_eq!(status, StatusCode::OK, "{body}");
            let cameras = body["drawing"]["cameras"].as_array().expect("cameras");
            assert_eq!(cameras.len(), n_cameras, "{}", body["sensor_id"]);
            for camera in cameras {
                let axis: [f64; 3] =
                    serde_json::from_value(camera["optical_axis"].clone()).expect("axis");
                let norm = axis.iter().map(|v| v * v).sum::<f64>().sqrt();
                assert!((norm - 1.0).abs() < 1e-9 && axis[2] > 0.0, "{camera}");
                assert!(
                    camera["position_m"].is_array() && camera["station_se3_camera"].is_object()
                );
                assert!(camera["half_fov_deg"].as_f64().expect("fov") > 0.0);
            }
        }
    }

    #[tokio::test]
    async fn pose_eval_reports_fallback_cells_and_centre_footprints() {
        let app = build_router(None);
        let mut req = pose_request(24.0);
        req["policy"] = json!(StudyPolicy::GeometricMask(SectorMaskParams {
            min_on_fraction: 0.95,
            ..SectorMaskParams::default()
        }));
        req["mask_display"] = json!({ "footprints": "center" });
        let (status, body) = post(&app, "/api/station/pose-eval", &req).await;
        assert_eq!(status, StatusCode::OK, "{body}");
        let geometric = &body["mask"]["geometric"];
        assert_eq!(geometric["fallback_applied"], true);
        let reenabled = geometric["reenabled_by_fallback"]
            .as_array()
            .expect("cells");
        assert_eq!(reenabled.len(), 48);
        assert!(reenabled.iter().any(|r| r == true));
        let footprints = geometric["footprints"].as_array().expect("footprints");
        assert_eq!(
            footprints.len(),
            1,
            "one footprint per camera seeing the centre"
        );

        req["mask_display"] = json!({ "footprints": "everything" });
        let (status, body) = post(&app, "/api/station/pose-eval", &req).await;
        assert_eq!(status, StatusCode::UNPROCESSABLE_ENTITY, "{body}");
        assert!(
            body["error"]
                .as_str()
                .expect("message")
                .contains("footprints")
        );
    }

    #[tokio::test]
    async fn volume_field_sensor_form_evaluates_the_working_volume() {
        let app = build_router(None);
        let spec = json!({ "voxel_dims": [4, 4, 3], "axial_dims": [8, 6], "xy_slice_dims": [6, 6], "num_xy_slices": 2 });
        let (status, field) = post(
            &app,
            "/api/station/volume-field",
            &json!({
                "design": flat_table_candidate(8, 1, 0.30, false, None),
                "sensor": StudySensorSelection::Generic(central_pupil()),
                "shape": WorkVolumeShape::default(),
                "target": small_target(),
                "spec": spec,
            }),
        )
        .await;
        assert_eq!(status, StatusCode::OK, "{field}");
        assert!(field["volume_max_w_m2"].as_f64().expect("max") > 0.0);
        let inside = field["voxel_inside_shape"].as_array().expect("mask");
        assert!(inside.iter().any(|v| v == true));

        let (status, body) = post(
            &app,
            "/api/station/volume-field",
            &json!({
                "design": flat_table_candidate(8, 1, 0.30, false, None),
                "sensor": StudySensorSelection::Generic(central_pupil()),
                "drives": [1.0],
            }),
        )
        .await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
        assert!(body["error"].as_str().expect("message").contains("either"));
        let (status, _) = post(
            &app,
            "/api/station/volume-field",
            &json!({ "design": flat_table_candidate(8, 1, 0.30, false, None) }),
        )
        .await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
    }

    #[tokio::test]
    async fn study_rejects_ambiguous_policy_labels() {
        let app = build_router(None);
        let mut spec = tiny_study(1);
        spec.candidates[0]
            .policies
            .push(StudyPolicy::GeometricMask(SectorMaskParams {
                min_on_fraction: 0.5,
                ..SectorMaskParams::default()
            }));
        let (status, body) = post(&app, "/api/station/study/start", &json!({ "spec": spec })).await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
        assert!(body["error"].as_str().expect("message").contains("geo_m15"));
    }

    /// A study row's pose spec, policy and oracle seeds reproduce the row's KPIs in pose-eval.
    #[tokio::test]
    async fn study_pose_rows_reproduce_in_pose_eval() {
        let app = build_router(None);
        let mut spec = tiny_study(1);
        spec.sampler.lateral_offset_fractions = vec![0.5];
        spec.sampler.lateral_offset_directions_deg = vec![30.0];
        spec.candidates[0].policies.push(StudyPolicy::OracleMask {
            max_gdr: 0.05,
            min_on_fraction: 0.25,
        });
        let (status, started) =
            post(&app, "/api/station/study/start", &json!({ "spec": spec })).await;
        assert_eq!(status, StatusCode::OK, "{started}");
        let job_id = started["job_id"].as_str().expect("id").to_string();
        let done = wait_finished(&app, &format!("/api/station/study/{job_id}")).await;
        assert_eq!(done["state"], "completed", "{done}");
        let candidate = &spec.candidates[0];
        for policy in ["geo_m15", "oracle_g0.05"] {
            let uri = format!(
                "/api/station/study/{job_id}/poses?candidate=t0&policy={policy}&target=small&rig=generic"
            );
            let (status, rows) = get_json(&app, &uri).await;
            assert_eq!(status, StatusCode::OK, "{rows}");
            let rows_list = rows["rows"].as_array().expect("rows");
            assert_eq!(rows_list.len(), 2);
            for row in rows_list {
                assert_eq!(row["pose_spec"]["kind"], "sampled");
                let req = json!({
                    "design": candidate.design,
                    "policy": rows["policy_spec"],
                    "oracle_seeds": rows["oracle_seeds"],
                    "target": spec.targets[0],
                    "sensor": StudySensorSelection::Generic(central_pupil()),
                    "volume": spec.volume,
                    "pose": row["pose_spec"],
                    "thresholds": spec.thresholds,
                    "power": spec.power,
                    "quadrature": spec.quadrature,
                    "radiosity": spec.radiosity,
                    "include_drawing": false,
                });
                let (status, eval) = post(&app, "/api/station/pose-eval", &req).await;
                assert_eq!(status, StatusCode::OK, "{eval}");
                assert_eq!(eval["pose"]["sampled"], row["pose"], "{policy}");
                assert_eq!(eval["kpi"], row["kpi"], "{policy} {}", row["pose"]["id"]);
            }
        }
    }

    #[test]
    fn job_states_serialize_snake_case() {
        assert_eq!(json!(JobState::Cancelling), json!("cancelling"));
    }

    /// The legacy request (no `target_material`, no shape) evaluates exactly what the handler
    /// evaluated before the optional fields were added.
    #[tokio::test]
    async fn volume_field_legacy_request_is_unchanged() {
        let app = build_router(None);
        let tricam = get_preset("tricam_compact_rig").expect("preset");
        let mut rig = RigStationInput::from_scene(
            "tricam",
            &tricam,
            calib_light_core::RigPriority::PrimaryHard,
        );
        rig.poses.truncate(1);
        let envelope: StationEnvelopeConstraints =
            combine_station_envelopes(std::slice::from_ref(&rig), 0.006, 2.0).expect("envelope");
        let design = AnnularStationDesign {
            quadrature: QuadratureSpec::coarse(),
            ..AnnularStationDesign::default()
        };
        let spec = VolumeFieldSpec {
            voxel_dims: [4, 4, 3],
            axial_dims: [8, 6],
            xy_slice_dims: [6, 6],
            num_xy_slices: 2,
            ..VolumeFieldSpec::default()
        };
        let drives = vec![0.75; 16];
        let legacy =
            json!({ "envelope": envelope, "design": design, "drives": drives, "spec": spec });
        let (status, field) = post(&app, "/api/station/volume-field", &legacy).await;
        assert_eq!(status, StatusCode::OK, "{field}");

        let rv = &envelope.rigs[0];
        let dummy = RigStationInput {
            id: rv.rig_id.clone(),
            name: rv.rig_name.clone(),
            priority: rv.priority,
            weight: rv.weight,
            rig: rv.canonical_rig.clone(),
            target: tricam.target.clone(),
            poses: rv.canonical_poses.clone(),
            target_origin_offset_m: [0.0; 3],
            station_se3_rig_override: None,
            canonicalize_rig: false,
            tool: Default::default(),
        };
        let tr = build_station_transport(
            &design,
            Some(QuadratureSpec::coarse()),
            &[(&dummy, &[0])],
            &TransportBuildConfig::default(),
        );
        let expected = evaluate_volume_illumination_field(
            &design,
            &tr,
            &drives,
            &envelope,
            &tricam.target.material,
            &spec,
        );
        assert_eq!(field, json!(expected));

        let mut explicit = legacy.clone();
        explicit["target_material"] = json!(tricam.target.material);
        let (_, same) = post(&app, "/api/station/volume-field", &explicit).await;
        assert_eq!(same, field);

        let mut shaped = legacy;
        shaped["spec"]["shape"] = json!(WorkVolumeShape::default());
        shaped["target_material"] = json!(TargetMaterial::ringgrid_matte_laminated_print());
        let (status, field) = post(&app, "/api/station/volume-field", &shaped).await;
        assert_eq!(status, StatusCode::OK, "{field}");
        let n_voxels: u64 = field["voxel_dims"]
            .as_array()
            .expect("dims")
            .iter()
            .map(|n| n.as_u64().expect("dim"))
            .product();
        let inside = field["voxel_inside_shape"].as_array().expect("mask");
        assert_eq!(inside.len() as u64, n_voxels);
        assert!(inside.iter().any(|v| v == true));
    }

    /// Latency of `/api/station/pose-eval` on the nominal 16 × 3 table, the 9-camera generic
    /// sensor and a 9 × 9 grid. Run with
    /// `cargo test --release -p calib-light-server pose_eval_latency -- --ignored --nocapture`.
    #[tokio::test]
    #[ignore = "latency measurement"]
    async fn pose_eval_latency() {
        let app = build_router(None);
        let mut req = json!({
            "design": flat_table_candidate(16, 3, 0.40, false, None),
            "policy": StudyPolicy::BalancedMask {
                margins_deg: MASK_MARGINS_DEG.to_vec(),
                refine: true,
                min_on_fraction: 0.25,
            },
            "target": StudyTargetVariant::eink(15.0, 0.20, 405.0),
            "sample_grid": [9, 9],
            "sensor": StudySensorSelection::Generic(GenericSensorSpec::default()),
            "pose": StudyPoseSpec::Stratum(stratum(0.175, 12.0)),
            "include_drawing": false,
        });
        let timed = |label: &str, headers: &HeaderMap, t: Instant| {
            println!(
                "{label}: {:.1} ms ({:?}; {:?})",
                elapsed_ms(t),
                headers[&CACHE_HEADER],
                headers["server-timing"]
            );
        };
        for (label, tilt) in [("cold", 12.0), ("warm pose", 12.0), ("new pose", 24.0)] {
            req["pose"] = json!(StudyPoseSpec::Stratum(stratum(0.175, tilt)));
            let t = Instant::now();
            let (status, headers, _) =
                post_raw(&app, "/api/station/pose-eval", req.to_string()).await;
            assert_eq!(status, StatusCode::OK);
            timed(label, &headers, t);
        }
    }
}
