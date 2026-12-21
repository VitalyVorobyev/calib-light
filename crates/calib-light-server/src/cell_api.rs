//! The cell objective over HTTP, for the studio: score one cell, and run the light search in the
//! background with its best-so-far polled.
//!
//! - `POST /api/cell/score`: `{cell?, station, divisions?, kappa?, structure?, exposure?,
//!   switching?, switch_margin_m?, entry_fresnel?, noise_of_found?, per_marker?}` →
//!   `{score, views, solve_ms, predict_ms, outside_validated, notes}`. Without `cell` the station
//!   is scored with its own cell, as its scene describes it (etendue's studio scores the open
//!   cell so); `notes` are what the import approximated or left out. Each view carries the exposure it
//!   was predicted at and, with switching, the lights on for it; `per_marker` adds every
//!   marker's levels, veil, saturation, bound and decoding chance.
//! - `POST /api/cell/optimize/start`: `{rigs: [{name, station}], cell?, options?}` → job status.
//! - `GET /api/cell/optimize/{job_id}`: the job status with `best` (the best so far) and, once
//!   finished, `result`.
//! - `POST /api/cell/optimize/{job_id}/cancel`.
//!
//! `station` names an etendue station by local files (`scene`, `scenario`, `photometric`,
//! `robot_meshes?`), read in place as the CLI reads them; the server is local. A given `cell`
//! replaces each rig's base cell (enclosure, kit, robot); the search keeps its kit and robot
//! finishes as given and optimises only what the predictor was validated on (yield and centre
//! noise; the structure term is a diagnostic).

use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::Instant;

use axum::extract::{Path, State};
use axum::routing::{get, post};
use axum::{Json, Router};
use calib_light_core::cell::search::{
    SearchOptions, SearchProgress, SearchResult, SearchRig, search,
};
use calib_light_core::cell::space::outside_validated;
use calib_light_core::cell::switching::{Switching, predict_switched, switch_plan};
use calib_light_core::cell::{
    CellDocument, CellScore, EtendueStation, Exposure, ScoredView, SolveOptions, SolvedCell,
    ViewOptions, import_station, predict_volume, score,
};
use serde::{Deserialize, Serialize};

use crate::jobs::{JobOutcome, JobProgress, JobStatus, JobStore, lock};
use crate::station_study_api::Shared;
use crate::{ApiError, AppState};

/// Concurrent searches kept.
const SEARCH_JOBS: usize = 4;

/// The state of the cell endpoints.
pub struct CellApiState {
    jobs: JobStore<SearchResult>,
    best: Mutex<HashMap<String, Arc<Mutex<Option<SearchProgress>>>>>,
}

impl Default for CellApiState {
    fn default() -> Self {
        Self {
            jobs: JobStore::new("cell_search", SEARCH_JOBS),
            best: Mutex::new(HashMap::new()),
        }
    }
}

/// An etendue station by its local files.
#[derive(Debug, Clone, Deserialize)]
pub struct StationFiles {
    pub scene: PathBuf,
    pub scenario: PathBuf,
    pub photometric: PathBuf,
    #[serde(default)]
    pub robot_meshes: Option<PathBuf>,
}

impl StationFiles {
    fn import(&self, cell: Option<&CellDocument>) -> Result<EtendueStation, ApiError> {
        let mut s = import_station(
            &self.scene,
            &self.scenario,
            &self.photometric,
            self.robot_meshes.as_deref(),
        )
        .map_err(|e| ApiError::bad_request(e.to_string()))?;
        if let Some(c) = cell {
            s.cell = c.clone();
        }
        Ok(s)
    }
}

#[derive(Debug, Clone, Deserialize)]
pub struct CellScoreRequest {
    /// The cell to score the station in (default: the station's own, from its scene).
    #[serde(default)]
    pub cell: Option<CellDocument>,
    pub station: StationFiles,
    #[serde(default = "default_divisions")]
    pub divisions: usize,
    #[serde(default = "default_kappa")]
    pub kappa: f64,
    #[serde(default = "default_true")]
    pub structure: bool,
    /// The exposure rule (default: the cameras' own).
    #[serde(default = "default_exposure")]
    pub exposure: Exposure,
    /// Lights switched per pose or per camera (default: all on).
    #[serde(default = "default_switching")]
    pub switching: Switching,
    #[serde(default = "default_switch_margin")]
    pub switch_margin_m: f64,
    #[serde(default)]
    pub entry_fresnel: bool,
    #[serde(default)]
    pub noise_of_found: bool,
    #[serde(default)]
    pub per_marker: bool,
}

fn default_exposure() -> Exposure {
    Exposure::AsGiven
}
fn default_switching() -> Switching {
    Switching::Static
}
fn default_switch_margin() -> f64 {
    0.030
}

fn default_divisions() -> usize {
    16
}
fn default_kappa() -> f64 {
    calib_light_core::cell::search::VALIDATED_KAPPA
}
fn default_true() -> bool {
    true
}

#[derive(Debug, Clone, Serialize)]
pub struct CellScoreResponse {
    pub score: CellScore,
    pub views: Vec<ScoredView>,
    pub solve_ms: f64,
    pub predict_ms: f64,
    pub outside_validated: Vec<String>,
    /// What reading the station approximated or left out.
    pub notes: Vec<String>,
}

async fn cell_score(
    Json(req): Json<CellScoreRequest>,
) -> Result<Json<CellScoreResponse>, ApiError> {
    let out = tokio::task::spawn_blocking(move || -> Result<CellScoreResponse, ApiError> {
        let station = req.station.import(req.cell.as_ref())?;
        let solved = SolvedCell::new(
            &station.cell,
            SolveOptions {
                divisions: req.divisions.clamp(2, 32),
            },
        )
        .map_err(|e| ApiError::bad_request(e.to_string()))?;
        let start = Instant::now();
        let options = ViewOptions {
            structure: req.structure,
            exposure: req.exposure,
            entry_fresnel: req.entry_fresnel,
            noise_of_found: req.noise_of_found,
            per_marker: req.per_marker,
            ..ViewOptions::default()
        };
        let views = if req.switching == Switching::Static {
            predict_volume(
                &solved,
                &station.cameras,
                &station.target,
                &station.poses,
                station.wavelength_nm,
                &options,
            )
        } else {
            let poses: Vec<usize> = (0..station.poses.len()).collect();
            let on = switch_plan(
                &station.cell,
                &station,
                &poses,
                req.switching,
                req.switch_margin_m,
            );
            predict_switched(
                &station.cell,
                &station,
                &poses,
                &on,
                &options,
                req.divisions.clamp(2, 32),
                None,
            )
        };
        let predict_ms = start.elapsed().as_secs_f64() * 1e3;
        Ok(CellScoreResponse {
            score: score(&views, req.kappa, &solved),
            views,
            solve_ms: solved.solve_ms,
            predict_ms,
            outside_validated: outside_validated(&station.cell),
            notes: station.notes.clone(),
        })
    })
    .await
    .map_err(|e| ApiError::internal(format!("task failed: {e}")))??;
    Ok(Json(out))
}

#[derive(Debug, Clone, Deserialize)]
pub struct NamedStation {
    pub name: String,
    pub station: StationFiles,
}

#[derive(Debug, Clone, Deserialize)]
pub struct CellOptimizeRequest {
    pub rigs: Vec<NamedStation>,
    #[serde(default)]
    pub cell: Option<CellDocument>,
    #[serde(default)]
    pub options: Option<SearchOptions>,
}

/// `GET /api/cell/optimize/{job_id}` response.
#[derive(Serialize)]
pub struct CellOptimizeStatus {
    #[serde(flatten)]
    pub status: JobStatus,
    /// The best set-up so far (from the last progress report).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub best: Option<SearchProgress>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub result: Option<Shared<SearchResult>>,
}

async fn optimize_start(
    State(state): State<AppState>,
    Json(req): Json<CellOptimizeRequest>,
) -> Result<Json<JobStatus>, ApiError> {
    if req.rigs.is_empty() {
        return Err(ApiError::bad_request("at least one rig"));
    }
    let rigs = tokio::task::spawn_blocking(
        move || -> Result<(Vec<SearchRig>, SearchOptions), ApiError> {
            let rigs = req
                .rigs
                .iter()
                .map(|r| {
                    Ok(SearchRig {
                        name: r.name.clone(),
                        station: r.station.import(req.cell.as_ref())?,
                    })
                })
                .collect::<Result<Vec<_>, ApiError>>()?;
            Ok((rigs, req.options.unwrap_or_default()))
        },
    )
    .await
    .map_err(|e| ApiError::internal(format!("task failed: {e}")))??;
    let (rigs, options) = rigs;
    let best = Arc::new(Mutex::new(None));
    let best_job = Arc::clone(&best);
    let status = state.cell.jobs.start(move |ctx| {
        let progress = |p: &SearchProgress| {
            ctx.report(JobProgress {
                completed: p.evaluations,
                total: p.planned,
                label: format!("best loss {:.3}", p.best_loss),
            });
            *lock(&best_job) = Some(p.clone());
        };
        let stop = || ctx.cancel_flag().load(std::sync::atomic::Ordering::Relaxed);
        let result = search(&rigs, &options, &progress, &stop);
        let cancelled = result.cancelled;
        Ok(JobOutcome { result, cancelled })
    })?;
    let mut map = lock(&state.cell.best);
    map.retain(|id, _| state.cell.jobs.get(id).is_ok());
    map.insert(status.job_id.clone(), best);
    Ok(Json(status))
}

async fn optimize_status(
    State(state): State<AppState>,
    Path(job_id): Path<String>,
) -> Result<Json<CellOptimizeStatus>, ApiError> {
    let (status, result) = state.cell.jobs.get(&job_id)?;
    let best = lock(&state.cell.best)
        .get(&job_id)
        .and_then(|b| lock(b).clone());
    Ok(Json(CellOptimizeStatus {
        status,
        best,
        result: result.map(Shared),
    }))
}

async fn optimize_cancel(
    State(state): State<AppState>,
    Path(job_id): Path<String>,
) -> Result<Json<JobStatus>, ApiError> {
    Ok(Json(state.cell.jobs.cancel(&job_id)?))
}

pub(crate) fn routes() -> Router<AppState> {
    Router::new()
        .route("/api/cell/score", post(cell_score))
        .route("/api/cell/optimize/start", post(optimize_start))
        .route("/api/cell/optimize/{job_id}", get(optimize_status))
        .route("/api/cell/optimize/{job_id}/cancel", post(optimize_cancel))
}

#[cfg(test)]
mod tests {
    use axum::body::Body;
    use axum::http::{Request, StatusCode};
    use tower::ServiceExt;

    use crate::build_router;

    async fn call(
        method: &str,
        uri: &str,
        body: serde_json::Value,
    ) -> (StatusCode, serde_json::Value) {
        let req = Request::builder()
            .method(method)
            .uri(uri)
            .header("content-type", "application/json")
            .body(Body::from(body.to_string()))
            .unwrap();
        let resp = build_router(None).oneshot(req).await.unwrap();
        let status = resp.status();
        let bytes = axum::body::to_bytes(resp.into_body(), 1 << 20)
            .await
            .unwrap();
        (
            status,
            serde_json::from_slice(&bytes).unwrap_or(serde_json::Value::Null),
        )
    }

    #[tokio::test]
    async fn the_cell_endpoints_refuse_what_they_cannot_read() {
        let station = serde_json::json!({
            "scene": "missing/scene.json",
            "scenario": "missing/scenario.json",
            "photometric": "missing/photometric.json"
        });
        let (status, body) = call(
            "POST",
            "/api/cell/score",
            serde_json::json!({"cell": {"lights": []}, "station": station}),
        )
        .await;
        assert_eq!(status, StatusCode::BAD_REQUEST, "{body}");
        // Without a cell the request reads (the station's own cell): the missing files refuse it.
        let (status, body) = call(
            "POST",
            "/api/cell/score",
            serde_json::json!({"station": station}),
        )
        .await;
        assert_eq!(status, StatusCode::BAD_REQUEST, "{body}");
        let (status, _) = call(
            "POST",
            "/api/cell/optimize/start",
            serde_json::json!({"rigs": [{"name": "rig", "station": station}]}),
        )
        .await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
        let (status, _) = call(
            "POST",
            "/api/cell/optimize/start",
            serde_json::json!({"rigs": []}),
        )
        .await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
        let (status, _) = call(
            "GET",
            "/api/cell/optimize/cell_search-9",
            serde_json::Value::Null,
        )
        .await;
        assert_eq!(status, StatusCode::NOT_FOUND);
    }
}
