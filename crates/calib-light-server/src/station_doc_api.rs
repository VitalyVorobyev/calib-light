//! Station documents (`calib-light station-design --export`) over HTTP, for the studio's
//! presentation of a design: what to draw and the levels its light gives each rig.
//!
//! - `GET /api/station-design/soft-table`: the current design, the soft-edged flat light table
//!   (`docs/assets/station_design/table_r90_350_z0_soft.json`, embedded at build time).
//! - `POST /api/station-design/open`: a station document as its JSON text, parsed and checked
//!   (`station_design::validate_document`).
//!
//! Both answer a [`StationDocView`]: the station's emitters with their radiance profiles, the
//! panel, every rig's cameras and the pattern it is shown (a PNG of the print over the active
//! area), and the levels of the light over the rig's working range (`document_levels`).

use std::sync::OnceLock;
use std::time::Instant;

use axum::Json;
use axum::Router;
use axum::routing::{get, post};
use calib_light_core::station_design::{
    CameraDrawing, DisplayPanel, EmitterDrawing, RigKind, RigLevels, StationDocument, StationPower,
    StudySensors, camera_drawings, document_levels, emitter_drawings, pattern_raster,
    validate_document,
};
use serde::Serialize;

use crate::{ApiError, AppState, encode_gray_png_base64};

/// The committed soft-table document.
const SOFT_TABLE_JSON: &str =
    include_str!("../../../docs/assets/station_design/table_r90_350_z0_soft.json");

/// Pixels per metre of a pattern raster (0.1 mm).
const PATTERN_PX_PER_M: f64 = 10_000.0;

/// The pattern a rig is shown, as a picture of the print.
#[derive(Debug, Clone, Serialize)]
pub struct PatternView {
    pub id: String,
    /// Marker pitch (m) of a ring grid.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pitch_m: Option<f64>,
    /// Grey PNG over the active area, row 0 at print-top.
    pub png_base64: String,
    pub width_px: u32,
    pub height_px: u32,
}

/// One rig: its cameras, the pattern it is shown and its levels.
#[derive(Debug, Clone, Serialize)]
pub struct RigView {
    pub id: String,
    pub kind: RigKind,
    pub name: String,
    pub cameras: Vec<CameraDrawing>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pattern: Option<PatternView>,
    /// Absent when the document has no target-frame exposure for the rig or no working range
    /// is known for it.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub levels: Option<RigLevels>,
}

/// A station document read for display.
#[derive(Debug, Clone, Serialize)]
pub struct StationDocView {
    /// `embedded` (the soft table) or `file`.
    pub source: &'static str,
    pub version: u32,
    pub station_id: String,
    pub station_name: String,
    pub wavelength_nm: f64,
    pub power: StationPower,
    pub emitters: Vec<EmitterDrawing>,
    pub panel: DisplayPanel,
    pub rigs: Vec<RigView>,
    pub assumptions: Vec<String>,
    /// Time to compute the levels (ms).
    pub levels_ms: f64,
}

fn pattern_view(
    rig: &calib_light_core::station_design::DesignRig,
    active_m: [f64; 2],
) -> Option<PatternView> {
    let named = rig.patterns.first()?;
    let (gray, width, height) = pattern_raster(&named.pattern, active_m, PATTERN_PX_PER_M).ok()?;
    let pitch_m = match &named.pattern {
        calib_light_core::TargetPattern::RingGrid { pitch_m, .. } => Some(*pitch_m),
        calib_light_core::TargetPattern::PuzzleBoard { cell_size_m, .. } => Some(*cell_size_m),
    };
    Some(PatternView {
        id: named.id.clone(),
        pitch_m,
        png_base64: encode_gray_png_base64(&gray, width, height).ok()?,
        width_px: width,
        height_px: height,
    })
}

/// `doc` checked and read for display.
pub(crate) fn document_view(
    doc: &StationDocument,
    source: &'static str,
) -> Result<StationDocView, ApiError> {
    validate_document(doc).map_err(|e| ApiError::bad_request(e.to_string()))?;
    let start = Instant::now();
    let mut levels = document_levels(doc, &StudySensors::three_sensors());
    let levels_ms = start.elapsed().as_secs_f64() * 1e3;
    let rigs = doc
        .rigs
        .iter()
        .map(|rig| RigView {
            id: rig.id.clone(),
            kind: rig.kind,
            name: rig.rig.name.clone(),
            cameras: camera_drawings(rig),
            pattern: pattern_view(rig, doc.panel.active_m),
            levels: levels
                .iter()
                .position(|l| l.rig == rig.id)
                .map(|i| levels.swap_remove(i)),
        })
        .collect();
    Ok(StationDocView {
        source,
        version: doc.version,
        station_id: doc.station.id.clone(),
        station_name: doc.station.name.clone(),
        wavelength_nm: doc.station.wavelength_nm,
        power: doc.power,
        emitters: emitter_drawings(doc),
        panel: doc.panel.clone(),
        rigs,
        assumptions: doc.assumptions.clone(),
        levels_ms,
    })
}

fn parse(text: &str) -> Result<StationDocument, ApiError> {
    serde_json::from_str(text)
        .map_err(|e| ApiError::bad_request(format!("not a station document: {e}")))
}

/// The soft table's view, computed once.
fn soft_table() -> Result<StationDocView, ApiError> {
    static VIEW: OnceLock<Result<StationDocView, String>> = OnceLock::new();
    VIEW.get_or_init(|| {
        let doc = parse(SOFT_TABLE_JSON).map_err(|e| e.message().to_string())?;
        document_view(&doc, "embedded").map_err(|e| e.message().to_string())
    })
    .clone()
    .map_err(ApiError::internal)
}

async fn soft_table_endpoint() -> Result<Json<StationDocView>, ApiError> {
    tokio::task::spawn_blocking(soft_table)
        .await
        .map_err(|e| ApiError::internal(format!("task failed: {e}")))?
        .map(Json)
}

async fn open_endpoint(body: String) -> Result<Json<StationDocView>, ApiError> {
    tokio::task::spawn_blocking(move || document_view(&parse(&body)?, "file"))
        .await
        .map_err(|e| ApiError::internal(format!("task failed: {e}")))?
        .map(Json)
}

pub(crate) fn routes() -> Router<AppState> {
    Router::new()
        .route("/api/station-design/soft-table", get(soft_table_endpoint))
        .route("/api/station-design/open", post(open_endpoint))
}

#[cfg(test)]
mod tests {
    use axum::body::Body;
    use axum::http::{Request, StatusCode};
    use tower::ServiceExt;

    use super::SOFT_TABLE_JSON;
    use crate::build_router;

    async fn call(method: &str, uri: &str, body: String) -> (StatusCode, serde_json::Value) {
        let req = Request::builder()
            .method(method)
            .uri(uri)
            .header("content-type", "application/json")
            .body(Body::from(body))
            .unwrap();
        let resp = build_router(None).oneshot(req).await.unwrap();
        let status = resp.status();
        let bytes = axum::body::to_bytes(resp.into_body(), 1 << 26)
            .await
            .unwrap();
        (
            status,
            serde_json::from_slice(&bytes).unwrap_or(serde_json::Value::Null),
        )
    }

    #[tokio::test]
    async fn the_soft_table_is_served_with_its_profile_rigs_and_levels() {
        let (status, body) = call("GET", "/api/station-design/soft-table", String::new()).await;
        assert_eq!(status, StatusCode::OK, "{body}");
        assert_eq!(body["station_id"], "table_r90_350_z0_soft");
        assert_eq!(body["wavelength_nm"], 405.0);
        let emitter = &body["emitters"][0];
        assert_eq!(emitter["kind"], "revolved");
        assert_eq!(emitter["start_rz_m"][0], 0.09);
        assert_eq!(emitter["end_rz_m"][0], 0.35);
        assert_eq!(emitter["edge_taper_m"][0], 0.1);
        let rigs = body["rigs"].as_array().unwrap();
        assert_eq!(rigs.len(), 3);
        let rig6 = &rigs[0];
        assert_eq!(rig6["cameras"].as_array().unwrap().len(), 6);
        assert!(!rig6["pattern"]["png_base64"].as_str().unwrap().is_empty());
        let poses = rig6["levels"]["poses"].as_array().unwrap();
        assert_eq!(poses.len(), 15);
        assert!(
            poses
                .iter()
                .all(|p| p["cameras_seeing"].as_u64().unwrap() > 0)
        );
    }

    #[tokio::test]
    async fn an_opened_document_is_read_and_a_broken_one_refused() {
        let (status, body) = call("POST", "/api/station-design/open", SOFT_TABLE_JSON.into()).await;
        assert_eq!(status, StatusCode::OK, "{body}");
        assert_eq!(body["source"], "file");
        let (status, body) = call(
            "POST",
            "/api/station-design/open",
            "{\"version\": 1}".into(),
        )
        .await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
        assert!(
            body["error"]
                .as_str()
                .unwrap_or_default()
                .contains("station document"),
            "{body}"
        );
        let mut doc: serde_json::Value = serde_json::from_str(SOFT_TABLE_JSON).unwrap();
        doc["version"] = 99.into();
        let (status, _) = call("POST", "/api/station-design/open", doc.to_string()).await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
    }
}
