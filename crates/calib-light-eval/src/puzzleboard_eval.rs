use std::collections::HashMap;

use calib_light_core::{ProjectedFeatureGt, SyntheticImage, TargetPattern};
use calib_targets::detect;
use calib_targets::puzzleboard::{
    PuzzleBoardDetector, PuzzleBoardParams, PuzzleBoardSearchMode, PuzzleBoardSpec,
};
use chess_corners::UpscaleConfig;

use crate::{
    DetectedCornerOverlay, DetectorEvalReport, EvalError, FeatureMatchError, summarize_matches,
};

/// Evaluate a PuzzleBoard synthetic image with `calib_targets::puzzleboard::PuzzleBoardDetector`.
pub(crate) fn evaluate_puzzleboard(
    synth: &SyntheticImage,
    pattern: &TargetPattern,
) -> Result<DetectorEvalReport, EvalError> {
    let TargetPattern::PuzzleBoard {
        rows,
        cols,
        cell_size_m,
        origin_row,
        origin_col,
        ..
    } = *pattern
    else {
        return Err(EvalError::InvalidConfig(
            "expected PuzzleBoard pattern".into(),
        ));
    };

    let cell_size_mm = (cell_size_m * 1000.0) as f32;
    let spec = PuzzleBoardSpec::with_origin(rows, cols, cell_size_mm, origin_row, origin_col)
        .map_err(|e| EvalError::InvalidConfig(format!("invalid PuzzleBoard spec: {e}")))?;
    let mut params = PuzzleBoardParams::for_board(spec);
    params.decode.search_all_components = false;
    params.decode.search_mode = PuzzleBoardSearchMode::FixedBoard;
    params.chess = params.chess.with_upscale(UpscaleConfig::fixed(2));

    let detector = PuzzleBoardDetector::new(params)
        .map_err(|e| EvalError::InvalidConfig(format!("PuzzleBoardDetector init: {e}")))?;
    let gray = synth.to_gray_image();
    let result = detector.detect(&detect::gray_view(&gray));

    let detection = match result {
        Ok(det) => det,
        Err(err) if err.is_not_found() => {
            return Ok(summarize_matches(
                "puzzleboard",
                synth.ground_truth_features.len(),
                0,
                Vec::new(),
                Vec::new(),
                Vec::new(),
                Vec::new(),
            ));
        }
        Err(err) => {
            return Err(EvalError::DetectorFailure(format!("puzzleboard: {err}")));
        }
    };

    let mut gt_by_grid: HashMap<[i32; 2], &ProjectedFeatureGt> = HashMap::new();
    for gt in &synth.ground_truth_features {
        if let Some(gc) = gt.grid_coord {
            gt_by_grid.insert([gc[0].rem_euclid(501), gc[1].rem_euclid(501)], gt);
        }
    }

    let mut matches = Vec::new();
    let mut unmatched_detections = Vec::new();
    let mut corners = Vec::new();

    for (idx, corner) in detection.corners.iter().enumerate() {
        let det_uv = [f64::from(corner.position.x), f64::from(corner.position.y)];
        let key = [corner.grid.u.rem_euclid(501), corner.grid.v.rem_euclid(501)];
        corners.push(DetectedCornerOverlay {
            id: format!("pb_{}_{}_{}", key[0], key[1], idx),
            x: det_uv[0],
            y: det_uv[1],
            i: Some(corner.grid.u),
            j: Some(corner.grid.v),
            score: Some(f64::from(corner.score)),
        });

        if let Some(gt) = gt_by_grid.get(&key) {
            let dx = det_uv[0] - gt.pixel_uv[0];
            let dy = det_uv[1] - gt.pixel_uv[1];
            matches.push(FeatureMatchError {
                id: gt.id.clone(),
                gt_px: gt.pixel_uv,
                detected_px: det_uv,
                error_px: [dx, dy],
                radial_error_px: dx.hypot(dy),
            });
        } else {
            unmatched_detections.push(det_uv);
        }
    }

    Ok(summarize_matches(
        "puzzleboard",
        synth.ground_truth_features.len(),
        detection.corners.len(),
        matches,
        unmatched_detections,
        Vec::new(),
        corners,
    ))
}
