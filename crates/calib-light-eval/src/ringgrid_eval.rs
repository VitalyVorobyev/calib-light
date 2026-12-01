use std::collections::HashMap;

use calib_light_core::{CoreError, ProjectedFeatureGt, SyntheticImage, TargetPattern};
use ringgrid::Detector;

use crate::{
    DetectedEllipse, DetectedRingOverlay, DetectorEvalReport, EvalError, FeatureMatchError,
    summarize_matches,
};

/// Evaluate a RingGrid synthetic image with `ringgrid::Detector::detect_adaptive`.
pub(crate) fn evaluate_ringgrid(
    synth: &SyntheticImage,
    pattern: &TargetPattern,
) -> Result<DetectorEvalReport, EvalError> {
    let layout = pattern
        .to_ringgrid_layout()
        .map_err(|e: CoreError| EvalError::InvalidConfig(e.to_string()))?;
    let is_coded = layout.is_coded();
    let detector = Detector::new(layout);
    let gray = synth.to_gray_image();
    let result = detector
        .detect_adaptive(&gray)
        .map_err(|e| EvalError::DetectorFailure(format!("ringgrid: {e}")))?;

    let mut gt_by_id: HashMap<usize, &ProjectedFeatureGt> = HashMap::new();
    let mut gt_by_grid: HashMap<[i32; 2], &ProjectedFeatureGt> = HashMap::new();
    for gt in &synth.ground_truth_features {
        if let Some(id) = gt.numeric_id {
            gt_by_id.insert(id, gt);
        }
        if let Some(gc) = gt.grid_coord {
            gt_by_grid.insert(gc, gt);
        }
    }

    let mut matches = Vec::new();
    let mut unmatched_detections = Vec::new();
    let mut rings = Vec::new();

    for (idx, marker) in result.detected_markers.iter().enumerate() {
        let det_uv = marker.center;
        if let Some(outer) = marker.ellipse_outer {
            rings.push(DetectedRingOverlay {
                id: marker
                    .id
                    .map(|id| format!("ring_{id}"))
                    .unwrap_or_else(|| format!("ring_det_{idx}")),
                x: det_uv[0],
                y: det_uv[1],
                outer: DetectedEllipse {
                    rx: outer.a,
                    ry: outer.b,
                    angle: outer.angle,
                },
                inner: marker.ellipse_inner.map(|inner| DetectedEllipse {
                    rx: inner.a,
                    ry: inner.b,
                    angle: inner.angle,
                }),
                label: marker.id.map(|id| id.to_string()),
            });
        }

        let matched_gt = if is_coded {
            marker.id.and_then(|id| gt_by_id.get(&id).copied())
        } else {
            marker
                .grid_coord
                .and_then(|gc| gt_by_grid.get(&gc).copied())
                .or_else(|| nearest_gt(&synth.ground_truth_features, det_uv, 8.0))
        };

        if let Some(gt) = matched_gt {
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
        "ringgrid",
        synth.ground_truth_features.len(),
        result.detected_markers.len(),
        matches,
        unmatched_detections,
        rings,
        Vec::new(),
    ))
}

fn nearest_gt(
    gts: &[ProjectedFeatureGt],
    uv: [f64; 2],
    max_dist_px: f64,
) -> Option<&ProjectedFeatureGt> {
    let mut best: Option<(&ProjectedFeatureGt, f64)> = None;
    for gt in gts {
        let d = (gt.pixel_uv[0] - uv[0]).hypot(gt.pixel_uv[1] - uv[1]);
        if d <= max_dist_px && best.is_none_or(|(_, bd)| d < bd) {
            best = Some((gt, d));
        }
    }
    best.map(|(g, _)| g)
}
