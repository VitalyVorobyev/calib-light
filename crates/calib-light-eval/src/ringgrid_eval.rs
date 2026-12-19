use std::collections::HashMap;

use calib_light_core::{
    CoreError, ProjectedFeatureGt, RingGridLattice, SyntheticImage, TargetPattern,
};
use ringgrid::{
    CenterSource, CircleRefinementMethod, DetectConfig, Detector, MarkerScalePrior, ScaleMode,
};

use crate::{
    DetectedEllipse, DetectedRingOverlay, DetectorEvalReport, EvalError, FeatureMatchError,
    summarize_matches,
};

/// Estimate projected `(min, max, median)` marker outer diameter in pixels from visible
/// ground-truth ring centers and known physical target geometry.
fn estimate_marker_diameter_px(
    synth: &SyntheticImage,
    pattern: &TargetPattern,
) -> Option<(f64, f64, f64)> {
    let TargetPattern::RingGrid {
        lattice,
        pitch_m,
        outer_radius_m,
        ..
    } = pattern
    else {
        return None;
    };
    let w = synth.width as f64;
    let h = synth.height as f64;
    let visible: Vec<&ProjectedFeatureGt> = synth
        .ground_truth_features
        .iter()
        .filter(|gt| {
            gt.pixel_uv[0] >= 0.0
                && gt.pixel_uv[0] < w
                && gt.pixel_uv[1] >= 0.0
                && gt.pixel_uv[1] < h
        })
        .collect();
    if visible.len() < 2 {
        return None;
    }

    let max_neighbor_world = match lattice {
        RingGridLattice::Hex => pitch_m * 1.95,
        RingGridLattice::Rect => pitch_m * 1.25,
    };
    let mut diams = Vec::with_capacity(visible.len());
    for (i, a) in visible.iter().enumerate() {
        let mut best_px = f64::INFINITY;
        let mut best_w = 0.0;
        for (j, b) in visible.iter().enumerate() {
            if i == j {
                continue;
            }
            let dw = (a.position_target_m[0] - b.position_target_m[0])
                .hypot(a.position_target_m[1] - b.position_target_m[1]);
            if dw > 1e-6 && dw <= max_neighbor_world {
                let dpx = (a.pixel_uv[0] - b.pixel_uv[0]).hypot(a.pixel_uv[1] - b.pixel_uv[1]);
                if dpx > 1.0 && dpx < best_px {
                    best_px = dpx;
                    best_w = dw;
                }
            }
        }
        if best_w > 0.0 && best_px.is_finite() {
            let px_per_m = best_px / best_w;
            let diam_px = 2.0 * outer_radius_m * px_per_m;
            if diam_px.is_finite() && diam_px >= 4.0 {
                diams.push(diam_px);
            }
        }
    }
    if diams.is_empty() {
        return None;
    }
    diams.sort_by(|a, b| a.total_cmp(b));
    let d_min = diams[0].max(6.0);
    let d_max = diams[diams.len() - 1].max(d_min);
    let d_med = diams[diams.len() / 2];
    Some((d_min, d_max, d_med))
}

/// Evaluate a RingGrid synthetic image using scale-aware proposals and photometric center refinement.
pub(crate) fn evaluate_ringgrid(
    synth: &SyntheticImage,
    pattern: &TargetPattern,
) -> Result<DetectorEvalReport, EvalError> {
    let layout = pattern
        .to_ringgrid_layout()
        .map_err(|e: CoreError| EvalError::InvalidConfig(e.to_string()))?;
    let is_coded = layout.is_coded();
    let diam_est = estimate_marker_diameter_px(synth, pattern);

    let mut config = if let Some((d_min, d_max, _)) = diam_est {
        let prior = MarkerScalePrior::new(
            (d_min * 0.65).max(6.0) as f32,
            (d_max * 1.45).max(12.0) as f32,
        );
        DetectConfig::from_target(layout).with_scale(ScaleMode::Fixed(prior))
    } else {
        DetectConfig::from_target(layout)
    };
    config.circle_refinement = CircleRefinementMethod::Photometric;

    let detector = Detector::with_config(config);
    let gray = synth.to_gray_image();
    let mut result = detector
        .detect(&gray)
        .map_err(|e| EvalError::DetectorFailure(format!("ringgrid: {e}")))?;

    // Fallback to hint-guided multiscale when perspective foreshortening exceeds single-tier range.
    if result.detected_markers.len() * 2 < synth.ground_truth_features.len() {
        let hint = diam_est.map(|(_, _, med)| med as f32);
        let tiers = detector.adaptive_tiers(&gray, hint);
        let ms_detector = Detector::with_config(
            detector
                .config()
                .clone()
                .with_scale(ScaleMode::Tiers { tiers }),
        );
        if let Ok(ms_res) = ms_detector.detect(&gray)
            && ms_res.detected_markers.len() > result.detected_markers.len()
        {
            result = ms_res;
        }
    }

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

    let nearest_tol_px = diam_est
        .map(|(_, _, med)| (med * 0.25).clamp(8.0, 35.0))
        .unwrap_or(10.0);

    let mut matches = Vec::new();
    let mut unmatched_detections = Vec::new();
    let mut rings = Vec::new();
    let mut photometric_refined_count = 0usize;

    for (idx, marker) in result.detected_markers.iter().enumerate() {
        if matches!(marker.center_source, CenterSource::Photometric(_)) {
            photometric_refined_count += 1;
        }
        let det_uv = marker.center;
        if let Some(outer) = marker.ellipse_outer {
            let num_label = marker
                .id
                .map(|id| id.to_string())
                .unwrap_or_else(|| idx.to_string());
            rings.push(DetectedRingOverlay {
                id: num_label.clone(),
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
                label: Some(num_label),
            });
        }

        let matched_gt = if is_coded {
            marker.id.and_then(|id| gt_by_id.get(&id).copied())
        } else {
            marker
                .grid_coord
                .and_then(|gc| gt_by_grid.get(&<[i32; 2]>::from(gc)).copied())
                .or_else(|| nearest_gt(&synth.ground_truth_features, det_uv, nearest_tol_px))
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

    let mut report = summarize_matches(
        "ringgrid",
        synth.ground_truth_features.len(),
        result.detected_markers.len(),
        matches,
        unmatched_detections,
        rings,
        Vec::new(),
    );
    report.refinement_method = Some("photometric".into());
    report.photometric_refined_count = photometric_refined_count;
    Ok(report)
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
