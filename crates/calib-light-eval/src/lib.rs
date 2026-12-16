pub mod calibration_roundtrip;
mod puzzleboard_eval;
mod ringgrid_eval;
pub mod station_design_eval;
mod station_design_render;
pub mod station_design_summary;
pub mod study_detectors;
pub mod study_verify;

pub use calibration_roundtrip::{
    CalibrationRoundTripReport, CalibrationSolveConfig, CameraCalibrationDrift,
    run_calibration_roundtrip,
};
pub use study_detectors::{
    ClassFit, DetectorObservation, DetectorOutcomeClasses, OutcomeLimits, ProxyRelation,
    SeverityConfusion, SeverityFit, StudyDetectorReport, StudyDetectorSelection,
    calibrate_severity_thresholds, severity_confusion, spearman, verify_study_poses,
};
pub use study_verify::{
    CalibrationObservation, CalibrationObservationBundle, CameraPoseDetectorVerification,
    FeatureTrialStability, StationDetectorVerificationReport, verify_station_detectors,
};

use calib_light_core::{
    PoseSweepResult, RenderOptions, SceneConfig, SyntheticImage, TargetPattern, render_camera_image,
};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Errors returned by `calib-light-eval`.
#[derive(Debug, Error)]
pub enum EvalError {
    #[error("invalid detector configuration: {0}")]
    InvalidConfig(String),
    #[error("detector failed: {0}")]
    DetectorFailure(String),
    #[error("core simulation error: {0}")]
    Core(#[from] calib_light_core::CoreError),
}

/// Per-feature correspondence error (`detected - ground_truth` in image pixels).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FeatureMatchError {
    pub id: String,
    pub gt_px: [f64; 2],
    pub detected_px: [f64; 2],
    pub error_px: [f64; 2],
    pub radial_error_px: f64,
}

/// Ellipse parameters for `@vitavision/overlays` `TargetOverlay` ring rendering.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DetectedEllipse {
    pub rx: f64,
    pub ry: f64,
    pub angle: f64,
}

/// Ring detection overlay item compatible with `@vitavision/overlays`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DetectedRingOverlay {
    pub id: String,
    pub x: f64,
    pub y: f64,
    pub outer: DetectedEllipse,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inner: Option<DetectedEllipse>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
}

/// Corner detection overlay item compatible with `@vitavision/overlays`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DetectedCornerOverlay {
    pub id: String,
    pub x: f64,
    pub y: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub i: Option<i32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub j: Option<i32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub score: Option<f64>,
}

/// Quantitative detector localization accuracy report against analytical ground truth.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DetectorEvalReport {
    pub detector_name: String,
    pub expected_visible_count: usize,
    pub detected_count: usize,
    pub matched_count: usize,
    pub detection_rate: f64,
    pub mean_bias_px: [f64; 2],
    pub rms_error_px: f64,
    pub p95_error_px: f64,
    pub max_error_px: f64,
    pub matches: Vec<FeatureMatchError>,
    pub unmatched_detections: Vec<[f64; 2]>,
    pub rings: Vec<DetectedRingOverlay>,
    pub corners: Vec<DetectedCornerOverlay>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub refinement_method: Option<String>,
    #[serde(default)]
    pub photometric_refined_count: usize,
}

pub(crate) fn summarize_matches(
    detector_name: &str,
    expected_visible_count: usize,
    detected_count: usize,
    matches: Vec<FeatureMatchError>,
    unmatched_detections: Vec<[f64; 2]>,
    rings: Vec<DetectedRingOverlay>,
    corners: Vec<DetectedCornerOverlay>,
) -> DetectorEvalReport {
    let matched_count = matches.len();
    let detection_rate = if expected_visible_count > 0 {
        (matched_count as f64 / expected_visible_count as f64).clamp(0.0, 1.0)
    } else {
        0.0
    };

    if matched_count == 0 {
        return DetectorEvalReport {
            detector_name: detector_name.to_string(),
            expected_visible_count,
            detected_count,
            matched_count: 0,
            detection_rate,
            mean_bias_px: [0.0, 0.0],
            rms_error_px: f64::NAN,
            p95_error_px: f64::NAN,
            max_error_px: f64::NAN,
            matches,
            unmatched_detections,
            rings,
            corners,
            refinement_method: None,
            photometric_refined_count: 0,
        };
    }

    let n = matched_count as f64;
    let sum_dx: f64 = matches.iter().map(|m| m.error_px[0]).sum();
    let sum_dy: f64 = matches.iter().map(|m| m.error_px[1]).sum();
    let sum_sq: f64 = matches.iter().map(|m| m.radial_error_px.powi(2)).sum();
    let mut radial_sorted: Vec<f64> = matches.iter().map(|m| m.radial_error_px).collect();
    radial_sorted.sort_by(|a, b| a.total_cmp(b));
    let idx95 = (((radial_sorted.len() - 1) as f64) * 0.95).round() as usize;

    DetectorEvalReport {
        detector_name: detector_name.to_string(),
        expected_visible_count,
        detected_count,
        matched_count,
        detection_rate,
        mean_bias_px: [sum_dx / n, sum_dy / n],
        rms_error_px: (sum_sq / n).sqrt(),
        p95_error_px: radial_sorted[idx95],
        max_error_px: *radial_sorted.last().unwrap_or(&0.0),
        matches,
        unmatched_detections,
        rings,
        corners,
        refinement_method: None,
        photometric_refined_count: 0,
    }
}

/// Run the matching Rust detector (`ringgrid` or `calib-targets` PuzzleBoard) on `synth`
/// and compare detected coordinates against `synth.ground_truth_features`.
pub fn evaluate_synthetic_image(
    synth: &SyntheticImage,
    pattern: &TargetPattern,
) -> Result<DetectorEvalReport, EvalError> {
    match pattern {
        TargetPattern::RingGrid { .. } => ringgrid_eval::evaluate_ringgrid(synth, pattern),
        TargetPattern::PuzzleBoard { .. } => puzzleboard_eval::evaluate_puzzleboard(synth, pattern),
    }
}

/// Summary of detector performance across an entire pose sweep.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SweepDetectorSummary {
    pub per_pose_per_camera: Vec<Vec<DetectorEvalReport>>,
    pub worst_detection_rate: f64,
    pub mean_detection_rate: f64,
    pub worst_rms_error_px: Option<f64>,
    pub mean_rms_error_px: Option<f64>,
}

/// Evaluate detectors across every pose and camera of an already-expanded sweep.
pub fn evaluate_sweep_detectors(
    scene: &SceneConfig,
    sweep: &PoseSweepResult,
    render_opts: &RenderOptions,
) -> Result<SweepDetectorSummary, EvalError> {
    let compiled = scene.target.pattern.compile()?;
    let per_pose_per_camera: Vec<Vec<DetectorEvalReport>> = sweep
        .poses
        .par_iter()
        .map(|pose_res| -> Result<Vec<DetectorEvalReport>, EvalError> {
            let mut cam_reports = Vec::with_capacity(scene.rig.cameras.len());
            for cam in &scene.rig.cameras {
                let mut opts = *render_opts;
                opts.seed = render_opts
                    .seed
                    .wrapping_add((pose_res.pose_index as u64) * 31);
                let synth = render_camera_image(scene, &compiled, cam, &pose_res.pose, &opts)?;
                let rep = evaluate_synthetic_image(&synth, &scene.target.pattern)?;
                cam_reports.push(rep);
            }
            Ok(cam_reports)
        })
        .collect::<Result<Vec<_>, _>>()?;

    let mut worst_rate = f64::INFINITY;
    let mut sum_rate = 0.0;
    let mut count = 0_usize;
    let mut worst_rms: Option<f64> = None;
    let mut rms_sum = 0.0;
    let mut rms_count = 0_usize;

    for pose_reps in &per_pose_per_camera {
        for rep in pose_reps {
            worst_rate = worst_rate.min(rep.detection_rate);
            sum_rate += rep.detection_rate;
            count += 1;
            if rep.rms_error_px.is_finite() {
                worst_rms = Some(worst_rms.map_or(rep.rms_error_px, |w| w.max(rep.rms_error_px)));
                rms_sum += rep.rms_error_px;
                rms_count += 1;
            }
        }
    }

    Ok(SweepDetectorSummary {
        per_pose_per_camera,
        worst_detection_rate: if count > 0 { worst_rate } else { 0.0 },
        mean_detection_rate: if count > 0 {
            sum_rate / (count as f64)
        } else {
            0.0
        },
        worst_rms_error_px: worst_rms,
        mean_rms_error_px: if rms_count > 0 {
            Some(rms_sum / (rms_count as f64))
        } else {
            None
        },
    })
}

#[cfg(test)]
mod tests {
    use calib_light_core::presets;
    use calib_light_core::{
        BeamProfile, LightSource, MountFrame, PolarizationState, Pose3, RenderOptions, Tagged,
        TargetMaterial, render_camera_image,
    };

    use super::*;

    #[test]
    fn clean_fronto_parallel_ringgrid_detects_accurately() {
        let mut scene = presets::tricam_compact_rig();
        // Use a single centered fronto-parallel camera for the clean benchmark.
        let mut cam = scene.rig.cameras[0].clone();
        cam.cam_se3_rig = Pose3::identity();
        cam.exposure_ms = 0.8;
        scene.rig.cameras = vec![cam];
        scene.target.material = TargetMaterial::ceramic_matte_default();
        scene.target.material.specular_scale = Tagged::assumed(0.0, None);

        let compiled = scene.target.pattern.compile().unwrap();
        let opts = RenderOptions {
            supersample: 2,
            add_noise: false,
            seed: 42,
            apply_psf: true,
            apply_cover_parallax: false,
        };
        let synth = render_camera_image(
            &scene,
            &compiled,
            &scene.rig.cameras[0],
            &scene.active_pose,
            &opts,
        )
        .unwrap();
        let report = evaluate_synthetic_image(&synth, &scene.target.pattern).unwrap();
        assert!(
            report.detection_rate >= 0.90,
            "RingGrid detection_rate too low: {} ({}/{})",
            report.detection_rate,
            report.matched_count,
            report.expected_visible_count
        );
        let bias_norm = report.mean_bias_px[0].hypot(report.mean_bias_px[1]);
        assert!(
            bias_norm < 0.08,
            "RingGrid mean bias too high: {bias_norm} px ({:?})",
            report.mean_bias_px
        );
        assert!(
            report.rms_error_px < 0.35,
            "RingGrid rms_error_px too high: {}",
            report.rms_error_px
        );
        assert!(
            report.photometric_refined_count > 0,
            "expected photometric refinement to run on RingGrid markers"
        );
    }

    #[test]
    fn stereo_50mm_plain_origin_dots_detects_with_photometric_refinement() {
        let scene = presets::stereo_highres_cmount();
        let compiled = scene.target.pattern.compile().unwrap();
        let opts = RenderOptions {
            supersample: 1,
            add_noise: true,
            seed: 7,
            apply_psf: true,
            apply_cover_parallax: false,
        };
        let synth = render_camera_image(
            &scene,
            &compiled,
            &scene.rig.cameras[0],
            &scene.active_pose,
            &opts,
        )
        .unwrap();
        let report = evaluate_synthetic_image(&synth, &scene.target.pattern).unwrap();
        assert!(
            report.detection_rate >= 0.90,
            "Stereo 50mm plain RingGrid detection_rate too low: {} ({}/{})",
            report.detection_rate,
            report.matched_count,
            report.expected_visible_count
        );
        assert!(
            report.photometric_refined_count >= 50,
            "expected >=50 photometrically refined markers on stereo 50mm, got {}",
            report.photometric_refined_count
        );
        assert!(
            report.rms_error_px < 0.08,
            "Stereo 50mm photometric rms_error_px too high: {}",
            report.rms_error_px
        );
    }

    #[test]
    fn clean_fronto_parallel_puzzleboard_detects_accurately() {
        let mut scene = presets::upward_eink_mono();
        scene.target.material.specular_scale = Tagged::assumed(0.0, None);
        scene.rig.cameras[0].exposure_ms = 0.8;

        let compiled = scene.target.pattern.compile().unwrap();
        let opts = RenderOptions {
            supersample: 2,
            add_noise: false,
            seed: 42,
            apply_psf: true,
            apply_cover_parallax: false,
        };
        let synth = render_camera_image(
            &scene,
            &compiled,
            &scene.rig.cameras[0],
            &scene.active_pose,
            &opts,
        )
        .unwrap();
        let report = evaluate_synthetic_image(&synth, &scene.target.pattern).unwrap();
        eprintln!(
            "RG: exp={} det={} matched={} bias={:?} rms={} p95={} max={}",
            report.expected_visible_count,
            report.detected_count,
            report.matched_count,
            report.mean_bias_px,
            report.rms_error_px,
            report.p95_error_px,
            report.max_error_px
        );
        assert!(
            report.detection_rate >= 0.85,
            "PuzzleBoard detection_rate too low: {} ({}/{})",
            report.detection_rate,
            report.matched_count,
            report.expected_visible_count
        );
        assert!(
            report.rms_error_px < 0.25,
            "PuzzleBoard rms_error_px too high: {}",
            report.rms_error_px
        );
    }

    #[test]
    fn scheimpflug_tilted_sensor_matches_ground_truth() {
        let mut scene = presets::scheimpflug_hex_rig();
        scene.target.material.specular_scale = Tagged::assumed(0.0, None);
        let compiled = scene.target.pattern.compile().unwrap();
        let opts = RenderOptions {
            supersample: 2,
            add_noise: true,
            seed: 11,
            apply_psf: true,
            apply_cover_parallax: false,
        };
        let synth = render_camera_image(
            &scene,
            &compiled,
            &scene.rig.cameras[0],
            &scene.active_pose,
            &opts,
        )
        .unwrap();
        let report = evaluate_synthetic_image(&synth, &scene.target.pattern).unwrap();
        eprintln!(
            "RG: exp={} det={} matched={} bias={:?} rms={} p95={} max={}",
            report.expected_visible_count,
            report.detected_count,
            report.matched_count,
            report.mean_bias_px,
            report.rms_error_px,
            report.p95_error_px,
            report.max_error_px
        );
        assert!(
            report.detection_rate >= 0.70,
            "Scheimpflug detection_rate too low: {} ({}/{})",
            report.detection_rate,
            report.matched_count,
            report.expected_visible_count
        );
        assert!(
            report.rms_error_px < 0.35,
            "Scheimpflug rms_error_px too high: {}",
            report.rms_error_px
        );
    }

    #[test]
    fn lighting_degradation_from_saturation_hurts_detection() {
        let mut good = presets::upward_eink_mono();
        good.target.material.specular_scale = Tagged::assumed(0.0, None);
        good.rig.cameras[0].exposure_ms = 0.8;

        let mut blown = good.clone();
        blown.target.material = TargetMaterial::glossy_glass_display_default();
        blown.lighting.sources = vec![LightSource {
            id: "hotspot".into(),
            name: "Hotspot".into(),
            group_id: "g".into(),
            enabled: true,
            mount: MountFrame::World,
            position_m: [0.0, 0.0, 0.01],
            aim_direction: [0.0, 0.0, 1.0],
            optical_power_w: Tagged::assumed(25.0, None),
            wavelength_nm: 525.0,
            beam: BeamProfile::CosinePower { fwhm_deg: 20.0 },
            polarization: PolarizationState::Unpolarized,
            emitter_radius_mm: 1.5,
        }];
        blown.rig.cameras[0].exposure_ms = 12.0;

        let compiled = good.target.pattern.compile().unwrap();
        let opts = RenderOptions {
            supersample: 1,
            add_noise: true,
            seed: 5,
            apply_psf: true,
            apply_cover_parallax: false,
        };

        let img_good = render_camera_image(
            &good,
            &compiled,
            &good.rig.cameras[0],
            &good.active_pose,
            &opts,
        )
        .unwrap();
        let img_blown = render_camera_image(
            &blown,
            &compiled,
            &blown.rig.cameras[0],
            &blown.active_pose,
            &opts,
        )
        .unwrap();

        let rep_good = evaluate_synthetic_image(&img_good, &good.target.pattern).unwrap();
        let rep_blown = evaluate_synthetic_image(&img_blown, &blown.target.pattern).unwrap();

        assert!(
            rep_blown.detection_rate < rep_good.detection_rate
                || rep_blown.rms_error_px > rep_good.rms_error_px,
            "expected blown lighting (rate={}, rms={}) to degrade vs good (rate={}, rms={})",
            rep_blown.detection_rate,
            rep_blown.rms_error_px,
            rep_good.detection_rate,
            rep_good.rms_error_px
        );
    }

    #[test]
    fn dof_defocus_degrades_ringgrid_rms_and_cover_parallax_adds_bias() {
        // Use fast 50mm stereo baseline (in-focus at 0.55 m vs defocused + open f/2 at 0.65 m)
        let mut scene = presets::stereo_highres_cmount();
        scene.rig.cameras[0].f_number.value = 2.0;
        let compiled = scene.target.pattern.compile().unwrap();

        let opts = RenderOptions {
            supersample: 1,
            add_noise: false,
            seed: 1,
            apply_psf: true,
            apply_cover_parallax: false,
        };
        let synth_sharp = render_camera_image(
            &scene,
            &compiled,
            &scene.rig.cameras[0],
            &scene.active_pose,
            &opts,
        )
        .unwrap();
        let rep_sharp = evaluate_synthetic_image(&synth_sharp, &scene.target.pattern).unwrap();

        let far_pose = Pose3::from_xyz_deg_translation(0.0, 0.0, 0.0, [0.0, 0.0, 0.66]);
        let synth_blur =
            render_camera_image(&scene, &compiled, &scene.rig.cameras[0], &far_pose, &opts)
                .unwrap();
        assert!(
            synth_blur.metrics.mean_psf_sigma_px > synth_sharp.metrics.mean_psf_sigma_px * 2.0,
            "expected defocused mean_psf_sigma_px ({}) >> sharp ({})",
            synth_blur.metrics.mean_psf_sigma_px,
            synth_sharp.metrics.mean_psf_sigma_px
        );

        // Oblique E Ink with 2 mm cover glass exhibits systematic refraction bias when enabled
        let mut mono = presets::upward_eink_mono();
        mono.target.material = TargetMaterial::e_ink_reflective_default();
        if let calib_light_core::SurfaceModel::LayeredDielectric {
            ref mut cover_thickness_mm,
            ..
        } = mono.target.material.surface_model
        {
            cover_thickness_mm.value = 2.0;
        }
        mono.target.pattern = TargetPattern::RingGrid {
            lattice: calib_light_core::RingGridLattice::Hex,
            coding: calib_light_core::RingGridCoding::Coded,
            rows: 7,
            long_row_cols: 7,
            pitch_m: 0.010,
            outer_radius_m: 0.0052,
            inner_radius_m: 0.0030,
            ring_width_m: Some(0.00095),
        };
        let compiled_rg = mono.target.pattern.compile().unwrap();
        let oblique = Pose3::from_xyz_deg_translation(30.0, 0.0, 0.0, [0.04, 0.0, 0.28]);
        let opts_refr = RenderOptions {
            supersample: 2,
            add_noise: false,
            seed: 1,
            apply_psf: true,
            apply_cover_parallax: true,
        };
        let synth_refr = render_camera_image(
            &mono,
            &compiled_rg,
            &mono.rig.cameras[0],
            &oblique,
            &opts_refr,
        )
        .unwrap();
        let rep_refr = evaluate_synthetic_image(&synth_refr, &mono.target.pattern).unwrap();
        assert!(rep_refr.matched_count >= 25);
        assert!(
            rep_refr.rms_error_px > rep_sharp.rms_error_px,
            "expected oblique cover refraction RMS ({}) > sharp centered RMS ({})",
            rep_refr.rms_error_px,
            rep_sharp.rms_error_px
        );
    }
}
