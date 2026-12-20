//! CalibLight simulation: scenes and presets, analytic calibration-target patterns, image
//! synthesis, pose sweeps and metrics, optimizers, the `vision-calibration` importer and the
//! station studies, on top of the physics of `calib-light-physics` (re-exported below).
//!
//! # Conventions
//!
//! Transforms are named `a_se3_b` and map `b` coordinates to `a` (`world_se3_rig`,
//! `cam_se3_rig`, `world_se3_target`, `station_se3_target`); poses serialize as
//! `{"rotation": [qx, qy, qz, qw], "translation": [tx, ty, tz]}` in metres; cameras are OpenCV
//! (`+X` right, `+Y` down, `+Z` forward). The planar target frame (centred, `+Y` print-down,
//! front face `−Z`) and its conversion to the etendue/lab-ui target frame are in
//! [`target_frame`]. The book's *Conventions* chapter is the full reference.

pub use calib_light_physics::{
    camera, error, geometry, material, optics, photometry, sensor, source, units,
};

pub mod annular_geom;
pub mod cell;
pub mod control;
pub mod exclusion;
pub mod flat_table_search;
pub mod illumination_map;
pub mod importer;
pub mod mask_pose_error;
pub mod metrics;
pub mod optimize;
pub mod patch_quadrature;
pub mod pattern;
pub mod polarizer;
pub mod presets;
pub mod radiometry;
pub mod recommended_station;
pub mod replay;
pub mod scene;
pub mod sector_mask;
pub mod station_design;
pub mod station_optimize;
pub mod station_study;
pub mod study_camera_kpi;
pub mod study_candidates;
pub mod study_figures;
pub mod study_interactive;
pub mod study_kpi;
pub mod study_sensor;
pub mod study_volume;
pub mod suite;
pub mod synth;
pub mod target_frame;
pub mod transport;
pub mod visibility;
pub mod volume_field;
pub mod work_volume;

pub use annular_geom::{
    AnnularLedArray, AnnularSectorExtent, AnnularStationDesign, BaffleLipSpec, FeasibilityReport,
    FillRing, FillRingSpec, FlatTableLayout, GeometryViolation, LAMBERTIAN_FWHM_DEG, LedBankSpec,
    LedChannel, NearFieldRefinement, OccluderTriangle, QuadratureSpec, ReflectorMaterial,
    ResolvedRefinement, ResolvedStationGeometry, RimBand, SpecularRefinement,
    StationCandidateFamily, StationOccluder, SurfacePatch, TransportMode, build_led_channels,
    build_station_patches, camera_housing_occluders, check_station_feasibility,
    flat_table_channel_id, flat_table_channel_index, ring_boundaries_m, target_and_tool_occluders,
};
pub use camera::{
    CameraRig, CameraSpec, DistortionModel, DofModelConfig, OpticalFilter, PsfKernelKind,
    SensorTilt,
};
pub use control::{
    ControlConstraints, ControlPolicy, ControlSolution, ControlValidationSummary, PoseControlEntry,
    RowConstraintViolation, ShotCommand, quantize_drives, solve_station_control,
    validate_rows_against_constraints,
};
pub use error::CoreError;
pub use exclusion::{
    CameraPoseExclusionSummary, ExclusionReport, PatchExclusionSummary, WorstGlareAttribution,
    evaluate_exclusion_analysis, reverse_mirror_direction,
};
pub use flat_table_search::{
    FlatTableEval, FlatTableJobSummary, FlatTableParams, FlatTableSearchResult,
    FlatTableSearchSpec, LevelPowerAtZ, SIMPLEST_DEGRADED_TOL, SIMPLEST_SEVERE_TOL,
    optimize_flat_table, optimize_flat_table_with_progress, sample_grid_for, search_policies,
    with_sample_grid,
};
pub use geometry::{NamedPose, Pose3, PoseSweepConfig, SweepAxis};
pub use illumination_map::{ChannelIlluminationMap, IlluminationLayer, TargetIlluminationMap};
pub use importer::{
    CanonicalizedRig, CanonicalizedRigSummary, ImportOptions, ImportedCalibration, SensorTemplate,
    canonicalize_rig_to_station_frame, import_vision_calibration_json,
    import_vision_calibration_path, import_vision_calibration_with_options, offset_target_poses,
};
pub use mask_pose_error::{MaskPoseErrorRow, MaskPoseOffset, mask_pose_error_study};
pub use material::{
    BrdfAngleSample, BrdfComponents, BrdfEvalReport, BrdfEvalRequest, BrdfPolarGrid,
    BrdfSpectralSample, DiffuseCoupling, DirectionalAlbedo, MaterialPreset,
    PolarizationComparisonRow, SurfaceModel, TargetMaterial, get_material_preset,
    ggx_roughness_for_lobe_fwhm_deg, list_material_presets,
};
pub use metrics::{
    ComparisonDeltas, LayoutComparison, PoseEvalResult, PoseSweepResult, SweepAggregateSummary,
    compare_layouts, evaluate_pose_sweep, sweep_to_csv,
};
pub use optics::{CameraBlur, FocusPlaneCam, PointBlur};
pub use optimize::{
    AutoExposeResult, FastMetricSnapshot, GroupOptimizationResult, ObjectivePreset,
    OptHistoryPoint, OptimizationObjective, OptimizationTarget, OptimizationVariables,
    OptimizedParamDelta, OptimizerAlgorithm, ParetoPoint, SystemOptimizationRequest,
    SystemOptimizationResult, check_filter_led_mismatch, optimize_group_scales,
    optimize_lighting_system, suggest_camera_exposure,
};
pub use pattern::{
    CompiledPattern, RingGridCoding, RingGridLattice, TargetFeatureGt, TargetPattern,
};
pub use photometry::CameraPhotometry;
pub use polarizer::{CrossPolarizerSpec, PolarizerFilm};
pub use presets::{
    PresetSummary, RigGeneratorParams, RigTopology, generate_camera_rig, get_preset, list_presets,
    summarize_scene_preset,
};
pub use radiometry::{
    IrradianceGrid, IrradianceSummary, SurfaceRadianceSample, compute_target_irradiance,
    evaluate_surface_electrons, evaluate_surface_electrons_with_baffles,
    evaluate_surface_electrons_with_occluders, is_occluded_by_baffles, ray_hits_baffle,
    ray_hits_baffle_with_eps, source_irradiance_at, source_irradiance_at_with_baffles,
    source_irradiance_at_with_occluders,
};
pub use recommended_station::{
    RECOMMENDED_CANDIDATE_ID, RECOMMENDED_OUTER_RADIUS_M, RECOMMENDED_RING_SPLITS_M,
    RecommendedStation, StationSizedFor, recommended_flat_table, recommended_station,
    recommended_table_params,
};
pub use replay::{HardwareReplayRecord, HardwareReplayTable, build_hardware_replay_table};
pub use scene::{SCENE_SCHEMA_VERSION, SceneConfig, TargetSpec};
pub use sector_mask::{
    MaskCamera, MaskFov, MaskTarget, SectorMask, SectorMaskParams, SectorTableLayout,
    SpecularFootprint, compute_sector_mask, min_angle_to_cells_deg,
};
pub use source::{
    AimMode, AmbientConfig, BeamProfile, DiffuserKind, LayoutGeneratorParams, LayoutKind,
    LightSource, LightingLayout, MountFrame, OpticalModifier, PolarizationState, ReflectorShape,
    ResolvedBaffle, ResolvedLighting, ResolvedModifier3d, ResolvedSource, generate_layout,
    resolve_world_lighting, resolve_world_sources,
};
pub use station_optimize::{
    CandidateFamilyKind, SecondaryRigEvalSummary, StationOptimizationRequest,
    StationOptimizationResult, StationParetoPoint, ToleranceRobustnessReport,
    VerifiedStationFinalist, compare_policies_on_design, new_cancel_token,
    optimize_annular_station,
};
pub use station_study::{
    CandidateRanking, ED103TC2_ACTIVE_M, ED103TC2_HOUSING_M, KpiSummary, PolicyEvaluation, PoseMap,
    PreparedStudyJob, SeveritySummary, StationStudyReport, StationStudySpec, StratumSeverity,
    StudyAggregate, StudyJobResult, StudyProgress, StudyTargetVariant, StudyVolumeField,
    TargetPoses, WorstPose, ZBreakdown, design_at_wavelength, evaluate_pose_maps, nominal_targets,
    rank_candidates, run_station_study, sensitivity_targets, severity_cmp, simplest_equivalent,
    study_volume_field,
};
pub use study_camera_kpi::{
    CameraKpi, ExposureMode, MARGIN_CAP, PROXY_NAMES, PoseRows, PoseSeverity, ProxyLimits,
    Severity, SeverityThresholds, camera_kpis, camera_kpis_limited, exposure_factors,
    proxy_higher_is_better, set_proxy_limit,
};
pub use study_candidates::{
    CandidateSet, GateContext, MASK_MARGINS_DEG, StudyCandidate, TABLE_INNER_RADIUS_M,
    build_candidates, flat_table_candidate, study_fill_ring,
};
pub use study_figures::{render_pose_map_png, render_pose_map_svg};
pub use study_interactive::{
    CameraGeometry, CameraMask, CameraSignalMap, ChannelGeometry, ChannelShape, FootprintSelection,
    GeometricMaskView, MaskDisplay, PatchQuad, PoseEvalMaps, PoseEvalOptions, PoseEvalSetup,
    PoseEvaluation, PoseMaskView, PoseTransport, ResolvedStudyPose, SensorVolumeFieldInputs,
    StationDrawing, StudyPoseSpec, StudySensorSelection, resolve_study_pose, sensor_volume_field,
    validate_interactive_design, validate_interactive_target,
};
pub use study_kpi::{
    ChannelEmitters, ContrastRequirement, DEFAULT_RATED_CELL_LOAD_W_M2, KpiContext, OnFloor,
    OperatingPoint, PoseKpi, StudyPolicy, StudyPowerModel, StudyThresholds, balanced_mask,
    evaluate_pose_kpi, geometric_channel_mask, merge_camera_shots, oracle_mask,
};
pub use study_sensor::{GenericSensorSpec, StudyRig, tune_bandpass};
pub use study_volume::{
    GateIntrusion, MechanicalGateReport, MechanicalStatus, PoseReject, PoseRejectReason,
    PoseSampleSet, PoseSamplerSpec, PoseSplit, PoseStratum, StationHeightProfile, StructureSegment,
    StudyPose, WorkVolumeShape, mechanical_gate, sample_study_poses,
};
pub use suite::{
    CalibrationSetupItem, FastSceneProxyResult, SetupEvalSummary, SuiteEvalRequest,
    SuiteIntegralMetrics, SuiteThresholds, evaluate_lighting_suite, evaluate_scene_fast_proxy,
};
pub use synth::{
    CameraImageMetrics, ProjectedFeatureGt, RenderOptions, SyntheticImage, render_camera_image,
    render_camera_image_with_illumination, render_camera_image_with_resolved,
};
pub use transport::{
    ChannelSpillSummary, ConvergenceLevelReport, LinearResponseModel, PoseFrame,
    PoseIrradianceRows, QuadratureConvergenceReport, RadiosityConfig, RadiosityStats,
    ResponseRowId, StationTransport, TransportBuildConfig, build_station_transport,
    evaluate_channel_illumination_map, evaluate_quadrature_convergence,
    evaluate_station_target_irradiance, evaluate_unit_irradiance_rows,
};
pub use units::{Provenance, SpectralCurve, Tagged};
pub use visibility::{
    CameraVisibilityDiagnostic, PreparedOccluder, SegmentClass, StationVisibilityDiagnostics,
    VisibilityQueryResult, build_pose_occluders, evaluate_station_visibility_diagnostics,
    query_disk_sampled_visibility, query_segment_visibility, segment_hits_prepared_occluder,
};
pub use volume_field::{
    AxialSliceField, VolumeFieldSpec, VolumeIlluminationField, VolumeZSliceSummary,
    evaluate_volume_illumination_field, render_volume_illustration_png,
    render_volume_illustration_svg,
};
pub use work_volume::{
    DerivedRigWorkVolume, PoseDistributionStats, RadialEnvelopeSample, RigPriority,
    RigStationInput, StationEnvelopeConstraints, StratifiedPoseSplit, ToolEnvelopeSpec,
    combine_station_envelopes, derive_rig_work_volume, stratify_calibration_poses,
};

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;
    use std::f64::consts::PI;

    use nalgebra::{Matrix3, Point2, Point3, Rotation3, Vector3};

    use super::*;
    use crate::camera::imx287_with_8mm_smount;

    fn single_led_scene(pos: [f64; 3], aim: [f64; 3], power_w: f64, fwhm_deg: f64) -> SceneConfig {
        let mut s = presets::upward_eink_mono();
        s.lighting.sources = vec![LightSource {
            id: "led_0".into(),
            name: "Single LED".into(),
            group_id: "g0".into(),
            enabled: true,
            mount: MountFrame::World,
            position_m: pos,
            aim_direction: aim,
            optical_power_w: Tagged::measured(power_w, None),
            wavelength_nm: 525.0,
            beam: BeamProfile::CosinePower { fwhm_deg },
            polarization: PolarizationState::Unpolarized,
            emitter_radius_mm: 0.0,
        }];
        s.lighting.ambient.irradiance_w_m2 = Tagged::measured(0.0, None);
        s
    }

    #[test]
    fn analytical_single_led_on_axis_inverse_square_and_cosine() {
        let power = 2.5;
        let fwhm = 60.0;
        let m = BeamProfile::cosine_exponent(fwhm);
        let d1 = 0.40;
        let d2 = 0.80;

        let src1 = ResolvedSource {
            id: "s".into(),
            group_id: "g".into(),
            mount: MountFrame::World,
            position_world_m: [0.0, 0.0, 0.0],
            aim_world: [0.0, 0.0, 1.0],
            effective_power_w: power,
            wavelength_nm: 525.0,
            beam: BeamProfile::CosinePower { fwhm_deg: fwhm },
            polarization: PolarizationState::Unpolarized,
            emitter_radius_mm: 0.0,
            is_secondary: false,
        };

        let n = Vector3::new(0.0, 0.0, -1.0);
        let e1 = source_irradiance_at(&src1, Point3::new(0.0, 0.0, d1), n);
        let expected_e1 = ((m + 1.0) * power) / (2.0 * PI * d1 * d1);
        assert!(
            (e1 - expected_e1).abs() < 1e-12,
            "e1={e1} expected={expected_e1}"
        );

        // Inverse-square law: E(2d) == E(d) / 4
        let e2 = source_irradiance_at(&src1, Point3::new(0.0, 0.0, d2), n);
        assert!((e2 - e1 * 0.25).abs() < 1e-12);

        // Incidence cosine dependence: tilted normal at angle alpha
        let alpha = 35.0_f64.to_radians();
        let n_tilted = Vector3::new(alpha.sin(), 0.0, -alpha.cos()).normalize();
        let e_tilted = source_irradiance_at(&src1, Point3::new(0.0, 0.0, d1), n_tilted);
        assert!((e_tilted - e1 * alpha.cos()).abs() < 1e-12);
    }

    #[test]
    fn ring_rotational_symmetry_and_linear_superposition() {
        let mut s = presets::upward_eink_mono();
        s.lighting.sources = generate_layout(&LayoutGeneratorParams {
            kind: LayoutKind::Ring,
            count: 8,
            radius_or_spacing_m: 0.12,
            bar_length_m: 0.12,
            z_m: 0.0,
            aim_point_m: [0.0, 0.0, 0.30],
            total_optical_power_w: 4.0,
            wavelength_nm: 525.0,
            fwhm_deg: 60.0,
            mount: MountFrame::World,
            polarization: PolarizationState::Unpolarized,
            ..LayoutGeneratorParams::default()
        });
        let pose = Pose3::from_xyz_deg_translation(0.0, 0.0, 0.0, [0.0, 0.0, 0.30]);
        let grid = compute_target_irradiance(&s, &pose, 21, 21);
        // Symmetric points (x, y) and (-x, -y) must agree
        let center_top = grid.values_w_m2[2 * 21 + 10];
        let center_bot = grid.values_w_m2[18 * 21 + 10];
        let center_left = grid.values_w_m2[10 * 21 + 2];
        let center_right = grid.values_w_m2[10 * 21 + 18];
        assert!((center_top - center_bot).abs() < 1e-11);
        assert!((center_left - center_right).abs() < 1e-11);

        // Linear superposition: E(A+B) == E(A) + E(B) and group_scales scaling
        let mut s_a = single_led_scene([0.1, 0.0, 0.0], [0.0, 0.0, 1.0], 1.2, 50.0);
        let mut s_b = single_led_scene([-0.1, 0.0, 0.0], [0.0, 0.0, 1.0], 0.8, 50.0);
        s_b.lighting.sources[0].id = "led_1".into();
        s_b.lighting.sources[0].group_id = "g1".into();

        let mut s_ab = s_a.clone();
        s_ab.lighting.sources.push(s_b.lighting.sources[0].clone());

        let ga = compute_target_irradiance(&s_a, &pose, 11, 11);
        let gb = compute_target_irradiance(&s_b, &pose, 11, 11);
        let gab = compute_target_irradiance(&s_ab, &pose, 11, 11);
        for i in 0..gab.values_w_m2.len() {
            assert!((gab.values_w_m2[i] - (ga.values_w_m2[i] + gb.values_w_m2[i])).abs() < 1e-11);
        }

        // Scale group g0 by 0.5 -> exactly half of ga + full gb
        s_ab.lighting.group_scales = BTreeMap::from([("g0".into(), 0.5)]);
        let gab_scaled = compute_target_irradiance(&s_ab, &pose, 11, 11);
        for i in 0..gab_scaled.values_w_m2.len() {
            assert!(
                (gab_scaled.values_w_m2[i] - (0.5 * ga.values_w_m2[i] + gb.values_w_m2[i])).abs()
                    < 1e-11
            );
        }
        s_a.lighting.group_scales.clear();
    }

    #[test]
    fn fixed_leds_stay_stationary_while_target_mounted_leds_move() {
        let mut s = presets::upward_eink_mono();
        s.lighting.sources = vec![
            LightSource {
                id: "fixed_rig".into(),
                name: "Fixed".into(),
                group_id: "fixed".into(),
                enabled: true,
                mount: MountFrame::Rig,
                position_m: [0.1, 0.0, 0.02],
                aim_direction: [0.0, 0.0, 1.0],
                optical_power_w: Tagged::assumed(1.0, None),
                wavelength_nm: 525.0,
                beam: BeamProfile::CosinePower { fwhm_deg: 60.0 },
                polarization: PolarizationState::Unpolarized,
                emitter_radius_mm: 1.5,
            },
            LightSource {
                id: "moving_target".into(),
                name: "Target Mounted".into(),
                group_id: "tgt".into(),
                enabled: true,
                mount: MountFrame::Target,
                position_m: [0.08, 0.0, -0.05],
                aim_direction: [-0.8, 0.0, 0.6],
                optical_power_w: Tagged::assumed(1.0, None),
                wavelength_nm: 525.0,
                beam: BeamProfile::CosinePower { fwhm_deg: 60.0 },
                polarization: PolarizationState::Unpolarized,
                emitter_radius_mm: 1.5,
            },
        ];

        let p1 = Pose3::from_xyz_deg_translation(0.0, 0.0, 0.0, [0.0, 0.0, 0.25]);
        let p2 = Pose3::from_xyz_deg_translation(15.0, -10.0, 20.0, [0.05, -0.03, 0.35]);

        let r1 = resolve_world_sources(&s.lighting, &s.rig.world_se3_rig, &s.rig.cameras, &p1);
        let r2 = resolve_world_sources(&s.lighting, &s.rig.world_se3_rig, &s.rig.cameras, &p2);

        assert_eq!(r1[0].position_world_m, r2[0].position_world_m);
        assert_eq!(r1[0].aim_world, r2[0].aim_world);
        assert_ne!(r1[1].position_world_m, r2[1].position_world_m);
    }

    #[test]
    fn scheimpflug_matches_opencv_and_project_unproject_roundtrip() {
        let tau_x = 0.04;
        let tau_y = 14.83_f64.to_radians();
        let h = SensorTilt::tilt_projection_matrix(tau_x, tau_y);

        // Independent OpenCV reference
        let rx = *Rotation3::from_axis_angle(&Vector3::x_axis(), -tau_x).matrix();
        let ry = *Rotation3::from_axis_angle(&Vector3::y_axis(), -tau_y).matrix();
        let r = ry * rx;
        let proj_z = Matrix3::new(
            r[(2, 2)],
            0.0,
            -r[(0, 2)],
            0.0,
            r[(2, 2)],
            -r[(1, 2)],
            0.0,
            0.0,
            1.0,
        );
        let h_ref = proj_z * r;
        assert!((h - h_ref).norm() < 1e-13);

        let mut cam = imx287_with_8mm_smount("c", "c");
        cam.sensor_tilt = SensorTilt::Scheimpflug {
            tilt_x: tau_x,
            tilt_y: tau_y,
        };
        cam.distortion = DistortionModel::BrownConrady5 {
            k1: -0.12,
            k2: 0.05,
            k3: -0.01,
            p1: 0.001,
            p2: -0.002,
            iters: 15,
        };

        let rig_pose = Pose3::identity();
        let p_world = [0.015, -0.012, 0.125];
        let uv = cam.project_world(p_world, &rig_pose).expect("visible");
        let (o, dir) = cam
            .unproject_pixel_world_ray(uv[0], uv[1], &rig_pose)
            .expect("unproject");
        let t = (p_world[2] - o[2]) / dir[2];
        let rec = [o[0] + t * dir[0], o[1] + t * dir[1], o[2] + t * dir[2]];
        let err = ((rec[0] - p_world[0]).powi(2) + (rec[1] - p_world[1]).powi(2)).sqrt();
        assert!(err < 1e-10, "roundtrip 3D error too high: {err}");

        // Distortion roundtrip
        let n = Point2::new(0.18, -0.11);
        let d = cam.distortion.distort(n);
        let n_rec = cam.distortion.undistort(d);
        assert!((n.x - n_rec.x).hypot(n.y - n_rec.y) < 1e-12);
    }

    #[test]
    fn importer_handles_rig_and_planar_exports_and_presets_roundtrip() {
        let rig_json = r#"{
            "schema_version": 1,
            "kind": "rig_extrinsics",
            "cameras": [
                {
                    "projection": { "type": "pinhole" },
                    "distortion": { "type": "brown_conrady5", "k1": -0.1, "k2": 0.02, "k3": 0.0, "p1": 0.0, "p2": 0.0, "iters": 12 },
                    "sensor": { "type": "scheimpflug", "tilt_x": 0.0, "tilt_y": 0.2588 },
                    "intrinsics": { "fx": 1245.0, "fy": 1246.0, "cx": 360.0, "cy": 270.0 }
                }
            ],
            "cam_se3_rig": [
                { "rotation": [0.0, 0.0, 0.0, 1.0], "translation": [0.0, 0.0, 0.0] }
            ],
            "rig_se3_target": [
                { "rotation": [0.0, 0.0, 0.0, 1.0], "translation": [0.0, 0.0, 0.125] }
            ]
        }"#;
        let imported = import_vision_calibration_json(rig_json, SensorTemplate::Imx287).unwrap();
        assert_eq!(imported.rig.cameras.len(), 1);
        assert_eq!(imported.poses.len(), 1);
        match imported.rig.cameras[0].sensor_tilt {
            SensorTilt::Scheimpflug { tilt_x, tilt_y } => {
                assert!((tilt_x - 0.0).abs() < 1e-12);
                assert!((tilt_y - 0.2588).abs() < 1e-12);
            }
            _ => panic!("expected Scheimpflug"),
        }

        let planar_json = r#"{
            "schema_version": 1,
            "kind": "planar_intrinsics",
            "camera": {
                "projection": { "type": "pinhole" },
                "distortion": { "type": "none" },
                "sensor": { "type": "identity" },
                "intrinsics": { "fx": 14490.0, "fy": 14490.0, "cx": 1024.0, "cy": 768.0 }
            },
            "cam_se3_target": [
                { "rotation": [0.0, 0.0, 0.0, 1.0], "translation": [0.0, 0.0, 0.55] }
            ]
        }"#;
        let planar_imp =
            import_vision_calibration_json(planar_json, SensorTemplate::Imx265).unwrap();
        assert_eq!(planar_imp.rig.cameras.len(), 1);
        assert_eq!(planar_imp.poses.len(), 1);

        for summary in list_presets() {
            let scene = get_preset(&summary.id).unwrap();
            let json = serde_json::to_string(&scene).unwrap();
            let round: SceneConfig = serde_json::from_str(&json).unwrap();
            assert_eq!(scene.name, round.name);
            assert_eq!(scene.rig.cameras.len(), round.rig.cameras.len());
            assert_eq!(scene.lighting.sources.len(), round.lighting.sources.len());
            for (a, b) in scene.lighting.sources.iter().zip(&round.lighting.sources) {
                assert_eq!(a.id, b.id);
                for k in 0..3 {
                    assert!((a.position_m[k] - b.position_m[k]).abs() < 1e-14);
                    assert!((a.aim_direction[k] - b.aim_direction[k]).abs() < 1e-14);
                }
            }
            let json2 = serde_json::to_string(&round).unwrap();
            let round2: SceneConfig = serde_json::from_str(&json2).unwrap();
            assert_eq!(round, round2);
        }
    }

    #[test]
    fn synth_linear_power_and_exposure_invariance_of_active_to_ambient() {
        let mut s1 = presets::upward_eink_mono();
        s1.target.material.specular_scale = Tagged::assumed(0.0, None);
        s1.lighting.ambient.irradiance_w_m2 = Tagged::assumed(2.0, None);
        // Scale down resolution slightly for fast test execution while preserving physics.
        s1.rig.cameras[0].width_px = 180;
        s1.rig.cameras[0].height_px = 135;
        s1.rig.cameras[0].fx = 290.0;
        s1.rig.cameras[0].fy = 290.0;
        s1.rig.cameras[0].cx = 90.0;
        s1.rig.cameras[0].cy = 67.5;
        s1.rig.cameras[0].exposure_ms = 0.5;

        let compiled = s1.target.pattern.compile().unwrap();
        let opts = RenderOptions {
            supersample: 1,
            add_noise: false,
            seed: 1,
            apply_psf: false,
            apply_cover_parallax: false,
        };

        // 1) Baseline
        let img1 = render_camera_image(&s1, &compiled, &s1.rig.cameras[0], &s1.active_pose, &opts)
            .unwrap();
        // 2) Double optical power (no ambient change) -> active/ambient doubles
        let mut s2 = s1.clone();
        for src in &mut s2.lighting.sources {
            src.optical_power_w.value *= 2.0;
        }
        let img2 = render_camera_image(&s2, &compiled, &s2.rig.cameras[0], &s2.active_pose, &opts)
            .unwrap();
        assert!(
            (img2.metrics.active_to_ambient_ratio / img1.metrics.active_to_ambient_ratio - 2.0)
                .abs()
                < 1e-3
        );

        // 3) Double exposure only -> both active and ambient scale by 2x -> ratio stays invariant!
        let mut s3 = s1.clone();
        s3.rig.cameras[0].exposure_ms *= 2.0;
        let img3 = render_camera_image(&s3, &compiled, &s3.rig.cameras[0], &s3.active_pose, &opts)
            .unwrap();
        assert!(
            (img3.metrics.active_to_ambient_ratio - img1.metrics.active_to_ambient_ratio).abs()
                < 1e-4
        );
        assert!(img3.metrics.usable_signal_dn > img1.metrics.usable_signal_dn * 1.9);
    }

    #[test]
    fn cross_polarization_reduces_glare_and_high_exposure_triggers_saturation() {
        // Place a single LED near the mirror reflection angle of the camera on a glossy target.
        let mut s_unpol = presets::upward_eink_mono();
        s_unpol.target.material = TargetMaterial::glossy_glass_display_default();
        s_unpol.rig.cameras[0].width_px = 180;
        s_unpol.rig.cameras[0].height_px = 135;
        s_unpol.rig.cameras[0].fx = 290.0;
        s_unpol.rig.cameras[0].fy = 290.0;
        s_unpol.rig.cameras[0].cx = 90.0;
        s_unpol.rig.cameras[0].cy = 67.5;
        s_unpol.lighting.ambient.irradiance_w_m2 = Tagged::assumed(0.0, None);
        s_unpol.lighting.sources = vec![LightSource {
            id: "glare_led".into(),
            name: "Glare LED".into(),
            group_id: "g".into(),
            enabled: true,
            mount: MountFrame::World,
            position_m: [0.0, 0.0, 0.02],
            aim_direction: [0.0, 0.0, 1.0],
            optical_power_w: Tagged::assumed(3.0, None),
            wavelength_nm: 525.0,
            beam: BeamProfile::CosinePower { fwhm_deg: 40.0 },
            polarization: PolarizationState::Unpolarized,
            emitter_radius_mm: 1.5,
        }];

        let compiled = s_unpol.target.pattern.compile().unwrap();
        let opts = RenderOptions {
            supersample: 1,
            add_noise: false,
            seed: 1,
            apply_psf: false,
            apply_cover_parallax: false,
        };
        let img_unpol = render_camera_image(
            &s_unpol,
            &compiled,
            &s_unpol.rig.cameras[0],
            &s_unpol.active_pose,
            &opts,
        )
        .unwrap();

        let mut s_xpol = s_unpol.clone();
        s_xpol.lighting.sources[0].polarization = PolarizationState::LinearVertical;
        s_xpol.rig.cameras[0].polarizer = PolarizationState::LinearHorizontal;
        let img_xpol = render_camera_image(
            &s_xpol,
            &compiled,
            &s_xpol.rig.cameras[0],
            &s_xpol.active_pose,
            &opts,
        )
        .unwrap();

        assert!(
            img_xpol.metrics.mean_glare_fraction < img_unpol.metrics.mean_glare_fraction * 0.4,
            "expected cross-pol glare ({}) << unpol glare ({})",
            img_xpol.metrics.mean_glare_fraction,
            img_unpol.metrics.mean_glare_fraction
        );
        assert!(
            img_xpol.metrics.p95_glare_fraction < img_unpol.metrics.p95_glare_fraction * 0.25,
            "expected cross-pol p95 glare ({}) << unpol p95 glare ({})",
            img_xpol.metrics.p95_glare_fraction,
            img_unpol.metrics.p95_glare_fraction
        );

        // Extreme exposure saturates the sensor
        let mut s_sat = s_unpol;
        s_sat.rig.cameras[0].exposure_ms = 250.0;
        let img_sat = render_camera_image(
            &s_sat,
            &compiled,
            &s_sat.rig.cameras[0],
            &s_sat.active_pose,
            &opts,
        )
        .unwrap();
        assert!(img_sat.metrics.saturated_fraction > 0.2);
    }

    #[test]
    fn multi_camera_sweep_and_ab_comparison_work_consistently() {
        let mut base = presets::tricam_compact_rig();
        for cam in &mut base.rig.cameras {
            cam.width_px = 120;
            cam.height_px = 90;
            cam.fx = 190.0;
            cam.fy = 190.0;
            cam.cx = 60.0;
            cam.cy = 45.0;
        }
        base.pose_sweep = PoseSweepConfig::Grid {
            x_m: SweepAxis::fixed(0.0),
            y_m: SweepAxis::fixed(0.0),
            z_m: SweepAxis {
                min: 0.20,
                max: 0.28,
                steps: 2,
            },
            rx_deg: SweepAxis {
                min: -12.0,
                max: 12.0,
                steps: 2,
            },
            ry_deg: SweepAxis::fixed(0.0),
            rz_deg: SweepAxis::fixed(0.0),
        };

        let mut cand = base.clone();
        // Candidate keeps exact same total optical power (4.2 W) but uses 4-quadrant layout
        cand.lighting.sources = generate_layout(&LayoutGeneratorParams {
            kind: LayoutKind::FourQuadrant,
            count: 12,
            radius_or_spacing_m: 0.12,
            bar_length_m: 0.12,
            z_m: 0.02,
            aim_point_m: [0.0, 0.0, 0.25],
            total_optical_power_w: 4.2,
            wavelength_nm: 405.0,
            fwhm_deg: 65.0,
            mount: MountFrame::Rig,
            polarization: PolarizationState::Unpolarized,
            ..LayoutGeneratorParams::default()
        });

        let opts = RenderOptions {
            supersample: 1,
            add_noise: false,
            seed: 7,
            apply_psf: false,
            apply_cover_parallax: false,
        };
        let cmp = compare_layouts(&base, &cand, 15, 15, &opts).unwrap();
        assert_eq!(cmp.baseline.poses.len(), 4);
        assert_eq!(cmp.candidate.poses.len(), 4);
        assert_eq!(cmp.baseline.poses[0].cameras.len(), 3);
        assert!(cmp.deltas.power_matched);
        let csv = sweep_to_csv(&cmp.baseline);
        assert_eq!(csv.lines().count(), 1 + 4 * 3);
    }

    #[test]
    fn fresnel_layered_brdf_parallax_and_material_presets_behave_physically() {
        // 1. Dielectric Fresnel (etendue-radiometry's) at normal incidence and Brewster angle
        use etendue_radiometry::{fresnel_conductor_sp, fresnel_reflectance_sp};
        let n: f64 = 1.5;
        let [rs0, rp0] = fresnel_reflectance_sp(1.0, n);
        let expected0 = ((n - 1.0) / (n + 1.0)).powi(2);
        assert!((rs0 - expected0).abs() < 1e-12);
        assert!((rp0 - expected0).abs() < 1e-12);

        let brewster = n.atan();
        let [_rs_b, rp_b] = fresnel_reflectance_sp(brewster.cos(), n);
        assert!(
            rp_b < 1e-12,
            "Rp at Brewster angle should vanish, got {rp_b}"
        );

        // 2. Conductor Fresnel has much higher reflectance than glass at normal incidence
        let [rs_m, rp_m] = fresnel_conductor_sp(1.0, 1.35, 6.2);
        assert!(rs_m > 0.85 && rp_m > 0.85);

        // 3. Six built-in material presets serialize cleanly and produce valid goniometer reports
        let presets = list_material_presets();
        assert_eq!(presets.len(), 6);
        for p in &presets {
            let report = p.material.evaluate_goniometer(&BrdfEvalRequest {
                material: p.material.clone(),
                incident_deg: 30.0,
                view_deg: -30.0,
                wavelength_nm: 525.0,
                source_pol: PolarizationState::Unpolarized,
                camera_pol: PolarizationState::Unpolarized,
            });
            assert_eq!(report.angular_slice.len(), 85);
            assert_eq!(
                report.polar_grid.diffuse_values.len(),
                report.polar_grid.n_theta * report.polar_grid.n_phi
            );
            assert_eq!(report.polarization_comparison.len(), 3);
            // Cross-pol should reduce glare fraction compared to unpolarized at the specular angle
            let unpol = &report.polarization_comparison[0];
            let xpol = &report.polarization_comparison[2];
            assert!(xpol.specular < unpol.specular);
        }

        // 4. Layered cover parallax is 0 at normal incidence and positive at 30 deg
        let eink = get_material_preset("eink_satin").unwrap();
        assert!(eink.cover_parallax_shift_um(0.0).abs() < 1e-12);
        assert!(eink.cover_parallax_shift_um(30.0_f64.to_radians()) > 100.0);
        let paper = get_material_preset("matte_paper").unwrap();
        assert_eq!(paper.cover_parallax_shift_um(30.0_f64.to_radians()), 0.0);
    }

    #[test]
    fn group_optimizer_improves_tilted_uniformity_and_auto_expose_hits_target() {
        // Tilted target under 4-quadrant lighting creates asymmetry that group scaling reduces
        let mut s = presets::upward_eink_mono();
        let tilted = Pose3::from_xyz_deg_translation(22.0, -14.0, 0.0, [0.02, -0.01, 0.28]);
        let opt = optimize_group_scales(&s, &tilted, 24, 24, true);
        assert!(opt.group_scales.len() >= 2);
        assert!(
            opt.after.cv < opt.before.cv,
            "expected optimized CV ({}) < before CV ({})",
            opt.after.cv,
            opt.before.cv
        );
        assert!(
            (opt.total_power_w - s.lighting.total_optical_power_w()).abs() < 0.05,
            "preserve_total_power should hold: {} vs {}",
            opt.total_power_w,
            s.lighting.total_optical_power_w()
        );

        // Auto-exposure brings mean white DN near 70% of 12-bit dynamic range
        s.rig.cameras[0].width_px = 120;
        s.rig.cameras[0].height_px = 90;
        s.rig.cameras[0].fx = 190.0;
        s.rig.cameras[0].fy = 190.0;
        s.rig.cameras[0].cx = 60.0;
        s.rig.cameras[0].cy = 45.0;
        s.rig.cameras[0].exposure_ms = 0.2;
        let auto = suggest_camera_exposure(&s, &s.rig.cameras[0], &s.active_pose, 0.70).unwrap();
        assert!(auto.filter_pass_warning.is_none());
        assert!(
            (auto.predicted_white_dn - auto.target_white_dn).abs() < auto.target_white_dn * 0.15,
            "predicted {} vs target {}",
            auto.predicted_white_dn,
            auto.target_white_dn
        );

        // Mismatched filter triggers explicit warning
        let mut mismatch = presets::tricam_compact_rig();
        mismatch.rig.cameras[0].width_px = 120;
        mismatch.rig.cameras[0].height_px = 90;
        mismatch.rig.cameras[0].fx = 190.0;
        mismatch.rig.cameras[0].fy = 190.0;
        mismatch.rig.cameras[0].cx = 60.0;
        mismatch.rig.cameras[0].cy = 45.0;
        for src in &mut mismatch.lighting.sources {
            src.wavelength_nm = 525.0;
        }
        let warn_res = suggest_camera_exposure(
            &mismatch,
            &mismatch.rig.cameras[0],
            &mismatch.active_pose,
            0.70,
        )
        .unwrap();
        assert!(warn_res.filter_pass_warning.is_some());
    }

    #[test]
    fn thin_lens_dof_diffraction_scheimpflug_posf_and_finite_led_physics() {
        let mut cam = crate::camera::imx265_with_50mm_cmount("c", "50mm");
        cam.focus_distance_m = 0.50;
        cam.f_number.value = 2.0;

        // 1. Exact zero CoC at focus plane on axis
        let coc_at_focus = cam
            .blur_model()
            .unwrap()
            .coc_px(&Point3::new(0.0, 0.0, 0.50));
        assert!(
            coc_at_focus < 1e-12,
            "CoC at focus plane must be 0, got {coc_at_focus}"
        );

        // 2. Stopping down f/2 -> f/8 quarters CoC and quadruples diffraction sigma
        let off_focus = Point3::new(0.0, 0.0, 0.54);
        let f2 = cam.blur_model().unwrap();
        let (coc_f2, diff_f2) = (f2.coc_px(&off_focus), f2.airy_sigma_px(525.0));
        cam.f_number.value = 8.0;
        let f8 = cam.blur_model().unwrap();
        let (coc_f8, diff_f8) = (f8.coc_px(&off_focus), f8.airy_sigma_px(525.0));
        assert!(coc_f2 > 1.0);
        assert!((coc_f8 - coc_f2 * 0.25).abs() < 1e-9);
        assert!((diff_f8 - diff_f2 * 4.0).abs() < 1e-12);

        // 3. Scheimpflug Plane of Sharp Focus: an off-axis point on PoSF has zero CoC,
        // while a point at constant z = s0 off-axis is out of focus.
        let mut scam = imx287_with_8mm_smount("s", "Scheimpflug");
        scam.focus_distance_m = 0.20;
        scam.sensor_tilt = SensorTilt::Scheimpflug {
            tilt_x: 0.0,
            tilt_y: 10.0_f64.to_radians(),
        };
        let smodel = scam.blur_model().unwrap();
        let posf = smodel.plane_of_best_focus_cam().unwrap();
        let (center, norm_arr, tilt_deg) = (posf.point, posf.normal, posf.tilt_deg);
        assert!(tilt_deg > 45.0, "expected steep PoSF tilt, got {tilt_deg}");
        let n_posf = Vector3::from(norm_arr);
        let c_posf = Vector3::from(center);
        let xn = 0.15;
        let yn = -0.05;
        // Ray lambda * [xn, yn, 1] intersects PoSF where (lambda * ray) . n == c . n
        let ray = Vector3::new(xn, yn, 1.0);
        let z_on_posf = c_posf.dot(&n_posf) / ray.dot(&n_posf);
        let coc_on_posf = smodel.coc_px(&Point3::from(ray * z_on_posf));
        assert!(
            coc_on_posf < 1e-9,
            "CoC on Scheimpflug PoSF must vanish, got {coc_on_posf}"
        );
        let coc_flat = smodel.coc_px(&Point3::from(ray * scam.focus_distance_m));
        assert!(
            coc_flat > 0.5,
            "Off-axis point at z=s0 should be defocused under Scheimpflug tilt, got {coc_flat}"
        );

        // 4. Finite LED emitter radius softens specular peak while preserving diffuse BRDF
        let mat = TargetMaterial::glossy_glass_display_default();
        let n = Vector3::z();
        let wi = Vector3::new(0.2, 0.0, 0.98).normalize();
        let wo = Vector3::new(-0.2, 0.0, 0.98).normalize();
        let pt = mat.evaluate_brdf_with_source_angle(
            1.0,
            n,
            wi,
            wo,
            525.0,
            PolarizationState::Unpolarized,
            PolarizationState::Unpolarized,
            0.0,
        );
        let wide = mat.evaluate_brdf_with_source_angle(
            1.0,
            n,
            wi,
            wo,
            525.0,
            PolarizationState::Unpolarized,
            PolarizationState::Unpolarized,
            8.0_f64.to_radians(),
        );
        assert!((pt.diffuse_sr_inv - wide.diffuse_sr_inv).abs() < 1e-12);
        assert!(
            wide.specular_sr_inv < pt.specular_sr_inv,
            "finite source should broaden & lower specular peak: {} vs {}",
            wide.specular_sr_inv,
            pt.specular_sr_inv
        );
    }

    #[test]
    fn cover_glass_refraction_shifts_oblique_pattern() {
        let mut scene = presets::upward_eink_mono();
        scene.target.material = TargetMaterial::e_ink_reflective_default();
        scene.rig.cameras[0].width_px = 180;
        scene.rig.cameras[0].height_px = 135;
        scene.rig.cameras[0].fx = 290.0;
        scene.rig.cameras[0].fy = 290.0;
        scene.rig.cameras[0].cx = 90.0;
        scene.rig.cameras[0].cy = 67.5;
        // Steep oblique tilt to induce strong refraction parallax through the 0.8 mm cover glass
        let pose = Pose3::from_xyz_deg_translation(35.0, 0.0, 0.0, [0.0, 0.0, 0.25]);
        let compiled = scene.target.pattern.compile().unwrap();

        let opts_no = RenderOptions {
            supersample: 1,
            add_noise: false,
            seed: 1,
            apply_psf: false,
            apply_cover_parallax: false,
        };
        let opts_yes = RenderOptions {
            apply_cover_parallax: true,
            ..opts_no
        };
        let img_no =
            render_camera_image(&scene, &compiled, &scene.rig.cameras[0], &pose, &opts_no).unwrap();
        let img_yes =
            render_camera_image(&scene, &compiled, &scene.rig.cameras[0], &pose, &opts_yes)
                .unwrap();

        assert!(img_yes.metrics.mean_cover_parallax_px > 0.1);
        let diff_count = img_no
            .raw_dn
            .iter()
            .zip(&img_yes.raw_dn)
            .filter(|&(a, b)| (i32::from(*a) - i32::from(*b)).abs() > 10)
            .count();
        assert!(
            diff_count > 10,
            "expected oblique cover glass refraction to shift pattern edges, diff_count={diff_count}"
        );
    }

    #[test]
    fn symmetric_orientation_rx_ry_rz_preserves_ring_and_bar_symmetry() {
        // 1. Positive Ry tilts outward (+radial), negative Ry tilts inward (-radial)
        let ring_out = generate_layout(&LayoutGeneratorParams {
            kind: LayoutKind::Ring,
            count: 8,
            radius_or_spacing_m: 0.12,
            z_m: 0.02,
            aim_mode: AimMode::Axial,
            tilt_ry_deg: 30.0,
            tilt_rx_deg: 10.0,
            rotate_rz_deg: 22.5,
            ..LayoutGeneratorParams::default()
        });
        for s in &ring_out {
            let radial = Vector3::new(s.position_m[0], s.position_m[1], 0.0).normalize();
            let aim = Vector3::from(s.aim_direction);
            assert!(aim.dot(&radial) > 0.3, "expected +Ry to tilt outward");
        }

        let ring_in = generate_layout(&LayoutGeneratorParams {
            kind: LayoutKind::Ring,
            count: 8,
            radius_or_spacing_m: 0.12,
            z_m: 0.02,
            aim_mode: AimMode::Axial,
            tilt_ry_deg: -30.0,
            ..LayoutGeneratorParams::default()
        });
        for s in &ring_in {
            let radial = Vector3::new(s.position_m[0], s.position_m[1], 0.0).normalize();
            let aim = Vector3::from(s.aim_direction);
            assert!(aim.dot(&radial) < -0.3, "expected -Ry to tilt inward");
        }

        // Ring with Rx/Ry/Rz retains point-inversion irradiance symmetry
        let mut s = presets::upward_eink_mono();
        s.lighting.sources = ring_out;
        let pose = Pose3::from_xyz_deg_translation(0.0, 0.0, 0.0, [0.0, 0.0, 0.30]);
        let grid = compute_target_irradiance(&s, &pose, 15, 15);
        assert!((grid.values_w_m2[2 * 15 + 4] - grid.values_w_m2[12 * 15 + 10]).abs() < 1e-10);

        // 2. DualBars mirror symmetry under Rx + Ry
        let bars = generate_layout(&LayoutGeneratorParams {
            kind: LayoutKind::DualBars,
            count: 6,
            radius_or_spacing_m: 0.14,
            bar_length_m: 0.16,
            z_m: 0.02,
            aim_mode: AimMode::Axial,
            tilt_ry_deg: 25.0,
            tilt_rx_deg: 12.0,
            ..LayoutGeneratorParams::default()
        });
        let left_0 = &bars[0];
        let right_0 = &bars[3];
        assert!((left_0.aim_direction[0] + right_0.aim_direction[0]).abs() < 1e-12);
        assert!((left_0.aim_direction[1] + right_0.aim_direction[1]).abs() < 1e-12);
        assert!((left_0.aim_direction[2] - right_0.aim_direction[2]).abs() < 1e-12);
    }

    #[test]
    fn optical_modifiers_diffuser_reflector_and_baffle_physics() {
        let mut base = presets::upward_eink_mono();
        base.target.material = TargetMaterial::glossy_glass_display_default();
        base.rig.cameras[0].width_px = 140;
        base.rig.cameras[0].height_px = 105;
        base.rig.cameras[0].fx = 220.0;
        base.rig.cameras[0].fy = 220.0;
        base.rig.cameras[0].cx = 70.0;
        base.rig.cameras[0].cy = 52.5;
        base.lighting.ambient.irradiance_w_m2 = Tagged::assumed(0.0, None);
        // Place ring close to mirror-reflection angle so bare LEDs create glare
        let lp = LayoutGeneratorParams {
            kind: LayoutKind::Ring,
            count: 4,
            radius_or_spacing_m: 0.015,
            z_m: 0.02,
            aim_point_m: [0.0, 0.0, 0.30],
            total_optical_power_w: 3.2,
            fwhm_deg: 35.0,
            emitter_radius_mm: 1.5,
            ..LayoutGeneratorParams::default()
        };
        base.lighting.sources = generate_layout(&lp);
        base.lighting.layout_params = Some(lp.clone());

        let compiled = base.target.pattern.compile().unwrap();
        let opts = RenderOptions {
            supersample: 1,
            add_noise: false,
            seed: 1,
            apply_psf: false,
            apply_cover_parallax: false,
        };
        let img_bare = render_camera_image(
            &base,
            &compiled,
            &base.rig.cameras[0],
            &base.active_pose,
            &opts,
        )
        .unwrap();

        // 1. Diffuser conserves total transmitted power & reduces peak specular glare hotspot
        let mut diff_scene = base.clone();
        diff_scene.lighting.modifiers = vec![OpticalModifier::Diffuser {
            id: "diff_0".into(),
            enabled: true,
            mount: MountFrame::Rig,
            shape: DiffuserKind::RingPlate,
            transmission: 0.80,
            haze_fraction: 0.90,
            scatter_fwhm_deg: 100.0,
            effective_radius_mm: 24.0,
            standoff_m: 0.015,
            radius_m: 0.12,
            z_m: 0.035,
        }];
        let res_diff = resolve_world_lighting(
            &diff_scene.lighting,
            &diff_scene.rig.world_se3_rig,
            &diff_scene.rig.cameras,
            &diff_scene.active_pose,
        );
        let sum_diff_w: f64 = res_diff.sources.iter().map(|s| s.effective_power_w).sum();
        assert!((sum_diff_w - 3.2 * 0.80).abs() < 1e-9);
        let img_diff = render_camera_image(
            &diff_scene,
            &compiled,
            &diff_scene.rig.cameras[0],
            &diff_scene.active_pose,
            &opts,
        )
        .unwrap();
        let max_glare_bare = img_bare
            .glare_fraction_map
            .iter()
            .copied()
            .fold(0.0_f32, f32::max);
        let max_glare_diff = img_diff
            .glare_fraction_map
            .iter()
            .copied()
            .fold(0.0_f32, f32::max);
        assert!(
            max_glare_diff < max_glare_bare,
            "diffuser should lower peak specular glare hotspot: {max_glare_diff} vs {max_glare_bare}"
        );

        // 2. Indirect Dome reflector with LEDs aimed outward (Ry=78 deg) & block_direct_light=true
        let mut dome_scene = base.clone();
        let dome_lp = LayoutGeneratorParams {
            aim_mode: AimMode::Axial,
            tilt_ry_deg: 78.0,
            radius_or_spacing_m: 0.10,
            ..lp
        };
        dome_scene.lighting.sources = generate_layout(&dome_lp);
        dome_scene.lighting.layout_params = Some(dome_lp);
        dome_scene.lighting.modifiers = vec![OpticalModifier::Reflector {
            id: "dome_0".into(),
            enabled: true,
            mount: MountFrame::Rig,
            shape: ReflectorShape::DomeCanopy,
            radius_m: 0.165,
            z_m: 0.045,
            height_m: 0.085,
            reflectance: 0.90,
            fwhm_deg: 115.0,
            block_direct_light: true,
            patch_count: 32,
        }];
        let res_dome = resolve_world_lighting(
            &dome_scene.lighting,
            &dome_scene.rig.world_se3_rig,
            &dome_scene.rig.cameras,
            &dome_scene.active_pose,
        );
        assert!(!res_dome.sources.is_empty());
        assert!(res_dome.sources.iter().all(|s| s.is_secondary));
        let irr_dome = compute_target_irradiance(&dome_scene, &dome_scene.active_pose, 12, 12);
        assert!(irr_dome.summary.mean_w_m2 > 1.0);

        // 3. Baffle ray occlusion blocks grazing rays through cylinder wall, passes axial rays
        let baffle = ResolvedBaffle {
            id: "baf".into(),
            local_se3_world: nalgebra::Isometry3::identity(),
            z_min_m: 0.01,
            z_max_m: 0.08,
            inner_radius_m: 0.05,
            outer_radius_m: 0.06,
        };
        assert!(!ray_hits_baffle(
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(0.0, 0.0, 0.25),
            &baffle
        ));
        assert!(ray_hits_baffle(
            Point3::new(0.09, 0.0, 0.02),
            Point3::new(0.0, 0.0, 0.10),
            &baffle
        ));
    }

    #[test]
    fn tilted_sensor_dof_wedge_and_oblique_blur_behave_physically() {
        let mut cam = imx287_with_8mm_smount("c", "Tilted");
        cam.focus_distance_m = 0.20;
        let flat_cam = cam.clone();
        cam.sensor_tilt = SensorTilt::Scheimpflug {
            tilt_x: 0.0,
            tilt_y: 14.83_f64.to_radians(),
        };
        let model = cam.blur_model().unwrap();
        let ((c_near, _), (c_far, _)) = model
            .dof_wedge_planes_cam(cam.dof_model.coc_criterion_px)
            .unwrap();
        assert!(c_near[2] < cam.focus_distance_m);
        assert!(c_far[2] > cam.focus_distance_m);

        // Off the plane of best focus, an off-axis point blurs more on the tilted sensor than on
        // the flat one.
        let p = Point3::new(0.28 * 0.24, 0.0, 0.24);
        let (sx_tilt, sy_tilt) = model.point_blur(&p, 525.0).unwrap().kernel_sigmas_px();
        let flat = flat_cam
            .blur_model()
            .unwrap()
            .point_blur(&p, 525.0)
            .unwrap();
        let (sx_flat, _) = flat.kernel_sigmas_px();
        // The exact footprint on the tilted sensor is anisotropic (which axis is longer depends
        // on the point: etendue-optics' second moments, not a fixed stretch along the tilt).
        assert!(
            (sx_tilt - sy_tilt).abs() > 0.01 * sx_tilt,
            "expected an anisotropic footprint on the tilted sensor ({sx_tilt} vs {sy_tilt})"
        );
        assert!(
            sx_tilt > sx_flat,
            "expected tilted sensor off-PoSF blur ({sx_tilt}) > flat sensor blur ({sx_flat})"
        );
    }

    #[test]
    fn suite_evaluation_and_system_optimizer_improve_glare_and_loss() {
        let mono = presets::upward_eink_mono();
        let tricam = presets::tricam_compact_rig();

        // Evaluating 525 nm shared light on 405 nm bandpass tricam flags filter mismatch
        let suite_bad = evaluate_lighting_suite(&SuiteEvalRequest {
            setups: vec![
                CalibrationSetupItem {
                    id: "mono".into(),
                    name: "Mono".into(),
                    weight: 1.0,
                    enabled: true,
                    scene: mono.clone(),
                },
                CalibrationSetupItem {
                    id: "tri".into(),
                    name: "TriCam".into(),
                    weight: 1.0,
                    enabled: true,
                    scene: tricam.clone(),
                },
            ],
            shared_lighting: mono.lighting.clone(),
            auto_expose_per_device: true,
            target_white_fraction: 0.70,
            use_exact_render: false,
            thresholds: SuiteThresholds::default(),
        })
        .unwrap();
        assert_eq!(suite_bad.total_setups, 2);
        assert!(suite_bad.setups[1].filter_warning.is_some());
        assert!(!suite_bad.setups[1].passed);

        // System optimizer (Hybrid & DE) reduces glare and loss on a glossy target
        let mut glossy_scene = mono;
        glossy_scene.target.material = TargetMaterial::glossy_glass_display_default();
        let bad_lp = LayoutGeneratorParams {
            kind: LayoutKind::Ring,
            count: 8,
            radius_or_spacing_m: 0.045,
            z_m: 0.02,
            aim_point_m: [0.0, 0.0, 0.30],
            total_optical_power_w: 3.5,
            fwhm_deg: 28.0,
            ..LayoutGeneratorParams::default()
        };
        glossy_scene.lighting.sources = generate_layout(&bad_lp);
        glossy_scene.lighting.layout_params = Some(bad_lp);

        for algo in [
            OptimizerAlgorithm::HybridGlobalLocal,
            OptimizerAlgorithm::DifferentialEvolution,
        ] {
            let opt = optimize_lighting_system(&SystemOptimizationRequest {
                target: OptimizationTarget::SingleScene {
                    scene: Box::new(glossy_scene.clone()),
                    auto_expose: true,
                },
                objective: OptimizationObjective::from_preset(ObjectivePreset::MinimizeGlare),
                variables: OptimizationVariables {
                    radius_m: Some([0.04, 0.22]),
                    z_m: Some([0.0, 0.10]),
                    fwhm_deg: Some([25.0, 110.0]),
                    tilt_ry_deg: Some([-40.0, 40.0]),
                    ..OptimizationVariables::default()
                },
                algorithm: algo,
                max_evaluations: 48,
                seed: 7,
            })
            .unwrap();
            assert!(
                opt.after_loss < opt.before_loss,
                "{algo:?} should reduce loss: {} vs {}",
                opt.after_loss,
                opt.before_loss
            );
            assert!(
                opt.after_metrics.worst_glare_p95 < opt.before_metrics.worst_glare_p95,
                "{algo:?} should reduce glare: {} vs {}",
                opt.after_metrics.worst_glare_p95,
                opt.before_metrics.worst_glare_p95
            );
        }
    }

    #[test]
    fn dual_bank_shared_lighting_passes_heterogeneous_405_and_525_fleet() {
        let mut mono = presets::upward_eink_mono();
        let mut tricam = presets::tricam_compact_rig();
        mono.target.material = TargetMaterial::matte_paper_default();
        tricam.target.material = TargetMaterial::matte_paper_default();

        // Single-wavelength 525 nm triggers a filter mismatch on the 405 nm bandpass TriCam rig.
        let single_lp = LayoutGeneratorParams {
            kind: LayoutKind::Ring,
            count: 12,
            radius_or_spacing_m: 0.18,
            z_m: 0.02,
            aim_point_m: [0.0, 0.0, 0.27],
            total_optical_power_w: 4.8,
            wavelength_nm: 525.0,
            secondary_wavelength_nm: None,
            secondary_power_fraction: 0.5,
            fwhm_deg: 75.0,
            ..LayoutGeneratorParams::default()
        };
        let single_lighting = LightingLayout {
            sources: generate_layout(&single_lp),
            group_scales: BTreeMap::new(),
            ambient: AmbientConfig::default(),
            layout_params: Some(single_lp.clone()),
            modifiers: Vec::new(),
        };
        let single_suite = evaluate_lighting_suite(&SuiteEvalRequest {
            setups: vec![
                CalibrationSetupItem {
                    id: "mono".into(),
                    name: "Mono 525".into(),
                    weight: 1.0,
                    enabled: true,
                    scene: mono.clone(),
                },
                CalibrationSetupItem {
                    id: "tri".into(),
                    name: "TriCam 405 BP".into(),
                    weight: 1.0,
                    enabled: true,
                    scene: tricam.clone(),
                },
            ],
            shared_lighting: single_lighting,
            auto_expose_per_device: true,
            target_white_fraction: 0.50,
            use_exact_render: false,
            thresholds: SuiteThresholds::default(),
        })
        .unwrap();
        assert!(single_suite.setups[1].filter_warning.is_some());
        assert!(single_suite.passing_setups < 2);

        let dual_lp = LayoutGeneratorParams {
            secondary_wavelength_nm: Some(405.0),
            ..single_lp
        };
        let dual_lighting = LightingLayout {
            sources: generate_layout(&dual_lp),
            group_scales: BTreeMap::new(),
            ambient: AmbientConfig::default(),
            layout_params: Some(dual_lp),
            modifiers: Vec::new(),
        };
        assert!((dual_lighting.total_optical_power_w() - 4.8).abs() < 1e-9);

        let suite = evaluate_lighting_suite(&SuiteEvalRequest {
            setups: vec![
                CalibrationSetupItem {
                    id: "mono".into(),
                    name: "Mono 525".into(),
                    weight: 1.0,
                    enabled: true,
                    scene: mono,
                },
                CalibrationSetupItem {
                    id: "tri".into(),
                    name: "TriCam 405 BP".into(),
                    weight: 1.0,
                    enabled: true,
                    scene: tricam,
                },
            ],
            shared_lighting: dual_lighting,
            auto_expose_per_device: true,
            target_white_fraction: 0.50,
            use_exact_render: false,
            thresholds: SuiteThresholds::default(),
        })
        .unwrap();
        assert_eq!(
            suite.passing_setups, 2,
            "expected both filtered and unfiltered rigs to pass: {:?}",
            suite.setups
        );
        assert!(suite.setups.iter().all(|s| s.filter_warning.is_none()));
    }
}
