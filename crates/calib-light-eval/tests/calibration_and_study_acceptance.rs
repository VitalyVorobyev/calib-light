use std::collections::BTreeMap;

use calib_light_core::{
    AnnularStationDesign, ControlConstraints, ControlPolicy, ControlSolution, NamedPose, Pose3,
    PoseControlEntry, QuadratureSpec, RadiosityConfig, RenderOptions, RigPriority, RigStationInput,
    ShotCommand, TargetPattern, TransportBuildConfig, build_station_transport, get_preset,
    solve_station_control,
};
use calib_light_eval::{
    CalibrationObservation, CalibrationObservationBundle, CalibrationSolveConfig,
    run_calibration_roundtrip, verify_station_detectors,
};
use nalgebra::{Isometry3, Point3, Vector3};

#[test]
fn acceptance_detector_multishot_fusion_and_glare_degradation() {
    let scene = get_preset("tricam_compact_rig").expect("tricam_compact_rig");
    let rig_in = RigStationInput::from_scene("tricam", &scene, RigPriority::PrimaryHard);

    let design = AnnularStationDesign {
        quadrature: QuadratureSpec::coarse(),
        ..AnnularStationDesign::default()
    };
    let cfg = TransportBuildConfig {
        sample_grid_nx: 4,
        sample_grid_ny: 4,
        radiosity: RadiosityConfig::default(),
        ambient_w_m2: 0.25,
        ambient_wavelength_nm: 405.0,
        use_cache: false,
    };
    let pose_indices = vec![0_usize, 1];
    let transport = build_station_transport(&design, None, &[(&rig_in, &pose_indices)], &cfg);
    let constraints = ControlConstraints {
        min_diffuse_well_fraction: 0.12,
        min_michelson_contrast: 0.30,
        max_glare_ratio_gamma: 0.40,
        max_well_fraction: 0.90,
        max_optical_power_w: 36.0,
        max_electrical_power_w: 110.0,
        exposure_bounds_ms: [0.3, 35.0],
        power_penalty_lambda: 0.002,
        pwm_bits: Some(10),
    };

    let sol_static = solve_station_control(
        &design,
        &transport.linear_model,
        &ControlPolicy::Static,
        &constraints,
        &[0],
        &[1],
        false,
    )
    .expect("solve static");

    let render_opts = RenderOptions {
        supersample: 1,
        add_noise: true,
        seed: 42,
        apply_psf: true,
        apply_cover_parallax: false,
    };

    // 1. Clean baffled RingGrid verification across 2 poses & 3 cameras with 2 noise trials
    let rep_clean = verify_station_detectors(
        &rig_in,
        &design,
        &transport,
        &sol_static,
        &[0, 1],
        &render_opts,
        2,
    )
    .expect("verify ringgrid clean");
    assert!(
        rep_clean.overall_completeness > 0.65,
        "Expected high RingGrid completeness under clean lighting, got {}",
        rep_clean.overall_completeness
    );
    assert!(
        rep_clean.overall_rms_error_px < 0.60,
        "Expected sub-pixel RingGrid RMS under clean lighting, got {} px",
        rep_clean.overall_rms_error_px
    );
    assert!(
        rep_clean.worst_contrast > 0.20,
        "Expected good target contrast, got {}",
        rep_clean.worst_contrast
    );
    assert!(
        !rep_clean.feature_stability.is_empty(),
        "Expected 2-trial feature stability stats"
    );

    // 2. Deliberately overexposed / glare-saturated command causes measurable clipped-ROI loss,
    //    and pairing it with a crisp normal shot in MultiShot fusion recovers completeness!
    let n_ch = transport.linear_model.n_channels();
    let overexposed_sol = ControlSolution {
        policy: ControlPolicy::Static,
        feasible: false,
        quantized_feasible: false,
        channel_ids: transport.linear_model.channel_ids.clone(),
        per_pose_commands: vec![PoseControlEntry {
            pose_id: rig_in.poses[0].name.clone(),
            pose_index: 0,
            shots: vec![ShotCommand {
                shot_index: 0,
                exposure_ms: 420.0, // massive overexposure causing saturation
                continuous_drives: vec![1.0; n_ch],
                quantized_drives: vec![1.0; n_ch],
                pwm_counts: vec![1023; n_ch],
                optical_power_w: 16.0,
                electrical_power_w: 45.0,
            }],
            row_shot_assignments: BTreeMap::new(),
        }],
        train_validation: sol_static.train_validation.clone(),
        heldout_validation: sol_static.heldout_validation.clone(),
        adaptive_lookup_max_glare_ratio: None,
        solve_time_ms: 0,
    };
    let rep_sat = verify_station_detectors(
        &rig_in,
        &design,
        &transport,
        &overexposed_sol,
        &[0],
        &render_opts,
        1,
    )
    .expect("verify saturated");
    assert!(
        rep_sat.total_clipped_rois > 0
            || rep_sat.overall_completeness < rep_clean.overall_completeness,
        "Overexposed shot must exhibit clipped ROIs or degraded completeness (clipped={}, compl={})",
        rep_sat.total_clipped_rois,
        rep_sat.overall_completeness
    );

    let base_shot = sol_static.per_pose_commands[0].shots[0].clone();
    let multishot_sol = ControlSolution {
        policy: ControlPolicy::MultiShot {
            max_shots: 2,
            max_sequence_energy_j: 5.0,
            max_sequence_time_ms: 500.0,
            settle_time_ms: 1.0,
        },
        feasible: true,
        quantized_feasible: true,
        channel_ids: transport.linear_model.channel_ids.clone(),
        per_pose_commands: vec![PoseControlEntry {
            pose_id: rig_in.poses[0].name.clone(),
            pose_index: 0,
            shots: vec![
                ShotCommand {
                    shot_index: 0,
                    exposure_ms: 420.0,
                    continuous_drives: vec![1.0; n_ch],
                    quantized_drives: vec![1.0; n_ch],
                    pwm_counts: vec![1023; n_ch],
                    optical_power_w: 16.0,
                    electrical_power_w: 45.0,
                },
                ShotCommand {
                    shot_index: 1,
                    exposure_ms: base_shot.exposure_ms,
                    continuous_drives: base_shot.continuous_drives.clone(),
                    quantized_drives: base_shot.quantized_drives.clone(),
                    pwm_counts: base_shot.pwm_counts.clone(),
                    optical_power_w: base_shot.optical_power_w,
                    electrical_power_w: base_shot.electrical_power_w,
                },
            ],
            row_shot_assignments: BTreeMap::new(),
        }],
        train_validation: sol_static.train_validation.clone(),
        heldout_validation: sol_static.heldout_validation.clone(),
        adaptive_lookup_max_glare_ratio: None,
        solve_time_ms: 0,
    };
    let rep_fused = verify_station_detectors(
        &rig_in,
        &design,
        &transport,
        &multishot_sol,
        &[0],
        &render_opts,
        1,
    )
    .expect("verify multi-shot fusion");
    assert!(
        rep_fused.overall_completeness >= rep_sat.overall_completeness
            && rep_fused.overall_completeness > 0.65,
        "Multi-shot fusion must discard clipped saturation from shot 0 and recover shot 1 features ({} vs sat {})",
        rep_fused.overall_completeness,
        rep_sat.overall_completeness
    );

    // 3. PuzzleBoard target verification on centered pose matching FOV & square-count requirements
    let mut pb_rig = rig_in.clone();
    pb_rig.target.pattern = TargetPattern::PuzzleBoard {
        rows: 10,
        cols: 10,
        cell_size_m: 0.006,
        origin_row: 0,
        origin_col: 0,
        dot_diameter_rel: 1.0 / 3.0,
    };
    pb_rig.target.width_m = 0.080;
    pb_rig.target.height_m = 0.080;
    pb_rig.poses = vec![NamedPose {
        name: "pb_center".into(),
        pose: Pose3::from_xyz_deg_translation(0.0, 0.0, 0.0, [0.0, 0.0, 0.25]),
    }];
    let tr_pb = build_station_transport(&design, None, &[(&pb_rig, &[0])], &cfg);
    let sol_pb = solve_station_control(
        &design,
        &tr_pb.linear_model,
        &ControlPolicy::Static,
        &constraints,
        &[0],
        &[0],
        false,
    )
    .expect("solve static pb");
    let rep_pb = verify_station_detectors(&pb_rig, &design, &tr_pb, &sol_pb, &[0], &render_opts, 1)
        .expect("verify puzzleboard");
    assert!(
        rep_pb.overall_completeness > 0.50,
        "Expected PuzzleBoard completeness > 0.50, got {}",
        rep_pb.overall_completeness
    );
}

#[test]
fn acceptance_calibration_roundtrip_noiseless_and_bias_detection() {
    let scene = get_preset("tricam_compact_rig").expect("tricam");
    let compiled = scene.target.pattern.compile().expect("compile pattern");
    let gt_rig = &scene.rig;

    // Generate 5 well-conditioned diverse target poses in front of tricam
    let pose_specs = [
        ("p0_center", [0.0, 0.0, 0.24], [0.05, -0.04, 0.02]),
        ("p1_tilt_x", [-0.015, 0.01, 0.25], [0.32, 0.05, -0.10]),
        ("p2_tilt_y", [0.018, -0.012, 0.26], [-0.06, -0.34, 0.14]),
        ("p3_near_rot", [-0.01, -0.015, 0.22], [0.22, 0.24, 0.38]),
        ("p4_heldout", [0.012, 0.014, 0.27], [-0.26, 0.22, -0.25]),
    ];
    let gt_poses: Vec<NamedPose> = pose_specs
        .iter()
        .map(|(name, t, r)| {
            let iso = Isometry3::new(
                Vector3::new(t[0], t[1], t[2]),
                Vector3::new(r[0], r[1], r[2]),
            );
            NamedPose {
                name: (*name).into(),
                pose: Pose3::from_isometry(&iso),
            }
        })
        .collect();

    let mut clean_obs = Vec::new();
    let mut biased_obs = Vec::new();
    for (p_idx, np) in gt_poses.iter().enumerate() {
        let p_iso = np.pose.to_isometry();
        for cam in &gt_rig.cameras {
            for feat in compiled.ground_truth_features() {
                let p_w = p_iso.transform_point(&Point3::from(feat.position_target_m));
                if let Some([u, v]) =
                    cam.project_world([p_w.x, p_w.y, p_w.z], &gt_rig.rig_se3_world)
                    && u >= 4.0
                    && v >= 4.0
                    && u <= f64::from(cam.width_px) - 4.0
                    && v <= f64::from(cam.height_px) - 4.0
                {
                    clean_obs.push(CalibrationObservation {
                        feature_id: feat.id.clone(),
                        pose_id: np.name.clone(),
                        pose_index: p_idx,
                        camera_id: cam.id.clone(),
                        position_target_m: feat.position_target_m,
                        detected_uv: [u, v],
                        gt_uv: [u, v],
                        sigma_px: 0.05,
                    });

                    // Inject deliberate 0.15 px radial bias outward from image center on training poses
                    let (bu, bv) = if p_idx < 4 {
                        let dx = u - cam.cx;
                        let dy = v - cam.cy;
                        let norm = (dx * dx + dy * dy).sqrt().max(1.0);
                        (u + 0.15 * (dx / norm), v + 0.15 * (dy / norm))
                    } else {
                        (u, v)
                    };
                    biased_obs.push(CalibrationObservation {
                        feature_id: feat.id.clone(),
                        pose_id: np.name.clone(),
                        pose_index: p_idx,
                        camera_id: cam.id.clone(),
                        position_target_m: feat.position_target_m,
                        detected_uv: [bu, bv],
                        gt_uv: [u, v],
                        sigma_px: 0.05,
                    });
                }
            }
        }
    }

    let clean_bundle = CalibrationObservationBundle {
        rig_id: "tricam".into(),
        frame_convention: "opencv_camera_target_neg_z".into(),
        target_normal_local: [0.0, 0.0, -1.0],
        observations: clean_obs,
    };
    let biased_bundle = CalibrationObservationBundle {
        rig_id: "tricam".into(),
        frame_convention: "opencv_camera_target_neg_z".into(),
        target_normal_local: [0.0, 0.0, -1.0],
        observations: biased_obs,
    };

    let solve_cfg = CalibrationSolveConfig {
        fit_intrinsics: true,
        fit_distortion: true,
        fit_k3: false,
        fit_scheimpflug: false,
        fit_extrinsics: true,
        max_iters: 30,
        init_perturb_scale: 0.015,
    };

    let rep_clean = run_calibration_roundtrip(
        &clean_bundle,
        gt_rig,
        &gt_poses,
        &[0, 1, 2, 3],
        &[4],
        &solve_cfg,
    )
    .expect("clean roundtrip");
    assert!(
        rep_clean.converged,
        "Clean calibration roundtrip must converge"
    );
    assert!(
        rep_clean.heldout_reproj_rms_px < 0.03,
        "Expected noiseless heldout reproj RMS < 0.03 px, got {}",
        rep_clean.heldout_reproj_rms_px
    );
    assert!(
        rep_clean.max_focal_err_px < 0.5 && rep_clean.max_rel_trans_err_mm < 0.3,
        "Expected tight GT parameter recovery, got df={:.3} px, dt={:.3} mm",
        rep_clean.max_focal_err_px,
        rep_clean.max_rel_trans_err_mm
    );

    let rep_biased = run_calibration_roundtrip(
        &biased_bundle,
        gt_rig,
        &gt_poses,
        &[0, 1, 2, 3],
        &[4],
        &solve_cfg,
    )
    .expect("biased roundtrip");
    assert!(
        rep_biased.heldout_reproj_rms_px > rep_clean.heldout_reproj_rms_px + 0.04,
        "Deliberate 0.15 px bias must visibly elevate heldout reproj RMS ({:.4} vs clean {:.4})",
        rep_biased.heldout_reproj_rms_px,
        rep_clean.heldout_reproj_rms_px
    );
    assert!(
        rep_biased.max_focal_err_px > rep_clean.max_focal_err_px + 0.05
            || rep_biased.max_distortion_field_rms_px
                > rep_clean.max_distortion_field_rms_px + 0.05,
        "Deliberate 0.15 px radial bias must drift intrinsics/distortion vs clean baseline"
    );
}
