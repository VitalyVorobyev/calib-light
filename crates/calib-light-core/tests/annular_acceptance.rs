use calib_light_core::{
    AnnularStationDesign, CameraRig, CandidateFamilyKind, ControlConstraints, ControlPolicy,
    NamedPose, Pose3, PoseSweepConfig, QuadratureSpec, RadiosityConfig, ReflectorMaterial,
    RigPriority, RigStationInput, SceneConfig, SegmentClass, StationEnvelopeConstraints,
    StationOptimizationRequest, ToolEnvelopeSpec, TransportBuildConfig, VolumeFieldSpec,
    build_hardware_replay_table, build_pose_occluders, build_station_transport,
    combine_station_envelopes, derive_rig_work_volume, evaluate_quadrature_convergence,
    evaluate_station_visibility_diagnostics, evaluate_surface_electrons_with_occluders,
    evaluate_volume_illumination_field, get_preset, optimize_annular_station, quantize_drives,
    query_disk_sampled_visibility, query_segment_visibility, render_volume_illustration_png,
    render_volume_illustration_svg, reverse_mirror_direction, solve_station_control,
    stratify_calibration_poses,
};
use nalgebra::{Isometry3, Point3, Vector3};

fn make_primary_and_secondary_inputs() -> (Vec<RigStationInput>, StationEnvelopeConstraints) {
    let tricam = get_preset("tricam_compact_rig").expect("tricam_compact_rig preset");
    let hexcam = get_preset("scheimpflug_hex_rig").expect("scheimpflug_hex_rig preset");
    let stereo = get_preset("stereo_highres_cmount").expect("stereo_highres_cmount preset");

    let inputs = vec![
        RigStationInput::from_scene("tricam", &tricam, RigPriority::PrimaryHard),
        RigStationInput::from_scene("hexcam", &hexcam, RigPriority::PrimaryHard),
        RigStationInput::from_scene("stereo", &stereo, RigPriority::SecondarySoft),
    ];
    let env = combine_station_envelopes(&inputs, 0.006, 2.0).expect("combine_station_envelopes");
    (inputs, env)
}

#[test]
fn acceptance_coordinate_canonicalization_and_reverse_mirror_geometry() {
    // 1. Exact analytical reverse-mirror direction check:
    // Surface at (0, 0, Z), tilted around X by alpha, viewed from camera pupil (0, 0, 0) along -Z:
    // n = (0, sin(alpha), -cos(alpha)), v = (0, 0, -1).dot? Wait: to_pupil = (0, 0, -Z) -> v = (0, 0, -1).
    // l_s = 2 * dot(n, v) * n - v makes angle 2 * alpha with v!
    let alpha_deg = 17.5_f64;
    let alpha = alpha_deg.to_radians();
    let p = Point3::new(0.0, 0.0, 0.22);
    let n = Vector3::new(0.0, alpha.sin(), -alpha.cos()).normalize();
    let pupil = Point3::new(0.0, 0.0, 0.0);
    let (v, l_s, dist) = reverse_mirror_direction(p, n, pupil).expect("front-facing");
    assert!((dist - 0.22).abs() < 1e-9);
    let angle_with_v_deg = v.dot(&l_s).clamp(-1.0, 1.0).acos().to_degrees();
    assert!(
        (angle_with_v_deg - 2.0 * alpha_deg).abs() < 0.05,
        "Expected 2*alpha = {:.3} deg, got {:.3} deg",
        2.0 * alpha_deg,
        angle_with_v_deg
    );

    // 2. Normal parallel to (0,0,-1), off-axis surface point p=(R, 0, H) -> l_s makes angle atan(R/H) * 2
    //Wait: ray from pupil (0,0,0) to p=(R,0,H) arrives at incidence atan(R/H) to normal (0,0,-1),
    // so l_s makes angle atan(R/H) with -Z axis (since v points toward pupil: (-R, 0, -H)/d, and l_s is (+R, 0, -H)/d).
    let r = 0.08_f64;
    let h = 0.20_f64;
    let p_off = Point3::new(r, 0.0, h);
    let n_z = Vector3::new(0.0, 0.0, -1.0);
    let (_v2, l_s2, _) = reverse_mirror_direction(p_off, n_z, pupil).expect("front-facing");
    let theta_from_neg_z_deg = l_s2.dot(&n_z).clamp(-1.0, 1.0).acos().to_degrees();
    let expected_deg = (r / h).atan().to_degrees();
    assert!(
        (theta_from_neg_z_deg - expected_deg).abs() < 0.05,
        "Expected atan(R/H) = {:.3} deg, got {:.3} deg",
        expected_deg,
        theta_from_neg_z_deg
    );

    // 3. Rig canonicalization & two distinct camera entrance pupils invariance under arbitrary world SE(3)
    let tricam = get_preset("tricam_compact_rig").expect("tricam");
    let world_shift = Isometry3::new(
        Vector3::new(0.42, -0.31, 0.77),
        Vector3::new(0.28, -0.41, 0.65),
    );
    let mut tricam_rot = tricam.clone();
    tricam_rot.rig.world_se3_rig =
        Pose3::from_isometry(&(world_shift * tricam.rig.world_se3_rig.to_isometry()));
    if let PoseSweepConfig::Explicit { poses } = &mut tricam_rot.pose_sweep {
        for np in poses {
            np.pose = Pose3::from_isometry(&(world_shift * np.pose.to_isometry()));
        }
    }

    let in_a = RigStationInput::from_scene("a", &tricam, RigPriority::PrimaryHard);
    let in_b = RigStationInput::from_scene("b", &tricam_rot, RigPriority::PrimaryHard);
    let wv_a = derive_rig_work_volume(&in_a, [7, 7, 5]).expect("wv_a");
    let wv_b = derive_rig_work_volume(&in_b, [7, 7, 5]).expect("wv_b");
    assert!(
        (wv_a.ring_radius_mean_m - wv_b.ring_radius_mean_m).abs() < 1e-6
            && (wv_a.pose_stats.z_min_m - wv_b.pose_stats.z_min_m).abs() < 1e-5
            && (wv_a.pose_stats.tilt_max_deg - wv_b.pose_stats.tilt_max_deg).abs() < 1e-4,
        "Canonical work volume must be invariant under arbitrary rigid world transform"
    );

    // Distinct pupils check on canonical rig
    let p0 = wv_a.canonical_rig.cameras[0].entrance_pupil_world(&wv_a.canonical_rig.world_se3_rig);
    let p1 = wv_a.canonical_rig.cameras[1].entrance_pupil_world(&wv_a.canonical_rig.world_se3_rig);
    assert!((p1 - p0).norm() > 0.02, "Distinct camera pupils expected");

    // 4. Multi-rig envelope & deterministic pose stratification
    let (_, env) = make_primary_and_secondary_inputs();
    assert!(!env.inner_keepout_profile.is_empty());
    assert!(!env.upper_ceiling_profile.is_empty());
    let s1 = stratify_calibration_poses(&wv_a.canonical_poses, 0.25, 4, 42);
    let s2 = stratify_calibration_poses(&wv_a.canonical_poses, 0.25, 4, 42);
    assert_eq!(s1, s2);
    assert!(!s1.train_indices.is_empty());
}

#[test]
fn acceptance_5_class_visibility_endpoint_epsilon_and_baffle_leakage() {
    let scene = get_preset("tricam_compact_rig").expect("tricam");
    let design = AnnularStationDesign::default();
    let resolved = design.resolve_geometry(Some(QuadratureSpec::coarse()));
    let tool = ToolEnvelopeSpec {
        target_thickness_m: 0.012,
        wrist_radius_m: 0.036,
        wrist_height_m: 0.09,
    };

    // 1. All 5 segment classes: endpoint on surface must NOT self-occlude a valid unobstructed ray
    let occluders = build_pose_occluders(
        &design,
        &resolved,
        &scene.rig,
        &scene.active_pose,
        scene.target.width_m,
        scene.target.height_m,
        &tool,
    );
    let patch0 = &resolved.patches[0];
    let ch0 = &resolved.channels[0];
    let led_to_patch = query_segment_visibility(
        SegmentClass::LedToPatch,
        Point3::from(ch0.position_local),
        Point3::from(patch0.pos_local),
        &occluders,
    );
    assert!(
        led_to_patch.visible,
        "LED to unobstructed inner reflector patch should be visible (not self-occluded)"
    );

    let p_target_center = Point3::from(scene.active_pose.translation);
    let patch_upper = resolved.patches.last().expect("upper rim patch");
    let patch_to_target = query_segment_visibility(
        SegmentClass::PatchToTarget,
        Point3::from(patch_upper.pos_local),
        p_target_center,
        &occluders,
    );
    assert!(
        patch_to_target.visible,
        "Upper reflector patch to target center should be visible, blocked by {:?}",
        patch_to_target.blocking_occluder_id
    );

    let pupil0 = scene.rig.cameras[0].entrance_pupil_world(&scene.rig.world_se3_rig);
    let target_to_pupil = query_segment_visibility(
        SegmentClass::TargetToPupil,
        p_target_center,
        pupil0,
        &occluders,
    );
    assert!(
        target_to_pupil.visible,
        "Camera view of target center unobstructed"
    );

    let disk_vis = query_disk_sampled_visibility(
        SegmentClass::TargetToPupil,
        p_target_center,
        Vector3::new(0.0, 0.0, -1.0),
        0.002,
        pupil0,
        Vector3::new(0.0, 0.0, 1.0),
        0.003,
        &occluders,
        5,
    );
    assert!(disk_vis.visible && disk_vis.transmission > 0.99);

    // 2. Properly baffled station has ZERO direct LED -> entrance pupil hits
    let diag_shielded = evaluate_station_visibility_diagnostics(
        &design,
        &resolved,
        &scene.rig,
        &scene.active_pose,
        scene.target.width_m,
        scene.target.height_m,
        &tool,
    );
    assert_eq!(
        diag_shielded.direct_led_to_pupil_total_hits, 0,
        "Tall inner baffle lip must shield all cameras from direct LED sight"
    );

    // 3. Deliberately shortening/disabling baffle exposes DirectLedToPupil leakage!
    let mut unshielded = design.clone();
    unshielded.baffle.enabled = false;
    unshielded.holder_z_max_m = 0.005;
    let res_unshielded = unshielded.resolve_geometry(Some(QuadratureSpec::coarse()));
    let diag_unshielded = evaluate_station_visibility_diagnostics(
        &unshielded,
        &res_unshielded,
        &scene.rig,
        &scene.active_pose,
        scene.target.width_m,
        scene.target.height_m,
        &tool,
    );
    assert!(
        diag_unshielded.direct_led_to_pupil_total_hits > 0
            || !diag_unshielded
                .direct_led_to_target_leaking_channels
                .is_empty(),
        "Disabling baffle should expose direct LED sight/leakage"
    );

    // Verify PatchToPupilStray and DirectLedToTarget classes execute cleanly
    let direct_check = query_segment_visibility(
        SegmentClass::DirectLedToTarget,
        Point3::from(ch0.position_local),
        p_target_center,
        &occluders,
    );
    assert!(
        !direct_check.visible,
        "Inner baffle blocks LED->target center"
    );
    let stray_check = query_segment_visibility(
        SegmentClass::PatchToPupilStray,
        Point3::from(patch0.pos_local),
        pupil0,
        &occluders,
    );
    let _ = stray_check.visible;
}

#[test]
fn acceptance_transport_materials_radiosity_superposition_and_convergence() {
    let tricam = get_preset("tricam_compact_rig").expect("tricam");
    let rig_in = RigStationInput::from_scene("tricam", &tricam, RigPriority::PrimaryHard);
    let pose_indices = vec![0_usize];

    // 1. 405 nm Material distinction: PTFE Spectralon (~95.5%) vs TiO2 paint (~56%)
    let d_ptfe = AnnularStationDesign {
        material: ReflectorMaterial::ptfe_spectralon(),
        quadrature: QuadratureSpec::coarse(),
        ..AnnularStationDesign::default()
    };
    let d_tio2 = AnnularStationDesign {
        material: ReflectorMaterial::matte_white_paint_tio2(),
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
    let tr_ptfe = build_station_transport(&d_ptfe, None, &[(&rig_in, &pose_indices)], &cfg);
    let tr_tio2 = build_station_transport(&d_tio2, None, &[(&rig_in, &pose_indices)], &cfg);
    assert!(
        tr_ptfe.linear_model.mean_optical_throughput
            > tr_tio2.linear_model.mean_optical_throughput * 1.45,
        "PTFE at 405 nm must deliver >1.45x throughput of TiO2 white paint ({} vs {})",
        tr_ptfe.linear_model.mean_optical_throughput,
        tr_tio2.linear_model.mean_optical_throughput
    );

    // 2. Multi-bounce radiosity: increases bounce gain cleanly & row sum <= 1
    let mut cfg_rad = cfg.clone();
    cfg_rad.radiosity = RadiosityConfig {
        enabled: true,
        max_iters: 8,
        tolerance: 1e-5,
    };
    let tr_rad = build_station_transport(&d_ptfe, None, &[(&rig_in, &pose_indices)], &cfg_rad);
    let stats = tr_rad
        .linear_model
        .radiosity_stats
        .as_ref()
        .expect("radiosity stats present");
    assert!(
        stats.bounce_gain_ratio >= 1.0 && stats.bounce_gain_ratio <= 2.5,
        "Radiosity bounce gain must be >= 1.0 and energy bounded, got {}",
        stats.bounce_gain_ratio
    );
    assert!(
        stats.max_form_factor_row_sum <= 1.0 + 1e-6,
        "Form factor row sum cannot exceed 1.0, got {}",
        stats.max_form_factor_row_sum
    );

    // 3. Superposition: LinearResponseModel vs forward evaluate_surface_electrons_with_occluders <= 1e-6!
    // Check across zero, one-hot, and mixed drives (with radiosity enabled!)
    let lm = &tr_rad.linear_model;
    let n_ch = lm.n_channels();
    let zero_drives = vec![0.0; n_ch];
    let mut one_hot = vec![0.0; n_ch];
    one_hot[0] = 1.0;
    let mixed: Vec<f64> = (0..n_ch)
        .map(|j| if j % 3 == 0 { 0.85 } else { 0.25 })
        .collect();

    let cam0 = &rig_in.rig.cameras[0];
    let mut unit_cam = cam0.clone();
    unit_cam.exposure_ms = 1.0;
    let unit_phot = unit_cam.photometry();
    let w_se3_cam = cam0.world_se3_cam(&rig_in.rig.world_se3_rig);
    let cam_origin = Point3::from(w_se3_cam.translation.vector);
    let cam_rot_inv = w_se3_cam.rotation.inverse();
    let target_pose = &rig_in.poses[0].pose;
    let target_iso = target_pose.to_isometry();
    let n_world = (target_iso.rotation * Vector3::new(0.0, 0.0, -1.0)).normalize();
    let occluders = build_pose_occluders(
        &d_ptfe,
        &tr_rad.resolved_geom,
        &rig_in.rig,
        target_pose,
        rig_in.target.width_m,
        rig_in.target.height_m,
        &rig_in.tool,
    );

    // Pick a row belonging to cam0
    let row_idx = lm
        .rows
        .iter()
        .position(|r| r.camera_id == cam0.id)
        .expect("cam0 row");
    let row_id = &lm.rows[row_idx];
    let p_world = target_iso.transform_point(&Point3::new(
        row_id.sample_target_xy_m[0],
        row_id.sample_target_xy_m[1],
        0.0,
    ));
    let to_cam = cam_origin - p_world;
    let dist_cam = to_cam.norm().max(1e-5);
    let wo_world = to_cam / dist_cam;
    let dir_cam: Vector3<f64> = (cam_rot_inv * (-wo_world)).normalize();
    let z_cam_m = (dir_cam.z * dist_cam).max(1e-3);
    let cos_theta_cam = dir_cam.z.clamp(0.0, 1.0);

    for drv in [&zero_drives, &one_hot, &mixed] {
        let (dw_m, _db_m, sp_m, aw_m, _dark_m) = lm.eval_row_electrons(row_idx, drv, 2.5);
        let fwd_srcs = tr_rad.to_resolved_sources_for_pose(
            &d_ptfe,
            &rig_in.rig.world_se3_rig,
            &rig_in.rig.cameras,
            target_pose,
            drv,
        );
        let surf_w = evaluate_surface_electrons_with_occluders(
            p_world,
            n_world,
            wo_world,
            cos_theta_cam,
            z_cam_m,
            1.0,
            &fwd_srcs,
            &[],
            &occluders,
            cfg_rad.ambient_w_m2,
            cfg_rad.ambient_wavelength_nm,
            &rig_in.target.material,
            cam0.polarizer,
            |cos_cam, _, wl_nm| unit_phot.electrons_per_unit_radiance(cos_cam, wl_nm) * 2.5,
        );
        let dw_fwd = surf_w.active_diffuse_e;
        let sp_fwd = surf_w.active_specular_e;
        let aw_fwd = surf_w.ambient_e;
        let rel_dw = (dw_m - dw_fwd).abs() / dw_fwd.max(1.0);
        let rel_sp = (sp_m - sp_fwd).abs() / sp_fwd.max(1.0);
        let rel_aw = (aw_m - aw_fwd).abs() / aw_fwd.max(1.0);
        assert!(
            rel_dw <= 1e-6 && rel_sp <= 1e-6 && rel_aw <= 1e-6,
            "Forward vs LinearResponseModel mismatch exceeded 1e-6: rel_dw={rel_dw:.2e}, rel_sp={rel_sp:.2e}, rel_aw={rel_aw:.2e}"
        );
    }

    // 4. Quadrature convergence across Coarse -> Medium -> Fine
    let drives_uni = vec![0.7; d_ptfe.led_array.n_sectors * d_ptfe.led_array.banks.len()];
    let conv =
        evaluate_quadrature_convergence(&d_ptfe, &[(&rig_in, &pose_indices)], &drives_uni, &cfg);
    assert_eq!(conv.levels.len(), 3);
    assert!(
        conv.diffuse_rel_delta_2_to_3 <= 0.03,
        "Expected diffuse convergence <= 3%, got {:.4}",
        conv.diffuse_rel_delta_2_to_3
    );
}

#[test]
fn acceptance_constrained_lp_multishot_quantization_replay_and_determinism() {
    let mut hexcam = get_preset("scheimpflug_hex_rig").expect("hexcam");
    let rig_in = RigStationInput::from_scene("hexcam", &hexcam, RigPriority::PrimaryHard);
    let pose_indices: Vec<usize> = (0..rig_in.poses.len().min(3)).collect();

    // Design a direct vs baffled setup to verify feasibility, infeasibility diagnostics, and 2-shot recovery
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
    let tr = build_station_transport(&design, None, &[(&rig_in, &pose_indices)], &cfg);
    let train_idx = vec![0_usize, 1];
    let val_idx = if pose_indices.len() > 2 {
        vec![2]
    } else {
        vec![0]
    };

    // 1. Feasible LP across Uniform, Static, Adaptive, MultiShot + PWM quantization + Replay match
    let feasible_constraints = ControlConstraints {
        min_diffuse_well_fraction: 0.08,
        min_michelson_contrast: 0.25,
        max_glare_ratio_gamma: 0.65,
        max_well_fraction: 0.92,
        max_optical_power_w: 40.0,
        max_electrical_power_w: 120.0,
        exposure_bounds_ms: [0.2, 40.0],
        power_penalty_lambda: 0.002,
        pwm_bits: Some(10),
    };
    for policy in [
        ControlPolicy::Uniform,
        ControlPolicy::Static,
        ControlPolicy::Adaptive,
        ControlPolicy::MultiShot {
            max_shots: 2,
            max_sequence_energy_j: 4.0,
            max_sequence_time_ms: 80.0,
            settle_time_ms: 1.5,
        },
    ] {
        let sol = solve_station_control(
            &design,
            &tr.linear_model,
            &policy,
            &feasible_constraints,
            &train_idx,
            &val_idx,
            false,
        )
        .expect("solve_station_control");
        assert!(
            sol.feasible && sol.quantized_feasible,
            "Policy {:?} should be feasible under loose bounds, violations: {:?}",
            policy,
            sol.train_validation.violations
        );
        let replay =
            build_hardware_replay_table(&design, &sol, &feasible_constraints, 0.25, 1.5, false);
        assert!(
            replay.dry_run_valid,
            "Replay should be valid: {:?}",
            replay.dry_run_warnings
        );
        if let Some(first_pose) = sol.per_pose_commands.first() {
            let (q_check, cnt_check) = quantize_drives(
                &design,
                &tr.linear_model,
                &first_pose.shots[0].continuous_drives,
                feasible_constraints.pwm_bits,
            );
            assert_eq!(q_check, first_pose.shots[0].quantized_drives);
            assert_eq!(cnt_check, first_pose.shots[0].pwm_counts);
        }
    }

    // 2. Impossible bounds report structured violations with offending rig/pose/camera
    let impossible = ControlConstraints {
        min_diffuse_well_fraction: 0.80,
        max_optical_power_w: 0.15,
        max_electrical_power_w: 0.50,
        exposure_bounds_ms: [0.1, 0.2],
        ..feasible_constraints.clone()
    };
    let bad_sol = solve_station_control(
        &design,
        &tr.linear_model,
        &ControlPolicy::Static,
        &impossible,
        &train_idx,
        &val_idx,
        false,
    )
    .expect("infeasible solve still returns diagnostics");
    assert!(!bad_sol.feasible);
    assert!(
        !bad_sol.train_validation.violations.is_empty(),
        "Infeasible problem must enumerate violating rows"
    );

    // 3. Synthetic 2-camera conflicting glare fixture:
    // Give target high specular shininess and two opposing tilted cams + tilted target so each half
    // glares one camera strongly; MultiShot (2 complementary sector shots) must reduce glare/improve feasibility!
    hexcam.target.material.specular_scale.value = 1.6;
    hexcam.target.material.ggx_roughness.value = 0.08;
    let rig_gloss = RigStationInput {
        id: "gloss_hex".into(),
        name: "Gloss Hex".into(),
        priority: RigPriority::PrimaryHard,
        weight: 1.0,
        rig: CameraRig {
            name: "2cam_oppose".into(),
            world_se3_rig: hexcam.rig.world_se3_rig,
            cameras: vec![hexcam.rig.cameras[0].clone(), hexcam.rig.cameras[3].clone()],
        },
        target: hexcam.target.clone(),
        poses: vec![NamedPose {
            name: "p0".into(),
            pose: hexcam.active_pose,
        }],
        target_origin_offset_m: [0.0, 0.0, 0.0],
        station_se3_rig_override: None,
        canonicalize_rig: false,
        tool: ToolEnvelopeSpec::default(),
    };
    let tr_gloss = build_station_transport(&design, None, &[(&rig_gloss, &[0])], &cfg);
    let tight_glare = ControlConstraints {
        max_glare_ratio_gamma: 0.18,
        min_diffuse_well_fraction: 0.04,
        ..feasible_constraints.clone()
    };
    let sol_1shot = solve_station_control(
        &design,
        &tr_gloss.linear_model,
        &ControlPolicy::Static,
        &tight_glare,
        &[0],
        &[0],
        false,
    )
    .unwrap();
    let sol_2shot = solve_station_control(
        &design,
        &tr_gloss.linear_model,
        &ControlPolicy::MultiShot {
            max_shots: 2,
            max_sequence_energy_j: 4.0,
            max_sequence_time_ms: 80.0,
            settle_time_ms: 1.5,
        },
        &tight_glare,
        &[0],
        &[0],
        false,
    )
    .unwrap();
    assert!(
        sol_2shot.train_validation.worst_glare_ratio
            <= sol_1shot.train_validation.worst_glare_ratio + 1e-4,
        "2-shot complementary partition must be no worse (and usually strictly lower glare) than 1-shot static"
    );

    // 4. Seed determinism for optimize_annular_station
    let (inputs, env) = make_primary_and_secondary_inputs();
    let req = StationOptimizationRequest {
        envelope: env,
        rig_inputs: inputs,
        candidate_families: vec![CandidateFamilyKind::AnnularBowl],
        materials: vec![ReflectorMaterial::ptfe_spectralon()],
        policy: ControlPolicy::Static,
        constraints: feasible_constraints,
        wavelength_nm: 405.0,
        secondary_wavelength_nm: None,
        n_sectors: 8,
        flat_table_n_rings: 2,
        max_evaluations_per_family: 3,
        seed: 777,
        radiosity: RadiosityConfig::default(),
        verify_finalists: 1,
        include_secondary_rigs_in_control: false,
        require_zero_direct_pupil_sight: true,
    };
    let run1 = optimize_annular_station(&req, None).expect("opt run1");
    let run2 = optimize_annular_station(&req, None).expect("opt run2");
    assert_eq!(run1.finalists.len(), run2.finalists.len());
    assert_eq!(run1.finalists[0].design.id, run2.finalists[0].design.id);
    assert!(
        (run1.finalists[0].score - run2.finalists[0].score).abs() < 1e-12,
        "Deterministic seed must yield identical finalist scores"
    );
}

#[test]
fn acceptance_legacy_scene_json_backwards_compat_and_volume_illustrations() {
    // 1. Legacy SceneConfig JSON missing newly added entrance_pupil_* and housing_* fields
    let mut val = serde_json::to_value(get_preset("tricam_compact_rig").expect("preset")).unwrap();
    if let Some(cams) = val
        .get_mut("rig")
        .and_then(|r| r.get_mut("cameras"))
        .and_then(|c| c.as_array_mut())
    {
        for cam in cams {
            if let Some(obj) = cam.as_object_mut() {
                obj.remove("entrance_pupil_offset_z_m");
                obj.remove("entrance_pupil_radius_m");
                obj.remove("housing_radius_m");
                obj.remove("housing_length_m");
            }
        }
    }
    let decoded: SceneConfig = serde_json::from_value(val)
        .expect("legacy SceneConfig JSON without new fields must deserialize");
    assert!(decoded.rig.cameras[0].housing_radius_m > 0.0);

    // 2. 3D Volumetric illumination field + XZ/XY SVG & PNG generation
    let (inputs, env) = make_primary_and_secondary_inputs();
    let design = AnnularStationDesign {
        quadrature: QuadratureSpec::coarse(),
        ..AnnularStationDesign::default()
    };
    let r_refs: Vec<(&RigStationInput, &[usize])> = inputs
        .iter()
        .filter(|r| r.priority == RigPriority::PrimaryHard)
        .map(|r| (r, &[0_usize][..]))
        .collect();
    let tr = build_station_transport(&design, None, &r_refs, &TransportBuildConfig::default());
    let drives = vec![0.8; tr.linear_model.n_channels()];
    let field = evaluate_volume_illumination_field(
        &design,
        &tr,
        &drives,
        &env,
        &inputs[0].target.material,
        &VolumeFieldSpec::default(),
    );
    assert!(field.volume_mean_w_m2 > 0.01);
    assert!(!field.axial_xz.irradiance_w_m2.is_empty());
    assert!(
        field.xy_slices.len() >= 3,
        "Volumetric field must contain multiple XY slices spanning Z, got {}",
        field.xy_slices.len()
    );

    let svg = render_volume_illustration_svg(&field, &design, &env);
    assert!(svg.starts_with("<svg ") && svg.contains("</svg>"));

    let png = render_volume_illustration_png(&field, &design, &env);
    assert_eq!(png.width(), 1280);
    assert_eq!(png.height(), 820);
    // Non-blank check: sample center pixels differ from background
    let has_bright = png.pixels().any(|p| p[0] > 40 || p[1] > 40 || p[2] > 50);
    assert!(has_bright, "Volumetric PNG must not be blank");
}
