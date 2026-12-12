//! Acceptance tests of the detector-grounded study extensions: render / response consistency of
//! illumination maps, the cross-polarised and fill-ring candidates, per-camera policies and
//! serde compatibility.

use calib_light_core::source::PolarizationState;
use calib_light_core::{
    CandidateSet, CrossPolarizerSpec, PoseKpi, PoseSamplerSpec, PreparedStudyJob, QuadratureSpec,
    RenderOptions, SectorMaskParams, SeverityThresholds, StationCandidateFamily,
    StationHeightProfile, StationStudySpec, StudyCandidate, StudyPolicy, StudyTargetVariant,
    StudyThresholds, WorkVolumeShape, flat_table_candidate, geometric_channel_mask,
    render_camera_image_with_illumination, run_station_study, study_fill_ring,
};

/// Generic sensor with three pupils, one target, one pose per z level (centred, 24° tilt).
fn small_spec(target: StudyTargetVariant, z_levels_m: Vec<f64>) -> StationStudySpec {
    let mut spec = StationStudySpec {
        volume: WorkVolumeShape::Cylinder {
            radius_m: 0.15,
            z_min_m: 0.05,
            z_max_m: 0.30,
        },
        sampler: PoseSamplerSpec {
            z_levels_m,
            tilt_levels_deg: vec![24.0],
            tilt_azimuths_deg: vec![0.0],
            lateral_offset_fractions: vec![0.0],
            lateral_offset_directions_deg: vec![0.0],
            ..PoseSamplerSpec::default()
        },
        targets: vec![target],
        quadrature: QuadratureSpec::coarse(),
        candidates: Vec::new(),
        ..StationStudySpec::default()
    };
    spec.generic_sensor
        .as_mut()
        .expect("default spec has a generic sensor")
        .pupils_per_ring = 1;
    spec
}

fn table(id: &str, design: calib_light_core::AnnularStationDesign) -> StudyCandidate {
    StudyCandidate {
        id: id.into(),
        group: "T1".into(),
        design,
        policies: vec![StudyPolicy::AllOn],
    }
}

fn pose_ids(spec: &StationStudySpec) -> Vec<String> {
    spec.pose_sets().expect("poses")[0]
        .poses
        .iter()
        .map(|p| p.id.clone())
        .collect()
}

#[test]
fn rendered_pre_noise_image_matches_the_response_rows() {
    // Black = white: the printed pattern does not modulate the signal.
    let mut target = StudyTargetVariant::eink(15.0, 0.20, 525.0);
    target.material.black_diffuse = target.material.white_diffuse.clone();
    let mut spec = small_spec(target, vec![0.10]);
    spec.candidates = vec![table("t", flat_table_candidate(8, 1, 0.35, false, None))];
    let ids = pose_ids(&spec);
    let prepared =
        PreparedStudyJob::prepare(&spec, "t", &spec.targets[0].id, "generic", &ids).expect("job");
    assert_eq!(prepared.poses.len(), 1);
    let kpi = prepared.pose_kpis(&spec, 0).expect("kpis").remove(0);
    let model = &prepared.transport().linear_model;
    let scene = prepared.scene();
    let compiled = scene.target.pattern.compile().expect("pattern");
    let opts = RenderOptions {
        supersample: 1,
        add_noise: false,
        seed: 0,
        apply_psf: false,
        apply_cover_parallax: false,
    };
    let rig = &prepared.rig_input().rig;
    let pose = prepared.rig_input().poses[0].pose;
    let mut checked = 0;
    for (ci, cam) in rig.cameras.iter().enumerate() {
        let Some(cam_kpi) = kpi.cameras.iter().find(|c| c.camera_id == cam.id) else {
            continue;
        };
        let map = prepared
            .channel_illumination_map(0, ci, [41, 31])
            .expect("map")
            .driven(&PreparedStudyJob::drives(&kpi, &cam.id));
        let mut camera = cam.clone();
        camera.exposure_ms = cam_kpi.exposure_ms;
        camera.dark_current_e_s.value = 0.0;
        let image =
            render_camera_image_with_illumination(&scene, &compiled, &camera, &pose, &opts, &map)
                .expect("render");
        let target_iso = pose.to_isometry();
        for (r, row) in model
            .rows
            .iter()
            .enumerate()
            .filter(|(_, row)| row.camera_id == cam.id)
        {
            let [x, y] = row.sample_target_xy_m;
            let p = target_iso * nalgebra::Point3::new(x, y, 0.0);
            let [u, v] = cam
                .project_world([p.x, p.y, p.z], &rig.rig_se3_world)
                .expect("visible sample projects");
            let idx = (v.round() as usize) * image.width as usize + u.round() as usize;
            let rendered_e =
                (f64::from(image.raw_dn[idx]) - camera.black_level_dn) / camera.gain_dn_per_e.value;
            let rate: f64 = (0..model.n_channels())
                .filter(|&j| kpi.mask[j])
                .map(|j| model.d_white_rate[r][j] + model.s_rate[r][j])
                .sum();
            let expected_e = kpi.global_level * camera.exposure_ms * rate;
            let rel = (rendered_e - expected_e).abs() / expected_e;
            assert!(
                rel < 0.03,
                "camera {} sample {}: rendered {rendered_e:.1} e- vs response {expected_e:.1} e- ({rel:.4})",
                cam.id,
                row.sample_index
            );
            checked += 1;
        }
    }
    assert!(checked >= 10, "only {checked} samples checked");
}

#[test]
fn cross_polarised_table_scales_diffuse_and_specular_by_the_film_terms() {
    for wl in [405.0, 525.0] {
        let target = StudyTargetVariant::eink(15.0, 0.20, wl);
        let mut spec = small_spec(target, vec![0.175]);
        let plain = flat_table_candidate(8, 1, 0.35, false, None);
        let mut xpol = plain.clone();
        xpol.cross_polarizer = Some(CrossPolarizerSpec::assumed_film_pair());
        spec.candidates = vec![table("plain", plain), table("xpol", xpol)];
        let ids = pose_ids(&spec);
        let t_id = spec.targets[0].id.clone();
        let job =
            |id: &str| PreparedStudyJob::prepare(&spec, id, &t_id, "generic", &ids).expect("job");
        let (a, b) = (job("plain"), job("xpol"));
        let (ma, mb) = (&a.transport().linear_model, &b.transport().linear_model);
        assert_eq!(ma.rows.len(), mb.rows.len());

        // Closed form from the material's ideal factors and the film transmittances.
        let material = &spec.targets[0].material;
        let pair = CrossPolarizerSpec::assumed_film_pair();
        let (k1s, k2s) = pair.source_film.principal_transmittances(wl);
        let (k1c, k2c) = pair.analyzer_film.principal_transmittances(wl);
        let n = nalgebra::Vector3::new(0.0, 0.0, 1.0);
        let wi = nalgebra::Vector3::new(0.3, 0.0, 1.0).normalize();
        let wo = nalgebra::Vector3::new(-0.3, 0.0, 1.0).normalize();
        let f = |s: PolarizationState, c: PolarizationState| {
            material.evaluate_brdf_with_source_angle(1.0, n, wi, wo, wl, s, c, 0.0)
        };
        let unpol = f(
            PolarizationState::Unpolarized,
            PolarizationState::Unpolarized,
        );
        let (va, hb) = (
            PolarizationState::LinearVertical,
            PolarizationState::LinearHorizontal,
        );
        let combine = |pick: fn(&calib_light_core::BrdfComponents) -> f64| {
            0.5 * (k1s * (k1c * pick(&f(va, hb)) + k2c * pick(&f(va, va)))
                + k2s * (k1c * pick(&f(hb, hb)) + k2c * pick(&f(hb, va))))
                / pick(&unpol)
        };
        let diffuse_ratio = combine(|b| b.diffuse_sr_inv);
        let specular_ratio = combine(|b| b.specular_sr_inv);
        let mut n_spec = 0;
        for r in 0..ma.rows.len() {
            let sum = |v: &[f64]| v.iter().sum::<f64>();
            let (da, db) = (sum(&ma.d_white_rate[r]), sum(&mb.d_white_rate[r]));
            assert!(
                (db / da - diffuse_ratio).abs() < 1e-9 * diffuse_ratio.max(1.0),
                "{wl}: D"
            );
            let (sa, sb) = (sum(&ma.s_rate[r]), sum(&mb.s_rate[r]));
            if sa > 1e-9 * da {
                assert!(
                    (sb / sa - specular_ratio).abs() < 1e-6 * specular_ratio,
                    "{wl}: S"
                );
                n_spec += 1;
            }
        }
        assert!(n_spec > 0, "{wl}: no glare rows");
        // Glare falls relative to the diffuse signal; the films cost their transmission.
        assert!(
            specular_ratio < 0.25 * diffuse_ratio,
            "{wl}: {specular_ratio} vs {diffuse_ratio}"
        );
        let t_pair = pair.source_film.unpolarized_transmittance(wl)
            * pair.analyzer_film.unpolarized_transmittance(wl);
        assert!(
            diffuse_ratio < 2.0 * t_pair && diffuse_ratio > 0.5 * t_pair,
            "{wl}"
        );
        // The light loss shows up as a higher global level and electrical power.
        let kpi =
            |j: &PreparedStudyJob| -> PoseKpi { j.pose_kpis(&spec, 0).expect("kpi").remove(0) };
        let (ka, kb) = (kpi(&a), kpi(&b));
        assert!(
            kb.total_electrical_w > ka.total_electrical_w / (diffuse_ratio + specular_ratio) * 0.5
        );
        assert!(kb.max_gdr < ka.max_gdr);
    }
}

#[test]
fn fill_ring_adds_direct_led_channels_that_light_the_target() {
    let mut design = flat_table_candidate(8, 1, 0.35, false, None);
    if let StationCandidateFamily::FlatSectorTable { fill_ring, .. } = &mut design.family {
        *fill_ring = Some(study_fill_ring(12, 35.0, 0.5));
    }
    let resolved = design.resolve_geometry(None);
    assert_eq!(resolved.channels.len(), 8 + 12);
    let direct = design.direct_led_channels(resolved.channels.len());
    assert!(direct[..8].iter().all(|&d| !d) && direct[8..].iter().all(|&d| d));
    // The fill LEDs are mechanical structure for the gate.
    let profile = StationHeightProfile::from_design(&design);
    assert!(
        profile
            .segments
            .iter()
            .any(|s| s.source.starts_with("fill_s"))
    );

    let target = StudyTargetVariant::ringgrid(525.0);
    let mut spec = small_spec(target, vec![0.05]);
    spec.candidates = vec![table("fill", design.clone())];
    let ids = pose_ids(&spec);
    let job = PreparedStudyJob::prepare(&spec, "fill", &spec.targets[0].id, "generic", &ids)
        .expect("job");
    let model = &job.transport().linear_model;
    // Fill channels carry no patch flux but reach the target directly.
    assert!(
        model
            .patch_flux_per_unit_drive_w
            .iter()
            .all(|f| f[8..].iter().all(|&v| v == 0.0))
    );
    assert!(
        model
            .d_white_rate
            .iter()
            .any(|row| row[8..].iter().any(|&v| v > 0.0))
    );
    // The geometric mask covers every channel.
    let frame = model.pose_frame("generic", 0).expect("frame");
    let mask =
        geometric_channel_mask(&design, frame, [5, 5], &SectorMaskParams::default()).expect("mask");
    assert_eq!(mask.len(), 20);
}

#[test]
fn balanced_policies_never_lose_to_all_on_under_the_severity_objective() {
    let target = StudyTargetVariant::eink(15.0, 0.20, 525.0);
    let mut spec = small_spec(target, vec![0.10, 0.30]);
    spec.candidates = spec
        .build_candidates(CandidateSet::Nominal)
        .expect("candidates");
    spec.candidates.retain(|c| c.id.contains("n8_m1"));
    assert_eq!(spec.candidates.len(), 1);
    let report = run_station_study(&spec, None, None).expect("study");
    let job = &report.jobs[0];
    let all_on = job
        .policies
        .iter()
        .find(|p| p.label == "all_on")
        .expect("all-ON");
    for label in ["balanced", "balanced_oracle", "per_camera_ub"] {
        let eval = job.policies.iter().find(|p| p.label == label).expect(label);
        for (k, k0) in eval.poses.iter().zip(&all_on.poses) {
            if label == "per_camera_ub" {
                // One shot per camera: no camera does worse than under all-ON.
                assert!(
                    k.severity.n_severe <= k0.severity.n_severe,
                    "{label} {}",
                    k.pose_id
                );
                continue;
            }
            assert_ne!(
                k.severity.objective_cmp(&k0.severity),
                std::cmp::Ordering::Less,
                "{label} {}: {:?} worse than {:?}",
                k.pose_id,
                k.severity,
                k0.severity
            );
        }
        assert_eq!(
            eval.policy.requires_per_camera_shots(),
            label == "per_camera_ub"
        );
    }
    // One ranking row per policy, ordered by severe share, with the handoff reference column.
    assert_eq!(report.ranking.len(), job.policies.len());
    assert!(
        report
            .ranking
            .windows(2)
            .all(|w| w[0].severe_share <= w[1].severe_share)
    );
    let top = report
        .ranking
        .iter()
        .find(|r| r.policy == "all_on")
        .expect("row");
    assert_eq!(top.min_feasible_share, all_on.aggregate.feasible_share_all);
}

#[test]
fn new_study_types_round_trip_and_old_json_still_loads() {
    let target = StudyTargetVariant::eink(15.0, 0.20, 405.0);
    let mut spec = small_spec(target, vec![0.10]);
    spec.candidates = spec
        .build_candidates(CandidateSet::Extended)
        .expect("candidates");
    assert!(spec.candidates.iter().any(|c| c.group == "P"));
    assert!(spec.candidates.iter().any(|c| c.group == "F"));
    let text = serde_json::to_string(&spec).expect("serialize");
    let back: StationStudySpec = serde_json::from_str(&text).expect("deserialize");
    assert_eq!(back, spec);

    let old: StudyThresholds =
        serde_json::from_str(r#"{"max_gdr":0.05,"min_uniformity":0.7}"#).expect("old thresholds");
    assert_eq!(old.severity, SeverityThresholds::default());
    let mut old_target = serde_json::to_value(&spec.targets[0]).expect("target");
    old_target
        .as_object_mut()
        .expect("object")
        .remove("pattern");
    let t: StudyTargetVariant = serde_json::from_value(old_target).expect("old target");
    assert!(t.pattern.is_none() && t.feature_pitch_m() > 0.0);
    let kpi: PoseKpi =
        serde_json::from_str(&serde_json::to_string(&PoseKpi::default()).expect("kpi"))
            .expect("kpi back");
    assert_eq!(kpi, PoseKpi::default());
}
