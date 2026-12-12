//! Acceptance tests of the volume study: flat-table ↔ sector-mask layout bridge, specular
//! accuracy of extended emitters, work-volume shapes and pose sampling, the mechanical gate,
//! masking policies, KPI arithmetic and the study driver.
//!
//! Frames: station frame == world frame (rigs at identity); `+Z` up from the upward-looking
//! sensor; target front normal `(0, 0, −1)` in the target frame.

use std::f64::consts::PI;

use calib_light_core::{
    AnnularStationDesign, BaffleLipSpec, CameraRig, CandidateSet, ControlConstraints,
    ControlPolicy, ED103TC2_ACTIVE_M, ED103TC2_HOUSING_M, FlatTableSearchSpec, GateContext,
    GenericSensorSpec, MaskPoseOffset, MechanicalStatus, NamedPose, NearFieldRefinement,
    PolarizationState, Pose3, PoseRejectReason, PoseSamplerSpec, PoseSplit, QuadratureSpec,
    RadiosityConfig, RigPriority, RigStationInput, SectorMaskParams, SpecularRefinement,
    StationCandidateFamily, StationHeightProfile, StationStudyReport, StationStudySpec,
    StationTransport, StudyPolicy, StudyTargetVariant, TargetMaterial, TargetSpec,
    ToolEnvelopeSpec, TransportBuildConfig, VolumeFieldSpec, WorkVolumeShape, build_candidates,
    build_station_transport, evaluate_unit_irradiance_rows, flat_table_candidate,
    flat_table_channel_index, geometric_channel_mask, get_material_preset, get_preset,
    mask_pose_error_study, mechanical_gate, optimize_flat_table, run_station_study,
    sample_study_poses, severity_cmp, solve_station_control,
};
use nalgebra::{Point3, Vector3};

// ---------------------------------------------------------------------------------------------
// Fixtures
// ---------------------------------------------------------------------------------------------

#[allow(clippy::too_many_arguments)]
fn table(
    inner_radius_m: f64,
    outer_radius_m: f64,
    n_sectors: usize,
    n_rings: usize,
    ring_split_radii_m: Vec<f64>,
    rotate_rz_deg: f64,
) -> StationCandidateFamily {
    StationCandidateFamily::FlatSectorTable {
        inner_radius_m,
        outer_radius_m,
        z_m: 0.0,
        n_sectors,
        n_rings,
        ring_split_radii_m,
        rotate_rz_deg,
        ring_trim: Vec::new(),
        off_reflectance: 0.5,
        transmission: 0.8,
        rim_tilt_deg: 45.0,
        rim_height_m: 0.0,
        fill_ring: None,
    }
}

fn table_design(
    family: StationCandidateFamily,
    quadrature: QuadratureSpec,
) -> AnnularStationDesign {
    AnnularStationDesign {
        id: "table".into(),
        name: "table".into(),
        family,
        baffle: BaffleLipSpec {
            enabled: false,
            ..BaffleLipSpec::default()
        },
        holder_radius_m: 0.0,
        quadrature,
        ..AnnularStationDesign::default()
    }
}

/// Unpolarized upward-looking camera at the origin with a wide field of view.
fn upward_rig_input(
    target_size_m: f64,
    material: TargetMaterial,
    poses: Vec<NamedPose>,
) -> RigStationInput {
    let scene = get_preset("tricam_compact_rig").expect("tricam_compact_rig preset");
    let mut cam = scene.rig.cameras[0].clone();
    cam.cam_se3_rig = Pose3::identity();
    cam.polarizer = PolarizationState::Unpolarized;
    cam.distortion = Default::default();
    cam.fx = 80.0;
    cam.fy = 80.0;
    cam.cx = 0.5 * f64::from(cam.width_px);
    cam.cy = 0.5 * f64::from(cam.height_px);
    RigStationInput {
        id: "upward".into(),
        name: "upward".into(),
        priority: RigPriority::PrimaryHard,
        weight: 1.0,
        rig: CameraRig {
            name: "upward".into(),
            rig_se3_world: Pose3::identity(),
            cameras: vec![cam],
        },
        target: TargetSpec {
            width_m: target_size_m,
            height_m: target_size_m,
            material,
            pattern: scene.target.pattern.clone(),
        },
        poses,
        target_origin_offset_m: [0.0; 3],
        station_se3_rig_override: None,
        canonicalize_rig: false,
        tool: ToolEnvelopeSpec::default(),
    }
}

fn build_config(grid: usize) -> TransportBuildConfig {
    TransportBuildConfig {
        sample_grid_nx: grid,
        sample_grid_ny: grid,
        radiosity: RadiosityConfig::default(),
        ambient_w_m2: 0.0,
        ambient_wavelength_nm: 525.0,
        use_cache: false,
    }
}

/// Camera electrons per unit radiance for row `row` (same formula as the transport).
fn row_e_per_radiance(tr: &StationTransport, rig_in: &RigStationInput, row: usize, wl: f64) -> f64 {
    let id = &tr.linear_model.rows[row];
    let pose = rig_in.poses[id.pose_index].pose.to_isometry();
    let [x, y] = id.sample_target_xy_m;
    let p = pose.transform_point(&Point3::new(x, y, 0.0));
    let cam = &rig_in.rig.cameras[0];
    let w_se3_cam = cam.world_se3_cam(&rig_in.rig.rig_se3_world);
    let to_cam = Point3::from(w_se3_cam.translation.vector) - p;
    let dist = to_cam.norm();
    let dir_cam = (w_se3_cam.rotation.inverse() * (-to_cam / dist)).normalize();
    let mut unit_cam = cam.clone();
    unit_cam.exposure_ms = 1.0;
    unit_cam.electrons_per_unit_radiance(
        dir_cam.z.clamp(0.0, 1.0),
        (dir_cam.z * dist).max(1e-3),
        wl,
    )
}

/// View angle (rad) between the target normal and the direction to the camera for row `row`.
fn row_view_angle(tr: &StationTransport, rig_in: &RigStationInput, row: usize) -> f64 {
    let id = &tr.linear_model.rows[row];
    let pose = rig_in.poses[id.pose_index].pose.to_isometry();
    let [x, y] = id.sample_target_xy_m;
    let p = pose.transform_point(&Point3::new(x, y, 0.0));
    let n = pose.rotation * Vector3::new(0.0, 0.0, -1.0);
    let cam_origin = rig_in.rig.cameras[0]
        .world_se3_cam(&rig_in.rig.rig_se3_world)
        .translation
        .vector;
    let wo = (Point3::from(cam_origin) - p).normalize();
    n.dot(&wo).clamp(-1.0, 1.0).acos()
}

// ---------------------------------------------------------------------------------------------
// A.1 Layout bridge
// ---------------------------------------------------------------------------------------------

#[test]
fn sector_table_bridge_matches_flat_table_cells() {
    let families = [
        table(0.125, 0.35, 8, 1, vec![], 0.0),
        table(0.125, 0.35, 12, 3, vec![0.2, 0.28], 7.5),
        // Invalid splits (wrong count / not increasing / outside) fall back to equal widths.
        table(0.125, 0.40, 6, 3, vec![0.3], -20.0),
        table(0.125, 0.40, 16, 3, vec![0.3, 0.2], 11.25),
        table(0.125, 0.40, 8, 2, vec![0.45], 200.0),
        // Clamped counts and radii.
        table(-0.1, 0.0, 100, 40, vec![], 3.0),
    ];
    for family in families {
        let flat = family.flat_table_layout().expect("table layout");
        let mask = family.sector_table_layout().expect("mask layout");
        mask.validate().expect("valid mask layout");
        assert_eq!(
            mask.ring_boundaries_m(),
            flat.ring_boundaries_m,
            "{family:?}"
        );
        assert_eq!(mask.n_cells(), flat.n_channels());
        for ring in 0..flat.n_rings {
            for sector in 0..flat.n_sectors {
                let j = flat_table_channel_index(ring, sector, flat.n_sectors);
                assert_eq!(mask.cell_index(sector, ring), Some(j));
                let ext = flat.cell_extent(ring, sector).expect("cell");
                // Interior points (cell centre and points near its corners) map to the same cell.
                for (fr, fp) in [
                    (0.5, 0.5),
                    (0.02, 0.02),
                    (0.98, 0.02),
                    (0.02, 0.98),
                    (0.98, 0.98),
                ] {
                    let r = ext.r_inner_m + fr * (ext.r_outer_m - ext.r_inner_m);
                    let phi = ext.phi_start_rad + fp * (ext.phi_end_rad - ext.phi_start_rad);
                    assert_eq!(
                        mask.cell_of_point(r * phi.cos(), r * phi.sin()),
                        Some(j),
                        "{family:?} ring {ring} sector {sector} ({fr}, {fp})"
                    );
                }
                let area = mask.cell_area_m2(j).expect("area");
                assert!((area - ext.area_m2()).abs() <= 1e-12 * area.max(1.0));
            }
        }
    }
    assert!(
        StationCandidateFamily::DirectRingReference {
            radius_m: 0.1,
            z_m: 0.0,
            aim_z_m: 0.2
        }
        .sector_table_layout()
        .is_none()
    );
}

// ---------------------------------------------------------------------------------------------
// A.2 Specular accuracy of extended emitters
// ---------------------------------------------------------------------------------------------

/// Quadrature with explicit near-field threshold and specular lobe fraction.
fn refined_quadrature(lobe_fraction: f64) -> QuadratureSpec {
    QuadratureSpec {
        near_field: NearFieldRefinement::Enabled {
            max_size_over_distance: 0.1,
        },
        specular: SpecularRefinement::Enabled { lobe_fraction },
        ..QuadratureSpec::coarse()
    }
}

/// Lobe fractions of the three convergence levels.
const LOBE_LEVELS: [f64; 3] = [0.5, 0.25, 0.125];

/// Target at `(0, 0, 0.2)` tilted 20° about `X`, seen by the upward camera at the origin: the
/// mirror ray of the central samples hits the table plane at `r ≈ 0.2 · tan 40° ≈ 0.17 m`.
fn tilted_pose() -> NamedPose {
    NamedPose {
        name: "tilted".into(),
        pose: Pose3::from_xyz_deg_translation(20.0, 0.0, 0.0, [0.0, 0.0, 0.2]),
    }
}

/// Specular rate of row 0 at unit drive of the driven channels, per quadrature level.
fn specular_levels(
    family: &StationCandidateFamily,
    material: &TargetMaterial,
    drives: &[f64],
) -> (Vec<f64>, StationTransport, RigStationInput) {
    let rig_in = upward_rig_input(0.004, material.clone(), vec![tilted_pose()]);
    let mut last = None;
    let rates = LOBE_LEVELS
        .iter()
        .map(|&k| {
            let design = table_design(family.clone(), refined_quadrature(k));
            let tr = build_station_transport(&design, None, &[(&rig_in, &[0])], &build_config(2));
            assert!(tr.linear_model.n_rows() > 0, "row must be visible");
            let (_, _, s, _, _) = tr.linear_model.eval_row_electrons(0, drives, 1.0);
            last = Some((*tr).clone());
            s
        })
        .collect();
    (rates, last.expect("three levels"), rig_in)
}

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs().max(1e-300)
}

#[test]
fn specular_inside_uniform_cell_converges_to_radiance_times_albedo() {
    // One huge uniformly lit cell: the whole lobe lies inside it.
    let family = table(0.02, 1.5, 1, 1, vec![], 0.0);
    let layout = family.flat_table_layout().expect("layout");
    let area = layout.cell_extent(0, 0).expect("cell").area_m2();
    // L = transmission * P / (pi * A) with bank-0 power 1 W.
    let radiance = layout.transmission * 1.0 / (PI * area);
    for (label, material) in [
        ("satin", get_material_preset("eink_satin").expect("satin")),
        (
            "glossy",
            get_material_preset("eink_glossy").expect("glossy"),
        ),
    ] {
        let (rates, tr, rig_in) = specular_levels(&family, &material, &[1.0]);
        let e_per_rad = row_e_per_radiance(&tr, &rig_in, 0, 405.0);
        let theta_v = row_view_angle(&tr, &rig_in, 0);
        let albedo = material
            .directional_albedo(1.0, theta_v, 405.0, 0.0)
            .specular;
        let expected = e_per_rad * radiance * albedo;
        let d12 = rel(rates[0], rates[1]);
        let d23 = rel(rates[1], rates[2]);
        println!(
            "{label}: S levels {rates:?}, expected {expected:.6e}, deltas {d12:.2e} -> {d23:.2e}, \
             error {:.2e}",
            rel(rates[2], expected)
        );
        assert!(d23 <= 0.03, "{label}: last level delta {d23}");
        assert!(
            rel(rates[2], expected) <= 0.05,
            "{label}: {} vs {expected}",
            rates[2]
        );
    }
}

#[test]
fn specular_far_outside_lit_cells_is_stable_across_levels() {
    // Inner ring 0.02..0.30 m unlit: the mirror ray lands at r ≈ 0.17 m, ≥ 3 lobe widths from the
    // lit outer ring 0.30..1.2 m (direction 56° vs 40° from vertical, i.e. 0.28 rad).
    let family = table(0.02, 1.2, 1, 2, vec![0.30], 0.0);
    let n_sectors = 1;
    let mut drives = vec![0.0; 2];
    drives[flat_table_channel_index(1, 0, n_sectors)] = 1.0;
    for (label, material) in [
        ("satin", get_material_preset("eink_satin").expect("satin")),
        (
            "glossy",
            get_material_preset("eink_glossy").expect("glossy"),
        ),
    ] {
        let width = material.specular_lobe_width_rad(20f64.to_radians().cos());
        assert!(0.28 >= 3.0 * width, "{label}: lobe width {width}");
        let (rates, ..) = specular_levels(&family, &material, &drives);
        println!("{label}: tail S levels {rates:?}");
        assert!(rates[2] > 0.0);
        assert!(rel(rates[1], rates[2]) <= 0.05, "{label}: {rates:?}");
    }
}

// ---------------------------------------------------------------------------------------------
// B. Working volume, pose sampling and the mechanical gate
// ---------------------------------------------------------------------------------------------

/// Station-frame active-area corners of `pose`.
fn corners(pose: &Pose3, width_m: f64, height_m: f64) -> Vec<Point3<f64>> {
    let iso = pose.to_isometry();
    [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)]
        .iter()
        .map(|&(fx, fy)| iso * Point3::new(fx * width_m, fy * height_m, 0.0))
        .collect()
}

#[test]
fn default_sampler_places_every_stratum_inside_the_volume() {
    let spec = PoseSamplerSpec::default();
    let shape = WorkVolumeShape::default();
    let [w, h] = ED103TC2_ACTIVE_M;
    let set = sample_study_poses(&spec, &shape, w, h, 7).expect("valid");
    // 5 heights × (1 untilted + 2 tilts × 5 azimuths) × (1 centred + 1 offset × 2 directions).
    assert_eq!(set.poses.len() + set.rejects.len(), 5 * 11 * 3);
    assert!(set.rejects.is_empty(), "{:?}", set.rejects);
    let mut ids: Vec<&str> = set.poses.iter().map(|p| p.id.as_str()).collect();
    ids.sort_unstable();
    ids.dedup();
    assert_eq!(ids.len(), set.poses.len(), "ids are unique");
    let [z_lo, _] = shape.z_range_m();
    for pose in &set.poses {
        let c = corners(&pose.station_se3_target, w, h);
        assert!(
            c.iter().all(|p| shape.contains([p.x, p.y, p.z])),
            "{}",
            pose.id
        );
        let iso = pose.station_se3_target.to_isometry();
        let normal = iso.rotation * Vector3::new(0.0, 0.0, -1.0);
        let tilt = normal.angle(&Vector3::new(0.0, 0.0, -1.0)).to_degrees();
        assert!((tilt - pose.stratum.tilt_deg).abs() < 1e-9, "{}", pose.id);
        assert!((iso.translation.vector.z - pose.stratum.z_level_m - pose.z_shift_m).abs() < 1e-12);
        assert!(pose.lateral_offset_m <= pose.lateral_slack_m + 1e-12);
        let lowest = c.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
        if pose.z_shift_m > 0.0 {
            // Minimal shift: the lowest corner sits on the volume floor.
            assert!((lowest - z_lo).abs() < 1e-9, "{}", pose.id);
        }
        if pose.stratum.lateral_offset_fraction == 1.0 {
            // Full offset: the target touches the cylinder wall.
            let r_max = c.iter().map(|p| p.x.hypot(p.y)).fold(0.0, f64::max);
            assert!(r_max > 0.15 - 1e-6, "{}: {r_max}", pose.id);
        }
    }
    let heldout = set
        .poses
        .iter()
        .filter(|p| p.split == PoseSplit::Heldout)
        .count();
    let share = heldout as f64 / set.poses.len() as f64;
    assert!((0.15..=0.35).contains(&share), "held-out share {share}");
    assert_eq!(
        set,
        sample_study_poses(&spec, &shape, w, h, 7).expect("valid")
    );
    let other = sample_study_poses(&spec, &shape, w, h, 8).expect("valid");
    assert!(
        set.poses
            .iter()
            .zip(&other.poses)
            .any(|(a, b)| a.split != b.split)
    );
    assert!(
        set.poses
            .iter()
            .zip(&other.poses)
            .all(|(a, b)| a.station_se3_target == b.station_se3_target)
    );
}

#[test]
fn sampler_reports_strata_that_do_not_fit() {
    let spec = PoseSamplerSpec {
        z_levels_m: vec![0.1],
        tilt_levels_deg: vec![0.0, 60.0],
        tilt_azimuths_deg: vec![0.0],
        lateral_offset_fractions: vec![0.0],
        ..PoseSamplerSpec::default()
    };
    let flat_box = WorkVolumeShape::Box {
        min_m: [-0.3, -0.3, 0.05],
        max_m: [0.3, 0.3, 0.15],
    };
    let set = sample_study_poses(&spec, &flat_box, 0.2, 0.2, 0).expect("valid");
    assert_eq!(set.poses.len(), 1);
    assert!(matches!(
        set.rejects[0].reason,
        PoseRejectReason::TooTallForVolume { .. }
    ));
    let narrow = WorkVolumeShape::Cylinder {
        radius_m: 0.05,
        z_min_m: 0.05,
        z_max_m: 0.30,
    };
    let set = sample_study_poses(&spec, &narrow, 0.2, 0.2, 0).expect("valid");
    assert!(set.poses.is_empty());
    assert!(
        set.rejects
            .iter()
            .any(|r| r.reason == PoseRejectReason::DoesNotFitLaterally)
    );
    assert!(sample_study_poses(&spec, &narrow, 0.0, 0.2, 0).is_err());
}

#[test]
fn gate_flags_the_raised_bowl_and_passes_the_flat_table() {
    let poses = sample_study_poses(
        &PoseSamplerSpec::default(),
        &WorkVolumeShape::default(),
        ED103TC2_ACTIVE_M[0],
        ED103TC2_ACTIVE_M[1],
        0,
    )
    .expect("valid")
    .poses;
    let clearance = PoseSamplerSpec::default().min_clearance_above_station_m;
    let gate = GateContext {
        targets: vec![(poses.as_slice(), ED103TC2_HOUSING_M)],
        clearance_m: clearance,
    };
    let table = flat_table_candidate(12, 2, 0.35, false, None);
    let report = mechanical_gate(
        &StationHeightProfile::from_design(&table),
        &poses,
        ED103TC2_HOUSING_M,
        clearance,
    );
    assert_eq!(report.status, MechanicalStatus::Clear);
    assert!(report.colliding_pose_ids.is_empty());

    let candidates = build_candidates(CandidateSet::Nominal, &gate, 0.05);
    let by_group = |g: &str| {
        candidates
            .iter()
            .find(|c| c.group == g)
            .unwrap_or_else(|| panic!("group {g}"))
    };
    let raised = by_group("R1a");
    let report = mechanical_gate(
        &StationHeightProfile::from_design(&raised.design),
        &poses,
        ED103TC2_HOUSING_M,
        clearance,
    );
    assert_eq!(report.status, MechanicalStatus::ReducedVolume);
    // The low tilted pose reaches over the bowl lip.
    assert!(
        report
            .colliding_pose_ids
            .iter()
            .any(|id| id.starts_with("z050_t24"))
    );
    assert!(report.worst.as_ref().is_some_and(|w| w.penetration_m > 0.0));
    // The re-fitted variants clear every pose; the rim of H1 is beyond the reach.
    for g in ["R1b", "R2b", "H1"] {
        assert!(gate.is_clear(&by_group(g).design), "{g}");
    }
}

// ---------------------------------------------------------------------------------------------
// E. Policies and KPIs
// ---------------------------------------------------------------------------------------------

/// Generic-sensor rig input observing `poses`.
fn generic_rig_input(
    sensor: &GenericSensorSpec,
    target: &StudyTargetVariant,
    poses: Vec<NamedPose>,
) -> RigStationInput {
    let scene = get_preset("tricam_compact_rig").expect("preset");
    RigStationInput {
        id: sensor.id.clone(),
        name: sensor.id.clone(),
        priority: RigPriority::PrimaryHard,
        weight: 1.0,
        rig: sensor.build_rig(target.wavelength_nm).expect("rig"),
        target: TargetSpec {
            width_m: target.width_m,
            height_m: target.height_m,
            material: target.material.clone(),
            pattern: scene.target.pattern.clone(),
        },
        poses,
        target_origin_offset_m: [0.0; 3],
        station_se3_rig_override: None,
        canonicalize_rig: false,
        tool: ToolEnvelopeSpec::default(),
    }
}

#[test]
fn geometric_mask_switches_off_the_cells_that_carry_the_glare() {
    // One central camera, a flat target at 175 mm: the mirror footprints of the target samples
    // cover the inner part of the table; the cells holding the specular rows must be OFF.
    let sensor = GenericSensorSpec {
        pupil_ring_radii_m: vec![0.0],
        pupils_per_ring: 1,
        ..GenericSensorSpec::default()
    };
    let target = StudyTargetVariant::eink(15.0, 0.20, 525.0);
    let pose = NamedPose {
        name: "flat".into(),
        pose: Pose3::from_xyz_deg_translation(0.0, 0.0, 0.0, [0.0, 0.0, 0.175]),
    };
    let rig_in = generic_rig_input(&sensor, &target, vec![pose]);
    let mut design = flat_table_candidate(16, 3, 0.40, false, None);
    design.led_array.banks[0].wavelength_nm = 525.0;
    let tr = build_station_transport(&design, None, &[(&rig_in, &[0])], &build_config(5));
    let model = &tr.linear_model;
    let frame = model.pose_frame(&sensor.id, 0).expect("pose frame");
    let params = SectorMaskParams {
        margin_deg: 15.0,
        ..SectorMaskParams::default()
    };
    let mask = geometric_channel_mask(&design, frame, [5, 5], &params).expect("table");
    let n = model.n_channels();
    assert_eq!(mask.len(), n);
    let on = mask.iter().filter(|&&m| m).count();
    assert!(on > 0 && on < n, "{on}/{n}");
    // Total specular and diffuse per channel over all rows.
    let s_tot: Vec<f64> = (0..n)
        .map(|j| (0..model.n_rows()).map(|r| model.s_rate[r][j]).sum())
        .collect();
    let d_tot: Vec<f64> = (0..n)
        .map(|j| (0..model.n_rows()).map(|r| model.d_white_rate[r][j]).sum())
        .collect();
    let s_all: f64 = s_tot.iter().sum();
    let s_on: f64 = (0..n).filter(|&j| mask[j]).map(|j| s_tot[j]).sum();
    let gdr_all = s_all / d_tot.iter().sum::<f64>();
    let gdr_on = s_on / (0..n).filter(|&j| mask[j]).map(|j| d_tot[j]).sum::<f64>();
    println!(
        "mask ON {on}/{n}: S share {:.4}, GDR all {gdr_all:.4} -> ON {gdr_on:.4}",
        s_on / s_all
    );
    let brightest = (0..n)
        .max_by(|&a, &b| s_tot[a].total_cmp(&s_tot[b]))
        .expect("channels");
    assert!(!mask[brightest], "the strongest glare cell is OFF");
    assert!(
        s_on <= 0.05 * s_all,
        "ON cells carry {:.3} of the glare",
        s_on / s_all
    );
    assert!(gdr_on < 0.2 * gdr_all);
    // Non-table designs are rejected.
    let ring = build_candidates(
        CandidateSet::Nominal,
        &GateContext {
            targets: Vec::new(),
            clearance_m: 0.01,
        },
        0.05,
    )
    .into_iter()
    .find(|c| c.group == "X")
    .expect("ring reference");
    assert!(geometric_channel_mask(&ring.design, frame, [5, 5], &params).is_err());
}

#[test]
fn sector_mask_control_uses_the_study_mask_at_one_global_level() {
    let sensor = GenericSensorSpec::default();
    let target = StudyTargetVariant::eink(15.0, 0.20, 525.0);
    let poses = [(0.0, 0.10), (24.0, 0.20)]
        .iter()
        .map(|&(tilt, z)| NamedPose {
            name: format!("t{tilt}_z{z}"),
            pose: Pose3::from_xyz_deg_translation(tilt, 0.0, 0.0, [0.0, 0.0, z]),
        })
        .collect();
    let rig_in = generic_rig_input(&sensor, &target, poses);
    let mut design = flat_table_candidate(12, 2, 0.35, false, None);
    design.led_array.banks[0].wavelength_nm = 525.0;
    let tr = build_station_transport(&design, None, &[(&rig_in, &[0, 1])], &build_config(5));
    let model = &tr.linear_model;
    let policy = ControlPolicy::SectorMask {
        margin_deg: 15.0,
        min_on_fraction: 0.25,
    };
    let constraints = ControlConstraints {
        pwm_bits: None,
        ..ControlConstraints::default()
    };
    let solution = solve_station_control(&design, model, &policy, &constraints, &[0], &[1], false)
        .expect("solve");
    assert_eq!(policy.label(), "sector_mask_m15");
    assert_eq!(solution.per_pose_commands.len(), 2);
    let params = SectorMaskParams {
        margin_deg: 15.0,
        min_on_fraction: 0.25,
        ..SectorMaskParams::default()
    };
    for entry in &solution.per_pose_commands {
        let frame = model
            .pose_frame(&sensor.id, entry.pose_index)
            .expect("frame");
        let mask = geometric_channel_mask(&design, frame, [5, 5], &params).expect("mask");
        let shot = &entry.shots[0];
        let level = shot.continuous_drives.iter().copied().fold(0.0, f64::max);
        assert!(level > 0.0 && level <= 1.0);
        for (j, (&d, &on)) in shot.continuous_drives.iter().zip(&mask).enumerate() {
            assert_eq!(
                d,
                if on { level } else { 0.0 },
                "pose {} channel {j}",
                entry.pose_id
            );
        }
        assert!(
            (constraints.exposure_bounds_ms[0]..=constraints.exposure_bounds_ms[1])
                .contains(&shot.exposure_ms)
        );
        // No row of the pose exceeds the well limit.
        for r in (0..model.n_rows()).filter(|&r| model.rows[r].pose_index == entry.pose_index) {
            let (dw, _, s, amb, dark) =
                model.eval_row_electrons(r, &shot.quantized_drives, shot.exposure_ms);
            let limit = constraints.max_well_fraction * model.camera_full_well_e[r];
            assert!(dw + s + amb + dark <= limit * (1.0 + 1e-9), "row {r}");
        }
    }
    // Non-table designs are rejected.
    let ring = AnnularStationDesign {
        family: StationCandidateFamily::DirectRingReference {
            radius_m: 0.16,
            z_m: 0.01,
            aim_z_m: 0.2,
        },
        ..design.clone()
    };
    assert!(solve_station_control(&ring, model, &policy, &constraints, &[0], &[1], false).is_err());
}

/// Small study: a few poses, one target, two tables with every policy.
fn small_study() -> StationStudySpec {
    let mut target = StudyTargetVariant::eink(15.0, 0.20, 525.0);
    target.sample_grid = [3, 3];
    let mut spec = StationStudySpec {
        sampler: PoseSamplerSpec {
            z_levels_m: vec![0.10, 0.25],
            tilt_levels_deg: vec![0.0, 24.0],
            tilt_azimuths_deg: vec![0.0, 22.5],
            lateral_offset_fractions: vec![0.0],
            ..PoseSamplerSpec::default()
        },
        targets: vec![target],
        ..StationStudySpec::default()
    };
    if let Some(sensor) = spec.generic_sensor.as_mut() {
        sensor.pupil_ring_radii_m = vec![0.0, 0.06];
        sensor.pupils_per_ring = 2;
    }
    spec.candidates = spec
        .build_candidates(CandidateSet::Nominal)
        .expect("candidates")
        .into_iter()
        .filter(|c| c.group == "T1")
        .take(2)
        .collect();
    spec
}

#[test]
fn oracle_is_never_worse_than_the_geometric_mask_and_the_study_is_deterministic() {
    let spec = small_study();
    let report = run_station_study(&spec, None, None).expect("study");
    assert!(!report.cancelled);
    assert_eq!(report.jobs.len(), 2);
    let max_gdr = spec.thresholds.max_gdr;
    for job in &report.jobs {
        let by_label = |prefix: &str| {
            job.policies
                .iter()
                .find(|p| p.label.starts_with(prefix))
                .unwrap_or_else(|| panic!("{prefix}"))
        };
        let (all_on, geo, oracle) = (by_label("all_on"), by_label("geo_"), by_label("oracle_"));
        let n = oracle.poses[0].mask.len();
        let floor = (0.25 * n as f64).ceil() as usize;
        for ((a, g), o) in all_on.poses.iter().zip(&geo.poses).zip(&oracle.poses) {
            assert_eq!(
                (a.pose_id.as_str(), g.pose_id.as_str()),
                (o.pose_id.as_str(), o.pose_id.as_str())
            );
            assert!(
                o.max_gdr <= a.max_gdr + 1e-12,
                "{}: oracle {} > all-ON {}",
                o.pose_id,
                o.max_gdr,
                a.max_gdr
            );
            if g.mask.iter().filter(|&&m| m).count() >= floor {
                assert!(
                    o.max_gdr <= g.max_gdr.max(max_gdr) + 1e-12,
                    "{}: oracle {} > geometric {}",
                    o.pose_id,
                    o.max_gdr,
                    g.max_gdr
                );
            }
            assert!(o.mask.iter().filter(|&&m| m).count() >= floor);
        }
        let agg = &oracle.aggregate;
        assert_eq!(agg.n_poses_reachable, oracle.poses.len());
        assert!(agg.feasible_share_all <= agg.feasible_share_reachable + 1e-12);
    }
    // Deterministic, byte-identical JSON across runs (parallel jobs, ordered output).
    let again = run_station_study(&spec, None, None).expect("study");
    let json = serde_json::to_string(&report).expect("json");
    assert_eq!(json, serde_json::to_string(&again).expect("json"));
    let back: StationStudyReport = serde_json::from_str(&json).expect("round trip");
    assert_eq!(back, report);
    // Cancellation before the start skips every job.
    let cancel = std::sync::atomic::AtomicBool::new(true);
    let cancelled = run_station_study(&spec, Some(&cancel), None).expect("study");
    assert!(cancelled.cancelled && cancelled.jobs.is_empty());
}

#[test]
fn flat_table_search_respects_the_budget_and_orders_by_severity() {
    let spec = small_study();
    let search = FlatTableSearchSpec {
        n_sectors: vec![8, 12],
        n_rings: vec![1, 2],
        outer_radii_m: vec![0.35],
        top_k: 1,
        max_evals: 6,
        search_sample_grid: 3,
        finalist_sample_grid: 4,
        n_finalists: 1,
        ..FlatTableSearchSpec::default()
    };
    let result = optimize_flat_table(&spec, &search, None).expect("search");
    assert_eq!(result.log.len(), 6, "4 grid points + 2 polish evaluations");
    assert!(!result.cancelled);
    assert_eq!(result.log.iter().filter(|e| e.stage == "grid").count(), 4);
    let mut ids: Vec<String> = result.log.iter().map(|e| e.params.id()).collect();
    ids.sort();
    ids.dedup();
    assert_eq!(ids.len(), 6, "no design is evaluated twice");
    for e in &result.log {
        assert_eq!(e.sample_grid, 3);
        // Implementable policies only; `best` is the better of the two under the study order.
        let labels: Vec<&str> = e.rows.iter().map(|r| r.policy.as_str()).collect();
        assert_eq!(labels.len(), 2);
        assert!(labels.contains(&"all_on") && labels.contains(&"balanced"));
        assert_eq!(e.best, e.rows[0]);
        assert!(severity_cmp(&e.rows[0], &e.rows[1]).is_lt());
        // One summary per policy, target and sensor, with every height level.
        assert_eq!(e.jobs.len(), 2);
        for job in &e.jobs {
            assert_eq!(job.per_z.len(), 2);
            for z in &job.per_z {
                assert!(z.level_min <= z.level_median && z.level_median <= z.level_max);
                assert!(z.median_total_electrical_w <= z.max_total_electrical_w + 1e-12);
            }
        }
        // Balanced never has more severe pairs than all-ON.
        let severe = |label: &str| {
            e.jobs
                .iter()
                .find(|j| j.policy == label)
                .map(|j| j.severity.severe_share)
                .expect("job")
        };
        assert!(severe("balanced") <= severe("all_on") + 1e-12);
    }
    // Pareto members are not dominated on (severe, degraded, radius, channels, power).
    assert!(!result.pareto.is_empty());
    for &i in &result.pareto {
        let a = &result.log[i].best;
        for other in &result.log {
            let b = &other.best;
            let dominates = b.severe_share <= a.severe_share
                && b.degraded_share <= a.degraded_share
                && b.outer_radius_m <= a.outer_radius_m
                && b.n_channels <= a.n_channels
                && b.max_median_electrical_w <= a.max_median_electrical_w
                && (b.severe_share < a.severe_share
                    || b.degraded_share < a.degraded_share
                    || b.outer_radius_m < a.outer_radius_m
                    || b.n_channels < a.n_channels
                    || b.max_median_electrical_w < a.max_median_electrical_w);
            assert!(!dominates, "Pareto member {i} is dominated");
        }
    }
    // Finalists: the best design of the log (plus possibly the simplest equivalent), on the
    // finalist grid, with the `balanced_oracle` bound.
    let best = result
        .log
        .iter()
        .min_by(|a, b| severity_cmp(&a.best, &b.best))
        .expect("log");
    assert!(!result.finalists.is_empty() && result.finalists.len() <= 2);
    assert!(result.finalists.iter().any(|f| f.params == best.params));
    for f in &result.finalists {
        assert_eq!((f.stage.as_str(), f.sample_grid), ("finalist", 4));
        assert!(f.rows.iter().any(|r| r.policy == "balanced_oracle"));
        assert_ne!(f.best.policy, "balanced_oracle");
    }
    assert_eq!(
        result,
        optimize_flat_table(&spec, &search, None).expect("search")
    );
    let cancel = std::sync::atomic::AtomicBool::new(true);
    let cancelled = optimize_flat_table(&spec, &search, Some(&cancel)).expect("search");
    assert!(cancelled.cancelled && cancelled.log.is_empty() && cancelled.finalists.is_empty());
}

#[test]
fn mask_pose_error_of_zero_reproduces_the_study() {
    let mut spec = small_study();
    spec.candidates.truncate(1);
    spec.candidates[0].policies.retain(|p| {
        matches!(
            p,
            StudyPolicy::GeometricMask(_) | StudyPolicy::BalancedMask { .. }
        )
    });
    let report = run_station_study(&spec, None, None).expect("study");
    let zero = MaskPoseOffset {
        label: "zero".into(),
        translation_m: [0.0; 3],
        rotation_deg: [0.0; 3],
    };
    let rows = mask_pose_error_study(&spec, &[zero], None)
        .expect("pose error")
        .expect("not cancelled");
    assert_eq!(rows.len(), spec.candidates[0].policies.len());
    for row in &rows {
        let study = report.jobs[0]
            .policies
            .iter()
            .find(|p| p.label == row.policy)
            .expect("policy");
        assert_eq!(row.severity, study.aggregate.severity, "{}", row.policy);
    }
    // A real offset changes the masks but stays deterministic.
    let offsets = MaskPoseOffset::standard_set(0.002, 1.0);
    let a = mask_pose_error_study(&spec, &offsets, None).expect("pose error");
    let b = mask_pose_error_study(&spec, &offsets, None).expect("pose error");
    assert_eq!(a, b);
    assert_eq!(
        a.expect("rows").len(),
        4 * spec.candidates[0].policies.len()
    );
    let cancel = std::sync::atomic::AtomicBool::new(true);
    assert!(
        mask_pose_error_study(&spec, &offsets, Some(&cancel))
            .expect("pose error")
            .is_none()
    );
}

#[test]
fn all_on_table_irradiance_follows_the_sin2_closed_form() {
    // Lambertian annulus r ∈ [a, b] of radiance L at distance z below a small horizontal target on
    // the axis: E = π L (b²/(b²+z²) − a²/(a²+z²)).
    let (a, b) = (0.125, 0.35);
    let family = table(a, b, 1, 1, vec![], 0.0);
    let design = table_design(family, QuadratureSpec::coarse());
    let poses = [0.05, 0.20]
        .iter()
        .map(|&z| NamedPose {
            name: format!("z{z}"),
            pose: Pose3::from_xyz_deg_translation(0.0, 0.0, 0.0, [0.0, 0.0, z]),
        })
        .collect();
    let material = get_material_preset("eink_satin").expect("satin");
    let rig_in = upward_rig_input(0.004, material, poses);
    let tr = build_station_transport(&design, None, &[(&rig_in, &[])], &build_config(3));
    let rows = evaluate_unit_irradiance_rows(&design, &tr, &rig_in, &[0, 1], 3, 3);
    let centre = |p: usize| {
        let r = &rows[p];
        let k = (0..r.sample_target_xy_m.len())
            .min_by(|&i, &j| {
                let n = |q: [f64; 2]| q[0].hypot(q[1]);
                n(r.sample_target_xy_m[i]).total_cmp(&n(r.sample_target_xy_m[j]))
            })
            .expect("samples");
        r.e_w_m2[k][0]
    };
    let form = |z: f64| b * b / (b * b + z * z) - a * a / (a * a + z * z);
    let expected = form(0.05) / form(0.20);
    let ratio = centre(0) / centre(1);
    println!("E(50 mm)/E(200 mm) = {ratio:.5}, closed form {expected:.5}");
    assert!(rel(ratio, expected) <= 0.03, "{ratio} vs {expected}");
}

// ---------------------------------------------------------------------------------------------
// Serialization
// ---------------------------------------------------------------------------------------------

#[test]
fn study_types_round_trip_and_legacy_json_still_parses() {
    let spec = StationStudySpec::default();
    let json = serde_json::to_string(&spec).expect("json");
    let back: StationStudySpec = serde_json::from_str(&json).expect("parse");
    assert_eq!(back, spec);
    // Partial spec: every omitted field takes its default.
    let partial: StationStudySpec = serde_json::from_str(r#"{"seed": 3}"#).expect("partial");
    assert_eq!(partial.seed, 3);
    assert_eq!(partial.volume, WorkVolumeShape::default());
    // Policies are tagged.
    let p = StudyPolicy::OracleMask {
        max_gdr: 0.05,
        min_on_fraction: 0.25,
    };
    let back: StudyPolicy =
        serde_json::from_str(&serde_json::to_string(&p).expect("json")).expect("parse");
    assert_eq!(back, p);
    // New optional fields stay out of legacy payloads.
    let q = serde_json::to_value(QuadratureSpec::coarse()).expect("json");
    assert!(q.get("specular").is_none());
    let v = serde_json::to_value(VolumeFieldSpec::default()).expect("json");
    assert!(v.get("shape").is_none());
    let legacy: VolumeFieldSpec = serde_json::from_str("{}").expect("legacy");
    assert!(legacy.shape.is_none());
}

#[test]
fn parallel_transport_rows_equal_the_sequential_build() {
    // 16 × 3 table, generic sensor, several poses: the per-(camera, sample) rows built on many
    // threads are bit-identical (same order, same values) to a one-thread build.
    let mut spec = small_study();
    spec.targets[0].sample_grid = [5, 4];
    let candidate = flat_table_candidate(16, 3, 0.40, false, None);
    spec.candidates = vec![calib_light_core::StudyCandidate {
        id: candidate.id.clone(),
        group: "T1".into(),
        design: candidate,
        policies: vec![StudyPolicy::AllOn],
    }];
    let pose_ids: Vec<String> = spec.pose_sets().expect("poses")[0]
        .poses
        .iter()
        .map(|p| p.id.clone())
        .collect();
    let build = || {
        calib_light_core::PreparedStudyJob::prepare(
            &spec,
            &spec.candidates[0].id,
            &spec.targets[0].id,
            "generic",
            &pose_ids,
        )
        .expect("prepare")
        .transport()
        .linear_model
        .clone()
    };
    let pool = |n| {
        rayon::ThreadPoolBuilder::new()
            .num_threads(n)
            .build()
            .expect("pool")
    };
    let sequential = pool(1).install(build);
    let parallel = pool(4).install(build);
    assert!(!sequential.rows.is_empty());
    assert_eq!(parallel, sequential);
    assert_eq!(
        serde_json::to_string(&parallel).expect("json"),
        serde_json::to_string(&sequential).expect("json")
    );
}
