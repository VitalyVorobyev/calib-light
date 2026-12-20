//! Acceptance tests for the flat sectorized Lambertian light table
//! ([`StationCandidateFamily::FlatSectorTable`]), its near-field transport accuracy, the analytic
//! polygon irradiance reference, and bit-stable behaviour of the legacy families.
//!
//! Frames: station frame == world frame (rig at identity); the table lies in `z = 0` emitting
//! toward `+Z`; the camera sits at the origin looking along `+Z` through the table's central hole;
//! the target front normal is `(0, 0, -1)` in the target frame.

use std::f64::consts::PI;

use calib_light_core::{
    AnnularStationDesign, BaffleLipSpec, CameraRig, FlatTableLayout, NamedPose,
    NearFieldRefinement, PolarizationState, Pose3, QuadratureSpec, RadiosityConfig, RigPriority,
    RigStationInput, StationCandidateFamily, StationTransport, SurfaceModel, Tagged,
    TargetMaterial, TargetSpec, ToolEnvelopeSpec, TransportBuildConfig, build_station_transport,
    evaluate_quadrature_convergence, evaluate_station_visibility_diagnostics, get_material_preset,
    get_preset, quantize_drives,
};
use etendue_radiometry::polygon_irradiance;
use nalgebra::{Point3, Vector3};

const R_IN: f64 = 0.125;
const R_OUT: f64 = 0.35;
/// Optical power per channel at unit drive (W): bank 0 of the default LED array.
const LED_POWER_W: f64 = 1.0;
const TRANSMISSION: f64 = 0.8;
const N_SECTORS: usize = 8;
/// Interior ring boundaries (m) of the three-ring reference table.
const RING_SPLITS: [f64; 2] = [0.2, 0.28];
/// Chords per arc when polygonizing cells for the analytic reference.
const ARC_SEGMENTS: usize = 96;

// ---------------------------------------------------------------------------------------------
// Fixtures
// ---------------------------------------------------------------------------------------------

fn table_family(
    n_rings: usize,
    ring_split_radii_m: Vec<f64>,
    ring_trim: Vec<f64>,
    rotate_rz_deg: f64,
) -> StationCandidateFamily {
    StationCandidateFamily::FlatSectorTable {
        inner_radius_m: R_IN,
        outer_radius_m: R_OUT,
        z_m: 0.0,
        n_sectors: N_SECTORS,
        n_rings,
        ring_split_radii_m,
        rotate_rz_deg,
        ring_trim,
        off_reflectance: 0.5,
        transmission: TRANSMISSION,
        rim_tilt_deg: 45.0,
        rim_height_m: 0.0,
        fill_ring: None,
    }
}

/// Three rings whose trims are proportional to their cell areas, so every cell has the same
/// radiance at equal drive.
fn uniform_radiance_family() -> StationCandidateFamily {
    let bounds = [R_IN, RING_SPLITS[0], RING_SPLITS[1], R_OUT];
    let areas: Vec<f64> = bounds
        .windows(2)
        .map(|w| w[1] * w[1] - w[0] * w[0])
        .collect();
    let max_area = areas.iter().copied().fold(0.0, f64::max);
    let trims = areas.iter().map(|a| a / max_area).collect();
    table_family(3, RING_SPLITS.to_vec(), trims, 10.0)
}

fn table_design(family: StationCandidateFamily) -> AnnularStationDesign {
    AnnularStationDesign {
        id: "flat_table".into(),
        name: "Flat sector table".into(),
        family,
        baffle: BaffleLipSpec {
            enabled: false,
            ..BaffleLipSpec::default()
        },
        holder_radius_m: 0.0,
        quadrature: QuadratureSpec::medium(),
        ..AnnularStationDesign::default()
    }
}

/// Lambertian target (no specular lobe, no cover layer): `d_white = e_per_radiance * rho/pi * E`.
fn lambertian_target() -> TargetMaterial {
    let mut material = get_material_preset("matte_paper").expect("matte_paper preset");
    material.surface_model = SurfaceModel::EmpiricalDielectric;
    material.specular_scale = Tagged::assumed(0.0, None);
    material
}

/// Upward-looking unpolarized camera at the origin with a very wide field of view.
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
            world_se3_rig: Pose3::identity(),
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

fn receiver_pose(name: &str, xyz_m: [f64; 3], tilt_x_deg: f64, tilt_y_deg: f64) -> NamedPose {
    NamedPose {
        name: name.into(),
        pose: Pose3::from_xyz_deg_translation(tilt_x_deg, tilt_y_deg, 0.0, xyz_m),
    }
}

fn build_config(grid: usize) -> TransportBuildConfig {
    TransportBuildConfig {
        sample_grid_nx: grid,
        sample_grid_ny: grid,
        radiosity: RadiosityConfig::default(),
        ambient_w_m2: 0.0,
        ambient_wavelength_nm: 405.0,
        use_cache: false,
    }
}

fn transport_for(
    design: &AnnularStationDesign,
    rig_in: &RigStationInput,
    cfg: &TransportBuildConfig,
) -> std::sync::Arc<StationTransport> {
    let poses: Vec<usize> = (0..rig_in.poses.len()).collect();
    build_station_transport(design, None, &[(rig_in, &poses)], cfg)
}

/// World position and front normal of the receiver of response row `row`.
fn row_receiver(
    tr: &StationTransport,
    rig_in: &RigStationInput,
    row: usize,
) -> (Point3<f64>, Vector3<f64>) {
    let id = &tr.linear_model.rows[row];
    let pose = rig_in.poses[id.pose_index].pose.to_isometry();
    let [x, y] = id.sample_target_xy_m;
    (
        pose.transform_point(&Point3::new(x, y, 0.0)),
        pose.rotation * Vector3::new(0.0, 0.0, -1.0),
    )
}

/// Receiver irradiance (W/m^2) of `row` at `drives`, recovered from the white diffuse rate of the
/// Lambertian target exactly as the transport defines it.
fn row_irradiance(
    tr: &StationTransport,
    rig_in: &RigStationInput,
    row: usize,
    drives: &[f64],
) -> f64 {
    let (p, _) = row_receiver(tr, rig_in, row);
    let cam = &rig_in.rig.cameras[0];
    let w_se3_cam = cam.world_se3_cam(&rig_in.rig.world_se3_rig);
    let to_cam = Point3::from(w_se3_cam.translation.vector) - p;
    let dist = to_cam.norm();
    let dir_cam = (w_se3_cam.rotation.inverse() * (-to_cam / dist)).normalize();
    let mut unit_cam = cam.clone();
    unit_cam.exposure_ms = 1.0;
    let e_per_radiance = unit_cam
        .photometry()
        .electrons_per_unit_radiance(dir_cam.z.clamp(0.0, 1.0), 405.0);
    let rho = rig_in
        .target
        .material
        .white_diffuse
        .value
        .sample(405.0)
        .clamp(0.0, 1.0);
    let (d_white, ..) = tr.linear_model.eval_row_electrons(row, drives, 1.0);
    d_white / (e_per_radiance * rho / PI)
}

/// Radiance (W/(m^2 sr)) of table cell `(ring, sector)` at unit drive from first principles:
/// `L = transmission * trim * P / (pi * A_cell)`.
fn cell_radiance(layout: &FlatTableLayout, ring: usize, sector: usize) -> f64 {
    let area = layout
        .cell_extent(ring, sector)
        .expect("table cell")
        .area_m2();
    TRANSMISSION * layout.ring_trim[ring] * LED_POWER_W / (PI * area)
}

/// Counter-clockwise (seen from `+Z`) polygon of a cell: outer arc then inner arc reversed.
fn cell_polygon(layout: &FlatTableLayout, ring: usize, sector: usize) -> Vec<Point3<f64>> {
    let ext = layout.cell_extent(ring, sector).expect("table cell");
    let arc = |r: f64, k: usize| {
        let phi = ext.phi_start_rad
            + (ext.phi_end_rad - ext.phi_start_rad) * (k as f64) / (ARC_SEGMENTS as f64);
        Point3::new(r * phi.cos(), r * phi.sin(), ext.z_m)
    };
    (0..=ARC_SEGMENTS)
        .map(|k| arc(ext.r_outer_m, k))
        .chain((0..=ARC_SEGMENTS).rev().map(|k| arc(ext.r_inner_m, k)))
        .collect()
}

/// Analytic irradiance (W/m^2) of all table cells at `drives` on receiver `(p, n)`.
fn analytic_irradiance(
    layout: &FlatTableLayout,
    drives: &[f64],
    p: Point3<f64>,
    n: Vector3<f64>,
) -> f64 {
    let mut total = 0.0;
    for ring in 0..layout.n_rings {
        for sector in 0..layout.n_sectors {
            let drive = drives[ring * layout.n_sectors + sector];
            if drive != 0.0 {
                let radiance = drive * cell_radiance(layout, ring, sector);
                total += polygon_irradiance(radiance, &cell_polygon(layout, ring, sector), &p, &n);
            }
        }
    }
    total
}

fn one_hot(n: usize, j: usize) -> Vec<f64> {
    let mut drives = vec![0.0; n];
    drives[j] = 1.0;
    drives
}

fn rel_err(value: f64, reference: f64) -> f64 {
    (value - reference).abs() / reference.abs().max(1e-300)
}

// ---------------------------------------------------------------------------------------------
// Analytic reference
// ---------------------------------------------------------------------------------------------

/// Brute-force `int L cos_e+ cos_r+ / d^2 dA` over parallelogram `v0 + s e1 + t e2` (front normal
/// `e1 x e2`), midpoint rule on an `n x n` grid.
fn brute_force_parallelogram(
    radiance: f64,
    v0: Point3<f64>,
    e1: Vector3<f64>,
    e2: Vector3<f64>,
    p: Point3<f64>,
    n_r: Vector3<f64>,
    n: usize,
) -> f64 {
    let n_e = e1.cross(&e2).normalize();
    let d_area = e1.cross(&e2).norm() / ((n * n) as f64);
    let mut sum = 0.0;
    for i in 0..n {
        for k in 0..n {
            let x = v0 + e1 * ((i as f64 + 0.5) / n as f64) + e2 * ((k as f64 + 0.5) / n as f64);
            let d = x - p;
            let r2 = d.norm_squared();
            let dir = d / r2.sqrt();
            let cos_e = n_e.dot(&(-dir)).max(0.0);
            let cos_r = n_r.dot(&dir).max(0.0);
            sum += cos_e * cos_r / r2;
        }
    }
    radiance * sum * d_area
}

#[test]
fn analytic_polygon_irradiance_matches_brute_force_quadrature() {
    let radiance = 37.0;
    let v0 = Point3::new(-0.05, 0.08, 0.02);
    let e1 = Vector3::new(0.12, 0.01, 0.015);
    let e2 = Vector3::new(-0.02, 0.09, 0.03);
    let polygon = [v0, v0 + e1, v0 + e1 + e2, v0 + e2];
    let face = e1.cross(&e2).normalize();
    let centroid = v0 + (e1 + e2) * 0.5;
    let side = e1.normalize();

    // (label, receiver, receiver normal, expect horizon clipping)
    let cases = [
        (
            "off_axis_tilted_unclipped",
            centroid + side * 0.03 + face * 0.15,
            (-face + side * 0.25).normalize(),
            false,
        ),
        (
            "off_axis_tilted_horizon_clipped",
            centroid + side * 0.02 + face * 0.02,
            (-face + side * 1.6).normalize(),
            true,
        ),
    ];
    for (label, p, n_r, clipped) in cases {
        let heights: Vec<f64> = polygon.iter().map(|v| n_r.dot(&(v - p))).collect();
        let straddles = heights.iter().any(|h| *h < 0.0) && heights.iter().any(|h| *h > 0.0);
        assert_eq!(
            straddles, clipped,
            "{label}: unexpected horizon configuration"
        );
        let analytic = polygon_irradiance(radiance, &polygon, &p, &n_r);
        let brute = brute_force_parallelogram(radiance, v0, e1, e2, p, n_r, 900);
        assert!(analytic > 0.0, "{label}: expected a positive irradiance");
        assert!(
            rel_err(analytic, brute) < 1e-3,
            "{label}: analytic {analytic:.6e} vs brute force {brute:.6e}"
        );
    }

    // A receiver behind the emitting face receives nothing.
    let behind = centroid - face * 0.05;
    assert_eq!(polygon_irradiance(radiance, &polygon, &behind, &face), 0.0);
}

// ---------------------------------------------------------------------------------------------
// Near-field transport accuracy
// ---------------------------------------------------------------------------------------------

#[test]
fn on_axis_irradiance_matches_closed_form_annulus() {
    let design = table_design(uniform_radiance_family());
    let layout = design
        .family
        .flat_table_layout()
        .expect("flat table layout");
    let radiance = cell_radiance(&layout, 0, 0);
    for ring in 0..layout.n_rings {
        assert!(rel_err(cell_radiance(&layout, ring, 3), radiance) < 1e-12);
    }
    let heights_m = [0.05, 0.15, 0.30];
    let poses = heights_m
        .iter()
        .map(|&z| receiver_pose(&format!("z{z}"), [0.0, 0.0, z], 0.0, 0.0))
        .collect();
    let rig_in = upward_rig_input(0.02, lambertian_target(), poses);
    let tr = transport_for(&design, &rig_in, &build_config(3));
    let all_on = vec![1.0; layout.n_channels()];
    let sin2 = |r: f64, z: f64| r * r / (r * r + z * z);
    for (pose_index, &z) in heights_m.iter().enumerate() {
        let row = tr
            .linear_model
            .rows
            .iter()
            .position(|r| r.pose_index == pose_index && r.sample_target_xy_m == [0.0, 0.0])
            .expect("on-axis row");
        let transport = row_irradiance(&tr, &rig_in, row, &all_on);
        let closed_form = PI * radiance * (sin2(R_OUT, z) - sin2(R_IN, z));
        let err = rel_err(transport, closed_form);
        println!(
            "z={z:.3} m: transport {transport:.6} W/m^2, closed form {closed_form:.6}, rel {err:.2e}"
        );
        assert!(
            err < 0.01,
            "z={z}: transport {transport} vs closed form {closed_form}"
        );
    }
}

#[test]
fn near_field_off_axis_and_tilted_receivers_match_analytic_polygons() {
    let design = table_design(uniform_radiance_family());
    let layout = design
        .family
        .flat_table_layout()
        .expect("flat table layout");
    let poses = vec![
        receiver_pose("off_axis", [0.10, 0.03, 0.05], 0.0, 0.0),
        receiver_pose("tilt_x_24", [0.0, 0.0, 0.05], 24.0, 0.0),
        receiver_pose("off_axis_tilt_y_24", [0.15, -0.07, 0.05], 0.0, 24.0),
    ];
    let rig_in = upward_rig_input(0.06, lambertian_target(), poses);
    let tr = transport_for(&design, &rig_in, &build_config(3));
    let n_ch = layout.n_channels();
    let all_on = vec![1.0; n_ch];
    let mut checked_rows = vec![0_usize; 3];
    let mut worst = 0.0_f64;
    for row in 0..tr.linear_model.n_rows() {
        let (p, n) = row_receiver(&tr, &rig_in, row);
        let total = analytic_irradiance(&layout, &all_on, p, n);
        let err = rel_err(row_irradiance(&tr, &rig_in, row, &all_on), total);
        worst = worst.max(err);
        assert!(err < 0.02, "row {row}: all-on rel error {err:.3e}");
        for j in 0..n_ch {
            let drives = one_hot(n_ch, j);
            let reference = analytic_irradiance(&layout, &drives, p, n);
            if reference > 0.05 * total {
                let err = rel_err(row_irradiance(&tr, &rig_in, row, &drives), reference);
                worst = worst.max(err);
                assert!(err < 0.02, "row {row}, channel {j}: rel error {err:.3e}");
            }
        }
        checked_rows[tr.linear_model.rows[row].pose_index] += 1;
    }
    println!("worst near-field rel error {worst:.3e}, rows per pose {checked_rows:?}");
    assert!(
        checked_rows.iter().all(|&n| n >= 5),
        "too few visible rows: {checked_rows:?}"
    );
}

#[test]
fn quadrature_levels_converge_for_diffuse_and_specular() {
    let design = table_design(uniform_radiance_family());
    // Satin cover (GGX roughness 0.18): its specular lobe is resolvable by surface quadrature.
    let mut material = get_material_preset("eink_satin").expect("eink_satin preset");
    material.surface_model = SurfaceModel::EmpiricalDielectric;
    let poses = vec![
        receiver_pose("near", [0.08, 0.02, 0.05], 0.0, 0.0),
        receiver_pose("near_tilted", [0.05, -0.03, 0.06], 24.0, 0.0),
        receiver_pose("mid", [0.10, 0.06, 0.12], 0.0, 12.0),
    ];
    let rig_in = upward_rig_input(0.06, material, poses);
    let pose_indices: Vec<usize> = (0..rig_in.poses.len()).collect();
    let n_ch = design
        .family
        .flat_table_layout()
        .expect("layout")
        .n_channels();
    let report = evaluate_quadrature_convergence(
        &design,
        &[(&rig_in, &pose_indices)],
        &vec![1.0; n_ch],
        &build_config(3),
    );
    for level in &report.levels {
        println!(
            "{}: {} patches, mean diffuse {:.4} e-/ms, p95 glare {:.4} e-/ms",
            level.label, level.patch_count, level.mean_diffuse_rate_e_ms, level.p95_glare_rate_e_ms
        );
    }
    println!(
        "diffuse deltas {:.2e} -> {:.2e}, glare deltas {:.2e} -> {:.2e}",
        report.diffuse_rel_delta_1_to_2,
        report.diffuse_rel_delta_2_to_3,
        report.glare_rel_delta_1_to_2,
        report.glare_rel_delta_2_to_3
    );
    assert!(
        report.levels[2].p95_glare_rate_e_ms > 0.0,
        "scene must produce glare"
    );
    assert!(report.diffuse_rel_delta_2_to_3 <= report.diffuse_rel_delta_1_to_2);
    assert!(report.glare_rel_delta_2_to_3 <= report.glare_rel_delta_1_to_2);
    assert!(report.diffuse_rel_delta_2_to_3 <= 0.02);
    assert!(report.glare_rel_delta_2_to_3 <= 0.05);
    assert!(report.converged_within_tolerance);
}

// ---------------------------------------------------------------------------------------------
// Channel addressing, linearity and symmetry
// ---------------------------------------------------------------------------------------------

fn near_field_rig() -> RigStationInput {
    let poses = vec![
        receiver_pose("a", [0.07, 0.02, 0.05], 0.0, 0.0),
        receiver_pose("b", [-0.04, 0.05, 0.08], 18.0, 0.0),
    ];
    upward_rig_input(0.05, lambertian_target(), poses)
}

/// Max relative difference between `a` and `b` scaled by the largest magnitude in `b`.
fn max_rel_matrix_diff(a: &[Vec<f64>], b: &[Vec<f64>]) -> f64 {
    let scale = b
        .iter()
        .flatten()
        .fold(0.0_f64, |m, v| m.max(v.abs()))
        .max(1e-300);
    a.iter()
        .flatten()
        .zip(b.iter().flatten())
        .fold(0.0_f64, |m, (x, y)| m.max((x - y).abs()))
        / scale
}

#[test]
fn channels_follow_ring_major_ids_and_rim_adds_one_ring() {
    let mut family = uniform_radiance_family();
    if let StationCandidateFamily::FlatSectorTable { rim_height_m, .. } = &mut family {
        *rim_height_m = 0.04;
    }
    let design = table_design(family);
    let layout = design.family.flat_table_layout().expect("layout");
    assert_eq!(layout.n_channels(), N_SECTORS * (3 + 1));
    let geom = design.resolve_geometry(None);
    assert_eq!(geom.channels.len(), N_SECTORS * (3 + 1));
    for (j, ch) in geom.channels.iter().enumerate() {
        let (ring, sector) = (j / N_SECTORS, j % N_SECTORS);
        assert_eq!(ch.channel_id, format!("s{sector}_r{ring}"));
        assert_eq!((ch.ring_idx, ch.sector_idx), (ring, sector));
        assert_eq!(
            calib_light_core::flat_table_channel_index(ring, sector, N_SECTORS),
            j
        );
    }
    // Every channel lights exactly the patches of its own cell, and the rim patches tilt inward.
    let tr = transport_for(&design, &near_field_rig(), &build_config(3));
    for (p_idx, patch) in tr.resolved_geom.patches.iter().enumerate() {
        let lit: Vec<usize> = tr.linear_model.patch_flux_per_unit_drive_w[p_idx]
            .iter()
            .enumerate()
            .filter(|(_, f)| **f > 0.0)
            .map(|(j, _)| j)
            .collect();
        assert_eq!(lit, vec![patch.ring_idx * N_SECTORS + patch.sector_idx]);
        if patch.ring_idx == 3 {
            let radial = Vector3::new(patch.pos_local[0], patch.pos_local[1], 0.0).normalize();
            assert!(Vector3::from(patch.normal_local).dot(&radial) < -0.5);
        }
    }
    // Emitted power equals transmitted LED power for every channel (radiometric convention).
    let opt = &tr.linear_model.channel_opt_w_per_unit;
    for j in 0..layout.n_channels() {
        let emitted: f64 = tr
            .linear_model
            .patch_flux_per_unit_drive_w
            .iter()
            .map(|r| r[j])
            .sum();
        assert!(rel_err(emitted, TRANSMISSION * opt[j]) < 1e-12);
    }
}

#[test]
fn superposition_rotation_and_ring_trim_are_exactly_linear() {
    let rig_in = near_field_rig();
    let cfg = build_config(3);
    let base = transport_for(
        &table_design(table_family(3, RING_SPLITS.to_vec(), vec![], 10.0)),
        &rig_in,
        &cfg,
    );
    let lm = &base.linear_model;
    let n_ch = lm.n_channels();
    assert_eq!(n_ch, N_SECTORS * 3);
    assert!(lm.n_rows() > 0);

    // Superposition: the sum of one-hot responses equals the all-on response.
    let all_on = vec![1.0; n_ch];
    for row in 0..lm.n_rows() {
        let (dw_all, db_all, s_all, ..) = lm.eval_row_electrons(row, &all_on, 1.0);
        let (mut dw, mut db, mut s) = (0.0, 0.0, 0.0);
        for j in 0..n_ch {
            let (a, b, c, ..) = lm.eval_row_electrons(row, &one_hot(n_ch, j), 1.0);
            (dw, db, s) = (dw + a, db + b, s + c);
        }
        assert!(rel_err(dw, dw_all) < 1e-9 && rel_err(db, db_all) < 1e-9);
        assert!((s - s_all).abs() <= 1e-9 * s_all.abs().max(1e-12));
    }

    // Rotating by one sector permutes channels: new (ring, k) == old (ring, k + 1).
    let sector_deg = 360.0 / N_SECTORS as f64;
    let rotated = transport_for(
        &table_design(table_family(
            3,
            RING_SPLITS.to_vec(),
            vec![],
            10.0 + sector_deg,
        )),
        &rig_in,
        &cfg,
    );
    let permute = |m: &[Vec<f64>]| -> Vec<Vec<f64>> {
        m.iter()
            .map(|row| {
                (0..n_ch)
                    .map(|j| {
                        let (ring, k) = (j / N_SECTORS, j % N_SECTORS);
                        row[ring * N_SECTORS + (k + 1) % N_SECTORS]
                    })
                    .collect()
            })
            .collect()
    };
    let rot = &rotated.linear_model;
    assert!(max_rel_matrix_diff(&rot.d_white_rate, &permute(&lm.d_white_rate)) < 1e-9);
    assert!(max_rel_matrix_diff(&rot.s_rate, &permute(&lm.s_rate)) < 1e-9);

    // Ring trim scales exactly the columns of its ring.
    let trim = 0.37;
    let trimmed = transport_for(
        &table_design(table_family(
            3,
            RING_SPLITS.to_vec(),
            vec![1.0, trim, 1.0],
            10.0,
        )),
        &rig_in,
        &cfg,
    );
    for (row_t, row_b) in trimmed
        .linear_model
        .d_white_rate
        .iter()
        .zip(&lm.d_white_rate)
    {
        for j in 0..n_ch {
            let expected = if j / N_SECTORS == 1 {
                trim * row_b[j]
            } else {
                row_b[j]
            };
            assert!((row_t[j] - expected).abs() <= 1e-9 * row_b[j].abs().max(1e-12));
        }
    }
}

#[test]
fn coplanar_cells_exchange_no_radiosity_while_rim_does() {
    let rig_in = near_field_rig();
    let mut rad_cfg = build_config(3);
    rad_cfg.radiosity = RadiosityConfig {
        enabled: true,
        ..RadiosityConfig::default()
    };
    let flat = table_design(uniform_radiance_family());
    let without = transport_for(&flat, &rig_in, &build_config(3));
    let with = transport_for(&flat, &rig_in, &rad_cfg);
    let stats = with
        .linear_model
        .radiosity_stats
        .as_ref()
        .expect("radiosity stats");
    assert_eq!(
        stats.max_form_factor_row_sum, 0.0,
        "coplanar cells must not see each other"
    );
    assert_eq!(stats.bounce_gain_ratio, 1.0);
    assert_eq!(
        with.linear_model.d_white_rate,
        without.linear_model.d_white_rate
    );

    // With an inclined rim the unlit cells act as passive reflectors (off_reflectance = 0.5).
    let mut family = uniform_radiance_family();
    if let StationCandidateFamily::FlatSectorTable { rim_height_m, .. } = &mut family {
        *rim_height_m = 0.05;
    }
    let rimmed = transport_for(&table_design(family), &rig_in, &rad_cfg);
    let stats = rimmed
        .linear_model
        .radiosity_stats
        .as_ref()
        .expect("radiosity stats");
    assert!(stats.max_form_factor_row_sum > 0.0 && stats.max_form_factor_row_sum < 1.0);
    assert!(
        stats.bounce_gain_ratio > 1.0,
        "rim/table inter-reflection must add light"
    );
}

// ---------------------------------------------------------------------------------------------
// Diagnostics, control and serialization
// ---------------------------------------------------------------------------------------------

#[test]
fn table_counts_no_direct_led_sight_but_reports_surface_stray() {
    let design = table_design(uniform_radiance_family());
    let mut rig_in = near_field_rig();
    let geom = design.resolve_geometry(None);
    let diagnose = |rig_in: &RigStationInput| {
        evaluate_station_visibility_diagnostics(
            &design,
            &geom,
            &rig_in.rig,
            &rig_in.poses[0].pose,
            rig_in.target.width_m,
            rig_in.target.height_m,
            &rig_in.tool,
        )
    };
    // The upward camera never has the table's emitting face in front of its pupil.
    let upward = diagnose(&rig_in);
    assert_eq!(upward.direct_led_to_pupil_total_hits, 0);
    assert!(upward.direct_led_to_target_leaking_channels.is_empty());
    assert_eq!(upward.max_direct_target_irradiance_w_m2, 0.0);
    assert_eq!(upward.max_out_of_fov_stray_w_m2, 0.0);

    // A camera above the table, tilted 50 deg outward, sees the cells as an extended diffuser.
    let world_se3_cam = Pose3::from_xyz_deg_translation(0.0, 50.0, 0.0, [0.05, 0.0, 0.03]);
    rig_in.rig.cameras[0].cam_se3_rig = world_se3_cam.inverse();
    let tilted = diagnose(&rig_in);
    assert_eq!(tilted.direct_led_to_pupil_total_hits, 0);
    assert!(tilted.direct_led_to_target_leaking_channels.is_empty());
    assert!(
        tilted.max_out_of_fov_stray_w_m2 > 0.0,
        "table surface must reach the pupil"
    );
}

#[test]
fn quantization_uses_the_driving_bank_lut_for_every_cell() {
    let mut design = table_design(uniform_radiance_family());
    design.led_array.banks[0].current_to_flux_lut = Some(vec![[0.0, 0.0], [0.5, 0.2], [1.0, 1.0]]);
    let tr = transport_for(&design, &near_field_rig(), &build_config(3));
    let n_ch = tr.linear_model.n_channels();
    let continuous = vec![0.5; n_ch];
    let (quantized, counts) = quantize_drives(&design, &tr.linear_model, &continuous, None);
    assert_eq!(quantized.len(), n_ch);
    assert!(quantized.iter().all(|q| (q - 0.2).abs() < 1e-12));
    assert!(counts.iter().all(|&c| c == 500));
}

/// `AnnularStationDesign::default()` serialized before the flat table existed.
const LEGACY_DEFAULT_DESIGN_JSON: &str = r#"{"id":"annular_bowl_405","name":"Indirect Annular Bowl (405 nm, 8x2)","mount":{"frame":"rig"},"family":{"kind":"annular_bowl","inner_radius_m":0.134,"outer_radius_m":0.255,"base_z_m":0.008,"rise_m":0.088,"exponent_p":1.65},"material":{"id":"ptfe_spectralon","name":"PTFE / Spectralon","reflectance_curve":{"value":{"points":[[365.0,0.94],[405.0,0.955],[450.0,0.97],[525.0,0.98],[630.0,0.985],[850.0,0.985]]},"provenance":"datasheet","note":"Representative sintered PTFE diffuse reflectance curve"},"scatter_fwhm_deg":120.0,"depolarizing":true,"output_polarizer":"unpolarized"},"baffle":{"enabled":true,"inner_radius_m":0.12,"outer_radius_m":0.125,"z_bottom_m":-0.01,"z_top_m":0.068,"overhang_inner_m":0.0,"reflectance":0.03},"led_array":{"n_sectors":8,"rotate_rz_deg":0.0,"banks":[{"bank_id":"b0_low","radius_m":0.13,"z_m":0.022,"aim_elevation_deg":18.0,"aim_azimuth_offset_deg":0.0,"fwhm_deg":45.0,"wavelength_nm":405.0,"max_optical_power_w_per_led":{"value":1.0,"provenance":"assumed","note":"Assumed nominal 405 nm LED radiant flux per channel"},"electrical_efficiency_opt_per_elec":{"value":0.35,"provenance":"assumed","note":"Nominal 405 nm LED wall-plug efficiency"},"emitter_radius_mm":1.8,"polarization":"unpolarized"},{"bank_id":"b1_high","radius_m":0.13,"z_m":0.036,"aim_elevation_deg":34.0,"aim_azimuth_offset_deg":0.0,"fwhm_deg":45.0,"wavelength_nm":405.0,"max_optical_power_w_per_led":{"value":1.0,"provenance":"assumed","note":"Assumed nominal 405 nm LED radiant flux per channel"},"electrical_efficiency_opt_per_elec":{"value":0.35,"provenance":"assumed","note":"Nominal 405 nm LED wall-plug efficiency"},"emitter_radius_mm":1.8,"polarization":"unpolarized"}]},"quadrature":{"n_radial":6,"n_azimuth":32},"holder_radius_m":0.118,"holder_z_min_m":-0.055,"holder_z_max_m":-0.004,"transport_mode":"physical_visibility"}"#;

#[test]
fn legacy_design_json_deserializes_and_flat_table_round_trips() {
    let legacy: AnnularStationDesign =
        serde_json::from_str(LEGACY_DEFAULT_DESIGN_JSON).expect("legacy design JSON");
    assert_eq!(legacy, AnnularStationDesign::default());
    assert_eq!(
        legacy.quadrature.near_field,
        NearFieldRefinement::FamilyDefault
    );
    // Written back unchanged but for `MountFrame`'s tag, which is `kind` since scene version 2.
    assert_eq!(
        serde_json::to_string(&legacy).expect("serialize"),
        LEGACY_DEFAULT_DESIGN_JSON.replacen(
            r#""mount":{"frame":"rig"}"#,
            r#""mount":{"kind":"rig"}"#,
            1
        )
    );

    let mut table = table_design(uniform_radiance_family());
    table.quadrature.near_field = NearFieldRefinement::Enabled {
        max_size_over_distance: 0.05,
    };
    let json = serde_json::to_string(&table).expect("serialize table");
    let back: AnnularStationDesign = serde_json::from_str(&json).expect("deserialize table");
    assert_eq!(back, table);

    // Minimal table JSON: optional fields take their documented defaults.
    let minimal = r#"{"kind":"flat_sector_table","inner_radius_m":0.125,"outer_radius_m":0.35,"z_m":0.0,"n_sectors":12,"n_rings":2}"#;
    let family: StationCandidateFamily = serde_json::from_str(minimal).expect("minimal table");
    let layout = family.flat_table_layout().expect("layout");
    assert_eq!(
        layout.ring_boundaries_m,
        vec![R_IN, 0.5 * (R_IN + R_OUT), R_OUT]
    );
    assert_eq!(layout.ring_trim, vec![1.0, 1.0]);
    assert!(layout.rim.is_none());
    assert_eq!(layout.transmission, 0.78);
}

// ---------------------------------------------------------------------------------------------
// Legacy families: response pinned to values computed before the flat table was introduced
// ---------------------------------------------------------------------------------------------

/// `(label, family, radiosity, d_white sum, s sum, patch flux sum, mean optical throughput)`.
///
/// Re-pinned when light transport and readout moved to `etendue-radiometry` (calib-light ADR
/// 0006): `d_white` × 0.53–0.56 (the e-ink cover's diffuse transfer is the leaf's Saunderson
/// print transfer, the old double-pass Fresnel was 1.8–1.9× too bright), `s` × 1.02–1.09 (Smith's
/// exact GGX masking for the Schlick form), both × the camera equation at the focus setting's
/// working f-number (±2 % over these target distances); flux and throughput unchanged.
type LegacyPin = (
    &'static str,
    StationCandidateFamily,
    bool,
    f64,
    f64,
    f64,
    f64,
);

fn legacy_pins() -> Vec<LegacyPin> {
    let bowl = AnnularStationDesign::default().family;
    vec![
        (
            "bowl",
            bowl.clone(),
            false,
            107887.30111707281,
            15569.707869286764,
            5.192330925710297,
            0.32452068285689356,
        ),
        (
            "bowl_radiosity",
            bowl,
            true,
            116503.15258571669,
            16852.279652178266,
            5.691419462444273,
            0.35571371640276706,
        ),
        (
            "cone",
            StationCandidateFamily::AnnularCone {
                inner_radius_m: 0.134,
                outer_radius_m: 0.255,
                base_z_m: 0.008,
                rise_m: 0.088,
            },
            false,
            67247.41684939804,
            9929.781043181085,
            2.9180414223366733,
            0.18237758889604208,
        ),
        (
            "faceted",
            StationCandidateFamily::FacetedAnnulus {
                inner_radius_m: 0.134,
                outer_radius_m: 0.255,
                base_z_m: 0.008,
                rise_m: 0.088,
                exponent_p: 1.65,
                n_facets: 16,
                n_radial_rings: 2,
            },
            false,
            103346.50806561041,
            14414.431288550286,
            4.885371937448305,
            0.30533574609051906,
        ),
        (
            "wall",
            StationCandidateFamily::BowlWithSideWall {
                inner_radius_m: 0.134,
                outer_radius_m: 0.235,
                base_z_m: 0.008,
                rise_m: 0.070,
                exponent_p: 1.65,
                wall_height_m: 0.03,
                wall_flare_deg: 8.0,
            },
            false,
            135157.20152948325,
            17070.4991056416,
            6.797327807327236,
            0.42483298795795227,
        ),
        (
            "panels",
            StationCandidateFamily::DirectDiffusePanels {
                inner_radius_m: 0.14,
                outer_radius_m: 0.22,
                z_m: 0.03,
                tilt_inward_deg: 45.0,
                panel_height_m: 0.05,
                n_sectors: 8,
                transmission: 0.78,
            },
            false,
            231257.8755588102,
            55753.54929039651,
            12.480000000000011,
            0.7800000000000007,
        ),
        (
            "ring",
            StationCandidateFamily::DirectRingReference {
                radius_m: 0.15,
                z_m: 0.02,
                aim_z_m: 0.25,
            },
            false,
            28881.10989846462,
            56878.211449992916,
            0.0,
            0.0,
        ),
    ]
}

#[test]
fn legacy_family_responses_are_unchanged() {
    // Pinned on the pre-change code; bit-identical on the reference platform. The tolerance only
    // absorbs last-ulp libm differences (sin/cos/powf) across platforms.
    const TOL: f64 = 1e-12;
    let tricam = get_preset("tricam_compact_rig").expect("tricam_compact_rig preset");
    let rig_in = RigStationInput::from_scene("tricam", &tricam, RigPriority::PrimaryHard);
    let poses = [0_usize, 1];
    for (label, family, radiosity, dw_sum, s_sum, flux_sum, throughput) in legacy_pins() {
        let design = AnnularStationDesign {
            family,
            quadrature: QuadratureSpec::coarse(),
            ..AnnularStationDesign::default()
        };
        let cfg = TransportBuildConfig {
            sample_grid_nx: 4,
            sample_grid_ny: 4,
            radiosity: RadiosityConfig {
                enabled: radiosity,
                ..RadiosityConfig::default()
            },
            use_cache: false,
            ..TransportBuildConfig::default()
        };
        let tr = build_station_transport(&design, None, &[(&rig_in, &poses)], &cfg);
        let lm = &tr.linear_model;
        let sum = |m: &[Vec<f64>]| m.iter().flatten().sum::<f64>();
        let close = |a: f64, b: f64| (a - b).abs() <= TOL * b.abs().max(1.0);
        assert_eq!(lm.n_rows(), 91, "{label}: row count");
        assert!(
            close(sum(&lm.d_white_rate), dw_sum),
            "{label}: d_white sum {}",
            sum(&lm.d_white_rate)
        );
        assert!(
            close(sum(&lm.s_rate), s_sum),
            "{label}: s sum {}",
            sum(&lm.s_rate)
        );
        assert!(
            close(sum(&lm.patch_flux_per_unit_drive_w), flux_sum),
            "{label}: patch flux sum {}",
            sum(&lm.patch_flux_per_unit_drive_w)
        );
        assert!(
            close(lm.mean_optical_throughput, throughput),
            "{label}: throughput"
        );
    }
}
