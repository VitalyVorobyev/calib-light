//! Acceptance tests for the sector-mask controller (`calib_light_core::sector_mask`).
//!
//! Conventions under test: station frame with the table in `z = z_m`; target front normal
//! `(0, 0, −1)` in the target frame; cell index `j = ring · n_sectors + sector`.

use std::f64::consts::{PI, TAU};
use std::time::Instant;

use calib_light_core::camera::imx287_with_8mm_smount;
use calib_light_core::sector_mask::UNCONSTRAINED_CLEARANCE_DEG;
use calib_light_core::{
    MaskCamera, MaskFov, MaskTarget, Pose3, SectorMask, SectorMaskParams, SectorTableLayout,
    SpecularFootprint, compute_sector_mask, min_angle_to_cells_deg,
};
use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};

// ---------------------------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------------------------

/// Deterministic 64-bit LCG (Knuth MMIX constants); no external RNG dependency.
struct Lcg(u64);

impl Lcg {
    fn next_f64(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.next_f64()
    }

    fn index(&mut self, lo: usize, hi_inclusive: usize) -> usize {
        lo + ((self.next_f64() * (hi_inclusive - lo + 1) as f64) as usize).min(hi_inclusive - lo)
    }

    fn unit_vector(&mut self) -> Vector3<f64> {
        loop {
            let v = Vector3::new(
                self.range(-1.0, 1.0),
                self.range(-1.0, 1.0),
                self.range(-1.0, 1.0),
            );
            let n = v.norm();
            if n > 0.1 && n <= 1.0 {
                return v / n;
            }
        }
    }
}

/// Target pose: tilt `tilt_deg` about the station axis at azimuth `tilt_axis_deg` (in the XY
/// plane), centre at `centre_m`. With `tilt_axis_deg = 0` this is a rotation about `+X`.
fn tilted_pose(tilt_deg: f64, tilt_axis_deg: f64, centre_m: [f64; 3]) -> Pose3 {
    let axis_phi = tilt_axis_deg.to_radians();
    let axis = nalgebra::Unit::new_normalize(Vector3::new(axis_phi.cos(), axis_phi.sin(), 0.0));
    let rot = UnitQuaternion::from_axis_angle(&axis, tilt_deg.to_radians());
    Pose3::from_isometry(&Isometry3::from_parts(
        Translation3::new(centre_m[0], centre_m[1], centre_m[2]),
        rot,
    ))
}

/// Rotate a whole pose about the station `Z` axis by `angle_rad`.
fn rotate_pose_about_z(pose: &Pose3, angle_rad: f64) -> Pose3 {
    let rz = Isometry3::rotation(Vector3::z() * angle_rad);
    Pose3::from_isometry(&(rz * pose.to_isometry()))
}

fn rotate_point_about_z(p: [f64; 3], angle_rad: f64) -> [f64; 3] {
    let (s, c) = angle_rad.sin_cos();
    [c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]]
}

fn layout(n_sectors: usize, n_rings: usize, rotate_rz_deg: f64) -> SectorTableLayout {
    SectorTableLayout {
        n_sectors,
        n_rings,
        rotate_rz_deg,
        ..SectorTableLayout::default()
    }
}

fn params(margin_deg: f64, min_on_fraction: f64) -> SectorMaskParams {
    SectorMaskParams {
        margin_deg,
        min_on_fraction,
        ..SectorMaskParams::default()
    }
}

fn target(pose: Pose3, width_m: f64, height_m: f64) -> MaskTarget {
    MaskTarget {
        station_se3_target: pose,
        width_m,
        height_m,
        grid: [5, 5],
    }
}

fn centre_footprint<'a>(mask: &'a SectorMask, camera_id: &str) -> &'a SpecularFootprint {
    // The 5 × 5 grid is row-major in y then x; the centre is sample 12.
    mask.footprints
        .iter()
        .find(|f| f.camera_id == camera_id && f.sample_index == 12)
        .expect("centre footprint present")
}

/// Mirror direction (test-side re-derivation): unit direction from `q` toward the light that
/// a surface with unit normal `n` would reflect into `pupil`.
fn mirror(q: Vector3<f64>, n: Vector3<f64>, pupil: Vector3<f64>) -> Option<Vector3<f64>> {
    let v = (pupil - q).normalize();
    let ndv = n.dot(&v);
    (ndv > 0.0).then(|| (n * (2.0 * ndv) - v).normalize())
}

/// Angle (deg) between `axis` and `p − apex`, computed with `atan2` for accuracy near zero.
fn angle_deg(apex: &Vector3<f64>, axis: &Vector3<f64>, p: Vector3<f64>) -> f64 {
    let w = p - apex;
    axis.cross(&w).norm().atan2(axis.dot(&w)).to_degrees()
}

/// Brute-force oracle for one closed cell: dense `n × n` sampling in `(ρ, φ)` (edges included),
/// then multi-start zoom refinement around the best samples. Returns `(dense, refined)` minimum
/// angles in degrees; both are upper bounds of the true minimum.
fn oracle_cell_min_deg(
    table: &SectorTableLayout,
    cell: usize,
    apex: &Vector3<f64>,
    axis: &Vector3<f64>,
) -> (f64, f64) {
    const N: usize = 60;
    let (sector, ring) = table.cell_sector_ring(cell).expect("cell in range");
    let radii = table.ring_boundaries_m();
    let (r0, r1) = (radii[ring], radii[ring + 1]);
    let pitch = TAU / table.n_sectors as f64;
    let p0 = table.rotate_rz_deg.to_radians() + pitch * sector as f64;
    let eval = |rho: f64, phi: f64| {
        angle_deg(
            apex,
            axis,
            Vector3::new(rho * phi.cos(), rho * phi.sin(), table.z_m),
        )
    };

    let mut samples: Vec<(f64, f64, f64)> = Vec::with_capacity(N * N);
    for i in 0..N {
        for j in 0..N {
            let rho = r0 + (r1 - r0) * i as f64 / (N - 1) as f64;
            let phi = p0 + pitch * j as f64 / (N - 1) as f64;
            samples.push((eval(rho, phi), rho, phi));
        }
    }
    samples.sort_by(|a, b| a.0.total_cmp(&b.0));
    let dense = samples[0].0;

    let mut refined = dense;
    for &(_, rho_start, phi_start) in samples.iter().take(3) {
        let (mut rho_c, mut phi_c) = (rho_start, phi_start);
        // Adaptive pattern search on a 15 × 15 window: recentre on the best point; shrink the
        // half-window by 2.5 only when that point is interior (so a long, skewed valley is
        // followed rather than abandoned), until it is below 1e-13 m.
        let (mut h_rho, mut h_phi) = (
            1.5 * (r1 - r0) / (N - 1) as f64,
            1.5 * pitch / (N - 1) as f64,
        );
        let mut iterations = 0;
        while h_rho.max(h_phi * r1) > 1e-13 && iterations < 2_000 {
            iterations += 1;
            let mut best = (f64::INFINITY, rho_c, phi_c, 0_i32, 0_i32);
            for a in -7..=7 {
                for b in -7..=7 {
                    let rho = (rho_c + h_rho * f64::from(a) / 7.0).clamp(r0, r1);
                    let phi = (phi_c + h_phi * f64::from(b) / 7.0).clamp(p0, p0 + pitch);
                    let value = eval(rho, phi);
                    if value < best.0 {
                        best = (value, rho, phi, a, b);
                    }
                }
            }
            let moved = (best.1, best.2) != (rho_c, phi_c);
            (rho_c, phi_c) = (best.1, best.2);
            refined = refined.min(best.0);
            if !moved || (best.3.abs() < 7 && best.4.abs() < 7) {
                h_rho /= 2.5;
                h_phi /= 2.5;
            }
        }
    }
    (dense, refined)
}

/// Random but valid layout, covering `n_sectors = 1`, `n_rings = 1`, `inner = 0` and explicit
/// ring splits.
fn random_layout(rng: &mut Lcg) -> SectorTableLayout {
    let n_sectors = rng.index(1, 12);
    let n_rings = rng.index(1, 3);
    let inner = if rng.next_f64() < 0.2 {
        0.0
    } else {
        rng.range(0.02, 0.15)
    };
    let outer = inner + rng.range(0.05, 0.4);
    let ring_split_radii_m = if n_rings > 1 && rng.next_f64() < 0.5 {
        let mut s: Vec<f64> = (1..n_rings).map(|_| rng.range(inner, outer)).collect();
        s.sort_by(f64::total_cmp);
        s
    } else {
        Vec::new()
    };
    SectorTableLayout {
        inner_radius_m: inner,
        outer_radius_m: outer,
        z_m: rng.range(-0.05, 0.05),
        n_sectors,
        n_rings,
        ring_split_radii_m,
        rotate_rz_deg: rng.range(-180.0, 180.0),
    }
}

/// Random calibration-like configuration: tilted target above a table, 1–3 upward cameras.
fn random_scene(rng: &mut Lcg) -> (MaskTarget, Vec<MaskCamera>) {
    let pose = tilted_pose(
        rng.range(0.0, 30.0),
        rng.range(0.0, 360.0),
        [
            rng.range(-0.05, 0.05),
            rng.range(-0.05, 0.05),
            rng.range(0.10, 0.35),
        ],
    );
    let n_cameras = rng.index(1, 3);
    let cameras = (0..n_cameras)
        .map(|i| {
            MaskCamera::new(
                format!("cam{i}"),
                [rng.range(-0.06, 0.06), rng.range(-0.06, 0.06), 0.0],
            )
        })
        .collect();
    (target(pose, 0.20966, 0.15725), cameras)
}

fn off_area(table: &SectorTableLayout, mask: &SectorMask) -> f64 {
    mask.on
        .iter()
        .enumerate()
        .filter(|(_, on)| !**on)
        .map(|(j, _)| table.cell_area_m2(j).expect("cell in range"))
        .sum()
}

// ---------------------------------------------------------------------------------------------
// Layout conventions
// ---------------------------------------------------------------------------------------------

#[test]
fn ring_boundaries_use_valid_splits_and_fall_back_to_equal_width() {
    let mut t = SectorTableLayout {
        inner_radius_m: 0.1,
        outer_radius_m: 0.4,
        n_rings: 3,
        ring_split_radii_m: vec![0.15, 0.3],
        ..SectorTableLayout::default()
    };
    assert!(t.has_valid_ring_splits());
    assert_eq!(t.ring_boundaries_m(), vec![0.1, 0.15, 0.3, 0.4]);

    let equal = [0.1, 0.2, 0.30000000000000004, 0.4];
    for bad in [
        vec![0.3, 0.15],       // not increasing
        vec![0.15, 0.15],      // not strictly increasing
        vec![0.1, 0.3],        // touches inner
        vec![0.15, 0.4],       // touches outer
        vec![0.15],            // wrong length
        vec![0.15, f64::NAN],  // non-finite
        vec![0.15, 0.3, 0.35], // wrong length
    ] {
        t.ring_split_radii_m = bad.clone();
        assert!(!t.has_valid_ring_splits(), "{bad:?}");
        let b = t.ring_boundaries_m();
        assert_eq!(b.len(), 4);
        for (x, e) in b.iter().zip(equal) {
            assert!((x - e).abs() < 1e-15, "{bad:?}: {b:?}");
        }
    }

    let single = SectorTableLayout::default();
    assert_eq!(single.ring_boundaries_m(), vec![0.095, 0.350]);
}

#[test]
fn cell_index_convention_is_ring_major() {
    let t = layout(8, 3, 0.0);
    assert_eq!(t.n_cells(), 24);
    for ring in 0..3 {
        for sector in 0..8 {
            let j = t.cell_index(sector, ring).expect("in range");
            assert_eq!(j, ring * 8 + sector);
            assert_eq!(t.cell_sector_ring(j), Some((sector, ring)));
        }
    }
    assert_eq!(t.cell_index(8, 0), None);
    assert_eq!(t.cell_index(0, 3), None);
    assert_eq!(t.cell_sector_ring(24), None);
}

#[test]
fn cell_of_point_handles_boundaries_wraparound_and_rotation() {
    let t = SectorTableLayout {
        inner_radius_m: 0.1,
        outer_radius_m: 0.3,
        n_sectors: 4,
        n_rings: 2,
        ..SectorTableLayout::default()
    };
    // Sector start boundaries are inclusive: +X → sector 0, +Y → sector 1, −X → 2, −Y → 3.
    assert_eq!(t.cell_of_point(0.15, 0.0), Some(0));
    assert_eq!(t.cell_of_point(0.0, 0.15), Some(1));
    assert_eq!(t.cell_of_point(-0.15, 0.0), Some(2));
    assert_eq!(t.cell_of_point(0.0, -0.15), Some(3));
    // Wraparound: just below +X belongs to the last sector.
    assert_eq!(t.cell_of_point(0.15, -1e-12), Some(3));
    // Ring boundaries: [0.1, 0.2) is ring 0, [0.2, 0.3) ring 1, outer radius excluded.
    assert_eq!(t.cell_of_point(0.1, 0.0), Some(0));
    assert_eq!(t.cell_of_point(0.2, 0.0), Some(4));
    assert_eq!(t.cell_of_point(0.3 - 1e-12, 0.0), Some(4));
    assert_eq!(t.cell_of_point(0.3, 0.0), None);
    assert_eq!(t.cell_of_point(0.05, 0.0), None);
    assert_eq!(t.cell_of_point(0.0, 0.0), None);
    assert_eq!(t.cell_of_point(f64::NAN, 0.1), None);

    // Rotating the layout by 45° moves +X to the end of the last sector.
    let r = SectorTableLayout {
        rotate_rz_deg: 45.0,
        ..t.clone()
    };
    assert_eq!(r.cell_of_point(0.15, 0.0), Some(3));
    let (s, c) = (50.0_f64).to_radians().sin_cos();
    assert_eq!(r.cell_of_point(0.15 * c, 0.15 * s), Some(0));
    // A rotation of −315° is the same layout as +45°.
    let r2 = SectorTableLayout {
        rotate_rz_deg: -315.0,
        ..t.clone()
    };
    for k in 0..72 {
        let phi = (k as f64 * 5.0 + 1.0).to_radians();
        let (x, y) = (0.25 * phi.cos(), 0.25 * phi.sin());
        assert_eq!(r.cell_of_point(x, y), r2.cell_of_point(x, y), "phi={phi}");
    }

    // Single sector, single ring: every annulus point is cell 0.
    let one = SectorTableLayout {
        n_sectors: 1,
        n_rings: 1,
        ..t
    };
    for k in 0..36 {
        let phi = (k as f64 * 10.0).to_radians();
        assert_eq!(one.cell_of_point(0.2 * phi.cos(), 0.2 * phi.sin()), Some(0));
    }
}

#[test]
fn cell_areas_sum_to_annulus_area() {
    let t = SectorTableLayout {
        n_sectors: 12,
        n_rings: 2,
        ring_split_radii_m: vec![0.21],
        ..SectorTableLayout::default()
    };
    let total: f64 = (0..t.n_cells()).map(|j| t.cell_area_m2(j).unwrap()).sum();
    let expected = PI * (0.35_f64.powi(2) - 0.095_f64.powi(2));
    assert!((total - expected).abs() < 1e-14);
    assert_eq!(t.cell_area_m2(t.n_cells()), None);
}

#[test]
fn invalid_inputs_are_rejected_without_panicking() {
    let good_target = target(tilted_pose(0.0, 0.0, [0.0, 0.0, 0.2]), 0.2, 0.15);
    let cams = vec![MaskCamera::new("c", [0.0, 0.0, 0.0])];
    let good_table = SectorTableLayout::default();
    let good_params = SectorMaskParams::default();
    assert!(compute_sector_mask(&good_target, &cams, &good_table, &good_params).is_ok());

    let bad_tables = [
        SectorTableLayout {
            n_sectors: 0,
            ..SectorTableLayout::default()
        },
        SectorTableLayout {
            n_rings: 0,
            ..SectorTableLayout::default()
        },
        SectorTableLayout {
            outer_radius_m: 0.05,
            ..SectorTableLayout::default()
        },
        SectorTableLayout {
            inner_radius_m: -0.1,
            ..SectorTableLayout::default()
        },
        SectorTableLayout {
            z_m: f64::NAN,
            ..SectorTableLayout::default()
        },
        SectorTableLayout {
            n_sectors: 1 << 20,
            n_rings: 1 << 20,
            ..SectorTableLayout::default()
        },
    ];
    for t in &bad_tables {
        assert!(
            compute_sector_mask(&good_target, &cams, t, &good_params).is_err(),
            "{t:?}"
        );
    }

    let mut zero_quat = good_target.clone();
    zero_quat.station_se3_target.rotation = [0.0; 4];
    let mut nan_pose = good_target.clone();
    nan_pose.station_se3_target.translation[2] = f64::NAN;
    let mut neg_width = good_target.clone();
    neg_width.width_m = -0.1;
    let mut huge_grid = good_target.clone();
    huge_grid.grid = [100_000, 3];
    for t in [&zero_quat, &nan_pose, &neg_width, &huge_grid] {
        assert!(compute_sector_mask(t, &cams, &good_table, &good_params).is_err());
    }

    for p in [
        params(-1.0, 0.25),
        params(91.0, 0.25),
        params(f64::NAN, 0.25),
        params(15.0, 1.5),
        SectorMaskParams {
            outline_samples: 1 << 30,
            ..SectorMaskParams::default()
        },
    ] {
        assert!(
            compute_sector_mask(&good_target, &cams, &good_table, &p).is_err(),
            "{p:?}"
        );
    }

    let bad_cams = [
        MaskCamera::new("nan", [f64::NAN, 0.0, 0.0]),
        MaskCamera::new("fov", [0.0; 3]).with_fov(MaskFov::Frustum {
            station_se3_camera: Pose3::identity(),
            tan_x_bounds: [0.5, -0.5],
            tan_y_bounds: [-0.5, 0.5],
        }),
    ];
    for c in bad_cams {
        assert!(compute_sector_mask(&good_target, &[c], &good_table, &good_params).is_err());
    }

    assert!(min_angle_to_cells_deg(&good_table, [0.0, 0.0, 0.0], [0.0, 0.0, -1.0]).is_err());
    assert!(min_angle_to_cells_deg(&good_table, [0.0, 0.0, 0.1], [0.0, 0.0, 0.0]).is_err());
    assert!(min_angle_to_cells_deg(&good_table, [0.0, 0.0, 0.1], [f64::NAN, 0.0, 1.0]).is_err());
}

// ---------------------------------------------------------------------------------------------
// Mirror geometry
// ---------------------------------------------------------------------------------------------

#[test]
fn untilted_target_above_pupil_mirrors_into_the_central_hole() {
    let h = 0.2;
    let small = target(tilted_pose(0.0, 0.0, [0.0, 0.0, h]), 0.02, 0.02);
    let cams = [MaskCamera::new("c", [0.0, 0.0, 0.0])];
    let table = SectorTableLayout::default();
    let mask = compute_sector_mask(&small, &cams, &table, &params(2.0, 0.0)).unwrap();

    assert_eq!(mask.n_visible_samples, 25);
    let centre = centre_footprint(&mask, "c");
    assert_eq!(centre.target_point_station_m, [0.0, 0.0, h]);
    let hit = centre.table_hit_m.expect("mirror ray points down");
    assert!(hit[0].abs() < 1e-15 && hit[1].abs() < 1e-15, "{hit:?}");
    assert!(
        (Vector3::from(centre.mirror_dir_station) - Vector3::new(0.0, 0.0, -1.0)).norm() < 1e-15
    );
    assert!(mask.on.iter().all(|&on| on));
    assert_eq!(mask.n_off, 0);
    assert!(!mask.fallback_applied);
    assert_eq!(mask.on_fraction, 1.0);
    // The 2° cone from 0.2 m stays well inside the 95 mm hole: clearance exceeds the margin.
    assert!(mask.min_angular_clearance_deg.iter().all(|&c| c > 2.0));
}

#[test]
fn horizontal_target_hit_points_match_the_closed_form() {
    // General closed form for a horizontal target at height q_z, pupil p, table plane z_t:
    //   hit_xy = q_xy + (q_z − z_t) / (q_z − p_z) · (q_xy − p_xy);
    // with z_t = p_z this is the mirror image 2·q_xy − p_xy.
    for (z_table, pupil) in [(0.0, [0.05, -0.03, 0.0]), (-0.02, [0.03, 0.04, 0.01])] {
        let table = SectorTableLayout {
            z_m: z_table,
            ..SectorTableLayout::default()
        };
        let tgt = target(tilted_pose(0.0, 0.0, [0.02, 0.01, 0.25]), 0.2, 0.15);
        let cams = [MaskCamera::new("c", pupil)];
        let mask = compute_sector_mask(&tgt, &cams, &table, &params(10.0, 0.0)).unwrap();
        assert_eq!(mask.footprints.len(), 25);
        for f in &mask.footprints {
            let q = f.target_point_station_m;
            let k = (q[2] - z_table) / (q[2] - pupil[2]);
            let expected = [q[0] + k * (q[0] - pupil[0]), q[1] + k * (q[1] - pupil[1])];
            let hit = f.table_hit_m.expect("hits the plane");
            assert!(
                (hit[0] - expected[0]).abs() < 1e-12 && (hit[1] - expected[1]).abs() < 1e-12,
                "{hit:?} vs {expected:?}"
            );
            if z_table == pupil[2] {
                assert!((hit[0] - (2.0 * q[0] - pupil[0])).abs() < 1e-12);
                assert!((hit[1] - (2.0 * q[1] - pupil[1])).abs() < 1e-12);
            }
            // The hit cell always has zero clearance and is OFF.
            if let Some(cell) = table.cell_of_point(hit[0], hit[1]) {
                assert_eq!(mask.min_angular_clearance_deg[cell], 0.0);
                assert!(!mask.on[cell]);
            }
        }
    }
}

#[test]
fn tilt_rotates_the_mirror_ray_by_twice_the_tilt() {
    // Pupil at the station origin, table 10 mm below it, target centre at height H.
    // Tilting by α about +X turns the normal to (0, sin α, −cos α), so the mirror ray of the
    // centre is (0, sin 2α, −cos 2α) and hits the table at y = (H − z_t)·tan 2α.
    let (h, z_table) = (0.2, -0.01);
    let table = SectorTableLayout {
        z_m: z_table,
        ..SectorTableLayout::default()
    };
    let cams = [MaskCamera::new("c", [0.0, 0.0, 0.0])];
    for alpha_deg in [0.0_f64, 5.0, 10.0, 20.0, 30.0] {
        let tgt = target(tilted_pose(alpha_deg, 0.0, [0.0, 0.0, h]), 0.2, 0.15);
        let mask = compute_sector_mask(&tgt, &cams, &table, &params(15.0, 0.0)).unwrap();
        let f = centre_footprint(&mask, "c");
        let two_alpha = (2.0 * alpha_deg).to_radians();
        let r = Vector3::from(f.mirror_dir_station);
        assert!((r - Vector3::new(0.0, two_alpha.sin(), -two_alpha.cos())).norm() < 1e-12);
        let hit = f.table_hit_m.expect("hits the plane");
        assert!(hit[0].abs() < 1e-12);
        assert!(
            (hit[1] - (h - z_table) * two_alpha.tan()).abs() < 1e-12,
            "alpha={alpha_deg}: {hit:?}"
        );
    }
}

#[test]
fn off_cells_follow_the_tilt_azimuth() {
    // A small target tilted by 20° about the horizontal axis at azimuth β mirrors its centre
    // toward azimuth β + 90° at radius (H − z_t)·tan 40° ≈ 0.168 m (inside the annulus).
    let table = layout(8, 1, -22.5); // sector k centred on azimuth k·45°
    let cams = [MaskCamera::new("c", [0.0, 0.0, 0.0])];
    let h = 0.2;
    let radius = h * 40.0_f64.to_radians().tan();
    for beta_deg in [0.0_f64, 30.0, 45.0, 100.0, 222.5, 300.0] {
        let tgt = target(tilted_pose(20.0, beta_deg, [0.0, 0.0, h]), 0.01, 0.01);
        let mask = compute_sector_mask(&tgt, &cams, &table, &params(3.0, 0.0)).unwrap();
        let phi = (beta_deg + 90.0).to_radians();
        let hit_cell = table
            .cell_of_point(radius * phi.cos(), radius * phi.sin())
            .expect("hit inside annulus");
        assert!(!mask.on[hit_cell], "beta={beta_deg}");
        let opposite = table
            .cell_of_point(-radius * phi.cos(), -radius * phi.sin())
            .expect("opposite inside annulus");
        assert!(mask.on[opposite], "beta={beta_deg}");
        // Only the hit sector and possibly its neighbours are dark.
        assert!(mask.n_off <= 3, "beta={beta_deg}: {:?}", mask.on);
    }
}

#[test]
fn rotating_the_scene_by_one_sector_pitch_permutes_the_mask() {
    let n_sectors = 8;
    let table = SectorTableLayout {
        n_sectors,
        n_rings: 2,
        rotate_rz_deg: 10.0,
        ..SectorTableLayout::default()
    };
    let pitch = TAU / n_sectors as f64;
    let base_pose = tilted_pose(15.0, 20.0, [0.03, 0.02, 0.2]);
    let pupils = [[0.04, 0.0, 0.0], [-0.02, 0.03, 0.0]];
    let p = params(12.0, 0.0);

    let run = |steps: usize| {
        let angle = pitch * steps as f64;
        let tgt = target(rotate_pose_about_z(&base_pose, angle), 0.2, 0.15);
        let cams: Vec<MaskCamera> = pupils
            .iter()
            .enumerate()
            .map(|(i, &pp)| MaskCamera::new(format!("c{i}"), rotate_point_about_z(pp, angle)))
            .collect();
        compute_sector_mask(&tgt, &cams, &table, &p).unwrap()
    };
    let base = run(0);
    assert!(base.n_off > 0 && base.n_off < table.n_cells());
    for steps in 1..=3 {
        let rotated = run(steps);
        for ring in 0..2 {
            for k in 0..n_sectors {
                let from = table.cell_index(k, ring).unwrap();
                let to = table.cell_index((k + steps) % n_sectors, ring).unwrap();
                let (a, b) = (
                    base.min_angular_clearance_deg[from],
                    rotated.min_angular_clearance_deg[to],
                );
                assert!(
                    (a - b).abs() < 1e-9,
                    "steps={steps} ring={ring} k={k}: {a} vs {b}"
                );
                assert_eq!(base.on[from], rotated.on[to]);
            }
        }
    }
}

#[test]
fn grazing_cone_with_axis_pointing_away_from_the_table() {
    // Apex 50 mm above the table, axis 5° above the horizon toward +X: the axis never hits the
    // plane, but a cone wider than 5° does. The closest table point to the axis is on the +X
    // ray at the outer rim, at angle 5° + atan(0.05 / 0.35).
    let table = layout(8, 1, -22.5);
    let apex = [0.0, 0.0, 0.05];
    let elev = 5.0_f64.to_radians();
    let axis = [elev.cos(), 0.0, elev.sin()];
    let angles = min_angle_to_cells_deg(&table, apex, axis).unwrap();
    let expected = 5.0 + (0.05_f64 / 0.35).atan().to_degrees();
    assert!(
        (angles[0] - expected).abs() < 1e-9,
        "{} vs {expected}",
        angles[0]
    );
    for (j, &a) in angles.iter().enumerate().skip(1) {
        assert!(a > angles[0], "cell {j}: {a}");
    }
    // Pointing straight up: every table direction is at least 90° away.
    let up = min_angle_to_cells_deg(&table, apex, [0.0, 0.0, 1.0]).unwrap();
    for a in up {
        assert!((90.0..=180.0).contains(&a));
    }
}

#[test]
fn footprint_outline_lies_on_the_cone_and_closes_for_ellipses() {
    let table = SectorTableLayout::default();
    let cams = [MaskCamera::new("c", [0.0, 0.0, 0.0])];
    let margin = 15.0;
    // Horizontal target: centre cone axis is vertical → circular section, closed polyline.
    let tgt = target(tilted_pose(0.0, 0.0, [0.0, 0.0, 0.2]), 0.2, 0.15);
    let mask = compute_sector_mask(&tgt, &cams, &table, &params(margin, 0.0)).unwrap();
    for f in &mask.footprints {
        let apex = Vector3::from(f.target_point_station_m);
        let axis = Vector3::from(f.mirror_dir_station);
        assert!(!f.outline_m.is_empty());
        for p in &f.outline_m {
            let a = angle_deg(&apex, &axis, Vector3::new(p[0], p[1], table.z_m));
            assert!((a - margin).abs() < 1e-9, "{a}");
        }
    }
    let centre = centre_footprint(&mask, "c");
    assert_eq!(centre.outline_m.len(), 65);
    assert_eq!(centre.outline_m.first(), centre.outline_m.last());
    let expected_r = 0.2 * margin.to_radians().tan();
    for p in &centre.outline_m {
        assert!((p[0].hypot(p[1]) - expected_r).abs() < 1e-12);
    }

    // Steep tilt: the 15° cone around a ray 60° from vertical opens into a hyperbola → open.
    let steep = target(tilted_pose(30.0, 0.0, [0.0, 0.0, 0.2]), 0.02, 0.02);
    let mask = compute_sector_mask(&steep, &cams, &table, &params(40.0, 0.0)).unwrap();
    let f = centre_footprint(&mask, "c");
    assert!(!f.outline_m.is_empty());
    assert_ne!(f.outline_m.first(), f.outline_m.last());
    let clip = 2.0 * table.outer_radius_m;
    assert!(f.outline_m.iter().all(|p| p[0].hypot(p[1]) <= clip));

    // Outlines can be disabled.
    let none = SectorMaskParams {
        outline_samples: 0,
        ..params(margin, 0.0)
    };
    let mask = compute_sector_mask(&tgt, &cams, &table, &none).unwrap();
    assert!(mask.footprints.iter().all(|f| f.outline_m.is_empty()));
}

// ---------------------------------------------------------------------------------------------
// Exactness against a brute-force oracle
// ---------------------------------------------------------------------------------------------

/// Compare the exact per-cell minimum angle with the oracle for one cone; returns the number of
/// cells checked.
fn check_cone_against_oracle(
    table: &SectorTableLayout,
    apex: Vector3<f64>,
    axis: Vector3<f64>,
    margin_deg: f64,
    context: &str,
) -> usize {
    let exact = min_angle_to_cells_deg(table, apex.into(), axis.into()).unwrap();
    for (cell, &e) in exact.iter().enumerate() {
        let (dense, refined) = oracle_cell_min_deg(table, cell, &apex, &axis);
        // The exact value is a true minimum: no sample may beat it.
        assert!(
            e <= refined + 1e-7,
            "{context} cell {cell}: exact {e} > sampled {refined}"
        );
        // ... and it is attained: the refined oracle converges onto it.
        assert!(
            refined - e < 1e-5,
            "{context} cell {cell}: exact {e} vs refined {refined} (dense {dense})"
        );
        // Decisions agree except inside a tiny band around the margin.
        let exact_off = e <= margin_deg;
        let oracle_off = refined <= margin_deg;
        if exact_off != oracle_off {
            assert!(
                (e - margin_deg).abs() < 1e-5,
                "{context} cell {cell}: decision differs ({e} vs {refined})"
            );
        }
    }
    exact.len()
}

#[test]
fn exact_min_angle_agrees_with_brute_force_on_random_poses() {
    let mut rng = Lcg(0x5EC7_0A11);
    let mut cases = 0;
    let mut cells = 0;
    while cases < 200 {
        let table = random_layout(&mut rng);
        let pose = tilted_pose(
            rng.range(0.0, 35.0),
            rng.range(0.0, 360.0),
            [
                rng.range(-0.08, 0.08),
                rng.range(-0.08, 0.08),
                table.z_m + rng.range(0.08, 0.40),
            ],
        );
        let iso = pose.to_isometry();
        let q = iso
            .transform_point(&nalgebra::Point3::new(
                rng.range(-0.105, 0.105),
                rng.range(-0.08, 0.08),
                0.0,
            ))
            .coords;
        let n = iso.transform_vector(&Vector3::new(0.0, 0.0, -1.0));
        let pupil = Vector3::new(rng.range(-0.08, 0.08), rng.range(-0.08, 0.08), 0.0);
        let Some(axis) = mirror(q, n, pupil) else {
            continue;
        };
        if q.z <= table.z_m + 1e-3 {
            continue;
        }
        let margin = rng.range(2.0, 30.0);
        cells += check_cone_against_oracle(&table, q, axis, margin, &format!("pose case {cases}"));
        cases += 1;
    }
    assert!(cells > 200);
}

#[test]
fn exact_min_angle_agrees_with_brute_force_on_adversarial_cones() {
    // Arbitrary axes (including upward-pointing grazing cones) and apexes very close to the
    // plane, where the angle varies sharply across a cell.
    let mut rng = Lcg(0xADE5_0001);
    for case in 0..120 {
        let table = random_layout(&mut rng);
        let height = if case % 4 == 0 {
            rng.range(0.001, 0.01)
        } else {
            rng.range(0.01, 0.4)
        };
        let apex = Vector3::new(
            rng.range(-0.4, 0.4),
            rng.range(-0.4, 0.4),
            table.z_m + height,
        );
        let axis = rng.unit_vector();
        let margin = rng.range(2.0, 60.0);
        check_cone_against_oracle(&table, apex, axis, margin, &format!("adversarial {case}"));
    }
}

#[test]
fn pipeline_clearance_is_the_minimum_over_footprints() {
    let mut rng = Lcg(42);
    for _ in 0..20 {
        let table = random_layout(&mut rng);
        let (tgt, cams) = random_scene(&mut rng);
        let tgt = MaskTarget {
            station_se3_target: Pose3 {
                translation: [
                    tgt.station_se3_target.translation[0],
                    tgt.station_se3_target.translation[1],
                    tgt.station_se3_target.translation[2] + table.z_m,
                ],
                ..tgt.station_se3_target
            },
            ..tgt
        };
        let mask = compute_sector_mask(&tgt, &cams, &table, &params(15.0, 0.0)).unwrap();
        let mut expected = vec![UNCONSTRAINED_CLEARANCE_DEG; table.n_cells()];
        for f in &mask.footprints {
            let a = min_angle_to_cells_deg(&table, f.target_point_station_m, f.mirror_dir_station)
                .unwrap();
            for (e, x) in expected.iter_mut().zip(a) {
                *e = e.min(x);
            }
        }
        for (cell, (&got, &want)) in mask
            .min_angular_clearance_deg
            .iter()
            .zip(&expected)
            .enumerate()
        {
            assert!((got - want).abs() < 1e-9, "cell {cell}: {got} vs {want}");
            assert_eq!(mask.on[cell], got > 15.0);
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Monotonicity
// ---------------------------------------------------------------------------------------------

#[test]
fn larger_margin_never_turns_a_cell_on() {
    let mut rng = Lcg(101);
    for _ in 0..30 {
        let table = random_layout(&mut rng);
        let (tgt, cams) = random_scene(&mut rng);
        let mut previous: Option<SectorMask> = None;
        for margin in [0.0, 5.0, 10.0, 15.0, 20.0, 40.0, 90.0] {
            let mask = compute_sector_mask(&tgt, &cams, &table, &params(margin, 0.0)).unwrap();
            if let Some(prev) = &previous {
                for (j, (&now, &before)) in mask.on.iter().zip(&prev.on).enumerate() {
                    assert!(!now || before, "cell {j} turned ON at margin {margin}");
                }
                assert_eq!(
                    mask.min_angular_clearance_deg,
                    prev.min_angular_clearance_deg
                );
            }
            previous = Some(mask);
        }
    }
}

#[test]
fn adding_a_camera_never_turns_a_cell_on() {
    let mut rng = Lcg(202);
    for _ in 0..30 {
        let table = random_layout(&mut rng);
        let (tgt, mut cams) = random_scene(&mut rng);
        let before = compute_sector_mask(&tgt, &cams, &table, &params(15.0, 0.0)).unwrap();
        cams.push(MaskCamera::new(
            "extra",
            [rng.range(-0.06, 0.06), rng.range(-0.06, 0.06), 0.0],
        ));
        let after = compute_sector_mask(&tgt, &cams, &table, &params(15.0, 0.0)).unwrap();
        for j in 0..table.n_cells() {
            assert!(!after.on[j] || before.on[j], "cell {j} turned ON");
            assert!(after.min_angular_clearance_deg[j] <= before.min_angular_clearance_deg[j]);
        }
    }
}

#[test]
fn refining_the_layout_never_increases_off_area() {
    let mut rng = Lcg(303);
    for _ in 0..30 {
        let (tgt, cams) = random_scene(&mut rng);
        let rot = rng.range(-180.0, 180.0);
        let n = rng.index(1, 8);
        let coarse = layout(n, 1, rot);
        let finer_sectors = layout(2 * n, 1, rot);
        let finer_rings = SectorTableLayout {
            n_rings: 2,
            ring_split_radii_m: vec![rng.range(0.1, 0.34)],
            ..coarse.clone()
        };
        let p = params(15.0, 0.0);
        let mc = compute_sector_mask(&tgt, &cams, &coarse, &p).unwrap();
        let ms = compute_sector_mask(&tgt, &cams, &finer_sectors, &p).unwrap();
        let mr = compute_sector_mask(&tgt, &cams, &finer_rings, &p).unwrap();
        assert!(off_area(&finer_sectors, &ms) <= off_area(&coarse, &mc) + 1e-15);
        assert!(off_area(&finer_rings, &mr) <= off_area(&coarse, &mc) + 1e-15);

        for k in 0..n {
            // Sector split: coarse sector k = fine sectors 2k and 2k+1.
            let children = [
                ms.min_angular_clearance_deg[2 * k],
                ms.min_angular_clearance_deg[2 * k + 1],
            ];
            let parent = mc.min_angular_clearance_deg[k];
            assert!((children[0].min(children[1]) - parent).abs() < 1e-9);
            // Ring split: coarse cell k = cells (k, ring 0) and (k, ring 1).
            let children = [
                mr.min_angular_clearance_deg[k],
                mr.min_angular_clearance_deg[n + k],
            ];
            assert!((children[0].min(children[1]) - parent).abs() < 1e-9);
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Fallback, facing and field of view
// ---------------------------------------------------------------------------------------------

#[test]
fn fallback_restores_the_minimum_on_fraction_in_clearance_order() {
    let table = layout(12, 2, 0.0);
    let tgt = target(tilted_pose(25.0, 30.0, [0.02, -0.03, 0.15]), 0.2, 0.15);
    let cams: Vec<MaskCamera> = (0..4)
        .map(|i| {
            let phi = i as f64 * PI / 2.0;
            MaskCamera::new(format!("c{i}"), [0.05 * phi.cos(), 0.05 * phi.sin(), 0.0])
        })
        .collect();
    let margin = 45.0;
    let raw = compute_sector_mask(&tgt, &cams, &table, &params(margin, 0.0)).unwrap();
    assert!(
        raw.on_fraction < 0.5,
        "scenario must darken most of the table"
    );
    assert!(!raw.fallback_applied);

    let min_on = 0.5;
    let fixed = compute_sector_mask(&tgt, &cams, &table, &params(margin, min_on)).unwrap();
    assert!(fixed.fallback_applied);
    assert!(fixed.on_fraction >= min_on - 1e-12);
    assert_eq!(
        fixed.min_angular_clearance_deg,
        raw.min_angular_clearance_deg
    );

    let total: f64 = (0..table.n_cells())
        .map(|j| table.cell_area_m2(j).unwrap())
        .sum();
    let restored: Vec<usize> = (0..table.n_cells())
        .filter(|&j| fixed.on[j] && !raw.on[j])
        .collect();
    let still_off: Vec<usize> = (0..table.n_cells()).filter(|&j| !fixed.on[j]).collect();
    assert!(!restored.is_empty());
    assert_eq!(fixed.n_off, still_off.len());
    let c = &fixed.min_angular_clearance_deg;
    let worst_restored = restored.iter().map(|&j| c[j]).fold(f64::INFINITY, f64::min);
    let best_off = still_off
        .iter()
        .map(|&j| c[j])
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(worst_restored >= best_off, "{worst_restored} < {best_off}");
    // Minimality: dropping the last (lowest-clearance) restored cell would violate the floor.
    let last = *restored
        .iter()
        .min_by(|&&a, &&b| c[a].total_cmp(&c[b]).then(b.cmp(&a)))
        .unwrap();
    let without_last = fixed.on_fraction - table.cell_area_m2(last).unwrap() / total;
    assert!(without_last < min_on);

    // Asking for everything ON restores every cell.
    let all = compute_sector_mask(&tgt, &cams, &table, &params(margin, 1.0)).unwrap();
    assert!(all.on.iter().all(|&on| on));
    assert!((all.on_fraction - 1.0).abs() < 1e-12);
}

#[test]
fn back_facing_target_contributes_nothing() {
    // Rotating by 180° about X makes the front face point to +Z, away from the cameras.
    let tgt = target(tilted_pose(180.0, 0.0, [0.0, 0.0, 0.2]), 0.2, 0.15);
    let cams = [MaskCamera::new("c", [0.0, 0.0, 0.0])];
    let table = SectorTableLayout::default();
    let mask = compute_sector_mask(&tgt, &cams, &table, &params(15.0, 0.25)).unwrap();
    assert_eq!(mask.n_visible_samples, 0);
    assert!(mask.footprints.is_empty());
    assert!(mask.on.iter().all(|&on| on));
    assert!(
        mask.min_angular_clearance_deg
            .iter()
            .all(|&c| c == UNCONSTRAINED_CLEARANCE_DEG)
    );
    assert!(!mask.fallback_applied);
    assert_eq!(mask.on_fraction, 1.0);

    // A target below the table plane cannot be lit and is ignored as well.
    let sunk = target(tilted_pose(0.0, 0.0, [0.0, 0.0, -0.1]), 0.2, 0.15);
    let mask = compute_sector_mask(
        &sunk,
        &[MaskCamera::new("c", [0.0, 0.0, -0.3])],
        &table,
        &params(15.0, 0.0),
    )
    .unwrap();
    assert_eq!(mask.n_visible_samples, 0);
}

#[test]
fn frustum_culls_target_points_outside_the_view() {
    let table = SectorTableLayout::default();
    let tgt = target(tilted_pose(0.0, 0.0, [0.0, 0.0, 0.2]), 0.2, 0.15);
    // Camera at the origin looking up (+Z) with tan(half-angle) = 0.3: |x|, |y| ≤ 0.06 m at 0.2 m.
    let half = 0.3_f64.atan().to_degrees();
    let fov = MaskFov::symmetric_deg(Pose3::identity(), half, half);
    let narrow = MaskCamera::new("narrow", [0.0, 0.0, 0.0]).with_fov(fov);
    let mask = compute_sector_mask(
        &tgt,
        std::slice::from_ref(&narrow),
        &table,
        &params(15.0, 0.0),
    )
    .unwrap();
    // x ∈ {−0.105, −0.052, 0, 0.052, 0.105}, y ∈ {−0.079, −0.039, 0, 0.039, 0.079}: 3 × 3 inside.
    assert_eq!(mask.n_visible_samples, 9);
    for f in &mask.footprints {
        let p = f.target_point_station_m;
        assert!(p[0].abs() <= 0.06 && p[1].abs() <= 0.06);
        assert!(fov.contains(p));
    }
    // Culling only removes constraints.
    let wide = compute_sector_mask(
        &tgt,
        &[MaskCamera::new("wide", [0.0, 0.0, 0.0])],
        &table,
        &params(15.0, 0.0),
    )
    .unwrap();
    assert_eq!(wide.n_visible_samples, 25);
    for j in 0..table.n_cells() {
        assert!(mask.min_angular_clearance_deg[j] >= wide.min_angular_clearance_deg[j]);
    }

    // A camera looking down (+Z_cam = −Z_station) sees nothing above it.
    let down = MaskCamera::new("down", [0.0, 0.0, 0.0]).with_fov(MaskFov::symmetric_deg(
        tilted_pose(180.0, 0.0, [0.0, 0.0, 0.0]),
        60.0,
        60.0,
    ));
    let mask = compute_sector_mask(&tgt, &[down], &table, &params(15.0, 0.0)).unwrap();
    assert_eq!(mask.n_visible_samples, 0);
}

#[test]
fn camera_spec_adapter_builds_pupil_and_conservative_frustum() {
    let spec = imx287_with_8mm_smount("cam0", "IMX287");
    let world_se3_rig = Pose3::identity(); // camera +Z (forward) = station +Z (up)
    let cam = MaskCamera::from_camera_spec(&spec, &world_se3_rig).unwrap();
    assert_eq!(cam.id, "cam0");
    let pupil = spec.entrance_pupil_world(&world_se3_rig);
    assert_eq!(cam.pupil_station_m, [pupil.x, pupil.y, pupil.z]);
    let MaskFov::Frustum {
        tan_x_bounds,
        tan_y_bounds,
        ..
    } = cam.fov
    else {
        panic!("expected a frustum");
    };
    assert!(tan_x_bounds[0] < 0.0 && tan_x_bounds[1] > 0.0);
    assert!(tan_y_bounds[0] < 0.0 && tan_y_bounds[1] > 0.0);
    assert!(cam.fov.contains([0.0, 0.0, 0.3]));
    assert!(!cam.fov.contains([0.0, 0.0, -0.3]));
    // Every pixel that projects inside the image is inside the frustum (conservative bound).
    for (u, v) in [
        (0.0, 0.0),
        (spec.width_px as f64 - 1.0, spec.height_px as f64 - 1.0),
    ] {
        let (o, d) = spec
            .unproject_pixel_world_ray(u, v, &world_se3_rig)
            .unwrap();
        let p = [o[0] + 0.3 * d[0], o[1] + 0.3 * d[1], o[2] + 0.3 * d[2]];
        assert!(cam.fov.contains(p), "pixel ({u}, {v})");
    }
}

// ---------------------------------------------------------------------------------------------
// Encoding, serde, determinism, interactive size
// ---------------------------------------------------------------------------------------------

#[test]
fn bits_and_drives_round_trip() {
    let table = layout(8, 2, 0.0);
    let tgt = target(tilted_pose(20.0, 0.0, [0.0, 0.0, 0.2]), 0.2, 0.15);
    let cams = [MaskCamera::new("c", [0.0, 0.0, 0.0])];
    let mask = compute_sector_mask(&tgt, &cams, &table, &params(15.0, 0.0)).unwrap();
    assert!(mask.n_off > 0 && mask.n_off < 16);

    let bits = mask.as_bits().expect("16 cells fit");
    assert_eq!(bits.count_ones() as usize, 16 - mask.n_off);
    assert_eq!(SectorMask::on_from_bits(bits, 16), Some(mask.on.clone()));
    assert_eq!(SectorMask::on_from_bits(bits | (1 << 16), 16), None);
    assert_eq!(SectorMask::on_from_bits(0, 65), None);
    assert_eq!(SectorMask::on_from_bits(u64::MAX, 64), Some(vec![true; 64]));

    let drives = mask.as_drives(0.8);
    assert_eq!(drives.len(), 16);
    for (d, &on) in drives.iter().zip(&mask.on) {
        assert_eq!(*d, if on { 0.8 } else { 0.0 });
    }
    let back: Vec<bool> = drives.iter().map(|&d| d > 0.0).collect();
    assert_eq!(back, mask.on);

    let big = SectorMask {
        on: vec![true; 65],
        ..SectorMask::default()
    };
    assert_eq!(big.as_bits(), None);
    let exactly_64 = SectorMask {
        on: vec![true; 64],
        ..SectorMask::default()
    };
    assert_eq!(exactly_64.as_bits(), Some(u64::MAX));
}

fn serde_round_trip<T>(value: &T)
where
    T: serde::Serialize + serde::de::DeserializeOwned + PartialEq + std::fmt::Debug,
{
    // Through `serde_json::Value` so the check covers the schema (names, tags, defaults) and is
    // bit-exact; serde_json's text float parser is not correctly rounded without
    // `float_roundtrip`.
    let json = serde_json::to_value(value).unwrap();
    let back: T = serde_json::from_value(json.clone()).unwrap();
    assert_eq!(&back, value, "{json}");
    // The text form must parse as well.
    let text = serde_json::to_string(value).unwrap();
    let _: T = serde_json::from_str(&text).unwrap();
}

#[test]
fn serde_round_trips_and_defaults() {
    let table = SectorTableLayout {
        n_rings: 2,
        ring_split_radii_m: vec![0.2],
        ..SectorTableLayout::default()
    };
    let tgt = target(tilted_pose(20.0, 10.0, [0.01, 0.0, 0.2]), 0.2, 0.15);
    let cams = vec![
        MaskCamera::new("free", [0.0, 0.0, 0.0]),
        MaskCamera::new("pinhole", [0.02, 0.0, 0.0]).with_fov(MaskFov::symmetric_deg(
            Pose3::identity(),
            40.0,
            30.0,
        )),
    ];
    let p = SectorMaskParams::default();
    let mask = compute_sector_mask(&tgt, &cams, &table, &p).unwrap();
    assert!(mask.footprints.iter().any(|f| f.table_hit_m.is_some()));

    serde_round_trip(&table);
    serde_round_trip(&tgt);
    for c in &cams {
        serde_round_trip(c);
    }
    serde_round_trip(&p);
    serde_round_trip(&mask);
    for f in &mask.footprints {
        serde_round_trip(f);
    }
    serde_round_trip(&SpecularFootprint::default());

    // Older / minimal documents fill in defaults.
    let t: SectorTableLayout = serde_json::from_str("{}").unwrap();
    assert_eq!(t, SectorTableLayout::default());
    let tg: MaskTarget = serde_json::from_str("{}").unwrap();
    assert_eq!(tg, MaskTarget::default());
    let pp: SectorMaskParams = serde_json::from_str("{}").unwrap();
    assert_eq!(pp, SectorMaskParams::default());
    let m: SectorMask = serde_json::from_str("{}").unwrap();
    assert_eq!(m, SectorMask::default());
    let c: MaskCamera = serde_json::from_str(r#"{"id":"a","pupil_station_m":[0,0,0]}"#).unwrap();
    assert_eq!(c.fov, MaskFov::Unbounded);
    let f: MaskFov = serde_json::from_str(
        r#"{"kind":"frustum","station_se3_camera":{"rotation":[0,0,0,1],"translation":[0,0,0]},
            "tan_x_bounds":[-0.5,0.4],"tan_y_bounds":[-0.3,0.3]}"#,
    )
    .unwrap();
    assert!(matches!(f, MaskFov::Frustum { .. }));
}

#[test]
fn results_are_deterministic() {
    let mut rng = Lcg(77);
    let table = random_layout(&mut rng);
    let (tgt, cams) = random_scene(&mut rng);
    let a = compute_sector_mask(&tgt, &cams, &table, &SectorMaskParams::default()).unwrap();
    let b = compute_sector_mask(&tgt, &cams, &table, &SectorMaskParams::default()).unwrap();
    assert_eq!(
        serde_json::to_string(&a).unwrap(),
        serde_json::to_string(&b).unwrap()
    );
}

#[test]
fn interactive_size_nine_cameras_twenty_five_points_forty_eight_cells() {
    let table = SectorTableLayout {
        n_sectors: 24,
        n_rings: 2,
        ..SectorTableLayout::default()
    };
    assert_eq!(table.n_cells(), 48);
    let mut cams = vec![MaskCamera::new("c0", [0.0, 0.0, 0.0])];
    cams.extend((0..8).map(|i| {
        let phi = i as f64 * TAU / 8.0;
        MaskCamera::new(
            format!("c{}", i + 1),
            [0.06 * phi.cos(), 0.06 * phi.sin(), 0.0],
        )
    }));
    let tgt = target(
        tilted_pose(25.0, 40.0, [0.02, 0.01, 0.15]),
        0.20966,
        0.15725,
    );
    let start = Instant::now();
    let mask = compute_sector_mask(&tgt, &cams, &table, &SectorMaskParams::default()).unwrap();
    let elapsed = start.elapsed();
    eprintln!(
        "9 cameras x 25 points x 48 cells: {elapsed:?} ({} OFF, fallback={})",
        mask.n_off, mask.fallback_applied
    );
    assert_eq!(mask.n_visible_samples, 9 * 25);
    assert_eq!(mask.on.len(), 48);
    assert!(mask.on_fraction >= 0.25 - 1e-12);
}
