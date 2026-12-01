pub mod camera;
pub mod error;
pub mod geometry;
pub mod importer;
pub mod material;
pub mod presets;
pub mod radiometry;
pub mod scene;
pub mod source;
pub mod units;

pub use camera::{CameraRig, CameraSpec, DistortionModel, OpticalFilter, SensorTilt};
pub use error::CoreError;
pub use geometry::{NamedPose, Pose3, PoseSweepConfig, SweepAxis};
pub use importer::{ImportedCalibration, SensorTemplate, import_vision_calibration_json};
pub use material::{BrdfComponents, TargetMaterial};
pub use presets::{PresetSummary, get_preset, list_presets};
pub use radiometry::{
    IrradianceGrid, IrradianceSummary, SurfaceRadianceSample, compute_target_irradiance,
    evaluate_surface_electrons, source_irradiance_at,
};
pub use scene::{SCENE_SCHEMA_VERSION, SceneConfig, TargetSpec};
pub use source::{
    AmbientConfig, BeamProfile, LayoutGeneratorParams, LayoutKind, LightSource, LightingLayout,
    MountFrame, PolarizationState, ResolvedSource, generate_layout, resolve_world_sources,
};
pub use units::{HC_J_NM, PLANCK_H, Provenance, SPEED_OF_LIGHT_C, SpectralCurve, Tagged};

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
            },
        ];

        let p1 = Pose3::from_xyz_deg_translation(0.0, 0.0, 0.0, [0.0, 0.0, 0.25]);
        let p2 = Pose3::from_xyz_deg_translation(15.0, -10.0, 20.0, [0.05, -0.03, 0.35]);

        let r1 = resolve_world_sources(&s.lighting, &s.rig.rig_se3_world, &s.rig.cameras, &p1);
        let r2 = resolve_world_sources(&s.lighting, &s.rig.rig_se3_world, &s.rig.cameras, &p2);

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
            tilt_x_rad: tau_x,
            tilt_y_rad: tau_y,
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
            SensorTilt::Scheimpflug {
                tilt_x_rad,
                tilt_y_rad,
            } => {
                assert!((tilt_x_rad - 0.0).abs() < 1e-12);
                assert!((tilt_y_rad - 0.2588).abs() < 1e-12);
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
}
