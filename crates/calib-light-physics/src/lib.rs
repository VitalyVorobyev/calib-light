pub mod camera;
pub mod error;
pub mod geometry;
pub mod material;
pub mod optics;
pub mod radiometry;
pub mod sensor;
pub mod serde_compat;
pub mod source;
pub mod units;

pub use camera::{
    CameraRig, CameraSpec, DistortionModel, DofModelConfig, OpticalFilter, PsfKernelKind,
    SensorTilt, imx265_with_50mm_cmount, imx287_with_8mm_smount,
};
pub use error::CoreError;
pub use geometry::{NamedPose, Pose3, PoseSweepConfig, SweepAxis};
pub use material::{
    BrdfAngleSample, BrdfComponents, BrdfEvalReport, BrdfEvalRequest, BrdfPolarGrid,
    BrdfSpectralSample, DiffuseCoupling, DirectionalAlbedo, MaterialPreset,
    PolarizationComparisonRow, SurfaceModel, TargetMaterial, fresnel_conductor_sp,
    fresnel_dielectric_sp, get_material_preset, ggx_roughness_for_lobe_fwhm_deg,
    list_material_presets,
};
pub use optics::{CameraBlur, FocusPlaneCam, PointBlur};
pub use radiometry::{
    IrradianceGrid, IrradianceSummary, SurfaceRadianceSample, evaluate_surface_electrons,
    evaluate_surface_electrons_with_baffles, evaluate_surface_electrons_with_occluder_fn,
    is_occluded_by_baffles, lambertian_polygon_irradiance, ray_hits_baffle,
    ray_hits_baffle_with_eps, source_irradiance_at, source_irradiance_at_with_baffles,
    source_irradiance_at_with_occluder_fn,
};
pub use sensor::{
    SensorReadoutSample, build_1d_psf_kernel, convolve_separable_aniso_banded,
    convolve_separable_aniso_serial, readout_pixel_emva1288, sample_poisson,
    sample_standard_normal,
};
pub use source::{
    AimMode, AmbientConfig, BeamProfile, DiffuserKind, LayoutGeneratorParams, LayoutKind,
    LightSource, LightingLayout, MountFrame, OpticalModifier, PolarizationState, ReflectorShape,
    ResolvedBaffle, ResolvedLighting, ResolvedModifier3d, ResolvedSource, generate_layout,
    resolve_world_lighting, resolve_world_sources,
};
pub use units::{HC_J_NM, PLANCK_H, Provenance, SPEED_OF_LIGHT_C, SpectralCurve, Tagged};

#[cfg(test)]
mod tests {
    use nalgebra::{Point3, Vector3};
    use rand::SeedableRng;
    use rand::rngs::StdRng;

    use super::*;

    #[test]
    fn cross_polarization_suppresses_metal_specular_glare() {
        let metal = get_material_preset("brushed_metal").expect("brushed_metal preset");
        let n = Vector3::new(0.0, 0.0, 1.0);
        let wi = Vector3::new(0.35, 0.0, 0.9367).normalize();
        let wo = Vector3::new(-0.35, 0.0, 0.9367).normalize();

        let unpol = metal.evaluate_brdf_with_source_angle(
            1.0,
            n,
            wi,
            wo,
            525.0,
            PolarizationState::Unpolarized,
            PolarizationState::Unpolarized,
            0.01,
        );
        let cross = metal.evaluate_brdf_with_source_angle(
            1.0,
            n,
            wi,
            wo,
            525.0,
            PolarizationState::LinearVertical,
            PolarizationState::LinearHorizontal,
            0.01,
        );
        assert!(unpol.specular_sr_inv > 0.05);
        assert!(
            cross.specular_sr_inv < unpol.specular_sr_inv * 0.2,
            "cross specular {} should be strongly suppressed vs unpol {}",
            cross.specular_sr_inv,
            unpol.specular_sr_inv
        );
    }

    #[test]
    fn occluder_predicate_blocks_direct_irradiance() {
        let src = ResolvedSource {
            id: "s0".into(),
            group_id: "g0".into(),
            mount: MountFrame::World,
            position_world_m: [0.0, 0.0, 0.5],
            aim_world: [0.0, 0.0, -1.0],
            effective_power_w: 2.0,
            wavelength_nm: 525.0,
            beam: BeamProfile::CosinePower { fwhm_deg: 60.0 },
            polarization: PolarizationState::Unpolarized,
            emitter_radius_mm: 0.0,
            is_secondary: false,
        };
        let p = Point3::new(0.0, 0.0, 0.0);
        let n = Vector3::new(0.0, 0.0, 1.0);
        let clear = source_irradiance_at_with_occluder_fn(&src, p, n, |_, _, _| false);
        let blocked = source_irradiance_at_with_occluder_fn(&src, p, n, |_, _, _| true);
        assert!(clear > 1.0);
        assert_eq!(blocked, 0.0);
    }

    #[test]
    fn camera_rig_reads_the_old_rig_pose_name_and_writes_the_new_one() {
        let pose = Pose3::from_xyz_deg_translation(10.0, -20.0, 30.0, [0.1, -0.2, 0.3]);
        let old = serde_json::json!({
            "name": "r",
            "rig_se3_world": pose,
            "cameras": [],
        });
        let rig: CameraRig = serde_json::from_value(old).expect("old field name parses");
        assert_eq!(rig.world_se3_rig, pose);
        let written = serde_json::to_value(&rig).expect("serializes");
        assert!(written.get("rig_se3_world").is_none());
        assert_eq!(
            serde_json::from_value::<Pose3>(written["world_se3_rig"].clone()).expect("pose"),
            pose
        );
    }

    /// Reads `legacy` and `canonical`, both into `expected`, and writes `canonical`.
    fn check_legacy_and_canonical<T>(
        legacy: serde_json::Value,
        canonical: serde_json::Value,
        expected: T,
    ) where
        T: serde::Serialize + serde::de::DeserializeOwned + PartialEq + std::fmt::Debug,
    {
        let from_legacy: T = serde_json::from_value(legacy).expect("legacy spelling reads");
        let from_canonical: T = serde_json::from_value(canonical.clone()).expect("canonical reads");
        assert_eq!(from_legacy, expected);
        assert_eq!(from_canonical, expected);
        assert_eq!(
            serde_json::to_value(&expected).expect("serializes"),
            canonical
        );
    }

    #[test]
    fn distortion_model_reads_the_kind_tag_and_writes_type() {
        let bc5 = DistortionModel::BrownConrady5 {
            k1: -0.1,
            k2: 0.02,
            k3: 0.0,
            p1: 0.001,
            p2: -0.002,
            iters: 12,
        };
        let fields = r#""k1":-0.1,"k2":0.02,"k3":0.0,"p1":0.001,"p2":-0.002,"iters":12"#;
        check_legacy_and_canonical(
            serde_json::from_str(&format!(r#"{{"kind":"brown_conrady5",{fields}}}"#)).unwrap(),
            serde_json::from_str(&format!(r#"{{"type":"brown_conrady5",{fields}}}"#)).unwrap(),
            bc5,
        );
        check_legacy_and_canonical(
            serde_json::json!({"kind": "none"}),
            serde_json::json!({"type": "none"}),
            DistortionModel::None,
        );
    }

    #[test]
    fn sensor_tilt_reads_the_kind_tag_and_rad_fields_and_writes_calibration_rs_names() {
        let tilt = SensorTilt::Scheimpflug {
            tilt_x: 0.01,
            tilt_y: 0.2588,
        };
        check_legacy_and_canonical(
            serde_json::json!({"kind": "scheimpflug", "tilt_x_rad": 0.01, "tilt_y_rad": 0.2588}),
            serde_json::json!({"type": "scheimpflug", "tilt_x": 0.01, "tilt_y": 0.2588}),
            tilt,
        );
        check_legacy_and_canonical(
            serde_json::json!({"kind": "identity"}),
            serde_json::json!({"type": "identity"}),
            SensorTilt::Identity,
        );
    }

    #[test]
    fn mount_frame_reads_the_frame_tag_and_writes_kind() {
        check_legacy_and_canonical(
            serde_json::json!({"frame": "camera", "camera_id": "cam_0"}),
            serde_json::json!({"kind": "camera", "camera_id": "cam_0"}),
            MountFrame::Camera {
                camera_id: "cam_0".into(),
            },
        );
        for (name, frame) in [
            ("world", MountFrame::World),
            ("rig", MountFrame::Rig),
            ("target", MountFrame::Target),
        ] {
            check_legacy_and_canonical(
                serde_json::json!({ "frame": name }),
                serde_json::json!({ "kind": name }),
                frame,
            );
        }
    }

    /// The `distortion` and `sensor` blocks of a calibration-rs camera (`DistortionParams`,
    /// `SensorParams`, OpenCV's `tau_x`/`tau_y` spelling included) paste into a `CameraSpec`.
    #[test]
    fn calibration_rs_camera_blocks_paste_into_a_camera_spec() {
        let mut cam = serde_json::to_value(imx287_with_8mm_smount("c0", "c")).unwrap();
        cam["distortion"] = serde_json::json!({
            "type": "brown_conrady5", "k1": -0.1, "k2": 0.02, "k3": 0.0, "p1": 0.0, "p2": 0.0, "iters": 8
        });
        cam.as_object_mut().unwrap().remove("sensor_tilt");
        cam["sensor"] = serde_json::json!({"type": "scheimpflug", "tau_x": 0.0, "tau_y": 0.2588});
        let spec: CameraSpec = serde_json::from_value(cam).expect("calibration-rs blocks read");
        assert_eq!(
            spec.distortion,
            DistortionModel::BrownConrady5 {
                k1: -0.1,
                k2: 0.02,
                k3: 0.0,
                p1: 0.0,
                p2: 0.0,
                iters: 8
            }
        );
        assert_eq!(
            spec.sensor_tilt,
            SensorTilt::Scheimpflug {
                tilt_x: 0.0,
                tilt_y: 0.2588
            }
        );
    }

    #[test]
    fn emva1288_readout_respects_linearity_and_saturation() {
        let cam = imx287_with_8mm_smount("c0", "Test Cam");
        let mut rng = StdRng::seed_from_u64(42);
        let low = readout_pixel_emva1288(500.0, &cam, false, &mut rng);
        let high = readout_pixel_emva1288(2000.0, &cam, false, &mut rng);
        let sat = readout_pixel_emva1288(cam.full_well_e.value * 2.0, &cam, false, &mut rng);
        assert!(!low.saturated);
        assert!(high.raw_dn > low.raw_dn);
        assert!(sat.saturated);
        assert_eq!(sat.raw_dn, cam.max_dn());
        assert_eq!(sat.gray_u8, 255);
    }

    #[test]
    fn psf_serial_convolution_conserves_energy() {
        let mut buf = vec![0.0_f64; 25 * 25];
        buf[12 * 25 + 12] = 1000.0;
        let out =
            convolve_separable_aniso_serial(&buf, 25, 25, 1.5, 1.5, PsfKernelKind::PillboxDisk);
        let total: f64 = out.iter().sum();
        assert!((total - 1000.0).abs() < 1e-6, "total={total}");
        assert!(out[12 * 25 + 12] < 1000.0);
        assert!(out[12 * 25 + 13] > 0.0);
    }
}
