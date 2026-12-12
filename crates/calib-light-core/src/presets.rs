use std::collections::BTreeMap;
use std::f64::consts::PI;

use crate::camera::{
    CameraRig, OpticalFilter, SensorTilt, imx265_with_50mm_cmount, imx287_with_8mm_smount,
};
use crate::geometry::{Pose3, PoseSweepConfig, SweepAxis};
use crate::importer::SensorTemplate;
use crate::material::TargetMaterial;
use crate::pattern::{RingGridCoding, RingGridLattice, TargetPattern};
use crate::scene::{SCENE_SCHEMA_VERSION, SceneConfig, TargetSpec};
use crate::source::{
    AimMode, AmbientConfig, LayoutGeneratorParams, LayoutKind, LightingLayout, MountFrame,
    PolarizationState, generate_layout,
};
use crate::units::{SpectralCurve, Tagged};

/// Summary metadata for a built-in public hardware preset.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PresetSummary {
    pub id: String,
    pub name: String,
    pub description: String,
    pub camera_count: usize,
    #[serde(default)]
    pub sensor_summary: String,
    #[serde(default)]
    pub lens_summary: String,
    #[serde(default)]
    pub working_distance_mm: [f64; 2],
    #[serde(default)]
    pub target_summary: String,
    #[serde(default)]
    pub wavelength_nm: f64,
    #[serde(default)]
    pub has_scheimpflug: bool,
    #[serde(default)]
    pub has_bandpass: bool,
    #[serde(default)]
    pub tags: Vec<String>,
}

/// Parametric camera rig topology for custom hardware preset authoring.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum RigTopology {
    #[default]
    Mono,
    Stereo,
    CircularRing,
}

/// Parameters for generating a multi-camera calibration rig.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RigGeneratorParams {
    pub name: String,
    pub topology: RigTopology,
    pub camera_count: usize,
    /// Full baseline (m) for `Stereo`, or ring radius (m) for `CircularRing`.
    pub radius_or_baseline_m: f64,
    pub aim_z_m: f64,
    pub sensor: SensorTemplate,
    pub focal_length_mm: f64,
    pub f_number: f64,
    pub scheimpflug_tilt_deg: f64,
    pub bandpass_nm: Option<f64>,
    pub exposure_ms: f64,
}

impl Default for RigGeneratorParams {
    fn default() -> Self {
        Self {
            name: "Custom Calibration Rig".into(),
            topology: RigTopology::CircularRing,
            camera_count: 3,
            radius_or_baseline_m: 0.065,
            aim_z_m: 0.25,
            sensor: SensorTemplate::Imx287,
            focal_length_mm: 8.0,
            f_number: 4.0,
            scheimpflug_tilt_deg: 0.0,
            bandpass_nm: None,
            exposure_ms: 1.0,
        }
    }
}

/// Build a parametric camera rig from `RigGeneratorParams`.
pub fn generate_camera_rig(params: &RigGeneratorParams) -> CameraRig {
    let aim_z = params.aim_z_m.clamp(0.05, 3.0);
    let f_mm = params.focal_length_mm.clamp(2.0, 200.0);
    let n_f = params.f_number.clamp(1.2, 22.0);
    let exp_ms = params.exposure_ms.clamp(0.05, 50.0);
    let tilt_rad = params.scheimpflug_tilt_deg.clamp(-30.0, 30.0).to_radians();

    let make_base_cam = |id: String, name: String| {
        let mut cam = match params.sensor {
            SensorTemplate::Imx287 => imx287_with_8mm_smount(id, name),
            SensorTemplate::Imx265 => imx265_with_50mm_cmount(id, name),
        };
        let f_px = (f_mm * 1000.0) / cam.pixel_pitch_um.value.max(0.1);
        cam.focal_length_mm = Tagged::datasheet(f_mm, Some("Configured lens focal length".into()));
        cam.fx = f_px;
        cam.fy = f_px;
        cam.f_number = Tagged::assumed(n_f, Some("Configured lens iris f-number".into()));
        cam.exposure_ms = exp_ms;
        cam.filter = match params.bandpass_nm {
            Some(wl) if wl > 200.0 => OpticalFilter::Bandpass {
                center_nm: wl,
                fwhm_nm: 20.0,
                peak_transmission: 0.90,
                out_of_band_od: 3.0,
            },
            _ => OpticalFilter::None,
        };
        cam
    };

    let cameras = match params.topology {
        RigTopology::Mono => {
            let mut cam = make_base_cam("cam_0".into(), format!("{} Cam 0", params.name));
            cam.focus_distance_m = aim_z;
            if tilt_rad.abs() > 1e-6 {
                cam.sensor_tilt = SensorTilt::Scheimpflug {
                    tilt_x_rad: 0.0,
                    tilt_y_rad: tilt_rad,
                };
            }
            vec![cam]
        }
        RigTopology::Stereo => {
            let half_b = (0.5 * params.radius_or_baseline_m).clamp(0.01, 0.5);
            [
                (-1.0_f64, "cam_left", "Left"),
                (1.0_f64, "cam_right", "Right"),
            ]
            .into_iter()
            .map(|(sign, id, lbl)| {
                let origin = [sign * half_b, 0.0, 0.0];
                let world_cam = Pose3::look_at_opencv(origin, [0.0, 0.0, aim_z], [0.0, 1.0, 0.0]);
                let mut cam = make_base_cam(id.into(), format!("{} {lbl}", params.name));
                cam.cam_se3_rig = world_cam.inverse();
                cam.focus_distance_m = half_b.hypot(aim_z);
                if tilt_rad.abs() > 1e-6 {
                    cam.sensor_tilt = SensorTilt::Scheimpflug {
                        tilt_x_rad: 0.0,
                        tilt_y_rad: sign * tilt_rad,
                    };
                }
                cam
            })
            .collect()
        }
        RigTopology::CircularRing => {
            let count = params.camera_count.clamp(2, 12);
            let ring_r = params.radius_or_baseline_m.clamp(0.015, 0.5);
            (0..count)
                .map(|i| {
                    let angle = 2.0 * PI * (i as f64) / (count as f64);
                    let origin = [ring_r * angle.cos(), ring_r * angle.sin(), 0.0];
                    let down_hint = if tilt_rad.abs() > 1e-6 {
                        [-angle.sin(), angle.cos(), 0.0]
                    } else {
                        [0.0, 1.0, 0.0]
                    };
                    let world_cam = Pose3::look_at_opencv(origin, [0.0, 0.0, aim_z], down_hint);
                    let mut cam =
                        make_base_cam(format!("cam_{i}"), format!("{} Cam {i}", params.name));
                    cam.cam_se3_rig = world_cam.inverse();
                    cam.focus_distance_m = ring_r.hypot(aim_z);
                    if tilt_rad.abs() > 1e-6 {
                        cam.sensor_tilt = SensorTilt::Scheimpflug {
                            tilt_x_rad: 0.0,
                            tilt_y_rad: tilt_rad,
                        };
                    }
                    cam
                })
                .collect()
        }
    };

    CameraRig {
        name: params.name.clone(),
        rig_se3_world: Pose3::identity(),
        cameras,
    }
}

/// Build enriched summary metadata for any [`SceneConfig`].
pub fn summarize_scene_preset(id: &str, s: &SceneConfig) -> PresetSummary {
    let cam = s.rig.cameras.first();
    let sensor_summary = if let Some(c) = cam {
        format!(
            "{}×{} · {:.2} µm",
            c.width_px, c.height_px, c.pixel_pitch_um.value
        )
    } else {
        "No cameras".into()
    };
    let has_scheimpflug = s
        .rig
        .cameras
        .iter()
        .any(|c| matches!(c.sensor_tilt, SensorTilt::Scheimpflug { .. }));
    let has_bandpass = s
        .rig
        .cameras
        .iter()
        .any(|c| matches!(c.filter, OpticalFilter::Bandpass { .. }));

    let lens_summary = if let Some(c) = cam {
        let tilt_note = match c.sensor_tilt {
            SensorTilt::Identity => String::new(),
            SensorTilt::Scheimpflug {
                tilt_x_rad,
                tilt_y_rad,
            } => format!(
                " · tilt ({:.1}°, {:.1}°)",
                tilt_x_rad.to_degrees(),
                tilt_y_rad.to_degrees()
            ),
        };
        format!(
            "{:.1} mm f/{:.1}{tilt_note}",
            c.focal_length_mm.value, c.f_number.value
        )
    } else {
        "—".into()
    };

    let working_distance_mm = match &s.pose_sweep {
        PoseSweepConfig::Grid { z_m, .. } => [z_m.min * 1000.0, z_m.max * 1000.0],
        PoseSweepConfig::Explicit { poses } => {
            let mut min_z = f64::INFINITY;
            let mut max_z = f64::NEG_INFINITY;
            for p in poses {
                let z = p.pose.translation[2] * 1000.0;
                min_z = min_z.min(z);
                max_z = max_z.max(z);
            }
            if min_z.is_finite() {
                [min_z, max_z]
            } else {
                let z = s.active_pose.translation[2] * 1000.0;
                [z, z]
            }
        }
    };

    let pat_str = match &s.target.pattern {
        TargetPattern::PuzzleBoard { rows, cols, .. } => format!("PuzzleBoard {rows}×{cols}"),
        TargetPattern::RingGrid {
            coding,
            rows,
            long_row_cols,
            ..
        } => {
            let kind = match coding {
                RingGridCoding::Coded => "Coded Rings",
                RingGridCoding::PlainOriginDots => "Origin Dots",
            };
            format!("{kind} {rows}×{long_row_cols}")
        }
    };
    let target_summary = format!(
        "{pat_str} · {:.0}×{:.0} mm · {}",
        s.target.width_m * 1000.0,
        s.target.height_m * 1000.0,
        s.target.material.name
    );

    let wavelength_nm = s
        .lighting
        .sources
        .first()
        .map_or(525.0, |src| src.wavelength_nm);

    let mut tags = vec![format!("{} cam", s.rig.cameras.len())];
    if has_scheimpflug {
        tags.push("Scheimpflug".into());
    }
    if has_bandpass {
        tags.push("Bandpass".into());
    }
    tags.push(format!("{:.0} nm", wavelength_nm));

    PresetSummary {
        id: id.to_string(),
        name: s.name.clone(),
        description: s.description.clone(),
        camera_count: s.rig.cameras.len(),
        sensor_summary,
        lens_summary,
        working_distance_mm,
        target_summary,
        wavelength_nm,
        has_scheimpflug,
        has_bandpass,
        tags,
    }
}

/// List all built-in public presets.
pub fn list_presets() -> Vec<PresetSummary> {
    [
        "upward_eink_mono",
        "stereo_highres_cmount",
        "tricam_compact_rig",
        "scheimpflug_hex_rig",
        "annular_station_study",
    ]
    .into_iter()
    .filter_map(|id| {
        let s = get_preset(id)?;
        Some(summarize_scene_preset(id, &s))
    })
    .collect()
}

/// Load a built-in public preset by ID.
pub fn get_preset(id: &str) -> Option<SceneConfig> {
    match id {
        "upward_eink_mono" => Some(upward_eink_mono()),
        "stereo_highres_cmount" => Some(stereo_highres_cmount()),
        "tricam_compact_rig" => Some(tricam_compact_rig()),
        "scheimpflug_hex_rig" => Some(scheimpflug_hex_rig()),
        "annular_station_study" => Some(annular_station_study()),
        _ => None,
    }
}

/// 1. Upward-looking IMX287 + 8 mm S-mount sensor, 140x140 mm E Ink target, 4-quadrant 525 nm ring.
pub fn upward_eink_mono() -> SceneConfig {
    let mut cam = imx287_with_8mm_smount("cam_0", "IMX287 8mm S-mount");
    cam.exposure_ms = 0.8;
    cam.focus_distance_m = 0.30;

    let layout_params = LayoutGeneratorParams {
        kind: LayoutKind::FourQuadrant,
        count: 8,
        radius_or_spacing_m: 0.11,
        bar_length_m: 0.16,
        z_m: 0.03,
        aim_point_m: [0.0, 0.0, 0.30],
        total_optical_power_w: 3.2,
        wavelength_nm: 525.0,
        fwhm_deg: 55.0,
        mount: MountFrame::Rig,
        polarization: PolarizationState::Unpolarized,
        aim_mode: AimMode::TargetPoint,
        tilt_rx_deg: 0.0,
        tilt_ry_deg: 0.0,
        rotate_rz_deg: 0.0,
        emitter_radius_mm: 1.5,
        secondary_wavelength_nm: None,
        secondary_power_fraction: 0.5,
    };
    let sources = generate_layout(&layout_params);

    SceneConfig {
        schema_version: SCENE_SCHEMA_VERSION,
        name: "Upward Mono IMX287 + E Ink Target".into(),
        description: "Single upward-looking IMX287 (8 mm S-mount) with 4-quadrant 525 nm LED ring and reflective E Ink cobot pose sweep.".into(),
        rig: CameraRig {
            name: "Mono Upward Bench".into(),
            rig_se3_world: Pose3::identity(),
            cameras: vec![cam],
        },
        target: TargetSpec {
            width_m: 0.140,
            height_m: 0.140,
            material: TargetMaterial::e_ink_reflective_default(),
            pattern: TargetPattern::PuzzleBoard {
                rows: 10,
                cols: 10,
                cell_size_m: 0.011,
                origin_row: 0,
                origin_col: 0,
                dot_diameter_rel: 1.0 / 3.0,
            },
        },
        lighting: LightingLayout {
            sources,
            group_scales: BTreeMap::new(),
            ambient: AmbientConfig::default(),
            layout_params: Some(layout_params),
            modifiers: Vec::new(),
        },
        active_pose: Pose3::from_xyz_deg_translation(0.0, 0.0, 0.0, [0.0, 0.0, 0.30]),
        pose_sweep: PoseSweepConfig::Grid {
            x_m: SweepAxis {
                min: -0.02,
                max: 0.02,
                steps: 2,
            },
            y_m: SweepAxis::fixed(0.0),
            z_m: SweepAxis {
                min: 0.24,
                max: 0.38,
                steps: 3,
            },
            rx_deg: SweepAxis {
                min: -18.0,
                max: 18.0,
                steps: 3,
            },
            ry_deg: SweepAxis::fixed(0.0),
            rz_deg: SweepAxis::fixed(0.0),
        },
    }
}

/// 2. Stereo IMX265 + 50 mm C-mount rig (120 mm baseline) with opposing 630 nm LED bars.
pub fn stereo_highres_cmount() -> SceneConfig {
    let focus_z = 0.55;
    let baseline_half = 0.06;

    let mut cam_l = imx265_with_50mm_cmount("cam_left", "IMX265 Left (50mm C-mount)");
    let world_l = Pose3::look_at_opencv(
        [-baseline_half, 0.0, 0.0],
        [0.0, 0.0, focus_z],
        [0.0, 1.0, 0.0],
    );
    cam_l.cam_se3_rig = world_l.inverse();
    cam_l.exposure_ms = 1.2;
    cam_l.focus_distance_m = baseline_half.hypot(focus_z);

    let mut cam_r = imx265_with_50mm_cmount("cam_right", "IMX265 Right (50mm C-mount)");
    let world_r = Pose3::look_at_opencv(
        [baseline_half, 0.0, 0.0],
        [0.0, 0.0, focus_z],
        [0.0, 1.0, 0.0],
    );
    cam_r.cam_se3_rig = world_r.inverse();
    cam_r.exposure_ms = 1.2;
    cam_r.focus_distance_m = baseline_half.hypot(focus_z);

    let layout_params = LayoutGeneratorParams {
        kind: LayoutKind::DualBars,
        count: 10,
        radius_or_spacing_m: 0.14,
        bar_length_m: 0.20,
        z_m: 0.04,
        aim_point_m: [0.0, 0.0, focus_z],
        total_optical_power_w: 6.0,
        wavelength_nm: 630.0,
        fwhm_deg: 45.0,
        mount: MountFrame::Rig,
        polarization: PolarizationState::Unpolarized,
        aim_mode: AimMode::TargetPoint,
        tilt_rx_deg: 0.0,
        tilt_ry_deg: 0.0,
        rotate_rz_deg: 0.0,
        emitter_radius_mm: 1.5,
        secondary_wavelength_nm: None,
        secondary_power_fraction: 0.5,
    };
    let sources = generate_layout(&layout_params);

    SceneConfig {
        schema_version: SCENE_SCHEMA_VERSION,
        name: "Stereo IMX265 50mm C-Mount Rig".into(),
        description: "Stereo IMX265 pair with 50 mm C-mount lenses (120 mm baseline), opposing 630 nm LED bars, and plain origin-dots RingGrid on ceramic matte target.".into(),
        rig: CameraRig {
            name: "Stereo 50mm Rig".into(),
            rig_se3_world: Pose3::identity(),
            cameras: vec![cam_l, cam_r],
        },
        target: TargetSpec {
            width_m: 0.072,
            height_m: 0.056,
            material: TargetMaterial::ceramic_matte_default(),
            pattern: TargetPattern::RingGrid {
                lattice: RingGridLattice::Hex,
                coding: RingGridCoding::PlainOriginDots,
                rows: 9,
                long_row_cols: 10,
                pitch_m: 0.0036,
                outer_radius_m: 0.0018,
                inner_radius_m: 0.00095,
                ring_width_m: None,
            },
        },
        lighting: LightingLayout {
            sources,
            group_scales: BTreeMap::new(),
            ambient: AmbientConfig::default(),
            layout_params: Some(layout_params),
            modifiers: Vec::new(),
        },
        active_pose: Pose3::from_xyz_deg_translation(0.0, 0.0, 0.0, [0.0, 0.0, focus_z]),
        pose_sweep: PoseSweepConfig::Grid {
            x_m: SweepAxis::fixed(0.0),
            y_m: SweepAxis::fixed(0.0),
            z_m: SweepAxis {
                min: 0.48,
                max: 0.62,
                steps: 3,
            },
            rx_deg: SweepAxis {
                min: -15.0,
                max: 15.0,
                steps: 3,
            },
            ry_deg: SweepAxis::fixed(0.0),
            rz_deg: SweepAxis::fixed(0.0),
        },
    }
}

/// 3. Tri-camera IMX287 + 8 mm S-mount rig with 405 nm LED ring and bandpass filtering.
pub fn tricam_compact_rig() -> SceneConfig {
    let focus_z = 0.25;
    let ring_r = 0.065;
    let cameras = (0..3)
        .map(|i| {
            let angle = 2.0 * PI * (i as f64) / 3.0;
            let origin = [ring_r * angle.cos(), ring_r * angle.sin(), 0.0];
            let world_cam = Pose3::look_at_opencv(origin, [0.0, 0.0, focus_z], [0.0, 1.0, 0.0]);
            let mut cam = imx287_with_8mm_smount(format!("cam_{i}"), format!("IMX287 Tri-Cam {i}"));
            cam.cam_se3_rig = world_cam.inverse();
            cam.filter = OpticalFilter::Bandpass {
                center_nm: 405.0,
                fwhm_nm: 20.0,
                peak_transmission: 0.90,
                out_of_band_od: 3.0,
            };
            cam.exposure_ms = 0.8;
            cam.focus_distance_m = ring_r.hypot(focus_z);
            cam
        })
        .collect();

    let layout_params = LayoutGeneratorParams {
        kind: LayoutKind::Ring,
        count: 12,
        radius_or_spacing_m: 0.095,
        bar_length_m: 0.12,
        z_m: 0.015,
        aim_point_m: [0.0, 0.0, focus_z],
        total_optical_power_w: 4.2,
        wavelength_nm: 405.0,
        fwhm_deg: 50.0,
        mount: MountFrame::Rig,
        polarization: PolarizationState::Unpolarized,
        aim_mode: AimMode::TargetPoint,
        tilt_rx_deg: 0.0,
        tilt_ry_deg: 0.0,
        rotate_rz_deg: 0.0,
        emitter_radius_mm: 1.5,
        secondary_wavelength_nm: None,
        secondary_power_fraction: 0.5,
    };
    let sources = generate_layout(&layout_params);

    SceneConfig {
        schema_version: SCENE_SCHEMA_VERSION,
        name: "Tri-Camera IMX287 405nm Rig".into(),
        description: "Three-camera IMX287 (8 mm S-mount) symmetric rig with 405 nm ring illumination and 405 nm bandpass filters.".into(),
        rig: CameraRig {
            name: "Tri-Camera Rig".into(),
            rig_se3_world: Pose3::identity(),
            cameras,
        },
        target: TargetSpec {
            width_m: 0.115,
            height_m: 0.105,
            material: TargetMaterial::e_ink_reflective_default(),
            pattern: TargetPattern::RingGrid {
                lattice: RingGridLattice::Hex,
                coding: RingGridCoding::Coded,
                rows: 7,
                long_row_cols: 7,
                pitch_m: 0.0085,
                outer_radius_m: 0.0046,
                inner_radius_m: 0.0028,
                ring_width_m: Some(0.00085),
            },
        },
        lighting: LightingLayout {
            sources,
            group_scales: BTreeMap::new(),
            ambient: AmbientConfig::default(),
            layout_params: Some(layout_params),
            modifiers: Vec::new(),
        },
        active_pose: Pose3::from_xyz_deg_translation(0.0, 0.0, 0.0, [0.0, 0.0, focus_z]),
        pose_sweep: PoseSweepConfig::Grid {
            x_m: SweepAxis::fixed(0.0),
            y_m: SweepAxis::fixed(0.0),
            z_m: SweepAxis {
                min: 0.20,
                max: 0.30,
                steps: 3,
            },
            rx_deg: SweepAxis {
                min: -15.0,
                max: 15.0,
                steps: 3,
            },
            ry_deg: SweepAxis::fixed(0.0),
            rz_deg: SweepAxis::fixed(0.0),
        },
    }
}

/// Six-camera Scheimpflug IMX287 rig (`tau_x = 0°`, `tau_y = 14.83°`, 32.2° x 24.43° FOV)
/// operating in a 115–132 mm working zone with 405 nm illumination.
pub fn scheimpflug_hex_rig() -> SceneConfig {
    let focus_z = 0.1235;
    let cam_ring_r = 0.052;
    let tau_y = 14.83_f64.to_radians();
    // 720 * 6.9 um / (2 * tan(32.2°/2)) -> f ~ 8.60 mm (fx ~ 1246.4 px) gives 32.2° x 24.43° FOV.
    let f_mm = 8.60;
    let f_px = (f_mm * 1000.0) / 6.9;

    let cameras = (0..6)
        .map(|i| {
            let angle = 2.0 * PI * (i as f64) / 6.0;
            let origin = [cam_ring_r * angle.cos(), cam_ring_r * angle.sin(), 0.0];
            let world_cam = Pose3::look_at_opencv(origin, [0.0, 0.0, focus_z], [0.0, 1.0, 0.0]);
            let mut cam =
                imx287_with_8mm_smount(format!("cam_{i}"), format!("IMX287 Scheimpflug {i}"));
            cam.fx = f_px;
            cam.fy = f_px;
            cam.focal_length_mm = Tagged::datasheet(
                f_mm,
                Some("Effective focal length for 32.2° x 24.43° FOV on IMX287".into()),
            );
            cam.sensor_tilt = SensorTilt::Scheimpflug {
                tilt_x_rad: 0.0,
                tilt_y_rad: tau_y,
            };
            cam.filter = OpticalFilter::Bandpass {
                center_nm: 405.0,
                fwhm_nm: 15.0,
                peak_transmission: 0.90,
                out_of_band_od: 3.5,
            };
            cam.lens_transmission = Tagged::assumed(
                SpectralCurve::from_points(vec![[395.0, 0.85], [405.0, 0.88], [450.0, 0.90]]),
                Some("405 nm AR-coated S-mount lens estimate".into()),
            );
            cam.f_number =
                Tagged::assumed(8.0, Some("Nominal compact Scheimpflug iris setting".into()));
            cam.focus_distance_m = cam_ring_r.hypot(focus_z);
            cam.exposure_ms = 1.6;
            cam.cam_se3_rig = world_cam.inverse();
            cam
        })
        .collect();

    let layout_params = LayoutGeneratorParams {
        kind: LayoutKind::FourQuadrant,
        count: 12,
        radius_or_spacing_m: 0.095,
        bar_length_m: 0.10,
        z_m: 0.01,
        aim_point_m: [0.0, 0.0, focus_z],
        total_optical_power_w: 1.8,
        wavelength_nm: 405.0,
        fwhm_deg: 45.0,
        mount: MountFrame::Rig,
        polarization: PolarizationState::Unpolarized,
        aim_mode: AimMode::TargetPoint,
        tilt_rx_deg: 0.0,
        tilt_ry_deg: 0.0,
        rotate_rz_deg: 0.0,
        emitter_radius_mm: 1.5,
        secondary_wavelength_nm: None,
        secondary_power_fraction: 0.5,
    };
    let sources = generate_layout(&layout_params);

    SceneConfig {
        schema_version: SCENE_SCHEMA_VERSION,
        name: "6-Cam Scheimpflug 405nm Rig".into(),
        description: "Six-camera IMX287 Scheimpflug rig (tau_x = 0°, tau_y = 14.83°, 32.2° x 24.43° FOV) for 115–132 mm working distance with 405 nm LED illumination.".into(),
        rig: CameraRig {
            name: "6-Camera Scheimpflug Rig".into(),
            rig_se3_world: Pose3::identity(),
            cameras,
        },
        target: TargetSpec {
            width_m: 0.056,
            height_m: 0.044,
            material: TargetMaterial::e_ink_reflective_default(),
            pattern: TargetPattern::PuzzleBoard {
                rows: 8,
                cols: 10,
                cell_size_m: 0.0044,
                origin_row: 0,
                origin_col: 0,
                dot_diameter_rel: 1.0 / 3.0,
            },
        },
        lighting: LightingLayout {
            sources,
            group_scales: BTreeMap::new(),
            ambient: AmbientConfig::default(),
            layout_params: Some(layout_params),
            modifiers: Vec::new(),
        },
        active_pose: Pose3::from_xyz_deg_translation(0.0, 0.0, 0.0, [0.0, 0.0, focus_z]),
        pose_sweep: PoseSweepConfig::Grid {
            x_m: SweepAxis::fixed(0.0),
            y_m: SweepAxis::fixed(0.0),
            z_m: SweepAxis {
                min: 0.115,
                max: 0.132,
                steps: 3,
            },
            rx_deg: SweepAxis {
                min: -10.0,
                max: 10.0,
                steps: 3,
            },
            ry_deg: SweepAxis::fixed(0.0),
            rz_deg: SweepAxis::fixed(0.0),
        },
    }
}

/// 5. Indirect annular 405 nm station study preset (public assumed fixture, outward LEDs + bowl + baffle).
pub fn annular_station_study() -> SceneConfig {
    let mut base = tricam_compact_rig();
    base.name = "Annular Station 405nm Study".into();
    base.description = "Public assumed annular indirect station fixture: 3-cam 405 nm rig inside central aperture with outward 8-sector x 2-bank LEDs, concave bowl reflector, and matte black baffle lip.".into();

    let design = crate::annular_geom::AnnularStationDesign::default();
    let geom = design.resolve_geometry(None);
    base.lighting.sources = geom
        .channels
        .iter()
        .map(|ch| ch.to_light_source(MountFrame::Rig, 0.75))
        .collect();
    base.lighting.layout_params = None;
    base.lighting.modifiers = vec![
        crate::source::OpticalModifier::Baffle {
            id: "annular_lip".into(),
            enabled: design.baffle.enabled,
            mount: MountFrame::Rig,
            z_min_m: design.baffle.z_bottom_m,
            z_max_m: design.baffle.z_top_m,
            inner_radius_m: design.baffle.inner_radius_m,
            outer_radius_m: design.baffle.outer_radius_m,
        },
        crate::source::OpticalModifier::Reflector {
            id: "annular_bowl".into(),
            enabled: true,
            mount: MountFrame::Rig,
            shape: crate::source::ReflectorShape::DomeCanopy,
            radius_m: design.family.outer_radius_m(),
            z_m: 0.088,
            height_m: 0.080,
            reflectance: design.material.reflectance_at(405.0),
            fwhm_deg: design.material.scatter_fwhm_deg,
            block_direct_light: true,
            patch_count: 64,
        },
    ];
    base.pose_sweep = PoseSweepConfig::Grid {
        x_m: SweepAxis {
            min: -0.025,
            max: 0.025,
            steps: 2,
        },
        y_m: SweepAxis::fixed(0.0),
        z_m: SweepAxis {
            min: 0.16,
            max: 0.28,
            steps: 3,
        },
        rx_deg: SweepAxis {
            min: -15.0,
            max: 15.0,
            steps: 3,
        },
        ry_deg: SweepAxis::fixed(0.0),
        rz_deg: SweepAxis::fixed(0.0),
    };
    base.active_pose = Pose3::from_xyz_deg_translation(0.0, 0.0, 0.0, [0.0, 0.0, 0.22]);
    base
}
