//! The station document: one station with its conventions, power, exposures and predicted
//! levels at named poses, for an independent renderer to reproduce.

use serde::{Deserialize, Serialize};

use super::annulus_lights::{AnnulusLight, annulus_lights};
use super::design::StationDesign;
use super::emitter::StationEmitter;
use super::light_map::{LightMapOptions, PointRadiance, probe_point};
use super::panel::DisplayPanel;
use super::poses::DesignPose;
use super::rigs::DesignRig;
use crate::geometry::Pose3;

/// Version of [`StationDocument`].
/// Version 2 adds the optional `cell` (version 1 documents read unchanged).
pub const STATION_DOCUMENT_VERSION: u32 = 2;

/// The station frame, spelled out for the reader of the document.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StationFrame {
    pub handedness: String,
    pub up_axis: String,
    pub table_plane_z_m: f64,
    pub origin: String,
    pub transforms: String,
    pub target_frame: String,
    pub emitter_meridian: String,
    #[serde(default)]
    pub led_ring: String,
}

impl Default for StationFrame {
    fn default() -> Self {
        Self {
            handedness: "right".into(),
            up_axis: "+Z".into(),
            table_plane_z_m: 0.0,
            origin: "centroid of the rig's entrance pupils; the mean optical axis is +Z, camera 0 \
                     lies toward +X"
                .into(),
            transforms: "a_se3_b maps b coordinates to a; {rotation: [qx, qy, qz, qw], \
                         translation: [x, y, z]} in metres"
                .into(),
            target_frame: "centred on the active area, +X print-right, +Y print-down, front face \
                           normal (0, 0, -1): a level target has the identity rotation and looks \
                           down at the rig"
                .into(),
            emitter_meridian: "a revolved emitter is the surface of revolution about +Z of the \
                               segment start_rz_m -> end_rz_m ([r, z]); it emits from the side on \
                               the left of that direction (an annulus written inside-out emits \
                               toward +Z); edge_taper_m are raised-cosine ramps of the radiance \
                               at the start and the end"
                .into(),
            led_ring: "LED k of n sits at azimuth phase_deg + 360 k / n on the circle of radius \
                       radius_m at height z_m and is aimed toward the axis, aim_elevation_deg \
                       above the horizontal; its radiant intensity is P (m + 1) / (2 pi) cos^m \
                       of the angle from the aim, with cos^m(fwhm_deg / 2) = 1/2 and P its \
                       optical power; it emits from a disc of radius emitter_radius_m facing the \
                       aim"
            .into(),
        }
    }
}

/// Exposure of one kind of frame on one rig.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FrameExposure {
    pub rig: String,
    /// `target` or `laser`.
    pub frame: String,
    pub exposure_ms: f64,
    /// Analogue gain relative to the target frame of the real procedure.
    pub gain: f64,
}

/// Predicted levels at one target point for one camera.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProbeLevels {
    /// Probe point in the target frame (m).
    pub target_xy_m: [f64; 2],
    /// Irradiance of the front face and radiance toward the camera (W m⁻², W m⁻² sr⁻¹): white
    /// ink, black ink (both diffuse only) and the glare of the cover.
    pub radiance: PointRadiance,
    /// Expected electrons of the pixel imaging the point at the frame's exposure, before noise:
    /// white ink, black ink (diffuse only) and glare.
    pub white_e: f64,
    pub black_e: f64,
    pub specular_e: f64,
}

/// Predicted levels of one camera at one named pose.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NamedPoseLevels {
    pub pose_id: String,
    pub station_se3_target: Pose3,
    pub rig: String,
    pub camera: String,
    pub exposure_ms: f64,
    pub probes: Vec<ProbeLevels>,
}

/// Power of a station at its drive.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct StationPower {
    /// Radiant flux leaving the emitters (before any polariser film).
    pub emitted_flux_w: f64,
    pub led_optical_power_w: f64,
    pub electrical_power_w: f64,
    /// Area of the diffuser and reflector surfaces.
    pub emitting_area_m2: f64,
}

/// One station, complete enough to rebuild and to check.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StationDocument {
    pub version: u32,
    pub frame: StationFrame,
    /// The station with its drive folded into the emitters (`drive = 1`): radiances and LED
    /// powers are absolute.
    pub station: StationDesign,
    pub power: StationPower,
    /// The station as uniform flat rings (etendue's `LightShape::Annulus`, a tapered edge as a
    /// staircase); absent when it has no such form.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub annulus_lights: Option<Vec<AnnulusLight>>,
    pub panel: DisplayPanel,
    pub rigs: Vec<DesignRig>,
    pub exposures: Vec<FrameExposure>,
    pub pose_levels: Vec<NamedPoseLevels>,
    /// What the numbers rest on.
    pub assumptions: Vec<String>,
    /// The cell around the station (enclosure, discs, absorbers, free lights), for the cell
    /// objective ([`crate::cell`]); absent for a station judged without one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cell: Option<crate::cell::CellDocument>,
}

impl StationDesign {
    /// The same station with the drive folded into every emitter.
    pub fn with_drive_applied(&self) -> Self {
        let mut out = self.clone();
        for emitter in &mut out.emitters {
            match emitter {
                StationEmitter::Revolved(e) => e.radiance_w_m2_sr *= self.drive,
                StationEmitter::LedRing(e) => e.optical_power_w_per_led *= self.drive,
            }
        }
        out.drive = 1.0;
        out
    }
}

/// Probe points of the active area `active_m`: the centre and the centres of its quadrants.
fn probe_points(active_m: [f64; 2]) -> [[f64; 2]; 5] {
    let (qx, qy) = (0.25 * active_m[0], 0.25 * active_m[1]);
    [[0.0, 0.0], [-qx, -qy], [qx, -qy], [qx, qy], [-qx, qy]]
}

/// Document of `station` for `panel` and `rigs`: levels at `poses` for every camera that sees a
/// probe point, at the rig's target-frame exposure in `exposures`.
pub fn station_document(
    station: &StationDesign,
    panel: &DisplayPanel,
    rigs: &[DesignRig],
    poses: &[DesignPose],
    exposures: Vec<FrameExposure>,
    assumptions: Vec<String>,
) -> StationDocument {
    let station = station.with_drive_applied();
    let opts = LightMapOptions::default();
    let mut pose_levels = Vec::new();
    for rig in rigs {
        let Some(exposure_ms) = exposures
            .iter()
            .find(|e| e.rig == rig.id && e.frame == "target")
            .map(|e| e.exposure_ms)
        else {
            continue;
        };
        for pose in poses {
            for camera in &rig.rig.cameras {
                let probes: Vec<ProbeLevels> = probe_points(panel.active_m)
                    .into_iter()
                    .filter_map(|xy| {
                        let (radiance, gain) = probe_point(
                            &station,
                            panel,
                            &pose.station_se3_target,
                            &rig.rig,
                            camera,
                            xy,
                            &opts,
                        );
                        (gain > 0.0).then_some(ProbeLevels {
                            target_xy_m: xy,
                            radiance,
                            white_e: radiance.white * gain * exposure_ms,
                            black_e: radiance.black * gain * exposure_ms,
                            specular_e: radiance.specular * gain * exposure_ms,
                        })
                    })
                    .collect();
                if !probes.is_empty() {
                    pose_levels.push(NamedPoseLevels {
                        pose_id: pose.id.clone(),
                        station_se3_target: pose.station_se3_target,
                        rig: rig.id.clone(),
                        camera: camera.id.clone(),
                        exposure_ms,
                        probes,
                    });
                }
            }
        }
    }
    StationDocument {
        version: STATION_DOCUMENT_VERSION,
        frame: StationFrame::default(),
        power: StationPower {
            emitted_flux_w: station.emitted_flux_w(),
            led_optical_power_w: station.led_optical_power_w(),
            electrical_power_w: station.electrical_power_w(),
            emitting_area_m2: station.emitting_area_m2(),
        },
        annulus_lights: annulus_lights(&station),
        station,
        panel: panel.clone(),
        rigs: rigs.to_vec(),
        exposures,
        pose_levels,
        assumptions,
        cell: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::station_design::poses::real_envelope_rig6;
    use crate::station_design::rigs::{RigKind, nominal_rig};
    use std::f64::consts::PI;

    #[test]
    fn document_levels_follow_the_closed_forms_on_the_axis() {
        let mut station = StationDesign::diffuser_table(0.125, 0.350, 0.0, 0.0);
        station.drive = 4.0;
        let panel = DisplayPanel::inkpad_lite_nominal();
        let rig = nominal_rig(RigKind::SixCamera);
        let poses: Vec<DesignPose> = real_envelope_rig6()
            .into_iter()
            .filter(|p| p.tilt_deg == 0.0 && (p.z_m - 0.140).abs() < 1e-9)
            .collect();
        assert_eq!(poses.len(), 1);
        let exposures = vec![FrameExposure {
            rig: "rig6".into(),
            frame: "target".into(),
            exposure_ms: 8.0,
            gain: 1.0,
        }];
        let doc = station_document(&station, &panel, &[rig], &poses, exposures, Vec::new());
        assert_eq!(doc.station.drive, 1.0);
        assert!((doc.power.emitted_flux_w - 4.0 * PI * doc.power.emitting_area_m2).abs() < 1e-6);
        assert_eq!(doc.pose_levels.len(), 6);
        let centre = &doc.pose_levels[0].probes[0];
        assert_eq!(centre.target_xy_m, [0.0, 0.0]);
        // Irradiance on the axis of the annulus, 140 mm up.
        let (a, b, h) = (0.125_f64, 0.350_f64, 0.140_f64);
        let e = PI * 4.0 * (b * b / (b * b + h * h) - a * a / (a * a + h * h));
        assert!((centre.radiance.irradiance_w_m2 / e - 1.0).abs() < 3e-3);
        // White ink: the bonded-cover factor at the camera's view angle.
        let cos_view = h / h.hypot(0.066);
        let white = panel.diffuse_factor(0.20, cos_view) * centre.radiance.irradiance_w_m2 / PI;
        assert!((centre.radiance.white / white - 1.0).abs() < 1e-9);
        // The mirror ray from the axis point lands 66 mm from the axis, inside the hole: no
        // glare there, and the electrons are radiance × gain × exposure.
        assert_eq!(centre.radiance.specular, 0.0);
        assert!(centre.white_e > 0.0 && centre.black_e / centre.white_e < 0.13);
        let json = serde_json::to_string(&doc).unwrap();
        assert_eq!(serde_json::from_str::<StationDocument>(&json).unwrap(), doc);
    }
}
