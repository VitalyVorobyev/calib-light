//! Sensors of a station study: a parametric generic upward-looking multi-pupil sensor and imported
//! real rigs, both expressed in the station frame (`rig_se3_world = identity`, `z = 0` near the
//! pupils, `+Z` up toward the working volume, cameras in the OpenCV convention).

use std::f64::consts::TAU;

use serde::{Deserialize, Serialize};

use crate::camera::{
    CameraRig, CameraSpec, OpticalFilter, imx265_with_50mm_cmount, imx287_with_8mm_smount,
};
use crate::error::CoreError;
use crate::geometry::Pose3;
use crate::importer::{SensorTemplate, canonicalize_rig_to_station_frame};
use crate::source::PolarizationState;
use crate::units::{SpectralCurve, Tagged};
use crate::work_volume::RigStationInput;

/// Full width at half maximum (nm) of the study bandpass filters.
const STUDY_FILTER_FWHM_NM: f64 = 20.0;
/// Out-of-band optical density of the study bandpass filters.
const STUDY_FILTER_OUT_OF_BAND_OD: f64 = 3.0;

/// Parametric stand-in for a not-yet-specified upward-looking multi-camera sensor.
///
/// Pupils sit on concentric rings in the plane `z = 0` (ring radius `0` holds one central pupil,
/// every other ring `pupils_per_ring` pupils, rings staggered by half a pupil pitch); every camera
/// looks at the convergence point `(0, 0, convergence_point_z_m)` with a square-pixel pinhole of
/// horizontal half field of view `half_fov_deg` and a bandpass filter centred on the study
/// wavelength whose peak transmission follows `filter_peak_transmission` (handoff §3.3
/// pass-through: 0.80 at 405 nm, 0.60 at 525 nm). Everything beyond the template sensor's
/// datasheet values is `Assumed`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct GenericSensorSpec {
    pub id: String,
    /// Largest admissible pupil ring radius (m), i.e. the sensor head radius.
    pub max_radius_m: f64,
    /// Pupil ring radii (m), each in `[0, max_radius_m]`.
    pub pupil_ring_radii_m: Vec<f64>,
    /// Pupils per non-central ring, `≥ 1`.
    pub pupils_per_ring: usize,
    /// Height (m) of the common aim point on the station axis.
    pub convergence_point_z_m: f64,
    /// Horizontal half field of view of every camera (deg), in `(0, 80]`.
    pub half_fov_deg: f64,
    pub sensor: SensorTemplate,
    pub f_number: f64,
    /// Reference exposure (ms) of the study's well-fill target.
    pub exposure_ms: f64,
    /// Peak transmission of the study bandpass filter versus its centre wavelength (nm).
    pub filter_peak_transmission: Tagged<SpectralCurve>,
}

impl Default for GenericSensorSpec {
    fn default() -> Self {
        Self {
            id: "generic".into(),
            max_radius_m: 0.120,
            pupil_ring_radii_m: vec![0.0, 0.060, 0.115],
            pupils_per_ring: 4,
            convergence_point_z_m: 0.175,
            half_fov_deg: 40.0,
            sensor: SensorTemplate::Imx287,
            f_number: 4.0,
            exposure_ms: 20.0,
            filter_peak_transmission: Tagged::assumed(
                SpectralCurve::from_points(vec![[405.0, 0.80], [525.0, 0.60]]),
                Some("Handoff §3.3 filter pass-through (unmeasured)".into()),
            ),
        }
    }
}

impl GenericSensorSpec {
    /// Reject rings outside `[0, max_radius_m]`, empty rings and degenerate optics.
    pub fn validate(&self) -> Result<(), CoreError> {
        let bad = |msg: String| Err(CoreError::InvalidConfig(format!("generic sensor: {msg}")));
        if self.pupil_ring_radii_m.is_empty() || self.pupils_per_ring == 0 {
            return bad("needs at least one ring and one pupil per ring".into());
        }
        if let Some(r) = self
            .pupil_ring_radii_m
            .iter()
            .find(|r| !(r.is_finite() && (0.0..=self.max_radius_m).contains(*r)))
        {
            return bad(format!(
                "ring radius {r} m outside [0, {}] m",
                self.max_radius_m
            ));
        }
        if !(self.half_fov_deg > 0.0 && self.half_fov_deg <= 80.0) {
            return bad(format!(
                "half FOV {} deg outside (0, 80]",
                self.half_fov_deg
            ));
        }
        if !(self.convergence_point_z_m > 0.0 && self.convergence_point_z_m.is_finite()) {
            return bad("convergence point must lie above the pupils".into());
        }
        Ok(())
    }

    /// Build the station-frame rig with bandpass filters centred on `wavelength_nm`.
    pub fn build_rig(&self, wavelength_nm: f64) -> Result<CameraRig, CoreError> {
        self.validate()?;
        let aim = [0.0, 0.0, self.convergence_point_z_m];
        let mut cameras = Vec::new();
        for (ring, &radius) in self.pupil_ring_radii_m.iter().enumerate() {
            let n = if radius == 0.0 {
                1
            } else {
                self.pupils_per_ring
            };
            let stagger = 0.5 * (ring % 2) as f64;
            for k in 0..n {
                let phi = TAU * (k as f64 + stagger) / n as f64;
                let origin = [radius * phi.cos(), radius * phi.sin(), 0.0];
                let id = format!("{}_r{ring}_c{k}", self.id);
                let mut cam = self.template_camera(&id);
                let station_se3_cam = Pose3::look_at_opencv(origin, aim, [0.0, 1.0, 0.0]);
                cam.cam_se3_rig = station_se3_cam.inverse();
                cam.focus_distance_m = radius.hypot(self.convergence_point_z_m);
                cameras.push(cam);
            }
        }
        let mut rig = CameraRig {
            name: format!("Generic sensor {}", self.id),
            rig_se3_world: Pose3::identity(),
            cameras,
        };
        tune_bandpass(&mut rig, wavelength_nm, &self.filter_peak_transmission);
        Ok(rig)
    }

    /// Template camera with the configured field of view, aperture and exposure.
    fn template_camera(&self, id: &str) -> CameraSpec {
        let mut cam = match self.sensor {
            SensorTemplate::Imx287 => imx287_with_8mm_smount(id, id),
            SensorTemplate::Imx265 => imx265_with_50mm_cmount(id, id),
        };
        let f_px = 0.5 * f64::from(cam.width_px) / self.half_fov_deg.to_radians().tan();
        cam.fx = f_px;
        cam.fy = f_px;
        cam.cx = 0.5 * f64::from(cam.width_px);
        cam.cy = 0.5 * f64::from(cam.height_px);
        cam.focal_length_mm = Tagged::assumed(
            f_px * cam.pixel_pitch_um.value * 1e-3,
            Some(format!(
                "Generic sensor: {} deg half FOV",
                self.half_fov_deg
            )),
        );
        cam.f_number = Tagged::assumed(self.f_number, Some("Generic sensor aperture".into()));
        cam.exposure_ms = self.exposure_ms;
        cam.polarizer = PolarizationState::Unpolarized;
        cam
    }
}

/// Replace every camera filter of `rig` by the study bandpass centred on `wavelength_nm` with the
/// peak transmission of `peak_transmission` at that wavelength.
pub fn tune_bandpass(
    rig: &mut CameraRig,
    wavelength_nm: f64,
    peak_transmission: &Tagged<SpectralCurve>,
) {
    let peak = peak_transmission
        .value
        .sample(wavelength_nm)
        .clamp(0.0, 1.0);
    for cam in &mut rig.cameras {
        cam.filter = OpticalFilter::Bandpass {
            center_nm: wavelength_nm,
            fwhm_nm: STUDY_FILTER_FWHM_NM,
            peak_transmission: peak,
            out_of_band_od: STUDY_FILTER_OUT_OF_BAND_OD,
        };
    }
}

/// A real camera rig expressed in the station frame.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StudyRig {
    pub id: String,
    pub name: String,
    /// Station-frame rig (`rig_se3_world = identity`).
    pub rig: CameraRig,
}

impl StudyRig {
    /// Station-frame copy of an imported or scene rig: an explicit `station_se3_rig_override` is
    /// applied as is; otherwise, with `canonicalize_rig`, the rig is moved to the canonical station
    /// frame of [`canonicalize_rig_to_station_frame`] (pupil centroid at the origin, mean optical
    /// axis `+Z`); otherwise its `rig_se3_world` is taken as the station pose. The input's recorded
    /// target poses are not used.
    pub fn from_rig_station_input(input: &RigStationInput) -> Self {
        let rig = match input.station_se3_rig_override {
            Some(station_se3_rig) => {
                let rig_from_station = station_se3_rig.to_isometry().inverse();
                let mut rig = input.rig.clone();
                for cam in &mut rig.cameras {
                    cam.cam_se3_rig =
                        Pose3::from_isometry(&(cam.cam_se3_rig.to_isometry() * rig_from_station));
                }
                rig.rig_se3_world = Pose3::identity();
                rig
            }
            None if input.canonicalize_rig => {
                canonicalize_rig_to_station_frame(&input.rig, &[]).rig
            }
            None => {
                let station_from_rig = input.rig.rig_se3_world.to_isometry();
                let mut rig = input.rig.clone();
                for cam in &mut rig.cameras {
                    cam.cam_se3_rig = Pose3::from_isometry(
                        &(cam.cam_se3_rig.to_isometry() * station_from_rig.inverse()),
                    );
                }
                rig.rig_se3_world = Pose3::identity();
                rig
            }
        };
        Self {
            id: input.id.clone(),
            name: input.name.clone(),
            rig,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn generic_rig_places_pupils_on_rings_and_aims_at_convergence_point() {
        let spec = GenericSensorSpec::default();
        let rig = spec.build_rig(525.0).expect("valid spec");
        assert_eq!(rig.cameras.len(), 1 + 2 * spec.pupils_per_ring);
        let identity = Pose3::identity();
        for cam in &rig.cameras {
            let w = cam.world_se3_cam(&identity);
            let o = w.translation.vector;
            assert!(o.z.abs() < 1e-12 && o.x.hypot(o.y) <= spec.max_radius_m + 1e-12);
            let axis = w.rotation * nalgebra::Vector3::z();
            let to_aim =
                (nalgebra::Vector3::new(0.0, 0.0, spec.convergence_point_z_m) - o).normalize();
            assert!(axis.dot(&to_aim) > 1.0 - 1e-9);
            match cam.filter {
                OpticalFilter::Bandpass {
                    center_nm,
                    peak_transmission,
                    ..
                } => {
                    assert_eq!(center_nm, 525.0);
                    assert!((peak_transmission - 0.60).abs() < 1e-12);
                }
                _ => panic!("expected bandpass"),
            }
            assert_eq!(
                cam.focal_length_mm.provenance,
                crate::units::Provenance::Assumed
            );
        }
    }

    #[test]
    fn invalid_generic_sensor_is_rejected() {
        let spec = GenericSensorSpec {
            pupil_ring_radii_m: vec![0.2],
            ..GenericSensorSpec::default()
        };
        assert!(spec.build_rig(405.0).is_err());
    }
}
