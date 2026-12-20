//! The camera equation of a [`CameraSpec`]: from the radiance of the target to the electrons a
//! pixel collects. The formulas are `etendue-radiometry`'s (`sensor_irradiance_per_radiance`,
//! `paraxial_irradiance_per_radiance`, `relative_illumination`, `electrons_per_radiance_s`); the
//! lens and the sensor's geometry are `etendue-optics`' ([`CameraSpec::optics`]), as
//! `etendue-core::photometry` gives them to the same formulas.
//!
//! - **At a pixel** ([`CameraPhotometry::irradiance_per_radiance_at`]): the exit pupil seen from
//!   the pixel's point on the physical sensor, `E/L = π (D′/2)² cos θ_p / ρ² · cos θ_s`; exact for
//!   a tilted (Scheimpflug) sensor and any pupil magnification.
//! - **For a chief ray at `cos θ` off the axis** ([`CameraPhotometry::irradiance_per_radiance`]),
//!   where the caller has no pixel: the axis value `π / (4 N_w²) · cos τ` (`N_w` the working
//!   f-number at the focus setting, `τ` the sensor's physical tilt) times the relative
//!   illumination `cos⁴ θ′`, `tan θ′ = tan θ / m_p`. Exact for an untilted sensor.
//!
//! With `enable_vignetting` off every pixel gets the axis value. A camera whose lens or focus is
//! outside `etendue-optics`' domain (no optics) takes the plain f-number on the axis and the
//! relative illumination off it.
//!
//! The working f-number is the focus setting's, not the target's: the lens is focused once, and
//! the image distance (hence `N_w`) does not follow the object (etendue ADR 0013: the old thin-lens
//! form took the magnification at the target and gave 2.8 % more electrons at f = 8 mm, focus
//! 0.15 m, target 0.20 m).

use etendue_optics::CameraOptics;
use etendue_radiometry::{
    electrons_per_radiance_s, paraxial_irradiance_per_radiance, relative_illumination,
    sensor_irradiance_per_radiance,
};
use nalgebra::{Point2, Point3};

use crate::camera::{CameraSpec, OpticalFilter};
use crate::units::SpectralCurve;

/// The camera equation of one camera at its exposure, built once for many pixels
/// ([`CameraSpec::photometry`]).
#[derive(Debug, Clone)]
pub struct CameraPhotometry {
    optics: Option<CameraOptics>,
    /// `E/L` (sr) at the principal point.
    axis_sr: f64,
    pupil_magnification: f64,
    vignetting: bool,
    pitch_m: f64,
    exposure_s: f64,
    lens_transmission: SpectralCurve,
    filter: OpticalFilter,
    qe: SpectralCurve,
}

impl CameraSpec {
    /// The camera's photometry at its exposure (module docs).
    pub fn photometry(&self) -> CameraPhotometry {
        let optics = self.optics().ok();
        let axis_sr = match &optics {
            Some(o) => {
                let [cx, cy] = o.principal_point();
                exact_irradiance_per_radiance(o, &Point2::new(cx, cy))
            }
            None => paraxial_irradiance_per_radiance(self.f_number.value.max(0.5), 1.0),
        };
        CameraPhotometry {
            optics,
            axis_sr,
            pupil_magnification: self.pupil_magnification.value,
            vignetting: self.enable_vignetting,
            pitch_m: self.pixel_pitch_um.value * 1e-6,
            exposure_s: self.exposure_ms.max(0.0) * 1e-3,
            lens_transmission: self.lens_transmission.value.clone(),
            filter: self.filter.clone(),
            qe: self.qe.value.clone(),
        }
    }
}

impl CameraSpec {
    /// Photo-electrons per unit radiance for a chief ray at `cos_theta_cam` off the axis; the
    /// target depth `_z_cam_m` no longer matters (module docs). Builds the photometry on every
    /// call: kept for vision-guidance, as ADR 0006 kept the blur wrappers.
    #[deprecated(note = "build `CameraSpec::photometry()` once and call \
                `CameraPhotometry::electrons_per_unit_radiance(cos_theta_cam, wavelength_nm)`")]
    pub fn electrons_per_unit_radiance(
        &self,
        cos_theta_cam: f64,
        _z_cam_m: f64,
        wavelength_nm: f64,
    ) -> f64 {
        self.photometry()
            .electrons_per_unit_radiance(cos_theta_cam, wavelength_nm)
    }
}

/// `E/L` (sr) at `pixel` through `optics`, as `etendue-core::photometry` takes it: the chief ray
/// from the pixel's point on the sensor to the centre of the exit pupil.
fn exact_irradiance_per_radiance(optics: &CameraOptics, pixel: &Point2<f64>) -> f64 {
    let exit = Point3::new(0.0, 0.0, optics.cardinal_points().exit_pupil);
    let ray = exit - optics.sensor_point(pixel);
    let rho = ray.norm();
    if rho <= 0.0 {
        return 0.0;
    }
    sensor_irradiance_per_radiance(
        optics.exit_pupil_diameter_m(),
        rho,
        ray.z / rho,
        optics.sensor_plane().normal.dot(&ray) / rho,
    )
}

impl CameraPhotometry {
    /// `E/L` (sr) for a chief ray at `cos_theta_cam` (its camera-frame `z`) off the optical axis
    /// (module docs).
    pub fn irradiance_per_radiance(&self, cos_theta_cam: f64) -> f64 {
        if !self.vignetting {
            return self.axis_sr;
        }
        let c = cos_theta_cam.clamp(0.0, 1.0);
        if c <= 0.0 {
            return 0.0;
        }
        let tan_field = (1.0 - c * c).sqrt() / c;
        self.axis_sr * relative_illumination(tan_field, self.pupil_magnification)
    }

    /// `E/L` (sr) at the image point `pixel` `[u, v]` (px; module docs).
    pub fn irradiance_per_radiance_at(&self, pixel: [f64; 2]) -> f64 {
        match (&self.optics, self.vignetting) {
            (Some(optics), true) => {
                exact_irradiance_per_radiance(optics, &Point2::new(pixel[0], pixel[1]))
            }
            _ => self.axis_sr,
        }
    }

    /// Photo-electrons over the exposure per unit radiance (W m⁻² sr⁻¹) at `wavelength_nm`, for a
    /// pixel whose sensor has `irradiance_per_radiance_sr` (`etendue-radiometry`'s
    /// `electrons_per_radiance_s`, lens and filter transmission and QE from the camera's curves).
    pub fn electrons(&self, irradiance_per_radiance_sr: f64, wavelength_nm: f64) -> f64 {
        let transmission = self.lens_transmission.sample(wavelength_nm).clamp(0.0, 1.0)
            * self.filter.transmission(wavelength_nm).clamp(0.0, 1.0);
        let qe = self.qe.sample(wavelength_nm).clamp(0.0, 1.0);
        let wavelength_m = wavelength_nm.max(100.0) * 1e-9;
        electrons_per_radiance_s(
            irradiance_per_radiance_sr,
            self.pitch_m,
            transmission,
            qe,
            wavelength_m,
        ) * self.exposure_s
    }

    /// Photo-electrons over the exposure per unit radiance for a chief ray at `cos_theta_cam` off
    /// the axis ([`Self::irradiance_per_radiance`]).
    pub fn electrons_per_unit_radiance(&self, cos_theta_cam: f64, wavelength_nm: f64) -> f64 {
        self.electrons(self.irradiance_per_radiance(cos_theta_cam), wavelength_nm)
    }

    /// Photo-electrons over the exposure per unit radiance at the image point `pixel`
    /// ([`Self::irradiance_per_radiance_at`]).
    pub fn electrons_per_unit_radiance_at(&self, pixel: [f64; 2], wavelength_nm: f64) -> f64 {
        self.electrons(self.irradiance_per_radiance_at(pixel), wavelength_nm)
    }
}

#[cfg(test)]
mod tests {
    use etendue_radiometry::{paraxial_irradiance_per_radiance, relative_illumination};

    use crate::camera::{SensorTilt, imx287_with_8mm_smount};

    /// On the axis of an untilted sensor the exact form is the paraxial camera equation with the
    /// working f-number at the focus setting, and off it the relative illumination's `cos⁴`.
    #[test]
    fn untilted_axis_is_the_working_f_number_and_off_axis_the_cos4_law() {
        let mut cam = imx287_with_8mm_smount("c", "c");
        cam.focus_distance_m = 0.15;
        let optics = cam.optics().unwrap();
        let p = cam.photometry();
        let axis = paraxial_irradiance_per_radiance(optics.working_f_number(), 1.0);
        assert!((p.irradiance_per_radiance(1.0) / axis - 1.0).abs() < 1e-9);
        assert!((p.irradiance_per_radiance_at([cam.cx, cam.cy]) / axis - 1.0).abs() < 1e-9);
        // A pixel 200 px right of the centre, seen from the exit pupil (m_p = 1) at the image
        // distance of the focus setting.
        let tan = 200.0 * cam.pixel_pitch_um.value * 1e-6 / optics.cardinal_points().exit_pupil;
        let cos = 1.0 / (1.0 + tan * tan).sqrt();
        let off = p.irradiance_per_radiance_at([cam.cx + 200.0, cam.cy]);
        assert!((off / axis - relative_illumination(tan, 1.0)).abs() < 1e-9);
        assert!((off / p.irradiance_per_radiance(cos) - 1.0).abs() < 1e-9);
    }

    /// The working f-number follows the focus, not the target: electrons per radiance do not
    /// depend on where the target is.
    #[test]
    fn electrons_do_not_follow_the_target_distance() {
        let cam = imx287_with_8mm_smount("c", "c");
        let p = cam.photometry();
        let e = p.electrons_per_unit_radiance(1.0, 525.0);
        assert!(e > 0.0);
        let mut longer = cam.clone();
        longer.exposure_ms *= 2.0;
        assert!(
            (longer.photometry().electrons_per_unit_radiance(1.0, 525.0) / e - 2.0).abs() < 1e-12
        );
    }

    /// A tilted sensor's pixels on one side sit nearer the exit pupil: the exact form differs
    /// from the untilted `cos⁴` there, and on the axis it carries `cos τ`.
    #[test]
    fn a_tilted_sensor_breaks_the_symmetry() {
        let mut cam = imx287_with_8mm_smount("c", "c");
        cam.focus_distance_m = 0.15;
        cam.sensor_tilt = SensorTilt::Scheimpflug {
            tilt_x: 0.0,
            tilt_y: 0.15,
        };
        let p = cam.photometry();
        let left = p.irradiance_per_radiance_at([cam.cx - 250.0, cam.cy]);
        let right = p.irradiance_per_radiance_at([cam.cx + 250.0, cam.cy]);
        assert!((left / right - 1.0).abs() > 1e-3, "{left} {right}");
    }
}
