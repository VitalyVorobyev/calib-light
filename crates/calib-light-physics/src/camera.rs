use std::f64::consts::PI;

use nalgebra::{Matrix3, Point2, Point3, Vector3};
use serde::{Deserialize, Serialize};

use crate::error::CoreError;
use crate::geometry::Pose3;
use crate::serde_compat::legacy_tag_serde;
use crate::source::PolarizationState;
use crate::units::{HC_J_NM, SpectralCurve, Tagged};

/// Radial-tangential lens distortion model.
///
/// Serialized like calibration-rs's `DistortionParams`: tagged on `type`, the same variant and
/// coefficient names, so a calibration-rs `distortion` block reads as is. Documents written
/// before the tag moved carry it as `kind`, which is still read.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
#[serde(remote = "Self", tag = "type", rename_all = "snake_case")]
pub enum DistortionModel {
    #[default]
    None,
    /// OpenCV / `vision-calibration` 5-parameter Brown-Conrady distortion.
    BrownConrady5 {
        k1: f64,
        k2: f64,
        k3: f64,
        p1: f64,
        p2: f64,
        #[serde(default = "default_undistort_iters")]
        iters: u32,
    },
}

fn default_undistort_iters() -> u32 {
    12
}

impl DistortionModel {
    /// Apply forward distortion to normalized pinhole coordinates `(x, y)`.
    pub fn distort(&self, p: Point2<f64>) -> Point2<f64> {
        match *self {
            DistortionModel::None => p,
            DistortionModel::BrownConrady5 {
                k1, k2, k3, p1, p2, ..
            } => {
                let x = p.x;
                let y = p.y;
                let r2 = x * x + y * y;
                let r4 = r2 * r2;
                let r6 = r4 * r2;
                let radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
                let xy = x * y;
                let dx = 2.0 * p1 * xy + p2 * (r2 + 2.0 * x * x);
                let dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * xy;
                Point2::new(x * radial + dx, y * radial + dy)
            }
        }
    }

    /// Invert distortion via fixed-point / damped Newton iteration.
    pub fn undistort(&self, d: Point2<f64>) -> Point2<f64> {
        match *self {
            DistortionModel::None => d,
            DistortionModel::BrownConrady5 {
                k1,
                k2,
                k3,
                p1,
                p2,
                iters,
            } => {
                let mut x = d.x;
                let mut y = d.y;
                let n_iters = iters.clamp(5, 30);
                for _ in 0..n_iters {
                    let r2 = x * x + y * y;
                    let r4 = r2 * r2;
                    let r6 = r4 * r2;
                    let radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
                    let xy = x * y;
                    let dx = 2.0 * p1 * xy + p2 * (r2 + 2.0 * x * x);
                    let dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * xy;

                    let fx = x * radial + dx - d.x;
                    let fy = y * radial + dy - d.y;
                    if fx * fx + fy * fy < 1e-24 {
                        break;
                    }
                    // Analytic Jacobian of Brown-Conrady5
                    let dradial_dr2 = k1 + 2.0 * k2 * r2 + 3.0 * k3 * r4;
                    let j00 = radial + 2.0 * x * x * dradial_dr2 + 2.0 * p1 * y + 6.0 * p2 * x;
                    let j01 = 2.0 * x * y * dradial_dr2 + 2.0 * p1 * x + 2.0 * p2 * y;
                    let j10 = 2.0 * x * y * dradial_dr2 + 2.0 * p1 * x + 2.0 * p2 * y;
                    let j11 = radial + 2.0 * y * y * dradial_dr2 + 6.0 * p1 * y + 2.0 * p2 * x;
                    let det = j00 * j11 - j01 * j10;
                    if det.abs() < 1e-18 {
                        break;
                    }
                    let step_x = (j11 * fx - j01 * fy) / det;
                    let step_y = (-j10 * fx + j00 * fy) / det;
                    x -= step_x;
                    y -= step_y;
                }
                Point2::new(x, y)
            }
        }
    }
}

/// Tilted sensor / Scheimpflug homography model matching OpenCV and `vision-calibration`.
///
/// Serialized like calibration-rs's `SensorParams`: tagged on `type`, tilts `tilt_x`/`tilt_y` in
/// radians (OpenCV's `tau_x`/`tau_y` are accepted, as calibration-rs accepts them), so a
/// calibration-rs `sensor` block reads as is. Documents written before the change carry the tag
/// as `kind` and the tilts as `tilt_x_rad`/`tilt_y_rad`; both are still read.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
#[serde(remote = "Self", tag = "type", rename_all = "snake_case")]
pub enum SensorTilt {
    #[default]
    Identity,
    /// OpenCV tilted sensor homography `proj_z * Ry(tilt_y) * Rx(tilt_x)` (radians).
    Scheimpflug {
        #[serde(alias = "tilt_x_rad", alias = "tau_x")]
        tilt_x: f64,
        #[serde(alias = "tilt_y_rad", alias = "tau_y")]
        tilt_y: f64,
    },
}

legacy_tag_serde!(DistortionModel, "type", ["kind"]);
legacy_tag_serde!(SensorTilt, "type", ["kind"]);

impl SensorTilt {
    /// OpenCV tilted-sensor homography matrix `H = proj_z * Ry(tau_y) * Rx(tau_x)`.
    pub fn tilt_projection_matrix(tau_x: f64, tau_y: f64) -> Matrix3<f64> {
        let (s_tx, c_tx) = tau_x.sin_cos();
        let (s_ty, c_ty) = tau_y.sin_cos();

        let rot_x = Matrix3::new(1.0, 0.0, 0.0, 0.0, c_tx, s_tx, 0.0, -s_tx, c_tx);
        let rot_y = Matrix3::new(c_ty, 0.0, -s_ty, 0.0, 1.0, 0.0, s_ty, 0.0, c_ty);
        let rot_xy = rot_y * rot_x;

        let r22 = rot_xy[(2, 2)];
        let proj_z = Matrix3::new(
            r22,
            0.0,
            -rot_xy[(0, 2)],
            0.0,
            r22,
            -rot_xy[(1, 2)],
            0.0,
            0.0,
            1.0,
        );
        proj_z * rot_xy
    }

    /// Map distorted normalized coordinates to sensor-plane coordinates.
    pub fn normalized_to_sensor(&self, n: Point2<f64>) -> Result<Point2<f64>, CoreError> {
        match *self {
            SensorTilt::Identity => Ok(n),
            SensorTilt::Scheimpflug { tilt_x, tilt_y } => {
                let h = Self::tilt_projection_matrix(tilt_x, tilt_y);
                let q = h * Vector3::new(n.x, n.y, 1.0);
                if q.z.abs() < 1e-12 {
                    return Err(CoreError::SingularTransform(
                        "Scheimpflug projection depth near zero".into(),
                    ));
                }
                Ok(Point2::new(q.x / q.z, q.y / q.z))
            }
        }
    }

    /// Map sensor-plane coordinates back to distorted normalized coordinates.
    pub fn sensor_to_normalized(&self, s: Point2<f64>) -> Result<Point2<f64>, CoreError> {
        match *self {
            SensorTilt::Identity => Ok(s),
            SensorTilt::Scheimpflug { tilt_x, tilt_y } => {
                let h = Self::tilt_projection_matrix(tilt_x, tilt_y);
                let h_inv = h.try_inverse().ok_or_else(|| {
                    CoreError::SingularTransform("Scheimpflug homography is singular".into())
                })?;
                let q = h_inv * Vector3::new(s.x, s.y, 1.0);
                if q.z.abs() < 1e-12 {
                    return Err(CoreError::SingularTransform(
                        "Scheimpflug unprojection depth near zero".into(),
                    ));
                }
                Ok(Point2::new(q.x / q.z, q.y / q.z))
            }
        }
    }
}

/// Optional optical filter placed in front of the lens or sensor.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum OpticalFilter {
    #[default]
    None,
    /// Gaussian-shaped bandpass filter with out-of-band optical density rejection.
    Bandpass {
        center_nm: f64,
        fwhm_nm: f64,
        peak_transmission: f64,
        out_of_band_od: f64,
    },
    Curve(SpectralCurve),
}

impl OpticalFilter {
    /// Filter transmission in `[0, 1]` at `wavelength_nm`.
    pub fn transmission(&self, wavelength_nm: f64) -> f64 {
        match self {
            OpticalFilter::None => 1.0,
            OpticalFilter::Bandpass {
                center_nm,
                fwhm_nm,
                peak_transmission,
                out_of_band_od,
            } => {
                let sigma = (fwhm_nm.max(1.0)) / (2.0 * (2.0 * 2.0_f64.ln()).sqrt());
                let d = (wavelength_nm - center_nm) / sigma;
                let pass = peak_transmission.clamp(0.0, 1.0) * (-0.5 * d * d).exp();
                let oob = 10.0_f64.powf(-out_of_band_od.clamp(0.0, 8.0));
                pass.max(oob).clamp(0.0, 1.0)
            }
            OpticalFilter::Curve(curve) => curve.sample(wavelength_nm).clamp(0.0, 1.0),
        }
    }
}

/// `(center_cam, unit_normal_cam)` pair defining a 3D plane in camera coordinates.
pub type PlanePointNormal = ([f64; 3], [f64; 3]);

/// Defocus blur kernel shape used when applying spatially varying DoF blur.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum PsfKernelKind {
    /// MTF-matched flat-top defocus disk PSF (realistic contrast collapse).
    #[default]
    PillboxDisk,
    /// Smooth Gaussian approximation.
    Gaussian,
}

/// Configurable physical Depth-of-Field and tilted-sensor blur model parameters.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DofModelConfig {
    #[serde(default)]
    pub psf_kernel: PsfKernelKind,
    /// Global multiplier on CoC defocus blur width (`1.0` = nominal geometric CoC).
    #[serde(default = "default_one")]
    pub coc_blur_scale: f64,
    /// Quadratic off-axis lens aberration blur at the image corner in pixels.
    #[serde(default = "default_field_aberration_px")]
    pub field_aberration_px: f64,
    /// Gain on tilted-sensor oblique chief-ray elongation & CRA/microlens softness.
    #[serde(default = "default_one")]
    pub oblique_tilt_blur_gain: f64,
    /// Acceptable CoC diameter criterion (px) for `in_focus_fraction` and 3D DoF wedge bounds.
    #[serde(default = "default_coc_criterion_px")]
    pub coc_criterion_px: f64,
}

fn default_one() -> f64 {
    1.0
}

fn default_field_aberration_px() -> f64 {
    0.25
}

fn default_coc_criterion_px() -> f64 {
    1.5
}

impl Default for DofModelConfig {
    fn default() -> Self {
        Self {
            psf_kernel: PsfKernelKind::PillboxDisk,
            coc_blur_scale: 1.0,
            field_aberration_px: 0.25,
            oblique_tilt_blur_gain: 1.0,
            coc_criterion_px: 1.5,
        }
    }
}

/// Complete geometric + radiometric model of one physical camera in a rig.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraSpec {
    pub id: String,
    pub name: String,
    pub width_px: u32,
    pub height_px: u32,
    /// Pixel pitch in micrometers (`um`).
    pub pixel_pitch_um: Tagged<f64>,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    #[serde(default)]
    pub distortion: DistortionModel,
    /// Sensor tilt; calibration-rs's camera block names it `sensor`, which is read too.
    #[serde(default, alias = "sensor")]
    pub sensor_tilt: SensorTilt,
    pub f_number: Tagged<f64>,
    pub focal_length_mm: Tagged<f64>,
    pub lens_transmission: Tagged<SpectralCurve>,
    #[serde(default)]
    pub filter: OpticalFilter,
    #[serde(default)]
    pub polarizer: PolarizationState,
    /// Sensor quantum efficiency curve (`0..1`).
    pub qe: Tagged<SpectralCurve>,
    /// Exposure duration in milliseconds (`ms`).
    pub exposure_ms: f64,
    /// Full well capacity in electrons (`e-`).
    pub full_well_e: Tagged<f64>,
    /// Temporal read noise standard deviation in electrons (`e-`).
    pub read_noise_e: Tagged<f64>,
    /// Dark current rate in `e-/s`.
    pub dark_current_e_s: Tagged<f64>,
    /// ADC bit depth (e.g. 8, 10, 12, 16).
    pub bit_depth: u8,
    /// System gain in `DN / e-`.
    pub gain_dn_per_e: Tagged<f64>,
    /// Digital offset / black level in `DN`.
    pub black_level_dn: f64,
    /// Isotropic Gaussian PSF sigma in pixels (`0.0` disables blur).
    pub psf_sigma_px: Tagged<f64>,
    #[serde(default = "default_true")]
    pub enable_vignetting: bool,
    /// Focus distance along the optical axis in meters (`m`).
    #[serde(default = "default_focus_distance_m")]
    pub focus_distance_m: f64,
    /// Enable physical thin-lens Depth-of-Field (Circle of Confusion + Scheimpflug PoSF + diffraction).
    #[serde(default = "default_true")]
    pub enable_dof: bool,
    /// Physical DoF kernel, field aberration, and tilted-sensor oblique blur configuration.
    #[serde(default)]
    pub dof_model: DofModelConfig,
    /// Extrinsics mapping Rig coordinates into this Camera's OpenCV frame (`T_cam_from_rig`).
    #[serde(default)]
    pub cam_se3_rig: Pose3,
    /// Axial entrance-pupil offset from the projection center along camera `+Z` (meters).
    #[serde(default = "default_pupil_offset")]
    pub entrance_pupil_offset_z_m: Tagged<f64>,
    /// Entrance-pupil radius in meters (`m`) for angular glare and finite-aperture visibility checks.
    #[serde(default = "default_pupil_radius")]
    pub entrance_pupil_radius_m: f64,
    /// Outer mechanical barrel radius of the camera/lens housing in meters (`m`).
    #[serde(default = "default_housing_radius")]
    pub housing_radius_m: f64,
    /// Axial mechanical length of the camera/lens housing behind the front rim in meters (`m`).
    #[serde(default = "default_housing_length")]
    pub housing_length_m: f64,
}

fn default_true() -> bool {
    true
}

fn default_focus_distance_m() -> f64 {
    0.30
}

fn default_pupil_offset() -> Tagged<f64> {
    Tagged::assumed(0.0, Some("Nominal zero entrance-pupil offset".into()))
}

fn default_pupil_radius() -> f64 {
    0.002
}

fn default_housing_radius() -> f64 {
    0.014
}

fn default_housing_length() -> f64 {
    0.032
}

impl CameraSpec {
    /// Maximum ADC digital number (`2^bit_depth - 1`).
    pub fn max_dn(&self) -> u16 {
        let bits = self.bit_depth.clamp(8, 16);
        ((1_u32 << bits) - 1) as u16
    }

    /// Returns `(tx, ty, n_sz)` describing the tilted sensor plane normal in camera coordinates.
    pub fn scheimpflug_tilt_slopes(&self) -> (f64, f64, f64) {
        match self.sensor_tilt {
            SensorTilt::Identity => (0.0, 0.0, 1.0),
            SensorTilt::Scheimpflug { tilt_x, tilt_y } => {
                let n_sx = tilt_y.sin();
                let n_sy = -tilt_x.sin() * tilt_y.cos();
                let n_sz = (tilt_x.cos() * tilt_y.cos()).max(0.1);
                (n_sx / n_sz, n_sy / n_sz, n_sz)
            }
        }
    }

    /// Airy disk diffraction Gaussian sigma approximation in pixels:
    /// `sigma_diff ~ 0.42 * lambda_um * N / pitch_um`.
    pub fn diffraction_sigma_px(&self, wavelength_nm: f64) -> f64 {
        let lambda_um = wavelength_nm.max(200.0) * 1.0e-3;
        let n_f = self.f_number.value.max(0.5);
        let pitch_um = self.pixel_pitch_um.value.max(0.1);
        0.42 * lambda_um * n_f / pitch_um
    }

    /// Thin-lens Circle-of-Confusion diameter in pixels at `(ray_dir_cam, z_cam_m)`,
    /// accounting for Scheimpflug sensor tilt and oblique chief-ray elongation when enabled.
    pub fn defocus_coc_px(&self, ray_dir_cam: Vector3<f64>, z_cam_m: f64) -> f64 {
        if !self.enable_dof {
            return 0.0;
        }
        let f = (self.focal_length_mm.value * 1.0e-3).max(1.0e-4);
        let n_f = self.f_number.value.max(0.5);
        let s0 = self.focus_distance_m.max(f * 1.05);
        let z = z_cam_m.max(f * 1.02);

        let s0_prime = f * s0 / (s0 - f);
        let z_prime = f * z / (z - f);
        let aperture_d = f / n_f;

        let ray_z = ray_dir_cam.z.max(1.0e-4);
        let xn = ray_dir_cam.x / ray_z;
        let yn = ray_dir_cam.y / ray_z;
        let (tx, ty, n_sz) = self.scheimpflug_tilt_slopes();
        let denom = (1.0 + tx * xn + ty * yn).max(0.15);
        let zs_prime = s0_prime / denom;

        let mut coc_m = (aperture_d / n_sz) * (z_prime - zs_prime).abs() / z_prime.max(1.0e-6);
        if matches!(self.sensor_tilt, SensorTilt::Scheimpflug { .. }) && n_sz < 0.9999 {
            let n_s = Vector3::new(tx * n_sz, ty * n_sz, n_sz).normalize();
            let r_u = ray_dir_cam.normalize();
            let cos_alpha = r_u.dot(&n_s).abs().clamp(0.18, 1.0);
            let oblique_gain = self.dof_model.oblique_tilt_blur_gain.clamp(0.0, 4.0);
            let oblique_scale = (n_sz / cos_alpha).max(1.0).powf(0.65 * oblique_gain);
            coc_m *= oblique_scale;
        }
        let pitch_m = self.pixel_pitch_um.value.max(0.1) * 1.0e-6;
        coc_m / pitch_m
    }

    /// Anisotropic effective optical PSF `(sigma_x_px, sigma_y_px, coc_px)` combining base PSF,
    /// Airy diffraction, geometric defocus, quadratic field aberration, and tilted-sensor CRA blur.
    pub fn effective_psf_aniso_px(
        &self,
        ray_dir_cam: Vector3<f64>,
        z_cam_m: f64,
        wavelength_nm: f64,
    ) -> (f64, f64, f64) {
        let base = self.psf_sigma_px.value.max(0.0);
        if !self.enable_dof {
            return (base, base, 0.0);
        }
        let diff = self.diffraction_sigma_px(wavelength_nm);
        let coc = self.defocus_coc_px(ray_dir_cam, z_cam_m);
        let coc_scale = self.dof_model.coc_blur_scale.clamp(0.2, 3.0);
        let kernel_k = match self.dof_model.psf_kernel {
            PsfKernelKind::PillboxDisk => 0.38,
            PsfKernelKind::Gaussian => 0.30,
        };
        let defocus = kernel_k * coc_scale * coc;

        let ray_z = ray_dir_cam.z.max(1.0e-4);
        let xn = ray_dir_cam.x / ray_z;
        let yn = ray_dir_cam.y / ray_z;
        let half_diag = 0.5 * (f64::from(self.width_px).hypot(f64::from(self.height_px))).max(10.0);
        let r_norm = ((xn * self.fx).hypot(yn * self.fy) / half_diag).clamp(0.0, 1.5);
        let sigma_field = self.dof_model.field_aberration_px.max(0.0) * r_norm * r_norm;

        let (tx, ty, n_sz) = self.scheimpflug_tilt_slopes();
        let mut sigma_cra = 0.0;
        let mut cos_alpha = 1.0;
        if matches!(self.sensor_tilt, SensorTilt::Scheimpflug { .. }) && n_sz < 0.9999 {
            let n_s = Vector3::new(tx * n_sz, ty * n_sz, n_sz).normalize();
            let r_u = ray_dir_cam.normalize();
            cos_alpha = r_u.dot(&n_s).abs().clamp(0.18, 1.0);
            let tan_alpha = (1.0 - cos_alpha * cos_alpha).max(0.0).sqrt() / cos_alpha;
            let oblique_gain = self.dof_model.oblique_tilt_blur_gain.clamp(0.0, 4.0);
            sigma_cra = 0.55 * oblique_gain * (1.0 - n_sz).sqrt() * tan_alpha;
        }

        let sigma_iso = (base * base
            + diff * diff
            + defocus * defocus
            + sigma_field * sigma_field
            + sigma_cra * sigma_cra)
            .sqrt();

        let tilt_mag = tx.hypot(ty);
        if tilt_mag > 1.0e-4 && n_sz < 0.9999 {
            let ux = tx.abs() / tilt_mag;
            let uy = ty.abs() / tilt_mag;
            let oblique_gain = self.dof_model.oblique_tilt_blur_gain.clamp(0.0, 4.0);
            let stretch = 1.0 + 0.40 * oblique_gain * (1.0 / cos_alpha - 1.0).max(0.0);
            let sx = (sigma_iso * (1.0 + (stretch - 1.0) * ux)).min(24.0);
            let sy = (sigma_iso * (1.0 + (stretch - 1.0) * uy)).min(24.0);
            (sx, sy, coc)
        } else {
            let s = sigma_iso.min(24.0);
            (s, s, coc)
        }
    }

    /// Total effective scalar optical PSF sigma in pixels combining base lens PSF, diffraction, and DoF.
    pub fn effective_psf_sigma_px(
        &self,
        ray_dir_cam: Vector3<f64>,
        z_cam_m: f64,
        wavelength_nm: f64,
    ) -> f64 {
        let (sx, sy, _) = self.effective_psf_aniso_px(ray_dir_cam, z_cam_m, wavelength_nm);
        0.5 * (sx + sy)
    }

    /// Analytical 3D Near and Far Depth-of-Field wedge planes in camera coordinates for `dof_model.coc_criterion_px`.
    /// Returns `((near_center, near_normal), (far_center, far_normal))`.
    pub fn dof_wedge_planes_cam(&self) -> (PlanePointNormal, PlanePointNormal) {
        let f = (self.focal_length_mm.value * 1.0e-3).max(1.0e-4);
        let n_f = self.f_number.value.max(0.5);
        let s0 = self.focus_distance_m.max(f * 1.05);
        let s0_prime = f * s0 / (s0 - f);
        let aperture_d = f / n_f;
        let pitch_m = self.pixel_pitch_um.value.max(0.1) * 1.0e-6;
        let coc_crit_m = self.dof_model.coc_criterion_px.clamp(0.2, 20.0) * pitch_m;
        let (tx, ty, n_sz) = self.scheimpflug_tilt_slopes();
        let k = ((coc_crit_m * n_sz) / aperture_d.max(1.0e-6)).clamp(0.0, 0.90);

        let a_near = (k / f + (1.0 - k) / s0).max(1.0e-4);
        let n_near_raw = Vector3::new(
            -((1.0 - k) / s0_prime) * tx,
            -((1.0 - k) / s0_prime) * ty,
            a_near,
        );
        let mut n_near = n_near_raw.normalize();
        if n_near.z < 0.0 {
            n_near = -n_near;
        }
        let c_near = [0.0, 0.0, 1.0 / a_near];

        let a_far = ((1.0 + k) / s0 - k / f).max(0.02);
        let n_far_raw = Vector3::new(
            -((1.0 + k) / s0_prime) * tx,
            -((1.0 + k) / s0_prime) * ty,
            a_far,
        );
        let mut n_far = n_far_raw.normalize();
        if n_far.z < 0.0 {
            n_far = -n_far;
        }
        let c_far = [0.0, 0.0, (1.0 / a_far).min(50.0)];

        (
            (c_near, [n_near.x, n_near.y, n_near.z]),
            (c_far, [n_far.x, n_far.y, n_far.z]),
        )
    }

    /// 3D Plane of Sharp Focus (PoSF) in camera coordinates: `(center_cam, unit_normal_cam, posf_tilt_deg)`.
    pub fn posf_plane_cam(&self) -> ([f64; 3], [f64; 3], f64) {
        let f = (self.focal_length_mm.value * 1.0e-3).max(1.0e-4);
        let s0 = self.focus_distance_m.max(f * 1.05);
        let s0_prime = f * s0 / (s0 - f);
        let (tx, ty, _) = self.scheimpflug_tilt_slopes();
        let raw_n = Vector3::new(-tx / s0_prime, -ty / s0_prime, 1.0 / s0);
        let mut n = raw_n.normalize();
        if n.z < 0.0 {
            n = -n;
        }
        let tilt_deg = n.z.clamp(-1.0, 1.0).acos().to_degrees();
        ([0.0, 0.0, s0], [n.x, n.y, n.z], tilt_deg)
    }

    /// Standard thin-lens on-axis Depth-of-Field near and far limits in meters for a given CoC limit in pixels.
    pub fn on_axis_dof_bounds_m(&self, coc_limit_px: f64) -> (f64, f64) {
        let f = (self.focal_length_mm.value * 1.0e-3).max(1.0e-4);
        let n_f = self.f_number.value.max(0.5);
        let s0 = self.focus_distance_m.max(f * 1.05);
        let pitch_m = self.pixel_pitch_um.value.max(0.1) * 1.0e-6;
        let coc_m = (coc_limit_px.max(0.1) * pitch_m).max(1.0e-9);
        let h = (f * f) / (n_f * coc_m) + f;
        let near = (h * s0) / (h + (s0 - f));
        let far = if s0 < h {
            (h * s0) / (h - (s0 - f)).max(1.0e-6)
        } else {
            f64::INFINITY
        };
        (near, far)
    }

    /// World-to-camera isometry `cam_se3_world = cam_se3_rig * world_se3_rig⁻¹`.
    pub fn cam_se3_world(&self, world_se3_rig: &Pose3) -> nalgebra::Isometry3<f64> {
        self.cam_se3_rig.to_isometry() * world_se3_rig.to_isometry().inverse()
    }

    /// Camera-to-world isometry `world_se3_cam = world_se3_rig * cam_se3_rig⁻¹`.
    pub fn world_se3_cam(&self, world_se3_rig: &Pose3) -> nalgebra::Isometry3<f64> {
        world_se3_rig.to_isometry() * self.cam_se3_rig.to_isometry().inverse()
    }

    /// Entrance-pupil center in World coordinates (accounting for `entrance_pupil_offset_z_m`).
    pub fn entrance_pupil_world(&self, world_se3_rig: &Pose3) -> Point3<f64> {
        self.world_se3_cam(world_se3_rig)
            .transform_point(&Point3::new(0.0, 0.0, self.entrance_pupil_offset_z_m.value))
    }

    /// Project a 3D World point into pixel `(u, v)`. Returns `None` if behind the camera (`z <= 1e-6`).
    pub fn project_world(&self, p_world: [f64; 3], world_se3_rig: &Pose3) -> Option<[f64; 2]> {
        let p_cam = self
            .cam_se3_world(world_se3_rig)
            .transform_point(&Point3::from(p_world));
        if p_cam.z <= 1e-6 {
            return None;
        }
        let n = Point2::new(p_cam.x / p_cam.z, p_cam.y / p_cam.z);
        let d = self.distortion.distort(n);
        let s = self.sensor_tilt.normalized_to_sensor(d).ok()?;
        Some([self.fx * s.x + self.cx, self.fy * s.y + self.cy])
    }

    /// Unproject a pixel `(u, v)` into a unit ray direction in Camera coordinates (`z > 0`).
    pub fn unproject_pixel_cam_ray(&self, u: f64, v: f64) -> Result<Vector3<f64>, CoreError> {
        let s = Point2::new((u - self.cx) / self.fx, (v - self.cy) / self.fy);
        let d = self.sensor_tilt.sensor_to_normalized(s)?;
        let n = self.distortion.undistort(d);
        Ok(Vector3::new(n.x, n.y, 1.0).normalize())
    }

    /// Unproject a pixel `(u, v)` into `(origin_world, unit_dir_world)`.
    pub fn unproject_pixel_world_ray(
        &self,
        u: f64,
        v: f64,
        world_se3_rig: &Pose3,
    ) -> Result<([f64; 3], [f64; 3]), CoreError> {
        let dir_cam = self.unproject_pixel_cam_ray(u, v)?;
        let w_c = self.world_se3_cam(world_se3_rig);
        let o = w_c.translation.vector;
        let dir_w = w_c.rotation * dir_cam;
        Ok(([o.x, o.y, o.z], [dir_w.x, dir_w.y, dir_w.z]))
    }

    /// Sample border rays on the camera `z = 1` plane (`[x, y, 1, ...]`), compatible with `@vitavision/three`'s `CameraFrustum`.
    pub fn border_rays_z1(&self, samples_per_edge: usize) -> Vec<f64> {
        let n = samples_per_edge.max(2);
        let w = self.width_px as f64 - 1.0;
        let h = self.height_px as f64 - 1.0;
        let mut pts = Vec::with_capacity(4 * n);
        for i in 0..n {
            pts.push((w * (i as f64) / (n as f64), 0.0));
        }
        for i in 0..n {
            pts.push((w, h * (i as f64) / (n as f64)));
        }
        for i in 0..n {
            pts.push((w * (1.0 - (i as f64) / (n as f64)), h));
        }
        for i in 0..n {
            pts.push((0.0, h * (1.0 - (i as f64) / (n as f64))));
        }

        let mut out = Vec::with_capacity(pts.len() * 3);
        for (u, v) in pts {
            if let Ok(ray) = self.unproject_pixel_cam_ray(u, v) {
                let z = ray.z.max(1e-4);
                out.push(ray.x / z);
                out.push(ray.y / z);
                out.push(1.0);
            }
        }
        out
    }

    /// Convert surface radiance `L` (`W / (m^2 sr)`) at `wavelength_nm` into photo-electrons per pixel
    /// for a given ray cosine (`cos_theta_cam = dir_cam.z`) and target distance `z_cam_m`.
    pub fn electrons_per_unit_radiance(
        &self,
        cos_theta_cam: f64,
        z_cam_m: f64,
        wavelength_nm: f64,
    ) -> f64 {
        let f_m = self.focal_length_mm.value * 1.0e-3;
        let mag = if z_cam_m > f_m + 1e-4 {
            f_m / (z_cam_m - f_m)
        } else {
            0.0
        };
        let n_f = self.f_number.value.max(0.5);
        let cos4 = if self.enable_vignetting {
            cos_theta_cam.clamp(0.0, 1.0).powi(4)
        } else {
            1.0
        };
        let t_lens = self
            .lens_transmission
            .value
            .sample(wavelength_nm)
            .clamp(0.0, 1.0);
        let t_filt = self.filter.transmission(wavelength_nm).clamp(0.0, 1.0);
        let qe = self.qe.value.sample(wavelength_nm).clamp(0.0, 1.0);
        let throughput = (PI / (4.0 * n_f * n_f * (1.0 + mag).powi(2))) * cos4 * t_lens * t_filt;

        let pitch_m = self.pixel_pitch_um.value * 1.0e-6;
        let area_pix = pitch_m * pitch_m;
        let t_exp_s = self.exposure_ms.max(0.0) * 1.0e-3;
        let e_photon = HC_J_NM / wavelength_nm.max(100.0);

        throughput * area_pix * t_exp_s * qe / e_photon
    }
}

/// Multi-camera calibration rig.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraRig {
    pub name: String,
    /// Rig pose in the World frame: `world_se3_rig` maps Rig coordinates to World
    /// (`T_world_from_rig`). Files written before the rename carry it as `rig_se3_world`, which
    /// is still read (same value, same meaning); it is always written as `world_se3_rig`.
    #[serde(default, alias = "rig_se3_world")]
    pub world_se3_rig: Pose3,
    pub cameras: Vec<CameraSpec>,
}

/// Public datasheet/nominal Sony IMX287 monochrome sensor + 8 mm S-mount baseline.
pub fn imx287_with_8mm_smount(id: impl Into<String>, name: impl Into<String>) -> CameraSpec {
    let pitch_um = 6.9;
    let focal_mm = 8.0;
    let f_px = (focal_mm * 1000.0) / pitch_um; // ~1159.4 px
    let full_well = 33_000.0;
    let max_dn = 4095.0;
    CameraSpec {
        id: id.into(),
        name: name.into(),
        width_px: 720,
        height_px: 540,
        pixel_pitch_um: Tagged::datasheet(pitch_um, Some("Sony IMX287 pixel pitch".into())),
        fx: f_px,
        fy: f_px,
        cx: 360.0,
        cy: 270.0,
        distortion: DistortionModel::None,
        sensor_tilt: SensorTilt::Identity,
        f_number: Tagged::assumed(4.0, Some("Nominal 8 mm S-mount iris setting".into())),
        focal_length_mm: Tagged::datasheet(focal_mm, Some("8 mm S-mount focal length".into())),
        lens_transmission: Tagged::assumed(
            SpectralCurve::from_points(vec![[400.0, 0.85], [525.0, 0.90], [850.0, 0.85]]),
            Some("Nominal uncoated/AR S-mount lens transmission".into()),
        ),
        filter: OpticalFilter::None,
        polarizer: PolarizationState::Unpolarized,
        qe: Tagged::datasheet(
            SpectralCurve::from_points(vec![
                [400.0, 0.50],
                [405.0, 0.52],
                [450.0, 0.63],
                [525.0, 0.68],
                [630.0, 0.54],
                [850.0, 0.14],
            ]),
            Some("Representative IMX287 monochrome Pregius QE curve".into()),
        ),
        exposure_ms: 2.0,
        full_well_e: Tagged::datasheet(full_well, Some("IMX287 approximate full well".into())),
        read_noise_e: Tagged::datasheet(3.1, Some("IMX287 approximate read noise".into())),
        dark_current_e_s: Tagged::assumed(2.0, None),
        bit_depth: 12,
        gain_dn_per_e: Tagged::assumed(
            max_dn / full_well,
            Some("Unity full-well mapping to 12-bit".into()),
        ),
        black_level_dn: 32.0,
        psf_sigma_px: Tagged::assumed(0.55, Some("Nominal lens + pixel sampling PSF".into())),
        enable_vignetting: true,
        focus_distance_m: 0.30,
        enable_dof: true,
        dof_model: DofModelConfig::default(),
        cam_se3_rig: Pose3::identity(),
        entrance_pupil_offset_z_m: default_pupil_offset(),
        entrance_pupil_radius_m: 0.0015,
        housing_radius_m: 0.012,
        housing_length_m: 0.028,
    }
}

/// Public datasheet/nominal Sony IMX265 monochrome sensor + 50 mm C-mount baseline.
pub fn imx265_with_50mm_cmount(id: impl Into<String>, name: impl Into<String>) -> CameraSpec {
    let pitch_um = 3.45;
    let focal_mm = 50.0;
    let f_px = (focal_mm * 1000.0) / pitch_um; // ~14492.75 px
    let full_well = 10_500.0;
    let max_dn = 4095.0;
    CameraSpec {
        id: id.into(),
        name: name.into(),
        width_px: 2048,
        height_px: 1536,
        pixel_pitch_um: Tagged::datasheet(pitch_um, Some("Sony IMX265 pixel pitch".into())),
        fx: f_px,
        fy: f_px,
        cx: 1024.0,
        cy: 768.0,
        distortion: DistortionModel::None,
        sensor_tilt: SensorTilt::Identity,
        f_number: Tagged::assumed(4.0, Some("Nominal 50 mm C-mount iris setting".into())),
        focal_length_mm: Tagged::datasheet(focal_mm, Some("50 mm C-mount focal length".into())),
        lens_transmission: Tagged::assumed(
            SpectralCurve::from_points(vec![[400.0, 0.88], [550.0, 0.92], [850.0, 0.88]]),
            Some("Nominal 50 mm C-mount AR lens transmission".into()),
        ),
        filter: OpticalFilter::None,
        polarizer: PolarizationState::Unpolarized,
        qe: Tagged::datasheet(
            SpectralCurve::from_points(vec![
                [400.0, 0.48],
                [450.0, 0.62],
                [525.0, 0.67],
                [630.0, 0.56],
                [850.0, 0.14],
            ]),
            Some("Representative IMX265 monochrome Pregius QE curve".into()),
        ),
        exposure_ms: 2.5,
        full_well_e: Tagged::datasheet(full_well, Some("IMX265 approximate full well".into())),
        read_noise_e: Tagged::datasheet(2.2, Some("IMX265 approximate read noise".into())),
        dark_current_e_s: Tagged::assumed(1.5, None),
        bit_depth: 12,
        gain_dn_per_e: Tagged::assumed(
            max_dn / full_well,
            Some("Unity full-well mapping to 12-bit".into()),
        ),
        black_level_dn: 32.0,
        psf_sigma_px: Tagged::assumed(0.60, Some("Nominal lens PSF".into())),
        enable_vignetting: true,
        focus_distance_m: 0.55,
        enable_dof: true,
        dof_model: DofModelConfig::default(),
        cam_se3_rig: Pose3::identity(),
        entrance_pupil_offset_z_m: default_pupil_offset(),
        entrance_pupil_radius_m: 0.00625,
        housing_radius_m: 0.018,
        housing_length_m: 0.055,
    }
}
