//! Camera optics and blur, from the ecosystem's lens and blur model `etendue-optics` (ADR 0006).
//!
//! CalibLight does no lens, depth-of-field or diffraction math of its own. [`CameraBlur`] builds
//! the crate's [`CameraOptics`] from a [`CameraSpec`] and asks it for the circle of confusion, the
//! plane of best focus, the depth of field and the blur budget. What it adds is only what the
//! crate does not own: the frame change into CalibLight's camera frame, two empirical blur terms
//! (field aberration and chief-ray-angle softness), and the image kernel's σ.
//!
//! # The camera, as the crate sees it
//!
//! - **The lens** is `Lens::new(f, N).with_pupil_magnification(m_p)`: an ideal thin lens (no
//!   principal-plane gap) whose entrance pupil sits where pupil magnification
//!   [`CameraSpec::pupil_magnification`] puts it. With `m_p = 1` (the default) the pupils are at
//!   the lens, the model CalibLight used before.
//! - **Frames.** CalibLight's camera frame is the pinhole's: OpenCV axes, origin at the centre of
//!   projection, which is the entrance pupil E. The crate's mechanical frame M has the same axes
//!   and its origin at the image-plane datum, so a camera-frame point is `p_M = p_cam + z_E ẑ`
//!   ([`CameraOptics::mech_se3_projection`]).
//! - **Focus.** [`CameraSpec::focus_distance_m`] is measured from the entrance pupil, along the
//!   axis, like every camera-frame depth (`FocusReference::EntrancePupil`). With `m_p = 1` that
//!   is the thin lens's object distance from the lens.
//! - **Tilt.** [`SensorTilt`] is the calibrated (calibration-rs model) tilt, the one the
//!   projection uses; the physical tilt that places the plane of best focus is
//!   `physical_tilt_from_model(τ′, m_p)` (equal to it with `m_p = 1`).
//!
//! # The blur of a point
//!
//! In the detectors' vocabulary (calibration-rs's `PointBlur`: a covariance in px², including
//! the pixel's `1/12`, `σ = √(tr Σ / 2)`), [`PointBlur::covariance_px2`] is the crate's budget plus
//! CalibLight's two terms, added as isotropic variances:
//!
//! ```text
//! Σ = k_d² Σ_defocus + (σ_airy² + σ_floor² + 1/12) I        (etendue-optics' BlurBudget)
//!   + (σ_field² + σ_cra²) I                                  (CalibLight's additions)
//! ```
//!
//! - `Σ_defocus`: the second moment of the exact defocus footprint (uniformly filled pupil);
//!   `σ_airy = 0.42 λ N_w`; `σ_floor` is [`CameraSpec::psf_sigma_px`]; `k_d` is
//!   [`DofModelConfig::detector_ratio`] (default the crate's `DEFAULT_DETECTOR_RATIO`, 1).
//! - `σ_field = field_aberration_px · r²`, with `r` the image radius over the half diagonal: an
//!   empirical off-axis aberration (the crate's lens is ideal).
//! - `σ_cra`: an empirical softness of a tilted sensor at oblique chief-ray angles (microlens and
//!   cover-glass effects), `0.55 · oblique_tilt_blur_gain · √(1 − n_z) · tan α`, with `n` the
//!   sensor normal and `α` the angle between the chief ray and it.
//!
//! The circle of confusion is the crate's (`4σ` of the defocus footprint), and with DoF disabled
//! a point has only the floor and the pixel.
//!
//! # The image kernel
//!
//! The renderer integrates every pixel over its area, so the pixel's `1/12` is already in the
//! image: the convolution takes the optical part, `Σ − I/12`, axis by axis
//! ([`PointBlur::kernel_sigmas_px`]). That kernel is an approximation of the PSF: separable and
//! axis-aligned (the covariance's off-diagonal term is dropped), of a fixed shape
//! ([`PsfKernelKind`]) rather than the footprint's, and its σ is capped at
//! [`MAX_KERNEL_SIGMA_PX`]. The book's optics chapter quantifies it.

use etendue_optics::{
    BlurBudget, BlurSettings, CameraOptics, DEFAULT_DETECTOR_RATIO, FocusReference, Lens,
    PIXEL_APERTURE_VARIANCE_PX2, physical_tilt_from_model,
};
use nalgebra::{Matrix2, Point3, Vector3};
use serde::{Deserialize, Serialize};

use crate::camera::{CameraSpec, PlanePointNormal, SensorTilt};
use crate::error::CoreError;

/// The largest σ (px) the image convolution takes along an axis.
pub const MAX_KERNEL_SIGMA_PX: f64 = 24.0;

/// The farthest depth (m) a depth-of-field limit is searched to; a far limit beyond it is
/// reported as this depth (the wedge planes) or as none (the axial limits).
pub const MAX_DOF_DEPTH_M: f64 = 50.0;

/// The defocus σ (px) given to a point the lens cannot image (inside its front focal length, or
/// with its image at the exit pupil): the kernel cap, so such a point is fully blurred.
pub const UNRESOLVED_DEFOCUS_SIGMA_PX: f64 = MAX_KERNEL_SIGMA_PX;

/// Shape of the image convolution kernel. The σ is the blur model's in both cases; the shape is
/// an approximation of the PSF (module docs of [`crate::optics`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum PsfKernelKind {
    /// Flat-topped (super-Gaussian) kernel, closer to a defocus disc's contrast collapse.
    #[default]
    PillboxDisk,
    /// Gaussian kernel.
    Gaussian,
}

/// Depth-of-field and blur settings of a camera that are not lens parameters.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DofModelConfig {
    /// Shape of the image convolution kernel.
    #[serde(default)]
    pub psf_kernel: PsfKernelKind,
    /// The detector constant `k_d`: the σ a detector reads off a defocused feature over the
    /// second-moment σ of its footprint (etendue-optics' `BlurSettings::detector_ratio`). Scene
    /// files before version 3 call it `coc_blur_scale`.
    #[serde(default = "default_detector_ratio", alias = "coc_blur_scale")]
    pub detector_ratio: f64,
    /// Quadratic off-axis lens aberration σ at the image corner (px): `σ_field`.
    #[serde(default = "default_field_aberration_px")]
    pub field_aberration_px: f64,
    /// Gain on the tilted sensor's chief-ray-angle softness `σ_cra` (0 disables it).
    #[serde(default = "default_one")]
    pub oblique_tilt_blur_gain: f64,
    /// Acceptable circle-of-confusion diameter (px) for `in_focus_fraction` and the depth of field.
    #[serde(default = "default_coc_criterion_px")]
    pub coc_criterion_px: f64,
}

fn default_detector_ratio() -> f64 {
    DEFAULT_DETECTOR_RATIO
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
            detector_ratio: DEFAULT_DETECTOR_RATIO,
            field_aberration_px: 0.25,
            oblique_tilt_blur_gain: 1.0,
            coc_criterion_px: 1.5,
        }
    }
}

/// The blur of one point in the detectors' vocabulary (module docs of [`crate::optics`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PointBlur {
    /// etendue-optics' budget; `None` with DoF disabled or for a point the lens cannot image.
    pub budget: Option<BlurBudget>,
    /// Circle-of-confusion diameter (px): `4σ` of the defocus footprint.
    pub coc_px: f64,
    /// `σ_field` (px).
    pub field_sigma_px: f64,
    /// `σ_cra` (px).
    pub cra_sigma_px: f64,
    /// `Σ` (px²): the budget plus `(σ_field² + σ_cra²) I`.
    pub covariance_px2: Matrix2<f64>,
}

impl PointBlur {
    /// `√(tr Σ / 2)` (px), as calibration-rs's `PointBlur::sigma_px`.
    #[must_use]
    pub fn sigma_px(&self) -> f64 {
        (self.covariance_px2.trace() / 2.0).sqrt()
    }

    /// The optical part of `Σ`, without the pixel aperture: `Σ − I/12` (px²).
    #[must_use]
    pub fn optical_covariance_px2(&self) -> Matrix2<f64> {
        self.covariance_px2 - Matrix2::identity() * PIXEL_APERTURE_VARIANCE_PX2
    }

    /// The image kernel's σ along `u` and `v` (px): the optical covariance's diagonal, each
    /// capped at [`MAX_KERNEL_SIGMA_PX`].
    #[must_use]
    pub fn kernel_sigmas_px(&self) -> (f64, f64) {
        let c = self.optical_covariance_px2();
        let axis = |v: f64| v.max(0.0).sqrt().min(MAX_KERNEL_SIGMA_PX);
        (axis(c[(0, 0)]), axis(c[(1, 1)]))
    }
}

/// The plane of best focus in the camera frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FocusPlaneCam {
    /// Where it crosses the optical axis (m): `(0, 0, focus_distance_m)`.
    pub point: [f64; 3],
    /// Unit normal, toward `+z`.
    pub normal: [f64; 3],
    /// Its angle to the image plane (degrees): `acos(n_z)`.
    pub tilt_deg: f64,
}

/// A camera's blur model: etendue-optics' optics built once from a [`CameraSpec`], plus
/// CalibLight's additions (module docs of [`crate::optics`]).
#[derive(Debug, Clone)]
pub struct CameraBlur {
    /// `None` when the lens is invalid and DoF is disabled (no blur, no focus geometry).
    optics: Option<CameraOptics>,
    enable_dof: bool,
    floor_sigma_px: f64,
    detector_ratio: f64,
    field_aberration_px: f64,
    half_diag_px: f64,
    fx: f64,
    fy: f64,
    /// The model sensor normal, `n_z`, and the σ_cra gain, for a tilted sensor.
    cra: Option<(Vector3<f64>, f64, f64)>,
}

impl CameraSpec {
    /// The camera's blur model ([`CameraBlur::new`]).
    ///
    /// # Errors
    ///
    /// As [`CameraBlur::new`].
    pub fn blur_model(&self) -> Result<CameraBlur, CoreError> {
        CameraBlur::new(self)
    }

    /// etendue-optics' optics of this camera: its lens, focus and physical tilt.
    ///
    /// # Errors
    ///
    /// [`CoreError::InvalidConfig`] when the lens, focus or tilt is outside the model's domain
    /// (a non-positive focal length, f-number, pitch or pupil magnification; a focus at or
    /// inside twice the focal length; a tilt beyond 45°).
    pub fn optics(&self) -> Result<CameraOptics, CoreError> {
        let invalid = |e: etendue_optics::Error| {
            CoreError::InvalidConfig(format!("camera '{}' optics: {e}", self.id))
        };
        let m_p = self.pupil_magnification.value;
        if !(m_p.is_finite() && m_p > 0.0) {
            return Err(CoreError::InvalidConfig(format!(
                "camera '{}': pupil magnification must be positive, got {m_p}",
                self.id
            )));
        }
        let lens = Lens::new(self.focal_length_mm.value * 1.0e-3, self.f_number.value)
            .with_pupil_magnification(m_p);
        let focus = lens
            .datum_focus_distance_m(FocusReference::EntrancePupil, self.focus_distance_m)
            .map_err(invalid)?;
        let tilt = match self.sensor_tilt {
            SensorTilt::Identity => [0.0, 0.0],
            SensorTilt::Scheimpflug { tilt_x, tilt_y } => {
                physical_tilt_from_model([tilt_x, tilt_y], m_p).map_err(invalid)?
            }
        };
        CameraOptics::new(
            lens,
            self.pixel_pitch_um.value * 1.0e-6,
            focus,
            tilt,
            [self.cx, self.cy],
        )
        .map_err(invalid)
    }
}

impl CameraBlur {
    /// The blur model of `cam`.
    ///
    /// # Errors
    ///
    /// With DoF enabled, as [`CameraSpec::optics`]. With DoF disabled it does not fail: an
    /// invalid lens only leaves the focus geometry unavailable.
    pub fn new(cam: &CameraSpec) -> Result<Self, CoreError> {
        let optics = match cam.optics() {
            Ok(o) => Some(o),
            Err(e) if cam.enable_dof => return Err(e),
            Err(_) => None,
        };
        let (tx, ty, n_sz) = cam.scheimpflug_tilt_slopes();
        let tilted = matches!(cam.sensor_tilt, SensorTilt::Scheimpflug { .. }) && n_sz < 0.9999;
        let cra = tilted.then(|| {
            (
                Vector3::new(tx * n_sz, ty * n_sz, n_sz).normalize(),
                n_sz,
                cam.dof_model.oblique_tilt_blur_gain.clamp(0.0, 4.0),
            )
        });
        Ok(Self {
            optics,
            enable_dof: cam.enable_dof,
            floor_sigma_px: cam.psf_sigma_px.value.max(0.0),
            detector_ratio: cam.dof_model.detector_ratio.clamp(0.2, 3.0),
            field_aberration_px: cam.dof_model.field_aberration_px.max(0.0),
            half_diag_px: 0.5 * (f64::from(cam.width_px).hypot(f64::from(cam.height_px))).max(10.0),
            fx: cam.fx,
            fy: cam.fy,
            cra,
        })
    }

    /// etendue-optics' optics, when the lens is valid.
    #[must_use]
    pub fn optics(&self) -> Option<&CameraOptics> {
        self.optics.as_ref()
    }

    /// A camera-frame point in etendue-optics' mechanical frame.
    fn mech(optics: &CameraOptics, p_cam: &Point3<f64>) -> Point3<f64> {
        optics.mech_se3_projection().transform_point(p_cam)
    }

    /// The blur of a point given in the camera frame (m) at `wavelength_nm`.
    ///
    /// # Errors
    ///
    /// [`CoreError::InvalidConfig`] for a point the lens cannot image (at or inside its front
    /// focal length, or with its image at the exit pupil) or a non-positive wavelength.
    pub fn point_blur(
        &self,
        p_cam: &Point3<f64>,
        wavelength_nm: f64,
    ) -> Result<PointBlur, CoreError> {
        let Some(optics) = self.optics.as_ref().filter(|_| self.enable_dof) else {
            let iso = self.floor_sigma_px.powi(2) + PIXEL_APERTURE_VARIANCE_PX2;
            return Ok(PointBlur {
                budget: None,
                coc_px: 0.0,
                field_sigma_px: 0.0,
                cra_sigma_px: 0.0,
                covariance_px2: Matrix2::identity() * iso,
            });
        };
        let settings = BlurSettings::new(wavelength_nm * 1.0e-9)
            .with_floor_sigma_px(self.floor_sigma_px)
            .with_detector_ratio(self.detector_ratio);
        let budget = optics
            .blur_budget(&Self::mech(optics, p_cam), &settings)
            .map_err(|e| CoreError::InvalidConfig(format!("point blur: {e}")))?;
        let (field, cra) = self.extra_sigmas_px(p_cam);
        Ok(PointBlur {
            budget: Some(budget),
            coc_px: budget.defocus.equivalent_diameter_px(),
            field_sigma_px: field,
            cra_sigma_px: cra,
            covariance_px2: budget.covariance_px2
                + Matrix2::identity() * (field * field + cra * cra),
        })
    }

    /// [`CameraBlur::point_blur`], with a point the lens cannot image given the defocus σ
    /// [`UNRESOLVED_DEFOCUS_SIGMA_PX`] (fully blurred) instead of an error.
    #[must_use]
    pub fn point_blur_or_unresolved(&self, p_cam: &Point3<f64>, wavelength_nm: f64) -> PointBlur {
        self.point_blur(p_cam, wavelength_nm).unwrap_or_else(|_| {
            let (field, cra) = self.extra_sigmas_px(p_cam);
            let s = UNRESOLVED_DEFOCUS_SIGMA_PX;
            let iso = s * s
                + self.floor_sigma_px.powi(2)
                + PIXEL_APERTURE_VARIANCE_PX2
                + field * field
                + cra * cra;
            PointBlur {
                budget: None,
                coc_px: 4.0 * s,
                field_sigma_px: field,
                cra_sigma_px: cra,
                covariance_px2: Matrix2::identity() * iso,
            }
        })
    }

    /// The circle-of-confusion diameter (px) of a camera-frame point: `4σ` of its defocus
    /// footprint; `0` with DoF disabled; `4 ·` [`UNRESOLVED_DEFOCUS_SIGMA_PX`] for a point the lens
    /// cannot image.
    #[must_use]
    pub fn coc_px(&self, p_cam: &Point3<f64>) -> f64 {
        match self.optics.as_ref().filter(|_| self.enable_dof) {
            None => 0.0,
            Some(optics) => optics
                .coc_px(&Self::mech(optics, p_cam))
                .unwrap_or(4.0 * UNRESOLVED_DEFOCUS_SIGMA_PX),
        }
    }

    /// Diffraction's best-fit Gaussian σ (px) at `wavelength_nm`, `0.42 λ N_w`; `0` with DoF
    /// disabled.
    #[must_use]
    pub fn airy_sigma_px(&self, wavelength_nm: f64) -> f64 {
        match self.optics.as_ref().filter(|_| self.enable_dof) {
            None => 0.0,
            Some(o) => o.airy_sigma_m(wavelength_nm * 1.0e-9) / o.pixel_pitch_m(),
        }
    }

    /// `σ_field` and `σ_cra` (px) of a camera-frame point.
    fn extra_sigmas_px(&self, p_cam: &Point3<f64>) -> (f64, f64) {
        let z = p_cam.z.max(1.0e-9);
        let (xn, yn) = (p_cam.x / z, p_cam.y / z);
        let r_norm = ((xn * self.fx).hypot(yn * self.fy) / self.half_diag_px).clamp(0.0, 1.5);
        let field = self.field_aberration_px * r_norm * r_norm;
        let cra = self.cra.map_or(0.0, |(n_s, n_sz, gain)| {
            let cos_alpha = p_cam.coords.normalize().dot(&n_s).abs().clamp(0.18, 1.0);
            let tan_alpha = (1.0 - cos_alpha * cos_alpha).max(0.0).sqrt() / cos_alpha;
            0.55 * gain * (1.0 - n_sz).sqrt() * tan_alpha
        });
        (field, cra)
    }

    /// The plane of best focus in the camera frame (the conjugate of the sensor plane).
    #[must_use]
    pub fn plane_of_best_focus_cam(&self) -> Option<FocusPlaneCam> {
        let optics = self.optics.as_ref()?;
        let plane = optics.plane_of_best_focus();
        let point = optics
            .mech_se3_projection()
            .inverse_transform_point(&plane.point);
        let n = plane.normal;
        Some(FocusPlaneCam {
            point: [point.x, point.y, point.z],
            normal: [n.x, n.y, n.z],
            tilt_deg: n.z.clamp(-1.0, 1.0).acos().to_degrees(),
        })
    }

    /// The axial depth of field for a circle-of-confusion limit `coc_limit_px`: the near and far
    /// depths (m, camera frame), the far one `None` beyond [`MAX_DOF_DEPTH_M`] or at infinity.
    /// `None` without a valid lens or for a limit at least the exit pupil.
    #[must_use]
    pub fn axial_dof_cam(&self, coc_limit_px: f64) -> Option<(f64, Option<f64>)> {
        let optics = self.optics.as_ref()?;
        let dof = optics
            .depth_of_field(coc_limit_px * optics.pixel_pitch_m())
            .ok()?;
        let z_e = optics.cardinal_points().entrance_pupil;
        let far = dof.far.map(|z| z - z_e).filter(|&z| z <= MAX_DOF_DEPTH_M);
        Some((dof.near - z_e, far))
    }

    /// The near and far limits of the depth of field for `coc_limit_px`, as planes in the camera
    /// frame: each through the limit's depth on the axis and on two off-axis rays (a quarter of
    /// the field along `x` and `y`), where the circle of confusion equals the limit. A far limit
    /// beyond [`MAX_DOF_DEPTH_M`] is placed there. With a tilted sensor the limits are not exact
    /// planes; these are the planes through three points of each.
    #[must_use]
    pub fn dof_wedge_planes_cam(
        &self,
        coc_limit_px: f64,
    ) -> Option<(PlanePointNormal, PlanePointNormal)> {
        let optics = self.optics.as_ref()?;
        let focus = self.plane_of_best_focus_cam()?;
        let (pn, nn) = (Vector3::from(focus.point), Vector3::from(focus.normal));
        let z_front =
            optics.cardinal_points().front_focal - optics.cardinal_points().entrance_pupil;
        let coc = |r: &Vector3<f64>, z: f64| {
            optics
                .coc_px(&Self::mech(optics, &Point3::from(r * z)))
                .unwrap_or(f64::INFINITY)
        };
        // Where `coc` crosses the limit between `lo` and `hi` (bisection; coc falls toward focus).
        let crossing = |r: &Vector3<f64>, lo: f64, hi: f64, toward_hi: bool| -> f64 {
            let (mut a, mut b) = (lo, hi);
            for _ in 0..100 {
                let m = 0.5 * (a + b);
                let over = coc(r, m) > coc_limit_px;
                if over == toward_hi { b = m } else { a = m }
            }
            0.5 * (a + b)
        };
        // A quarter of the half diagonal, as a normalised image coordinate.
        let half = (0.25 * self.half_diag_px / self.fx.max(1.0)).min(0.5);
        let rays = [
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(half, 0.0, 1.0),
            Vector3::new(0.0, half, 1.0),
        ];
        let mut near = Vec::with_capacity(3);
        let mut far = Vec::with_capacity(3);
        for r in &rays {
            let z_focus = nn.dot(&pn) / nn.dot(r);
            let lo = 1.5 * z_front;
            if !(z_focus > lo && z_focus < MAX_DOF_DEPTH_M) {
                return None;
            }
            let z_near = if coc(r, lo) <= coc_limit_px {
                lo
            } else {
                crossing(r, lo, z_focus, false)
            };
            let z_far = if coc(r, MAX_DOF_DEPTH_M) <= coc_limit_px {
                MAX_DOF_DEPTH_M
            } else {
                crossing(r, z_focus, MAX_DOF_DEPTH_M, true)
            };
            near.push(r * z_near);
            far.push(r * z_far);
        }
        let plane = |p: &[Vector3<f64>]| -> PlanePointNormal {
            let mut n = (p[1] - p[0]).cross(&(p[2] - p[0])).normalize();
            if n.z < 0.0 {
                n = -n;
            }
            ([p[0].x, p[0].y, p[0].z], [n.x, n.y, n.z])
        };
        Some((plane(&near), plane(&far)))
    }
}

/// The pre-ADR-0006 camera blur API, kept for callers that have not moved to [`CameraBlur`].
impl CameraSpec {
    /// Circle-of-confusion diameter (px) of the point at depth `z_cam_m` along `ray_dir_cam`.
    #[deprecated(note = "build `CameraSpec::blur_model()` once and call `CameraBlur::coc_px`")]
    pub fn defocus_coc_px(&self, ray_dir_cam: Vector3<f64>, z_cam_m: f64) -> f64 {
        if !self.enable_dof {
            return 0.0;
        }
        match self.blur_model() {
            Ok(model) => model.coc_px(&point_on_ray(ray_dir_cam, z_cam_m)),
            Err(_) => 4.0 * UNRESOLVED_DEFOCUS_SIGMA_PX,
        }
    }

    /// The image kernel's `(σ_u, σ_v)` (px) and the circle of confusion (px) of the point at depth
    /// `z_cam_m` along `ray_dir_cam` ([`PointBlur::kernel_sigmas_px`], [`PointBlur::coc_px`]).
    #[deprecated(
        note = "build `CameraSpec::blur_model()` once and call `CameraBlur::point_blur`; \
                `kernel_sigmas_px()` and `coc_px` are this tuple"
    )]
    pub fn effective_psf_aniso_px(
        &self,
        ray_dir_cam: Vector3<f64>,
        z_cam_m: f64,
        wavelength_nm: f64,
    ) -> (f64, f64, f64) {
        let blur = self.legacy_point_blur(ray_dir_cam, z_cam_m, wavelength_nm);
        let (sx, sy) = blur.kernel_sigmas_px();
        (sx, sy, blur.coc_px)
    }

    /// The point's σ in the detectors' vocabulary (px), [`PointBlur::sigma_px`].
    #[deprecated(
        note = "build `CameraSpec::blur_model()` once and call `CameraBlur::point_blur(..).sigma_px()`"
    )]
    pub fn effective_psf_sigma_px(
        &self,
        ray_dir_cam: Vector3<f64>,
        z_cam_m: f64,
        wavelength_nm: f64,
    ) -> f64 {
        self.legacy_point_blur(ray_dir_cam, z_cam_m, wavelength_nm)
            .sigma_px()
    }

    fn legacy_point_blur(&self, ray_dir_cam: Vector3<f64>, z_cam_m: f64, wl_nm: f64) -> PointBlur {
        let p = point_on_ray(ray_dir_cam, z_cam_m);
        match self.blur_model() {
            Ok(model) => model.point_blur_or_unresolved(&p, wl_nm),
            // DoF enabled on a lens outside the model's domain: fully blurred.
            Err(_) => {
                let s = UNRESOLVED_DEFOCUS_SIGMA_PX;
                let floor = self.psf_sigma_px.value.max(0.0);
                PointBlur {
                    budget: None,
                    coc_px: 4.0 * s,
                    field_sigma_px: 0.0,
                    cra_sigma_px: 0.0,
                    covariance_px2: Matrix2::identity()
                        * (s * s + floor * floor + PIXEL_APERTURE_VARIANCE_PX2),
                }
            }
        }
    }
}

/// The point at depth `z` (m) along a camera-frame ray.
fn point_on_ray(ray: Vector3<f64>, z: f64) -> Point3<f64> {
    Point3::from(ray * (z / ray.z.max(1.0e-9)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::{imx265_with_50mm_cmount, imx287_with_8mm_smount};

    fn tilted(tilt_y: f64, m_p: f64) -> CameraSpec {
        let mut cam = imx287_with_8mm_smount("c", "c");
        cam.focus_distance_m = 0.14;
        cam.sensor_tilt = SensorTilt::Scheimpflug {
            tilt_x: 0.0,
            tilt_y,
        };
        cam.pupil_magnification.value = m_p;
        cam
    }

    /// The thin-lens circle of confusion, `(f/N) |z′ − s′| / z′`, on an untilted sensor.
    #[test]
    fn untilted_coc_is_the_thin_lens_disc() {
        for cam in [
            imx287_with_8mm_smount("a", "a"),
            imx265_with_50mm_cmount("b", "b"),
        ] {
            let model = cam.blur_model().unwrap();
            let f = cam.focal_length_mm.value * 1e-3;
            let aperture = f / cam.f_number.value;
            let s0 = cam.focus_distance_m;
            let s0p = f * s0 / (s0 - f);
            for k in [0.5, 0.8, 1.0, 1.3, 3.0] {
                for (xn, yn) in [(0.0, 0.0), (0.3, -0.2)] {
                    let z = s0 * k;
                    let zp = f * z / (z - f);
                    let thin = aperture * (zp - s0p).abs() / zp / (cam.pixel_pitch_um.value * 1e-6);
                    let coc = model.coc_px(&Point3::new(xn * z, yn * z, z));
                    assert!((coc - thin).abs() < 1e-9 * thin.max(1.0), "{coc} vs {thin}");
                }
            }
        }
    }

    #[test]
    fn the_budget_is_the_crates_plus_the_two_terms() {
        let cam = tilted(0.2, 1.0);
        let model = cam.blur_model().unwrap();
        let p = Point3::new(0.02, -0.01, 0.15);
        let blur = model.point_blur(&p, 525.0).unwrap();
        let budget = blur.budget.unwrap();
        let extra = blur.field_sigma_px.powi(2) + blur.cra_sigma_px.powi(2);
        assert!(blur.cra_sigma_px > 0.0 && blur.field_sigma_px > 0.0);
        assert!(
            (blur.covariance_px2 - budget.covariance_px2 - Matrix2::identity() * extra).norm()
                < 1e-12
        );
        assert!((blur.sigma_px().powi(2) - budget.sigma_px().powi(2) - extra).abs() < 1e-12);
        let (kx, ky) = blur.kernel_sigmas_px();
        let opt = blur.optical_covariance_px2();
        assert!((kx * kx - opt[(0, 0)]).abs() < 1e-12 && (ky * ky - opt[(1, 1)]).abs() < 1e-12);
        // DoF off: the floor and the pixel only.
        let mut off = cam.clone();
        off.enable_dof = false;
        let flat = off.blur_model().unwrap().point_blur(&p, 525.0).unwrap();
        assert_eq!(flat.coc_px, 0.0);
        let floor = cam.psf_sigma_px.value;
        assert!((flat.sigma_px().powi(2) - floor * floor - 1.0 / 12.0).abs() < 1e-12);
        assert!((flat.kernel_sigmas_px().0 - floor).abs() < 1e-12);
    }

    /// With `m_p = 1` the plane of best focus is the thin lens's Scheimpflug plane; pupil
    /// magnification moves it (the calibrated tilt is kept, the physical tilt grows).
    #[test]
    fn plane_of_best_focus_follows_the_tilt_and_the_pupils() {
        let cam = tilted(0.25, 1.0);
        let f = cam.focal_length_mm.value * 1e-3;
        let s0 = cam.focus_distance_m;
        let s0p = f * s0 / (s0 - f);
        let (tx, ty, _) = cam.scheimpflug_tilt_slopes();
        let thin = Vector3::new(-tx / s0p, -ty / s0p, 1.0 / s0).normalize();
        let plane = cam.blur_model().unwrap().plane_of_best_focus_cam().unwrap();
        assert!((Vector3::from(plane.normal) - thin).norm() < 1e-12);
        assert!((plane.point[2] - s0).abs() < 1e-12);
        // A point on the plane is in focus.
        let n = Vector3::from(plane.normal);
        let on = Point3::new(0.01, 0.0, s0 - n.x * 0.01 / n.z);
        assert!(cam.blur_model().unwrap().coc_px(&on) < 1e-6);
        let wide = tilted(0.25, 2.5)
            .blur_model()
            .unwrap()
            .plane_of_best_focus_cam()
            .unwrap();
        assert!(wide.tilt_deg > plane.tilt_deg + 5.0);
        assert!((wide.point[2] - s0).abs() < 1e-12);
    }

    #[test]
    fn depth_of_field_brackets_the_focus_and_meets_the_limit() {
        let cam = tilted(0.0, 1.0);
        let model = cam.blur_model().unwrap();
        let limit = cam.dof_model.coc_criterion_px;
        let (near, far) = model.axial_dof_cam(limit).unwrap();
        let far = far.unwrap();
        assert!(near < cam.focus_distance_m && far > cam.focus_distance_m);
        for z in [near, far] {
            let coc = model.coc_px(&Point3::new(0.0, 0.0, z));
            assert!((coc - limit).abs() < 1e-6, "{coc}");
        }
        let ((cn, nn), (cf, nf)) = model.dof_wedge_planes_cam(limit).unwrap();
        assert!((cn[2] - near).abs() < 1e-9 && (cf[2] - far).abs() < 1e-9);
        assert!((nn[2] - 1.0).abs() < 1e-9 && (nf[2] - 1.0).abs() < 1e-9);
    }

    #[test]
    fn unresolvable_points_saturate_instead_of_failing() {
        let model = imx287_with_8mm_smount("c", "c").blur_model().unwrap();
        let inside = Point3::new(0.0, 0.0, 0.004);
        assert!(model.point_blur(&inside, 525.0).is_err());
        let blur = model.point_blur_or_unresolved(&inside, 525.0);
        assert_eq!(blur.kernel_sigmas_px().0, MAX_KERNEL_SIGMA_PX);
        assert_eq!(model.coc_px(&inside), 4.0 * UNRESOLVED_DEFOCUS_SIGMA_PX);
    }

    #[test]
    fn invalid_optics_fail_only_with_dof_enabled() {
        let mut cam = imx287_with_8mm_smount("c", "c");
        cam.focus_distance_m = 0.01; // inside 2f
        assert!(cam.blur_model().is_err());
        cam.enable_dof = false;
        let model = cam.blur_model().unwrap();
        assert!(model.optics().is_none() && model.plane_of_best_focus_cam().is_none());
    }
}
