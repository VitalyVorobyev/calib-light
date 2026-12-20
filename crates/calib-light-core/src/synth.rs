use etendue_radiometry::readout;
use nalgebra::{Point3, Vector3};
use rand::SeedableRng;
use rand::rngs::StdRng;
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::camera::{CameraSpec, PsfKernelKind};
use crate::error::CoreError;
use crate::geometry::Pose3;
use crate::illumination_map::TargetIlluminationMap;
use crate::pattern::CompiledPattern;
use crate::radiometry::{SurfaceRadianceSample, evaluate_surface_electrons_with_occluders};
use crate::scene::SceneConfig;
use crate::sensor::{build_1d_psf_kernel, readout_pixel_emva1288};
use crate::source::{ResolvedBaffle, ResolvedSource, resolve_world_lighting};
use crate::visibility::PreparedOccluder;

/// Options controlling synthetic camera image generation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct RenderOptions {
    /// Subpixel supersampling per axis (`1..=4`, default `2` -> 2x2 subpixels).
    pub supersample: u8,
    /// Enable deterministic Poisson photon shot noise + Gaussian read noise.
    pub add_noise: bool,
    /// RNG seed for reproducible noise simulation.
    pub seed: u64,
    /// Apply isotropic Gaussian lens/sampling PSF blur before sensor noise.
    pub apply_psf: bool,
    /// Apply Snell's law cover-glass refraction parallax shift on layered dielectric targets.
    #[serde(default)]
    pub apply_cover_parallax: bool,
}

impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            supersample: 2,
            add_noise: true,
            seed: 42,
            apply_psf: true,
            apply_cover_parallax: false,
        }
    }
}

/// Ground-truth feature projected into a synthesized camera image.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProjectedFeatureGt {
    pub id: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub numeric_id: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub grid_coord: Option<[i32; 2]>,
    pub position_target_m: [f64; 3],
    pub pixel_uv: [f64; 2],
}

/// Quantitative radiometric and calibration-proxy metrics for one rendered camera frame.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraImageMetrics {
    pub camera_id: String,
    pub white_mean_dn: f64,
    pub black_mean_dn: f64,
    /// `(white - black) / (white + black)` above black level.
    pub michelson_contrast: f64,
    /// `(white - black) / black` above black level.
    pub weber_contrast: f64,
    /// Usable signal range `white_mean_dn - black_mean_dn`.
    pub usable_signal_dn: f64,
    /// Estimated temporal SNR on white regions.
    pub snr_white: f64,
    /// Mean specular fraction of total light on target pixels (`0..1`).
    pub mean_glare_fraction: f64,
    /// 95th percentile specular fraction on target pixels (`0..1`).
    pub p95_glare_fraction: f64,
    /// Fraction of target pixels clamped at full-well saturation (`0..1`).
    pub saturated_fraction: f64,
    /// Ratio of mean active LED signal to ambient signal on white target pixels.
    pub active_to_ambient_ratio: f64,
    /// Fraction of camera pixels intersecting the target board (`0..1`).
    pub target_coverage_fraction: f64,
    /// Number of ground-truth features visible inside the image bounds.
    pub visible_gt_features: usize,
    /// Cramér–Rao-inspired edge localization noise floor proxy (pixels).
    pub crlb_proxy_px: f64,
    /// Mean blur σ (px) across target pixels, in the detectors' vocabulary (`PointBlur::sigma_px`:
    /// the pixel's `1/12` included).
    #[serde(default)]
    pub mean_psf_sigma_px: f64,
    /// Maximum blur σ (px) across target pixels, as `mean_psf_sigma_px`.
    #[serde(default)]
    pub max_psf_sigma_px: f64,
    /// Diffraction's best-fit Gaussian σ (px) at the dominant wavelength, `0.42 λ N_w`.
    #[serde(default)]
    pub diffraction_sigma_px: f64,
    /// Mean cover-glass Snell refraction parallax shift in pixels across target pixels.
    #[serde(default)]
    pub mean_cover_parallax_px: f64,
    /// Mean circle-of-confusion diameter (px) across target pixels: `4σ` of the defocus footprint.
    #[serde(default)]
    pub mean_coc_px: f64,
    /// Maximum Circle-of-Confusion diameter in pixels across target pixels.
    #[serde(default)]
    pub max_coc_px: f64,
    /// Fraction of target pixels within `camera.dof_model.coc_criterion_px` (`0..1`).
    #[serde(default)]
    pub in_focus_fraction: f64,
}

/// Synthesized linear camera frame with per-pixel masks and independent ground truth.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SyntheticImage {
    pub camera_id: String,
    pub width: u32,
    pub height: u32,
    pub bit_depth: u8,
    /// Linear quantized digital numbers (`0 ..= 2^bit_depth - 1`).
    pub raw_dn: Vec<u16>,
    /// Linear 8-bit scaled image for detector evaluation and preview (`0..=255`).
    pub gray_u8: Vec<u8>,
    /// Per-pixel saturation indicator (`true` when photoelectron count >= full well).
    pub saturated_mask: Vec<bool>,
    /// Per-pixel specular glare fraction in `[0, 1]`.
    pub glare_fraction_map: Vec<f32>,
    /// Per-pixel Circle-of-Confusion diameter in pixels.
    #[serde(default)]
    pub coc_px_map: Vec<f32>,
    /// Ground-truth features projected analytically into the image.
    pub ground_truth_features: Vec<ProjectedFeatureGt>,
    pub metrics: CameraImageMetrics,
}

impl SyntheticImage {
    /// Convert `gray_u8` into an `image::GrayImage`.
    pub fn to_gray_image(&self) -> image::GrayImage {
        image::GrayImage::from_raw(self.width, self.height, self.gray_u8.clone())
            .expect("gray_u8 buffer matches width * height")
    }
}

fn convolve_separable_aniso(
    buf: &[f64],
    w: usize,
    h: usize,
    sigma_x: f64,
    sigma_y: f64,
    kernel_kind: PsfKernelKind,
) -> Vec<f64> {
    if (sigma_x <= 0.05 && sigma_y <= 0.05) || w == 0 || h == 0 {
        return buf.to_vec();
    }

    let tmp = if sigma_x > 0.05 {
        let kx = build_1d_psf_kernel(sigma_x, kernel_kind);
        let rx = ((kx.len() - 1) / 2) as isize;
        let mut t = vec![0.0_f64; w * h];
        t.par_chunks_mut(w).enumerate().for_each(|(y, row)| {
            let src_row = &buf[y * w..(y + 1) * w];
            for (x, out) in row.iter_mut().enumerate() {
                let mut acc = 0.0;
                for (ki, &kv) in kx.iter().enumerate() {
                    let dx = (ki as isize) - rx;
                    let sx = ((x as isize) + dx).clamp(0, (w - 1) as isize) as usize;
                    acc += src_row[sx] * kv;
                }
                *out = acc;
            }
        });
        t
    } else {
        buf.to_vec()
    };

    if sigma_y <= 0.05 {
        return tmp;
    }
    let ky = build_1d_psf_kernel(sigma_y, kernel_kind);
    let ry = ((ky.len() - 1) / 2) as isize;
    let mut out = vec![0.0_f64; w * h];
    out.par_chunks_mut(w).enumerate().for_each(|(y, row)| {
        for (x, cell) in row.iter_mut().enumerate() {
            let mut acc = 0.0;
            for (ki, &kv) in ky.iter().enumerate() {
                let dy = (ki as isize) - ry;
                let sy = ((y as isize) + dy).clamp(0, (h - 1) as isize) as usize;
                acc += tmp[sy * w + x] * kv;
            }
            *cell = acc;
        }
    });
    out
}

/// Dense multi-scale PSF stack convolution supporting anisotropic tilted-sensor defocus & disk MTF.
fn convolve_spatially_varying_psf(
    buf: &[f64],
    sigma_x_map: &[f32],
    sigma_y_map: &[f32],
    w: usize,
    h: usize,
    kernel_kind: PsfKernelKind,
) -> Vec<f64> {
    if buf.is_empty() || sigma_x_map.len() != buf.len() || sigma_y_map.len() != buf.len() {
        return buf.to_vec();
    }
    let mut s_min = f64::INFINITY;
    let mut s_max = 0.0_f64;
    let mut ratio_sum = 0.0_f64;
    let mut ratio_count = 0_usize;
    for (&sx, &sy) in sigma_x_map.iter().zip(sigma_y_map.iter()) {
        let fx = f64::from(sx).max(0.0);
        let fy = f64::from(sy).max(0.0);
        let sm = 0.5 * (fx + fy);
        s_min = s_min.min(sm);
        s_max = s_max.max(sm);
        if fy > 0.05 {
            ratio_sum += (fx / fy).clamp(0.4, 2.5);
            ratio_count += 1;
        }
    }
    if s_max <= 0.05 {
        return buf.to_vec();
    }
    let mean_aniso_ratio = if ratio_count > 0 {
        ratio_sum / (ratio_count as f64)
    } else {
        1.0
    };
    let ratio_x = (2.0 * mean_aniso_ratio / (1.0 + mean_aniso_ratio)).clamp(0.5, 1.8);
    let ratio_y = (2.0 / (1.0 + mean_aniso_ratio)).clamp(0.5, 1.8);

    if (s_max - s_min) < 0.06 {
        let s_mid = 0.5 * (s_min + s_max);
        return convolve_separable_aniso(buf, w, h, s_mid * ratio_x, s_mid * ratio_y, kernel_kind);
    }

    let mut levels = Vec::with_capacity(16);
    levels.push(s_min);
    let mut cur = s_min;
    while cur + 0.04 < s_max && levels.len() < 16 {
        let next = (cur * 1.22).max(cur + 0.16);
        if next >= s_max * 0.96 || levels.len() == 15 {
            levels.push(s_max);
            break;
        }
        levels.push(next);
        cur = next;
    }
    if levels.len() == 1 {
        return convolve_separable_aniso(buf, w, h, s_min * ratio_x, s_min * ratio_y, kernel_kind);
    }

    let level_bufs: Vec<Vec<f64>> = levels
        .iter()
        .map(|&s_lvl| {
            convolve_separable_aniso(buf, w, h, s_lvl * ratio_x, s_lvl * ratio_y, kernel_kind)
        })
        .collect();

    (0..buf.len())
        .into_par_iter()
        .map(|i| {
            let s = (0.5 * (f64::from(sigma_x_map[i]) + f64::from(sigma_y_map[i])))
                .clamp(levels[0], s_max);
            let mut hi = levels.len() - 1;
            for (k, &lvl) in levels.iter().enumerate().skip(1) {
                if s <= lvl {
                    hi = k;
                    break;
                }
            }
            let lo = hi.saturating_sub(1);
            let span = (levels[hi] - levels[lo]).max(1.0e-6);
            let t = ((s - levels[lo]) / span).clamp(0.0, 1.0);
            (1.0 - t) * level_bufs[lo][i] + t * level_bufs[hi][i]
        })
        .collect()
}

/// Synthesize a quantitative linear camera frame for one camera in the scene at `target_pose`.
pub fn render_camera_image(
    scene: &SceneConfig,
    compiled_pattern: &CompiledPattern,
    camera: &CameraSpec,
    target_pose: &Pose3,
    opts: &RenderOptions,
) -> Result<SyntheticImage, CoreError> {
    let resolved = resolve_world_lighting(
        &scene.lighting,
        &scene.rig.world_se3_rig,
        &scene.rig.cameras,
        target_pose,
    );
    render_camera_image_with_resolved(
        scene,
        compiled_pattern,
        camera,
        target_pose,
        opts,
        &resolved.sources,
        &resolved.baffles,
        &[],
    )
}

/// Synthesize a quantitative linear camera frame using explicit resolved sources, baffles, and occluders.
#[allow(clippy::too_many_arguments)]
pub fn render_camera_image_with_resolved(
    scene: &SceneConfig,
    compiled_pattern: &CompiledPattern,
    camera: &CameraSpec,
    target_pose: &Pose3,
    opts: &RenderOptions,
    sources: &[ResolvedSource],
    baffles: &[ResolvedBaffle],
    occluders: &[PreparedOccluder],
) -> Result<SyntheticImage, CoreError> {
    let ambient_w_m2 = scene.lighting.ambient.irradiance_w_m2.value.max(0.0);
    let ambient_nm = scene.lighting.ambient.wavelength_nm;
    let (wl_weighted, power_sum) = sources.iter().fold((0.0, 0.0), |(ws, ps), s| {
        (
            ws + s.wavelength_nm * s.effective_power_w,
            ps + s.effective_power_w,
        )
    });
    let dom_wl_nm = if power_sum > 1.0e-9 {
        wl_weighted / power_sum
    } else {
        ambient_nm
    };
    let photometry = camera.photometry();
    render_target_image(
        scene,
        compiled_pattern,
        camera,
        target_pose,
        opts,
        dom_wl_nm,
        |hit| {
            evaluate_surface_electrons_with_occluders(
                hit.p_world,
                hit.n_world,
                hit.wo_world,
                hit.cos_cam,
                hit.z_cam_m,
                hit.white_fraction,
                sources,
                baffles,
                occluders,
                ambient_w_m2,
                ambient_nm,
                &scene.target.material,
                camera.polarizer,
                |_, _, wl| photometry.electrons_per_unit_radiance_at(hit.pixel, wl),
            )
        },
    )
}

/// Synthesize a camera frame whose target radiance comes from a precomputed
/// [`TargetIlluminationMap`] (bilinear in target coordinates, converted to electrons with the
/// pixel's own view geometry). The scene's ambient light reaches only the background; sources,
/// baffles and occluders are already folded into the map.
pub fn render_camera_image_with_illumination(
    scene: &SceneConfig,
    compiled_pattern: &CompiledPattern,
    camera: &CameraSpec,
    target_pose: &Pose3,
    opts: &RenderOptions,
    map: &TargetIlluminationMap,
) -> Result<SyntheticImage, CoreError> {
    let photometry = camera.photometry();
    render_target_image(
        scene,
        compiled_pattern,
        camera,
        target_pose,
        opts,
        map.dominant_wavelength_nm(),
        |hit| {
            map.surface_electrons(hit.p_local, hit.white_fraction, |wl| {
                photometry.electrons_per_unit_radiance_at(hit.pixel, wl)
            })
        },
    )
}

/// Geometry of one camera ray hitting the target front face.
struct SurfaceHit {
    /// The image point `[u, v]` (px) of the ray.
    pixel: [f64; 2],
    p_world: Point3<f64>,
    /// Hit point in target coordinates (m).
    p_local: [f64; 2],
    n_world: Vector3<f64>,
    /// Unit direction toward the camera (World).
    wo_world: Vector3<f64>,
    cos_cam: f64,
    z_cam_m: f64,
    white_fraction: f64,
}

/// Shared renderer: ray-casts the target, asks `surface` for the electrons of every hit, then
/// applies PSF, noise, quantisation and metrics. `dom_wl_nm` sets the diffraction and background
/// PSF wavelength.
#[allow(clippy::too_many_arguments)]
fn render_target_image<F>(
    scene: &SceneConfig,
    compiled_pattern: &CompiledPattern,
    camera: &CameraSpec,
    target_pose: &Pose3,
    opts: &RenderOptions,
    dom_wl_nm: f64,
    surface: F,
) -> Result<SyntheticImage, CoreError>
where
    F: Fn(&SurfaceHit) -> SurfaceRadianceSample + Sync,
{
    let w = camera.width_px as usize;
    let h = camera.height_px as usize;
    if w == 0 || h == 0 {
        return Err(CoreError::InvalidConfig(
            "camera resolution must be non-zero".into(),
        ));
    }

    let (target_w, target_h) = scene.target_dimensions_m();
    let half_tw = 0.5 * target_w;
    let half_th = 0.5 * target_h;
    let target_iso = target_pose.to_isometry();
    let target_inv = target_iso.inverse();
    let target_origin = target_iso.translation.vector;
    let n_world = (target_iso.rotation * Vector3::new(0.0, 0.0, -1.0)).normalize();

    let world_se3_cam = camera.world_se3_cam(&scene.rig.world_se3_rig);
    let cam_origin = Point3::from(world_se3_cam.translation.vector);

    let ambient_w_m2 = scene.lighting.ambient.irradiance_w_m2.value.max(0.0);
    let ambient_nm = scene.lighting.ambient.wavelength_nm;
    let blur = camera.blur_model()?;
    let diffraction_sigma_px = blur.airy_sigma_px(dom_wl_nm);
    // Background pixels get the blur of the in-focus point on the axis.
    let (bg_sx, bg_sy) = blur
        .point_blur_or_unresolved(&Point3::new(0.0, 0.0, camera.focus_distance_m), dom_wl_nm)
        .kernel_sigmas_px();
    let bg_psf_sigma_x = bg_sx as f32;
    let bg_psf_sigma_y = bg_sy as f32;

    let ss = opts.supersample.clamp(1, 4) as usize;
    let ss_inv = 1.0 / ((ss * ss) as f64);

    // Precompute background electrons for non-target pixels.
    let bg_electrons = {
        let mut bg = 0.0;
        if ambient_w_m2 > 0.0 {
            let l_bg = (ambient_w_m2 * 0.02) / std::f64::consts::PI;
            bg += l_bg
                * camera
                    .photometry()
                    .electrons_per_unit_radiance(1.0, ambient_nm);
        }
        bg
    };

    struct PixelAccum {
        total_e: f64,
        glare_frac: f32,
        hit_target: bool,
        white_frac: f64,
        active_e: f64,
        ambient_e: f64,
        psf_sigma_x_px: f32,
        psf_sigma_y_px: f32,
        detector_sigma_px: f32,
        coc_px: f32,
        parallax_px: f64,
    }

    let pixel_accums: Vec<PixelAccum> = (0..h)
        .into_par_iter()
        .flat_map_iter(|py| {
            let mut row = Vec::with_capacity(w);
            for px in 0..w {
                let mut total_e = 0.0;
                let mut total_spec_e = 0.0;
                let mut total_active_e = 0.0;
                let mut total_amb_e = 0.0;
                let mut total_white = 0.0;
                let mut total_sigma_x = 0.0;
                let mut total_sigma_y = 0.0;
                let mut total_detector_sigma = 0.0;
                let mut total_coc = 0.0;
                let mut total_parallax_px = 0.0;
                let mut hit_count = 0_usize;

                for sy in 0..ss {
                    let v = (py as f64) + ((sy as f64) + 0.5) / (ss as f64) - 0.5;
                    for sx in 0..ss {
                        let u = (px as f64) + ((sx as f64) + 0.5) / (ss as f64) - 0.5;
                        let dir_cam = match camera.unproject_pixel_cam_ray(u, v) {
                            Ok(d) => d,
                            Err(_) => {
                                total_e += bg_electrons;
                                continue;
                            }
                        };
                        let dir_world = (world_se3_cam.rotation * dir_cam).normalize();
                        let denom = dir_world.dot(&n_world);
                        if denom >= -1e-6 {
                            total_e += bg_electrons;
                            continue;
                        }
                        let t = (target_origin - cam_origin.coords).dot(&n_world) / denom;
                        if t <= 1e-4 {
                            total_e += bg_electrons;
                            continue;
                        }
                        let p_world = cam_origin + dir_world * t;
                        let p_local = target_inv.transform_point(&p_world);
                        if p_local.x.abs() > half_tw || p_local.y.abs() > half_th {
                            total_e += bg_electrons;
                            continue;
                        }

                        hit_count += 1;
                        let cos_view = (-dir_world).dot(&n_world).clamp(1.0e-4, 1.0);
                        let theta_view = cos_view.acos();
                        let shift_m =
                            scene.target.material.cover_parallax_shift_um(theta_view) * 1.0e-6;
                        let p_local_pattern = if opts.apply_cover_parallax && shift_m > 1.0e-9 {
                            let d_tan = dir_world - dir_world.dot(&n_world) * n_world;
                            let d_tan_norm = d_tan.norm();
                            if d_tan_norm > 1.0e-9 {
                                let p_pigment_world = p_world - (shift_m / d_tan_norm) * d_tan;
                                target_inv.transform_point(&p_pigment_world)
                            } else {
                                p_local
                            }
                        } else {
                            p_local
                        };

                        let white_frac = compiled_pattern
                            .sample_white_fraction(p_local_pattern.x, p_local_pattern.y);
                        total_white += white_frac;

                        let p_cam_z = (dir_cam.z * t).max(1e-3);
                        let point_blur =
                            blur.point_blur_or_unresolved(&Point3::from(dir_cam * t), dom_wl_nm);
                        let (ps_x, ps_y) = point_blur.kernel_sigmas_px();
                        total_sigma_x += ps_x;
                        total_sigma_y += ps_y;
                        total_detector_sigma += point_blur.sigma_px();
                        total_coc += point_blur.coc_px;
                        total_parallax_px += shift_m * camera.fx / p_cam_z;

                        let cos_cam = dir_cam.z.clamp(0.0, 1.0);
                        let wo_world = -dir_world;
                        let rad = surface(&SurfaceHit {
                            pixel: [u, v],
                            p_world,
                            p_local: [p_local.x, p_local.y],
                            n_world,
                            wo_world,
                            cos_cam,
                            z_cam_m: p_cam_z,
                            white_fraction: white_frac,
                        });

                        let act = rad.active_diffuse_e + rad.active_specular_e;
                        total_active_e += act;
                        total_spec_e += rad.active_specular_e;
                        total_amb_e += rad.ambient_e;
                        total_e += act + rad.ambient_e;
                    }
                }

                let mean_e = total_e * ss_inv;
                let mean_spec = total_spec_e * ss_inv;
                let glare_frac = if mean_e > 1e-6 {
                    (mean_spec / mean_e).clamp(0.0, 1.0) as f32
                } else {
                    0.0
                };
                let hit_target = hit_count > 0;
                row.push(PixelAccum {
                    total_e: mean_e,
                    glare_frac,
                    hit_target,
                    white_frac: if hit_count > 0 {
                        total_white / (hit_count as f64)
                    } else {
                        0.0
                    },
                    active_e: total_active_e * ss_inv,
                    ambient_e: total_amb_e * ss_inv,
                    psf_sigma_x_px: if hit_count > 0 {
                        (total_sigma_x / (hit_count as f64)) as f32
                    } else {
                        bg_psf_sigma_x
                    },
                    psf_sigma_y_px: if hit_count > 0 {
                        (total_sigma_y / (hit_count as f64)) as f32
                    } else {
                        bg_psf_sigma_y
                    },
                    detector_sigma_px: if hit_count > 0 {
                        (total_detector_sigma / (hit_count as f64)) as f32
                    } else {
                        0.0
                    },
                    coc_px: if hit_count > 0 {
                        (total_coc / (hit_count as f64)) as f32
                    } else {
                        0.0
                    },
                    parallax_px: if hit_count > 0 {
                        total_parallax_px / (hit_count as f64)
                    } else {
                        0.0
                    },
                });
            }
            row
        })
        .collect();

    let raw_e: Vec<f64> = pixel_accums.iter().map(|p| p.total_e).collect();
    let sigma_x_map: Vec<f32> = pixel_accums.iter().map(|p| p.psf_sigma_x_px).collect();
    let sigma_y_map: Vec<f32> = pixel_accums.iter().map(|p| p.psf_sigma_y_px).collect();
    let blurred_e = if opts.apply_psf {
        convolve_spatially_varying_psf(
            &raw_e,
            &sigma_x_map,
            &sigma_y_map,
            w,
            h,
            camera.dof_model.psf_kernel,
        )
    } else {
        raw_e
    };

    let chain = camera.readout();
    let exposure_s = camera.exposure_ms.max(0.0) * 1e-3;
    let gain = chain.gain_dn_per_e;

    let mut rng = StdRng::seed_from_u64(opts.seed);
    let mut raw_dn = Vec::with_capacity(w * h);
    let mut gray_u8 = Vec::with_capacity(w * h);
    let mut saturated_mask = Vec::with_capacity(w * h);
    let mut glare_fraction_map = Vec::with_capacity(w * h);
    let mut coc_px_map = Vec::with_capacity(w * h);

    let mut white_dns = Vec::new();
    let mut black_dns = Vec::new();
    let mut white_active_sum = 0.0;
    let mut white_ambient_sum = 0.0;
    let mut target_glare_vals = Vec::new();
    let mut target_pixels = 0_usize;
    let mut saturated_target_pixels = 0_usize;
    let mut white_e_sum = 0.0;
    let mut target_sigma_sum = 0.0;
    let mut max_psf_sigma_px = 0.0_f64;
    let mut target_parallax_sum = 0.0;
    let mut target_coc_sum = 0.0;
    let mut max_coc_px = 0.0_f64;
    let mut in_focus_target_pixels = 0_usize;
    let coc_crit_px = camera.dof_model.coc_criterion_px.max(0.1);

    for (i, acc) in pixel_accums.iter().enumerate() {
        let sample = readout_pixel_emva1288(blurred_e[i], camera, opts.add_noise, &mut rng);
        let is_sat = sample.saturated;
        let e_clamped = sample.clamped_e;
        let dn_f = sample.dn_f;
        let dn = sample.raw_dn;
        let u8_val = sample.gray_u8;

        raw_dn.push(dn);
        gray_u8.push(u8_val);
        saturated_mask.push(is_sat);
        glare_fraction_map.push(acc.glare_frac);
        coc_px_map.push(if acc.hit_target { acc.coc_px } else { 0.0 });

        if acc.hit_target {
            target_pixels += 1;
            let psf_s = f64::from(acc.detector_sigma_px);
            target_sigma_sum += psf_s;
            max_psf_sigma_px = max_psf_sigma_px.max(psf_s);
            let coc_v = f64::from(acc.coc_px);
            target_coc_sum += coc_v;
            max_coc_px = max_coc_px.max(coc_v);
            if coc_v <= coc_crit_px {
                in_focus_target_pixels += 1;
            }
            target_parallax_sum += acc.parallax_px;
            if is_sat {
                saturated_target_pixels += 1;
            }
            target_glare_vals.push(f64::from(acc.glare_frac));
            let net_dn = (dn_f - camera.black_level_dn).max(0.0);
            if acc.white_frac >= 0.9 {
                white_dns.push(net_dn);
                white_active_sum += acc.active_e;
                white_ambient_sum += acc.ambient_e;
                white_e_sum += e_clamped;
            } else if acc.white_frac <= 0.1 {
                black_dns.push(net_dn);
            }
        }
    }

    // Independent ground truth projection
    let mut gt_features = Vec::new();
    for feat in compiled_pattern.ground_truth_features() {
        let p_world = target_iso.transform_point(&Point3::from(feat.position_target_m));
        let to_cam = cam_origin.coords - p_world.coords;
        if to_cam.dot(&n_world) <= 0.0 {
            continue;
        }
        if let Some([u, v]) =
            camera.project_world([p_world.x, p_world.y, p_world.z], &scene.rig.world_se3_rig)
            && u >= 2.0
            && u <= (w as f64 - 2.0)
            && v >= 2.0
            && v <= (h as f64 - 2.0)
        {
            gt_features.push(ProjectedFeatureGt {
                id: feat.id.clone(),
                numeric_id: feat.numeric_id,
                grid_coord: feat.grid_coord,
                position_target_m: feat.position_target_m,
                pixel_uv: [u, v],
            });
        }
    }

    let white_mean_dn = if white_dns.is_empty() {
        0.0
    } else {
        white_dns.iter().sum::<f64>() / (white_dns.len() as f64)
    };
    let black_mean_dn = if black_dns.is_empty() {
        0.0
    } else {
        black_dns.iter().sum::<f64>() / (black_dns.len() as f64)
    };
    let usable_signal_dn = (white_mean_dn - black_mean_dn).max(0.0);
    let michelson_contrast = if white_mean_dn + black_mean_dn > 1e-6 {
        (white_mean_dn - black_mean_dn) / (white_mean_dn + black_mean_dn)
    } else {
        0.0
    };
    let weber_contrast = if black_mean_dn > 1e-6 {
        (white_mean_dn - black_mean_dn) / black_mean_dn
    } else if white_mean_dn > 1e-6 {
        white_mean_dn
    } else {
        0.0
    };

    let mean_white_e = if white_dns.is_empty() {
        0.0
    } else {
        white_e_sum / (white_dns.len() as f64)
    };
    // The white signal's SNR by EMVA 1288 (etendue-radiometry): the dark electrons the readout
    // added are noise, not signal, and the quantisation counts.
    let dark_e = readout(0.0, exposure_s, &chain).dark_e;
    let snr_white = readout((mean_white_e - dark_e).max(0.0), exposure_s, &chain).snr;

    let (mean_glare_fraction, p95_glare_fraction) = if target_glare_vals.is_empty() {
        (0.0, 0.0)
    } else {
        let mean_g = target_glare_vals.iter().sum::<f64>() / (target_glare_vals.len() as f64);
        target_glare_vals.sort_by(|a, b| a.total_cmp(b));
        let idx95 = ((target_glare_vals.len() - 1) as f64 * 0.95).round() as usize;
        (mean_g, target_glare_vals[idx95])
    };

    let saturated_fraction = if target_pixels > 0 {
        (saturated_target_pixels as f64) / (target_pixels as f64)
    } else {
        0.0
    };

    let active_to_ambient_ratio = if white_ambient_sum > 1e-9 {
        white_active_sum / white_ambient_sum
    } else if white_active_sum > 0.0 {
        1.0e6
    } else {
        0.0
    };

    let target_coverage_fraction = (target_pixels as f64) / ((w * h) as f64);
    let mean_psf_sigma_px = if target_pixels > 0 {
        target_sigma_sum / (target_pixels as f64)
    } else {
        0.5 * f64::from(bg_psf_sigma_x + bg_psf_sigma_y)
    };
    let mean_coc_px = if target_pixels > 0 {
        target_coc_sum / (target_pixels as f64)
    } else {
        0.0
    };
    let in_focus_fraction = if target_pixels > 0 {
        (in_focus_target_pixels as f64) / (target_pixels as f64)
    } else {
        1.0
    };
    let mean_cover_parallax_px = if target_pixels > 0 {
        target_parallax_sum / (target_pixels as f64)
    } else {
        0.0
    };
    let visible_gt_features = gt_features.len();
    let crlb_proxy_px = if usable_signal_dn > 1.0 && visible_gt_features > 0 {
        let mid_e = 0.5 * (mean_white_e + (black_mean_dn / gain));
        let sigma_dn = readout(mid_e, 0.0, &chain).variance_dn2.sqrt();
        let edge_w = (2.0 * mean_psf_sigma_px.max(camera.psf_sigma_px.value)).max(1.0);
        (sigma_dn * edge_w) / (usable_signal_dn * (visible_gt_features as f64).sqrt())
    } else {
        10.0
    };

    Ok(SyntheticImage {
        camera_id: camera.id.clone(),
        width: camera.width_px,
        height: camera.height_px,
        bit_depth: camera.bit_depth,
        raw_dn,
        gray_u8,
        saturated_mask,
        glare_fraction_map,
        coc_px_map,
        ground_truth_features: gt_features,
        metrics: CameraImageMetrics {
            camera_id: camera.id.clone(),
            white_mean_dn,
            black_mean_dn,
            michelson_contrast,
            weber_contrast,
            usable_signal_dn,
            snr_white,
            mean_glare_fraction,
            p95_glare_fraction,
            saturated_fraction,
            active_to_ambient_ratio,
            target_coverage_fraction,
            visible_gt_features,
            crlb_proxy_px,
            mean_psf_sigma_px,
            max_psf_sigma_px,
            diffraction_sigma_px,
            mean_cover_parallax_px,
            mean_coc_px,
            max_coc_px,
            in_focus_fraction,
        },
    })
}
