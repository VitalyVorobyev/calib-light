use nalgebra::{Point3, Vector3};
use rand::rngs::StdRng;
use rand::{RngExt, SeedableRng};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use crate::camera::CameraSpec;
use crate::error::CoreError;
use crate::geometry::Pose3;
use crate::pattern::CompiledPattern;
use crate::radiometry::evaluate_surface_electrons;
use crate::scene::SceneConfig;
use crate::source::resolve_world_sources;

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
}

impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            supersample: 2,
            add_noise: true,
            seed: 42,
            apply_psf: true,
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

fn convolve_separable_gaussian(buf: &[f64], w: usize, h: usize, sigma: f64) -> Vec<f64> {
    if sigma <= 0.05 || w == 0 || h == 0 {
        return buf.to_vec();
    }
    let radius = (sigma * 3.0).ceil() as isize;
    let mut kernel = Vec::with_capacity((2 * radius + 1) as usize);
    let mut ksum = 0.0;
    for k in -radius..=radius {
        let v = (-0.5 * ((k as f64) / sigma).powi(2)).exp();
        kernel.push(v);
        ksum += v;
    }
    for v in &mut kernel {
        *v /= ksum;
    }

    let mut tmp = vec![0.0_f64; w * h];
    tmp.par_chunks_mut(w).enumerate().for_each(|(y, row)| {
        let src_row = &buf[y * w..(y + 1) * w];
        for (x, out) in row.iter_mut().enumerate() {
            let mut acc = 0.0;
            for (ki, &kv) in kernel.iter().enumerate() {
                let dx = (ki as isize) - radius;
                let sx = ((x as isize) + dx).clamp(0, (w - 1) as isize) as usize;
                acc += src_row[sx] * kv;
            }
            *out = acc;
        }
    });

    let mut out = vec![0.0_f64; w * h];
    out.par_chunks_mut(w).enumerate().for_each(|(y, row)| {
        for (x, cell) in row.iter_mut().enumerate() {
            let mut acc = 0.0;
            for (ki, &kv) in kernel.iter().enumerate() {
                let dy = (ki as isize) - radius;
                let sy = ((y as isize) + dy).clamp(0, (h - 1) as isize) as usize;
                acc += tmp[sy * w + x] * kv;
            }
            *cell = acc;
        }
    });
    out
}

fn sample_standard_normal(rng: &mut StdRng) -> f64 {
    let u1: f64 = rng.random::<f64>().clamp(1e-12, 1.0 - 1e-12);
    let u2: f64 = rng.random::<f64>();
    (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
}

fn sample_poisson(rng: &mut StdRng, lambda: f64) -> f64 {
    if lambda <= 0.0 {
        return 0.0;
    }
    if lambda < 30.0 {
        let l = (-lambda).exp();
        let mut k = 0_u32;
        let mut p = 1.0;
        loop {
            k += 1;
            p *= rng.random::<f64>();
            if p <= l {
                return (k - 1) as f64;
            }
        }
    } else {
        (lambda + lambda.sqrt() * sample_standard_normal(rng))
            .round()
            .max(0.0)
    }
}

/// Synthesize a quantitative linear camera frame for one camera in the scene at `target_pose`.
pub fn render_camera_image(
    scene: &SceneConfig,
    compiled_pattern: &CompiledPattern,
    camera: &CameraSpec,
    target_pose: &Pose3,
    opts: &RenderOptions,
) -> Result<SyntheticImage, CoreError> {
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

    let world_se3_cam = camera.world_se3_cam(&scene.rig.rig_se3_world);
    let cam_origin = Point3::from(world_se3_cam.translation.vector);

    let sources = resolve_world_sources(
        &scene.lighting,
        &scene.rig.rig_se3_world,
        &scene.rig.cameras,
        target_pose,
    );
    let ambient_w_m2 = scene.lighting.ambient.irradiance_w_m2.value.max(0.0);
    let ambient_nm = scene.lighting.ambient.wavelength_nm;

    let ss = opts.supersample.clamp(1, 4) as usize;
    let ss_inv = 1.0 / ((ss * ss) as f64);

    // Precompute background electrons for non-target pixels.
    let bg_electrons = {
        let mut bg = 0.0;
        if ambient_w_m2 > 0.0 {
            let l_bg = (ambient_w_m2 * 0.02) / std::f64::consts::PI;
            bg += l_bg * camera.electrons_per_unit_radiance(1.0, 0.5, ambient_nm);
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
                        let white_frac =
                            compiled_pattern.sample_white_fraction(p_local.x, p_local.y);
                        total_white += white_frac;

                        let p_cam_z = (dir_cam.z * t).max(1e-3);
                        let cos_cam = dir_cam.z.clamp(0.0, 1.0);
                        let wo_world = -dir_world;
                        let rad = evaluate_surface_electrons(
                            p_world,
                            n_world,
                            wo_world,
                            cos_cam,
                            p_cam_z,
                            white_frac,
                            &sources,
                            ambient_w_m2,
                            ambient_nm,
                            &scene.target.material,
                            camera.polarizer,
                            |c, z, wl| camera.electrons_per_unit_radiance(c, z, wl),
                        );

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
                });
            }
            row
        })
        .collect();

    let raw_e: Vec<f64> = pixel_accums.iter().map(|p| p.total_e).collect();
    let blurred_e = if opts.apply_psf {
        convolve_separable_gaussian(&raw_e, w, h, camera.psf_sigma_px.value)
    } else {
        raw_e
    };

    let dark_e = camera.dark_current_e_s.value.max(0.0) * (camera.exposure_ms.max(0.0) * 1e-3);
    let full_well = camera.full_well_e.value.max(1.0);
    let read_noise = camera.read_noise_e.value.max(0.0);
    let gain = camera.gain_dn_per_e.value.max(1e-9);
    let max_dn = camera.max_dn();
    let max_dn_f = f64::from(max_dn);

    let mut rng = StdRng::seed_from_u64(opts.seed);
    let mut raw_dn = Vec::with_capacity(w * h);
    let mut gray_u8 = Vec::with_capacity(w * h);
    let mut saturated_mask = Vec::with_capacity(w * h);
    let mut glare_fraction_map = Vec::with_capacity(w * h);

    let mut white_dns = Vec::new();
    let mut black_dns = Vec::new();
    let mut white_active_sum = 0.0;
    let mut white_ambient_sum = 0.0;
    let mut target_glare_vals = Vec::new();
    let mut target_pixels = 0_usize;
    let mut saturated_target_pixels = 0_usize;
    let mut white_e_sum = 0.0;

    for (i, acc) in pixel_accums.iter().enumerate() {
        let mu_e = (blurred_e[i] + dark_e).max(0.0);
        let e_noisy = if opts.add_noise {
            sample_poisson(&mut rng, mu_e) + read_noise * sample_standard_normal(&mut rng)
        } else {
            mu_e
        };
        let is_sat = e_noisy >= full_well;
        let e_clamped = e_noisy.clamp(0.0, full_well);
        let dn_f = (e_clamped * gain + camera.black_level_dn).clamp(0.0, max_dn_f);
        let dn = dn_f.round() as u16;
        let u8_val = ((dn_f / max_dn_f) * 255.0).round().clamp(0.0, 255.0) as u8;

        raw_dn.push(dn);
        gray_u8.push(u8_val);
        saturated_mask.push(is_sat);
        glare_fraction_map.push(acc.glare_frac);

        if acc.hit_target {
            target_pixels += 1;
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
            camera.project_world([p_world.x, p_world.y, p_world.z], &scene.rig.rig_se3_world)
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
    let noise_white_e = (mean_white_e + read_noise * read_noise).sqrt();
    let snr_white = if noise_white_e > 1e-9 {
        mean_white_e / noise_white_e
    } else {
        0.0
    };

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
    let visible_gt_features = gt_features.len();
    let crlb_proxy_px = if usable_signal_dn > 1.0 && visible_gt_features > 0 {
        let mid_e = 0.5 * (mean_white_e + (black_mean_dn / gain));
        let sigma_dn = gain * (mid_e + read_noise * read_noise).sqrt();
        let edge_w = (2.0 * camera.psf_sigma_px.value).max(1.0);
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
        },
    })
}
