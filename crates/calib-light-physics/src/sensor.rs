use rand::{Rng, RngExt};

use crate::camera::{CameraSpec, PsfKernelKind};

/// Output of single-pixel EMVA 1288 sensor readout.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorReadoutSample {
    /// Linear quantized digital number (`0 ..= 2^bit_depth - 1`).
    pub raw_dn: u16,
    /// Linear 8-bit scaled pixel value (`0..=255`).
    pub gray_u8: u8,
    /// `true` when noisy electron count reached or exceeded full-well capacity.
    pub saturated: bool,
    /// Electron count clamped to `[0, full_well_e]`.
    pub clamped_e: f64,
    /// Continuous digital number before integer rounding, clamped to `[0, max_dn]`.
    pub dn_f: f64,
}

/// Draw one sample from `N(0, 1)` via Box-Muller transform.
#[inline]
pub fn sample_standard_normal<R: Rng + ?Sized>(rng: &mut R) -> f64 {
    let u1: f64 = rng.random::<f64>().clamp(1e-12, 1.0 - 1e-12);
    let u2: f64 = rng.random::<f64>();
    (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
}

/// Draw one Poisson sample with mean `lambda` (exact Knuth algorithm for `lambda < 30`, Gaussian approximation above).
#[inline]
pub fn sample_poisson<R: Rng + ?Sized>(rng: &mut R, lambda: f64) -> f64 {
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

/// Convert expected signal photo-electrons `signal_e` through dark current, Poisson shot noise,
/// Gaussian read noise, full-well clipping, system gain, black level, and ADC quantization.
#[inline]
pub fn readout_pixel_emva1288<R: Rng + ?Sized>(
    signal_e: f64,
    camera: &CameraSpec,
    add_noise: bool,
    rng: &mut R,
) -> SensorReadoutSample {
    let dark_e = camera.dark_current_e_s.value.max(0.0) * (camera.exposure_ms.max(0.0) * 1e-3);
    let full_well = camera.full_well_e.value.max(1.0);
    let read_noise = camera.read_noise_e.value.max(0.0);
    let gain = camera.gain_dn_per_e.value.max(1e-9);
    let max_dn_f = f64::from(camera.max_dn());

    let mu_e = (signal_e + dark_e).max(0.0);
    let e_noisy = if add_noise {
        sample_poisson(rng, mu_e) + read_noise * sample_standard_normal(rng)
    } else {
        mu_e
    };
    let saturated = e_noisy >= full_well;
    let clamped_e = e_noisy.clamp(0.0, full_well);
    let dn_f = (clamped_e * gain + camera.black_level_dn).clamp(0.0, max_dn_f);
    let raw_dn = dn_f.round() as u16;
    let gray_u8 = ((dn_f / max_dn_f) * 255.0).round().clamp(0.0, 255.0) as u8;

    SensorReadoutSample {
        raw_dn,
        gray_u8,
        saturated,
        clamped_e,
        dn_f,
    }
}

/// Build a normalized 1D separable PSF kernel (`Gaussian` or super-Gaussian `PillboxDisk`).
pub fn build_1d_psf_kernel(sigma: f64, kernel_kind: PsfKernelKind) -> Vec<f64> {
    let radius = match kernel_kind {
        PsfKernelKind::Gaussian => (sigma * 3.0).ceil() as isize,
        PsfKernelKind::PillboxDisk => (sigma * 2.4).ceil() as isize,
    }
    .max(1);
    let mut kernel = Vec::with_capacity((2 * radius + 1) as usize);
    let mut ksum = 0.0;
    for k in -radius..=radius {
        let kf = k as f64;
        let v = match kernel_kind {
            PsfKernelKind::Gaussian => (-0.5 * (kf / sigma).powi(2)).exp(),
            // Super-Gaussian flat-top approximation to geometric defocus disk MTF.
            PsfKernelKind::PillboxDisk => (-0.5 * (kf.abs() / (1.20 * sigma)).powi(4)).exp(),
        };
        kernel.push(v);
        ksum += v;
    }
    if ksum > 0.0 {
        for v in &mut kernel {
            *v /= ksum;
        }
    }
    kernel
}

/// Single-threaded, `wasm32`-compatible separable anisotropic optical PSF convolution.
pub fn convolve_separable_aniso_serial(
    buf: &[f64],
    w: usize,
    h: usize,
    sigma_x: f64,
    sigma_y: f64,
    kernel_kind: PsfKernelKind,
) -> Vec<f64> {
    if (sigma_x <= 0.05 && sigma_y <= 0.05) || w == 0 || h == 0 || buf.len() != w * h {
        return buf.to_vec();
    }

    let tmp = if sigma_x > 0.05 {
        let kx = build_1d_psf_kernel(sigma_x, kernel_kind);
        let rx = ((kx.len() - 1) / 2) as isize;
        let mut t = vec![0.0_f64; w * h];
        for y in 0..h {
            let src_row = &buf[y * w..(y + 1) * w];
            let dst_row = &mut t[y * w..(y + 1) * w];
            for (x, out) in dst_row.iter_mut().enumerate() {
                let mut acc = 0.0;
                for (ki, &kv) in kx.iter().enumerate() {
                    let dx = (ki as isize) - rx;
                    let sx = ((x as isize) + dx).clamp(0, (w - 1) as isize) as usize;
                    acc += src_row[sx] * kv;
                }
                *out = acc;
            }
        }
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
    for y in 0..h {
        let row = &mut out[y * w..(y + 1) * w];
        for (x, cell) in row.iter_mut().enumerate() {
            let mut acc = 0.0;
            for (ki, &kv) in ky.iter().enumerate() {
                let dy = (ki as isize) - ry;
                let sy = ((y as isize) + dy).clamp(0, (h - 1) as isize) as usize;
                acc += tmp[sy * w + x] * kv;
            }
            *cell = acc;
        }
    }
    out
}
