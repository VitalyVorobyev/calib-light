use etendue_radiometry::{Readout, readout};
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

impl CameraSpec {
    /// The camera's readout chain as `etendue-radiometry` takes it (gain, black level, bit depth
    /// held to 8 … 16, full well, read noise, dark current), the sensor's numbers held to their
    /// physical ranges.
    pub fn readout(&self) -> Readout {
        Readout::new(
            self.gain_dn_per_e.value.max(1e-9),
            self.black_level_dn,
            u32::from(self.bit_depth.clamp(8, 16)),
            self.full_well_e.value.max(1.0),
            self.read_noise_e.value.max(0.0),
            self.dark_current_e_s.value.max(0.0),
        )
    }
}

/// Convert expected signal photo-electrons `signal_e` through dark current, Poisson shot noise,
/// Gaussian read noise, full-well clipping, system gain, black level, and ADC quantization.
///
/// The arithmetic is `etendue-radiometry`'s readout (EMVA 1288's linear model: the dark
/// electrons, the mean DN held to the ADC, one exposure's digitisation); the noise draws stay
/// here, as the leaf leaves them to the caller.
#[inline]
pub fn readout_pixel_emva1288<R: Rng + ?Sized>(
    signal_e: f64,
    camera: &CameraSpec,
    add_noise: bool,
    rng: &mut R,
) -> SensorReadoutSample {
    let chain = camera.readout();
    let exposure_s = camera.exposure_ms.max(0.0) * 1e-3;
    let dark_e = readout(signal_e, exposure_s, &chain).dark_e;
    let mu_e = (signal_e + dark_e).max(0.0);
    let e_noisy = if add_noise {
        sample_poisson(rng, mu_e) + chain.read_noise_e * sample_standard_normal(rng)
    } else {
        mu_e
    };
    let saturated = e_noisy >= chain.full_well_e;
    let clamped_e = e_noisy.clamp(0.0, chain.full_well_e);
    // The continuous level of the clamped electrons (no dark: they are already in them).
    let dn_f = readout(clamped_e, 0.0, &chain).mean_dn;
    let raw_dn = chain.digitise(e_noisy);
    let max_dn_f = chain.max_dn();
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

/// Blur widths at or below this many pixels skip their convolution pass (identity pass).
const PSF_MIN_SIGMA_PX: f64 = 0.05;

/// Single-threaded, `wasm32`-compatible separable anisotropic optical PSF convolution.
///
/// Computes `out = K_y * (K_x * buf)` on a row-major `w x h` image (`buf[y * w + x]`, any
/// linear unit, typically photo-electrons) with the normalized 1D kernels of
/// [`build_1d_psf_kernel`] (`sigma_x`, `sigma_y` in pixels):
///
/// ```text
/// t[y, x]   = sum_k kx[k] * buf[y, clamp(x + k - rx, 0, w - 1)]
/// out[y, x] = sum_k ky[k] * t[clamp(y + k - ry, 0, h - 1), x]
/// ```
///
/// Both passes clamp at the border (edge replication). The kernels sum to one, so a constant
/// image is preserved, and the image sum is conserved up to rounding for content farther than
/// the kernel radius from the border (near it, the replicated edge pixels gain weight).
///
/// A pass whose `sigma <= 0.05` px is skipped. If both are skipped, if `w` or `h` is zero, or
/// if `buf.len() != w * h` (including a `w * h` that overflows), the input is returned
/// unchanged (copied). Images smaller than the kernel are valid: the clamped taps repeat the
/// edge pixels. [`convolve_separable_aniso_banded`] is the multi-threaded, bit-identical form.
pub fn convolve_separable_aniso_serial(
    buf: &[f64],
    w: usize,
    h: usize,
    sigma_x: f64,
    sigma_y: f64,
    kernel_kind: PsfKernelKind,
) -> Vec<f64> {
    convolve_separable_aniso_banded(buf, w, h, sigma_x, sigma_y, kernel_kind, 1)
}

/// [`convolve_separable_aniso_serial`] with each pass split into contiguous row bands that run
/// on up to `workers` scoped `std` threads.
///
/// Every output pixel is the same sum, over the same taps in the same order, as in the serial
/// function, so the result is **bit-identical** to [`convolve_separable_aniso_serial`] for any
/// `workers` (the band split only decides which thread writes which rows). `workers` is clamped
/// to `1..=h` (`0` means one); with one worker, and always on `wasm32` (no threads), no thread
/// is spawned and this is exactly the serial function. The calling thread works on bands too,
/// and if the OS refuses a thread the remaining ones take its bands. Edge cases and the
/// identity fallbacks are those of the serial function. Allocation: the intermediate and
/// output images (`2 * w * h` values) and the two kernels, nothing per pixel.
#[allow(clippy::too_many_arguments)]
pub fn convolve_separable_aniso_banded(
    buf: &[f64],
    w: usize,
    h: usize,
    sigma_x: f64,
    sigma_y: f64,
    kernel_kind: PsfKernelKind,
    workers: usize,
) -> Vec<f64> {
    let blur_x = sigma_x > PSF_MIN_SIGMA_PX;
    let blur_y = sigma_y > PSF_MIN_SIGMA_PX;
    if (!blur_x && !blur_y) || w == 0 || h == 0 || w.checked_mul(h) != Some(buf.len()) {
        return buf.to_vec();
    }

    let tmp = if blur_x {
        let kx = build_1d_psf_kernel(sigma_x, kernel_kind);
        let mut t = vec![0.0_f64; w * h];
        for_each_row_band(&mut t, w, workers, |y0, band| {
            psf_pass_x(&buf[y0 * w..y0 * w + band.len()], w, &kx, band);
        });
        t
    } else {
        buf.to_vec()
    };

    if !blur_y {
        return tmp;
    }
    let ky = build_1d_psf_kernel(sigma_y, kernel_kind);
    let mut out = vec![0.0_f64; w * h];
    for_each_row_band(&mut out, w, workers, |y0, band| {
        psf_pass_y(&tmp, w, h, &ky, y0, band);
    });
    out
}

/// Horizontal pass over whole rows: `dst` and `src` hold the same rows (`w` values each).
fn psf_pass_x(src: &[f64], w: usize, kx: &[f64], dst: &mut [f64]) {
    let rx = ((kx.len() - 1) / 2) as isize;
    for (src_row, dst_row) in src.chunks_exact(w).zip(dst.chunks_exact_mut(w)) {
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
}

/// Vertical pass for the rows `y0..` of `dst` (whole rows) from the full `w x h` image `src`.
fn psf_pass_y(src: &[f64], w: usize, h: usize, ky: &[f64], y0: usize, dst: &mut [f64]) {
    let ry = ((ky.len() - 1) / 2) as isize;
    for (dy, row) in dst.chunks_exact_mut(w).enumerate() {
        let y = y0 + dy;
        for (x, cell) in row.iter_mut().enumerate() {
            let mut acc = 0.0;
            for (ki, &kv) in ky.iter().enumerate() {
                let dy = (ki as isize) - ry;
                let sy = ((y as isize) + dy).clamp(0, (h - 1) as isize) as usize;
                acc += src[sy * w + x] * kv;
            }
            *cell = acc;
        }
    }
}

/// Run `pass(y0, band)` over contiguous bands of whole rows of `dst` (row width `w`, `w > 0`):
/// `ceil(h / workers)` rows per band, the bands drawn from a shared queue by the calling thread
/// and up to `workers - 1` scoped threads; inline for one worker and on `wasm32`. If a thread
/// cannot be spawned the others (at least the calling thread) drain the queue, so every band is
/// computed exactly once either way.
fn for_each_row_band<F>(dst: &mut [f64], w: usize, workers: usize, pass: F)
where
    F: Fn(usize, &mut [f64]) + Sync,
{
    #[cfg(not(target_arch = "wasm32"))]
    {
        let h = dst.len() / w;
        let workers = workers.clamp(1, h.max(1));
        if workers > 1 {
            let rows_per = h.div_ceil(workers);
            let queue = std::sync::Mutex::new(dst.chunks_mut(rows_per * w).enumerate());
            let drain = || {
                loop {
                    let next = queue.lock().unwrap_or_else(|e| e.into_inner()).next();
                    let Some((k, band)) = next else { break };
                    pass(k * rows_per, band);
                }
            };
            std::thread::scope(|scope| {
                for _ in 1..workers {
                    if std::thread::Builder::new()
                        .spawn_scoped(scope, drain)
                        .is_err()
                    {
                        break;
                    }
                }
                drain();
            });
            return;
        }
    }
    #[cfg(target_arch = "wasm32")]
    let _ = (w, workers);
    pass(0, dst);
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The serial convolution as it was before the row-pass refactor, kept verbatim as the
    /// bit-exactness oracle.
    fn legacy_serial(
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

    /// Deterministic pseudo-random image in `[0, 3e4)` (splitmix64).
    fn noise_image(w: usize, h: usize, seed: u64) -> Vec<f64> {
        let mut state = seed;
        (0..w * h)
            .map(|_| {
                state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
                let mut z = state;
                z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
                z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
                z ^= z >> 31;
                (z >> 11) as f64 / (1_u64 << 53) as f64 * 3.0e4
            })
            .collect()
    }

    fn bits(v: &[f64]) -> Vec<u64> {
        v.iter().map(|x| x.to_bits()).collect()
    }

    const KINDS: [PsfKernelKind; 2] = [PsfKernelKind::Gaussian, PsfKernelKind::PillboxDisk];
    /// Isotropic, anisotropic, x-only, y-only, below-threshold (identity) and exactly-at-threshold.
    const SIGMAS: [(f64, f64); 7] = [
        (1.3, 1.3),
        (2.7, 0.8),
        (0.0, 1.9),
        (1.1, 0.0),
        (0.04, 0.03),
        (0.05, 0.05),
        (0.051, 6.0),
    ];

    #[test]
    fn serial_refactor_is_bit_identical_to_the_legacy_loop() {
        let (w, h) = (53, 37);
        let buf = noise_image(w, h, 7);
        for kind in KINDS {
            for (sx, sy) in SIGMAS {
                assert_eq!(
                    bits(&convolve_separable_aniso_serial(&buf, w, h, sx, sy, kind)),
                    bits(&legacy_serial(&buf, w, h, sx, sy, kind)),
                    "{kind:?} sigma ({sx}, {sy})"
                );
            }
        }
    }

    #[test]
    fn banded_is_bit_identical_to_serial_for_any_worker_count() {
        let (w, h) = (97, 61);
        let buf = noise_image(w, h, 41);
        for kind in KINDS {
            for (sx, sy) in SIGMAS {
                let serial = bits(&convolve_separable_aniso_serial(&buf, w, h, sx, sy, kind));
                for workers in [0, 1, 2, 3, 4, 7, 8, 16, 30, 60, 61, 62, 200] {
                    let banded = convolve_separable_aniso_banded(&buf, w, h, sx, sy, kind, workers);
                    assert_eq!(
                        bits(&banded),
                        serial,
                        "{kind:?} sigma ({sx}, {sy}), {workers} workers"
                    );
                }
            }
        }
    }

    #[test]
    fn image_smaller_than_the_kernel_is_clamped_and_banded_identically() {
        for (w, h) in [(3, 2), (1, 5), (4, 1), (1, 1)] {
            let buf = noise_image(w, h, 3);
            let (lo, hi) = buf
                .iter()
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), &v| {
                    (a.min(v), b.max(v))
                });
            for kind in KINDS {
                // 3-sigma Gaussian radius 18 px, far wider than the image.
                let serial = convolve_separable_aniso_serial(&buf, w, h, 6.0, 4.5, kind);
                assert_eq!(serial.len(), w * h);
                // A convex combination of the input pixels (normalized, non-negative kernels).
                assert!(
                    serial
                        .iter()
                        .all(|&v| v >= lo * (1.0 - 1e-12) && v <= hi * (1.0 + 1e-12)),
                    "{w}x{h}"
                );
                // A constant image stays constant.
                let flat = convolve_separable_aniso_serial(&vec![2.5; w * h], w, h, 6.0, 4.5, kind);
                assert!(flat.iter().all(|&v| (v - 2.5).abs() < 1e-12), "{w}x{h}");
                assert_eq!(
                    bits(&serial),
                    bits(&legacy_serial(&buf, w, h, 6.0, 4.5, kind))
                );
                for workers in 0..=h + 2 {
                    let banded =
                        convolve_separable_aniso_banded(&buf, w, h, 6.0, 4.5, kind, workers);
                    assert_eq!(bits(&banded), bits(&serial), "{w}x{h}, {workers} workers");
                }
            }
        }
    }

    #[test]
    fn degenerate_inputs_are_returned_unchanged() {
        let kind = PsfKernelKind::Gaussian;
        let buf = noise_image(4, 3, 5);
        // Zero width or height, length mismatch, and a `w * h` that overflows `usize`.
        for (b, w, h) in [
            (&[][..], 0, 0),
            (&[][..], 0, 5),
            (&[][..], 5, 0),
            (&buf[..], 0, 3),
            (&buf[..], 4, 0),
            (&buf[..], 5, 3),
            (&buf[..], 3, 3),
            (&[][..], usize::MAX, 2),
        ] {
            for workers in [0, 1, 4] {
                let out = convolve_separable_aniso_banded(b, w, h, 1.5, 1.5, kind, workers);
                assert_eq!(bits(&out), bits(b), "{w}x{h} len {}", b.len());
            }
            assert_eq!(
                bits(&convolve_separable_aniso_serial(b, w, h, 1.5, 1.5, kind)),
                bits(b)
            );
        }
    }
}
