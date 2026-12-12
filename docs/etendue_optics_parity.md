# Parity: CalibLight's optics before and after `etendue-optics` (ADR 0006)

This note compares the old and the new optics model. "Old" is origin/main `2db9571`, with
calib-light-physics' own thin-lens model. "New" is the same code calling `etendue-optics`
(etendue `e2e61ce`).

All built-in presets are sampled on the same grid: a 5×5 pixel grid over each camera's image
(2 %–98 % of width and height), at depths of 0.6–1.5 × the focus distance (nine depths), at
525 nm. Every camera has `m_p = 1` (the default) and `k_d = 1`. The changes below are intended
corrections.

## 1. Circle of confusion, focus plane, depth of field

| preset | tilt | max \|Δ CoC\| | CoC new/old − 1 (RMS / max) | new / old CoC without the oblique factor − 1 (RMS / max) | plane of best focus (°) | axial DoF near / far (mm), old → new | σ_airy (px), old → new |
|---|---|---|---|---|---|---|---|
| upward_eink_mono | none | 1.9e-13 px | 1.5e-13 / 2.5e-13 | same | 0 | 252.5 / 369.4 → 252.3 / 369.9 | 0.1278 → 0.1313 |
| stereo_highres_cmount (×2) | none | 1.9e-12 px | 5.8e-14 / 1.1e-13 | same | 0 | 551.0 / 555.6 → 551.0 / 555.6 | 0.2557 → 0.2811 |
| tricam_compact_rig (×3), annular_station_study (×3) | none | 6.2e-13 px | 4.3e-13 / 7.3e-13 | same | 0 | 222.5 / 307.9 → 222.3 / 308.2 | 0.1278 → 0.1319 |
| scheimpflug_hex_rig (×6) | τy = 14.83° | 0.95 px | 4.0 % / 5.3 % (always smaller, mean −3.8 %) | 3.0 % / 5.2 % (mean −1.6 %) | 75.479 → 75.479 | 117.6 / 155.6 → 117.5 / 155.9 | 0.2557 → 0.2732 |

- **Untilted: parity to about 1e-12 px.** On an untilted sensor the old thin-lens disc and the
  crate's exact footprint are the same quantity.
- **Tilted: the new CoC is the exact footprint's 4σ.** The old closed form is first order in the
  tilt, and the old oblique factor `(n_z / cos α)^0.65` raised it further. Both overstated the
  blur: the new CoC is 3.8 % smaller on average (5.3 % at most), and 1.6 % smaller (5.2 % at most)
  than the closed form without the factor. The ratio depends on the pixel, not on the depth.
  etendue's study found 0.6 % RMS for the closed form over a narrower set of points; this grid
  reaches the image corners.
- **The plane of best focus** is unchanged with `m_p = 1`: the normals agree to rounding, as the
  thin lens's Scheimpflug plane. A camera given `m_p ≠ 1` gets a steeper plane.
- **Axial depth of field.** The old hyperfocal approximation is replaced by the exact limits of the
  disc, a 0.1–0.5 mm change. On the tilted preset, the 3D wedge planes move by ≤ 0.4 mm on the axis
  and their tilts by ≤ 0.11° (near 73.46° → 73.35°, far 77.49° → 77.59°).
- **Diffraction** uses the working f-number `N_w = N (1 + M / m_p)`: +2.7 % to +10 % at these
  magnifications.

## 2. The blur σ

| preset | kernel σ new / old (median) | detector σ new / old (median) |
|---|---|---|
| upward_eink_mono | 0.927 | 1.023 |
| stereo_highres_cmount | 0.750 | 0.751 |
| tricam_compact_rig, annular_station_study | 0.908 | 0.998 |
| scheimpflug_hex_rig | 0.652 | 0.660 |

- **"Kernel σ"** is what the image convolution receives:
  - old: `√(σ₀² + σ_diff² + (κ c)² + σ_field² + σ_cra²)` with `κ = 0.38`, stretched along the tilt;
  - new: the axes of `Σ − I/12`.

  Where defocus dominates, it falls by `0.25 / 0.38 = 0.66`: the second moment of the disc,
  `c/4`, replaces `0.38 c`.
- **"Detector σ"** is `mean_psf_sigma_px` / `max_psf_sigma_px`, reported in calibration-rs's
  vocabulary. It includes the pixel's `1/12` in quadrature (+0.29 px), which the old σ did not,
  so near focus it rises slightly.
- **Tilted sensors.** The exact footprint carries the anisotropy (`σ_u / σ_v` 0.96–1.11 on the
  hex rig, off-diagonal `|ρ| ≤ 0.055`) in place of the old fixed stretch along the tilt. Which
  axis is longer depends on the point.

## 3. The image kernel against the model

The convolution keeps CalibLight's separable kernels for now. Measured against the σ it is given:

| kernel | its second moment / σ |
|---|---|
| `Gaussian` (truncated at 3σ) | 1.000 at 0.75 px, 0.998 at 1 px, 0.988 at 10 px, 0.987 at 24 px; 0.93 at 0.5 px, 0.29 at 0.3 px (point-sampled) |
| `PillboxDisk` (super-Gaussian, the default) | 0.83 for σ ≥ 1 px (0.82–0.83); 0.93 at 0.75 px, 0.40 at 0.5 px, 0 at 0.3 px |

The default pillbox image is therefore about 17 % sharper than the model it is fed. Old images
were already 17 % sharper than their own `0.38 c`, so the old rendered defocus was about `0.315 c`;
the new one is about `0.21 c`, against the physical `0.25 c`. The shared image operator in
etendue-synth replaces this kernel in a later step.

## 4. Outputs that change

Changes in every CLI output compared, with the old and new binaries on the same version-1 preset
scene files:

| output | before | after | why |
|---|---|---|---|
| `render` scheimpflug_hex_rig, PuzzleBoard detector | 63/63, RMS 0.284 px, p95 0.483 px, bias (−0.062, −0.026) px; contrast 0.559 | 63/63, RMS 0.226 px, p95 0.302 px, bias (−0.060, −0.013) px; contrast 0.578 | defocus σ is the second moment (−34 %), no oblique factor |
| `render` stereo_highres_cmount | contrast 0.838 | contrast 0.840 | same |
| `sweep` tricam_compact_rig | worst contrast 0.287, worst sat. 0.035; CRLB proxy e.g. 0.00354 px | worst contrast 0.307, worst sat. 0.036; CRLB proxy e.g. 0.00283 px | sharper image; the CRLB proxy's edge width is the detector σ |
| `derive-volume` scheimpflug_hex_rig | mean in-focus fraction 0.2444 | 0.2519; focus-mask voxels 52 → 54 of 1,728 | exact CoC on the tilted sensor is smaller |
| `derive-volume` untilted rigs | — | identical | CoC parity |

### The detector experiment of `volume-study`

`volume-study --rigs tricam_compact_rig,scheimpflug_hex_rig --sample-grid 9 --verify-detectors`,
old and new binary. Its proxies do not use the blur, so `ranking.csv`, `poses.csv`,
`pose_cameras.csv` and every proxy table are byte-identical. The detector experiment renders
with the blur, in the tested view and in its clean reference alike, so its outcomes move:

| quantity | before | after |
|---|---|---|
| informative views (of 11,520) | 7,940 | 7,920 |
| ok / degraded / severe | 5,861 / 1,268 / 811 | 6,423 / 985 / 512 |
| refitted severe limits: CNR, glare gradient, GDR, Michelson, camera U | 81.4, 0.956, 2.104, 0.164, 0.152 | 65.9, 0.808, 1.845, 0.182, 0.143 |
| refitted degraded limits: same order | 81.3, 0.414, 1.002, 0.281, 0.176 | 67.3, 0.424, 1.017, 0.281, 0.172 |
| proxy rank correlations vs excess RMS: same order | −0.22, +0.22, +0.19, −0.24, −0.13 | −0.25, +0.32, +0.27, −0.35, −0.09 |
| agreement of the committed (spec) limits / of the refit | 0.72 / 0.42 | 0.78 / 0.58 |
| severe views the spec limits miss | 515 of 811 | 236 of 512 |
| `all_on` ok % at z = 50 / 100 / 175 / 300 mm | 85.5 / 89.7 / 87.3 / 81.2 | 88.7 / 85.3 / 94.7 / 96.2 |
| `oracle_g0.05` ok % at the same heights | 69.2 / 83.1 / 81.5 / 76.0 | 70.8 / 78.7 / 89.4 / 89.9 |
| `geo_m5` … `geo_m20` ok % at z = 300 mm | 73.6–74.1 | 84.5–86.6 |

- **Why.** The rendered defocus is about a third smaller (Section 3), so fewer views far from
  focus fail; the detector is more often limited by the light than by the blur.
- **What holds.** Every proxy is kept with its expected sign; at every height the policy order
  is the same (`all_on` best, then `oracle_g0.05`, then `geo_m5` … `geo_m20`); the limits remain
  a coarse screen.
- **What this run cannot check.** The committed limits of `volume_study_report.md` §2.2 were
  fitted on the report's own run (the private rig exports, 17 columns, extended candidates) under
  the old blur. This run uses the presets and 9 columns, and its refit is far from those limits
  both before and after. The committed limits agree better with the new outcomes than with the
  old ones, but whether a refit of the report's run moves them needs that run repeated.

The scene and rig JSONs gain `pupil_magnification` and `detector_ratio` (was `coc_blur_scale`).
Unit and acceptance tests: one assertion changed, the tilted-sensor test in `calib-light-core`. It
asserted the old fixed stretch along the tilt (`σ_u > σ_v`); it now asserts an anisotropic
footprint, because the exact footprint is longer along `v` at that point.
