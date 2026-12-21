# Camera Optics, DoF & Scheimpflug

*Implementation: `crates/calib-light-physics/src/camera.rs` (projection), `crates/calib-light-physics/src/optics.rs` (focus and blur, through [`etendue-optics`](https://github.com/VitalyVorobyev/etendue/tree/main/crates/etendue-optics)), `crates/calib-light-core/src/synth.rs` (the image).*

---

## Geometric Projection, Distortion & OpenCV Scheimpflug Tilt

World points $\mathbf{p}_W$ transform to camera space via $\mathbf{p}_C = T_{C \leftarrow W}\,\mathbf{p}_W$. Let normalized pinhole coordinates be $\mathbf{n} = (X_C/Z_C, Y_C/Z_C)^T$. Forward projection applies:

1. **5-parameter Brown–Conrady distortion** $\mathbf{d} = \mathcal{D}(\mathbf{n}; k_1, k_2, k_3, p_1, p_2)$ (and exact analytic-Jacobian damped Newton inversion during ray unprojection, converging to $< 10^{-12}$ normalized error).
2. **OpenCV Scheimpflug tilted-sensor homography** for sensor tilts $(\tau_x, \tau_y)$:

$$
R_{xy} = R_y(\tau_y)\,R_x(\tau_x), \qquad
H(\tau_x, \tau_y) =
\begin{bmatrix}
r_{22} & 0 & -r_{02} \\
0 & r_{22} & -r_{12} \\
0 & 0 & 1
\end{bmatrix} R_{xy}.
$$

Sensor coordinates $\mathbf{s} = (q_x/q_z, q_y/q_z)^T$ from $\mathbf{q} = H\,[d_x, d_y, 1]^T$ map to pixels via $u = f_x s_x + c_x$, $v = f_y s_y + c_y$. Because `project_world` and `unproject_pixel_world_ray` are exact inverses, 3D ray-plane roundtrip accuracy is verified to $< 10^{-10}\text{ m}$.

---

## The Camera Equation & Bandpass Filtering

*Implementation: `crates/calib-light-physics/src/photometry.rs` (`CameraSpec::photometry`), on
`etendue-radiometry`'s camera equation and `etendue-optics`' lens (ADR 0006 amendment).*

Surface radiance $L$ ($\text{W}\,\text{m}^{-2}\text{sr}^{-1}$) produces expected photo-electrons
per pixel

$$
\mu_{e^-} = L \, \frac{E}{L} \, T_{\text{lens}}(\lambda)\,T_{\text{filt}}(\lambda) \, \frac{p^2 \, t_{\text{exp}} \, \text{QE}(\lambda)}{hc / \lambda},
$$

with pixel pitch $p$, exposure $t_{\text{exp}}$ and the sensor irradiance per unit radiance $E/L$
(sr). At a pixel, $E/L$ is the exit pupil (diameter $D'$) seen from the pixel's point on the
physical, possibly tilted sensor at distance $\rho$:
$E/L = \pi (D'/2)^2 \cos\theta_p \cos\theta_s / \rho^2$. For a chief ray at $\theta$ off the
axis without a pixel, it is the axis value $\pi \cos\tau / (4 N_w^2)$ times the relative
illumination $\cos^4\theta'$, $\tan\theta' = \tan\theta / m_p$. $N_w$ is the working
f-number at the lens's focus setting (the image distance does not follow the target), $\tau$ the
sensor's physical tilt and $m_p$ the pupil magnification. With vignetting off, every pixel takes the
axis value.

Bandpass filters use Gaussian FWHM transmission floored by out-of-band rejection $10^{-\text{OD}}$.

---

## Focus, Depth of Field and Blur: `etendue-optics`

CalibLight has no lens, focus or blur formulas of its own. They come from the ecosystem's lens and
blur model, the crate `etendue-optics` (ADR 0006), and the derivations are on etendue's
[Defocus and the blur budget](https://vitalyvorobyev.github.io/etendue/models/blur.html) page.
`calib_light_physics::optics` builds the crate's camera from a `CameraSpec` and adds only what the
crate does not own.

### The camera as the crate sees it

| `CameraSpec` | etendue-optics |
|---|---|
| `focal_length_mm`, `f_number` | `Lens::new(f, N)`: an ideal thin lens (no principal-plane gap) |
| `pupil_magnification` (default 1) | `.with_pupil_magnification(m_p)`: the entrance pupil at `e = f (1 − 1/m_p)` |
| `focus_distance_m` | measured from the entrance pupil: `FocusReference::EntrancePupil` |
| `sensor_tilt` (calibrated tilt τ′) | physical tilt `physical_tilt_from_model(τ′, m_p)` |
| `pixel_pitch_um`, `cx`, `cy` | the sensor |
| `psf_sigma_px` | the blur floor `σ_floor` |
| `dof_model.detector_ratio` | the detector constant `k_d` |

The camera frame's origin is the centre of projection, which is the entrance pupil; the crate's
mechanical frame has the same axes and its origin at the image plane, so a point moves by the
pupil's axial position and nothing else. With `m_p = 1` the pupils are at the lens and the focus
distance is the thin lens's object distance, as before.

### What it gives

- **The circle of confusion** `c` (px): `4σ` of the exact geometric defocus footprint, the exit pupil
  projected through the point's image onto the (tilted) sensor. On an untilted sensor it is the
  thin-lens disc `(f/N) |z′ − s′₀| / z′`, unchanged from the old model to about 1e-12 px. On a tilted
  sensor it replaces the old first-order form and its empirical oblique factor, which overstated it.
  `in_focus_fraction`, the CoC maps and the work-volume focus masks use it against
  `coc_criterion_px`.
- **The plane of best focus**: the conjugate of the sensor plane (Scheimpflug and hinge rule). With
  `m_p = 1` it is the old plane of sharp focus. Pupil magnification tilts it further: a real
  Scheimpflug camera needs `m_p ≈ 2.2–3` to put it where its blur shows it.
- **The depth of field**: along the axis, from the exact disc, and the 3D near and far limits. On a
  tilted sensor these are the planes through the points where the crate's CoC meets the limit on the
  axis and on two off-axis rays.
- **Diffraction**: the Airy pattern's best-fit Gaussian, `σ_airy = 0.42 λ N_w / p`, with the working
  f-number `N_w = N (1 + M / m_p)`.

### The blur of a point

A point's blur is a covariance Σ (px²) in calibration-rs's detector vocabulary (`PointBlur`: the
pixel's `1/12` included, `σ = √(tr Σ / 2)`):

$$
\Sigma = \underbrace{k_d^2\,\Sigma_{\text{defocus}} + \left(\sigma_{\text{airy}}^2 + \sigma_{\text{floor}}^2 + \tfrac{1}{12}\right) I}_{\text{etendue-optics' blur budget}} \;+\; \underbrace{\left(\sigma_{\text{field}}^2 + \sigma_{\text{cra}}^2\right) I}_{\text{CalibLight's additions}}.
$$

- $\Sigma_{\text{defocus}}$ is the footprint's second moment. A uniform disc of diameter $c$ has
  $\sigma = c/4$. The old model used $\kappa c$ with $\kappa = 0.38$ (pillbox) or $0.30$ (Gaussian);
  $\kappa$ is gone.
- $k_d$ (`detector_ratio`, default 1) is the ratio of the σ a detector reads off a defocused
  feature to the footprint's second-moment σ. An edge fit on a uniform disc reads about $0.27c$
  ($k_d \approx 1.08$). The ratio depends on the target and the detector, so it is a setting, not a
  constant.
- $\sigma_{\text{field}} = $ `field_aberration_px` $\cdot\, r^2$ ($r$ the image radius over the half
  diagonal) is an empirical off-axis aberration; the crate's lens is ideal.
- $\sigma_{\text{cra}} = 0.55\,g\,\sqrt{1 - n_z}\,\tan\alpha$ is an empirical softness of a tilted
  sensor at oblique chief-ray angles (microlenses, cover glass), with $g$ the
  `oblique_tilt_blur_gain`, $n$ the sensor normal and $\alpha$ the chief ray's angle to it.

`mean_psf_sigma_px` and `max_psf_sigma_px` in the image metrics are this σ. `diffraction_sigma_px`
is $\sigma_{\text{airy}}$. With DoF disabled a point has only the floor and the pixel.

### The image kernel, and how far it is from the model

The renderer integrates each pixel over its area (supersampling), so the pixel's `1/12` is already in
the image. The convolution therefore takes the optical part $\Sigma - I/12$, as σ along $u$ and
along $v$. It is an approximation of the PSF until etendue-synth's shared image operator replaces it:

| Approximation | Size on the presets |
|---|---|
| **Shape.** `PillboxDisk` is a super-Gaussian $e^{-x^4 / (2 (1.2 σ)^4)}$ per axis, separable. Its second moment is $0.83\,σ$ for $σ ≥ 1$ px, and smaller below that (0.40 σ at 0.5 px; at 0.3 px it is a single sample). `Gaussian` is within 1–1.3 % of $σ$ for $σ ≥ 0.75$ px. | the pillbox image is 17 % sharper than the model |
| **Separable, axis-aligned.** The off-diagonal term of Σ is dropped. | $\lvert ρ \rvert ≤ 0.055$ on the Scheimpflug preset, 0 untilted |
| **One anisotropy per image.** The multi-level stack blends per pixel on the mean σ and applies one $σ_u/σ_v$ ratio to the whole image. | $σ_u/σ_v$ 0.96–1.11 on the Scheimpflug preset |
| **Cap.** σ is capped at 24 px per axis (`MAX_KERNEL_SIGMA_PX`). A point the lens cannot image gets the cap. | not reached on the presets |

The parity measurement (`docs/etendue_optics_parity.md`) has the per-preset numbers.

To apply spatially varying defocus without seams, the stack builds blur levels using the semigroup
property ($\sigma_{\Delta,k} = \sqrt{\sigma_k^2 - \sigma_{k-1}^2}$) and interpolates each pixel
linearly between its bracketing levels.

**References:** [Brown 1966](references.md#brown1966); [Conrady 1919](references.md#conrady1919); [Steger 2017](references.md#steger2017); [OpenCV `calib3d`](references.md#opencv); [Zhang 2000](references.md#zhang2000); [Bell et al. 2016](references.md#bell2016).
