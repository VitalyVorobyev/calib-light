# Camera Optics, DoF & Scheimpflug

*Implementation: `crates/calib-light-core/src/camera.rs`, `crates/calib-light-core/src/synth.rs`*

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

## Radiometric Thin-Lens Throughput & Bandpass Filtering

For a lens of focal length $f$, $f$-number $N = f/D$, pixel pitch $p$, lens transmission $T_{\text{lens}}(\lambda)$, filter transmission $T_{\text{filt}}(\lambda)$, quantum efficiency $\text{QE}(\lambda)$, exposure $t_{\text{exp}}$, and pixel ray cosine $\cos\theta_C = \hat{d}_{C,z}$, surface radiance $L$ ($\text{W}\,\text{m}^{-2}\text{sr}^{-1}$) produces expected photo-electrons per pixel:

$$
\mu_{e^-} = L \, \underbrace{\frac{\pi}{4 N^2 (1 + M)^2} \cos^4\theta_C \, T_{\text{lens}}(\lambda)\,T_{\text{filt}}(\lambda)}_{\text{optical throughput } (\text{sr})} \, \frac{p^2 \, t_{\text{exp}} \, \text{QE}(\lambda)}{hc / \lambda},
$$

where paraxial lateral magnification is $M = f / (z_C - f)$. Bandpass filters use Gaussian FWHM transmission floored by out-of-band rejection $10^{-\text{OD}}$.

---

## Thin-Lens Circle of Confusion & Scheimpflug Plane of Sharp Focus

When **Depth of Field (`enable_dof`)** is active with nominal on-axis focus distance $s_0$, let the conjugate image distances be $s'_0 = \frac{f s_0}{s_0 - f}$ and $z' = \frac{f z}{z - f}$, and entrance-pupil diameter $D = f/N$.

From row 2 of $R_{xy}$, the tilted sensor plane normal in camera coordinates has slopes:

$$
t_x = \frac{\sin\tau_y}{\cos\tau_x\cos\tau_y}, \qquad t_y = -\tan\tau_x, \qquad n_{s,z} = \cos\tau_x\cos\tau_y.
$$

Along normalized ray $(x_n, y_n, 1)$, the tilted sensor sits at image distance $z'_s = s'_0 / (1 + t_x x_n + t_y y_n)$. The thin-lens Circle-of-Confusion (CoC) diameter on the sensor in pixels is therefore:

$$
c_{\text{px}}(x_n, y_n, z) = \frac{D}{p \, n_{s,z}} \, \frac{|z' - z'_s|}{z'}.
$$

Setting $z' = z'_s$ directly yields the exact **3D Plane of Sharp Focus (PoSF)** in camera coordinates:

$$
\frac{z}{s_0} - \frac{t_x}{s'_0}\,x - \frac{t_y}{s'_0}\,y = 1, \qquad
\tan\psi = \frac{\sqrt{t_x^2 + t_y^2}}{M}.
$$

Because $M \ll 1$ for close-range calibration (e.g., $M \approx 0.068$ at $134\text{ mm}$ with $f = 8.6\text{ mm}$), a moderate sensor tilt $\tau_y = 14.8^\circ$ tilts the 3D PoSF by $\psi \approx 75.5^\circ$ (the hinge rule), aligning sharp focus across angled ring cameras!

---

## Diffraction, Oblique Tilt Blur & Spatially Varying PSF Stack

At every target pixel, CalibLight combines baseline lens/sampling blur $\sigma_0$, Airy disk diffraction $\sigma_{\text{diff}} \approx 0.42\,\lambda_{\mu\text{m}}\,N / p_{\mu\text{m}}$, uniform CoC second-moment $\sigma_{\text{CoC}} = c_{\text{px}} / 4$, and optional oblique-incidence distortion/aberration blur $\sigma_{\text{oblique}}$ (configured via `DofModelConfig`, choosing between `Gaussian` vs. `PillboxDisk` CoC kernel and scaling off-axis/tilted-plane defocus degradation) in quadrature:

$$
\sigma_{\text{eff}}(u, v) = \sqrt{\sigma_0^2 + \sigma_{\text{diff}}^2 + \left(\kappa_{\text{CoC}}\,c_{\text{px}}(u, v)\right)^2 + \sigma_{\text{oblique}}^2(u, v)}.
$$

In addition to per-pose metrics (`coc_p95_px`, `dof_pass`), CalibLight evaluates focus depth across a swept 1D target depth/tilt profile (**DoF Wedge**) and across multi-device calibration fleets.

To apply spatially varying defocus quickly without artifact seams, the PSF stack builds multi-scale blur levels using the semigroup property ($\sigma_{\Delta,k} = \sqrt{\sigma_k^2 - \sigma_{k-1}^2}$) and linearly interpolates each pixel between its bracketing blur levels.
