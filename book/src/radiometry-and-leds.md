# Radiometry & LED Emission

*Implementation: `crates/calib-light-core/src/source.rs`, `crates/calib-light-core/src/radiometry.rs`*

---

## Spectral Radiant Flux & Exact Hemispherical Normalization

Each active source in CalibLight specifies total optical radiant power $\Phi$ in Watts (`W`), peak wavelength $\lambda$ in nanometers (`nm`), polarization state, physical emitter radius $r_{\text{emit}}$ (`mm`), and an angular intensity distribution `BeamProfile`.

### Cosine-Power Model

For standard LED lenses with Full Width at Half Maximum angle $\text{FWHM}$ (`fwhm_deg` $\in (0, 180)$), CalibLight models radiant intensity $I(\theta)$ ($\text{W}/\text{sr}$) as $I(\theta) = I_0 \cos^m \theta$ where:

$$
m = \frac{-\ln 2}{\ln\bigl(\cos(\text{FWHM}/2)\bigr)}.
$$

Integrating over the forward hemisphere enforces $\int_0^{2\pi}\!\!\int_0^{\pi/2} I_0 \cos^m\theta \sin\theta\,d\theta\,d\phi = \Phi$, yielding the exact normalized radiant intensity:

$$
\frac{I(\theta)}{\Phi} = \frac{m + 1}{2\pi} \cos^m\theta \quad [\text{sr}^{-1}].
$$

Notice that a Lambertian emitter ($\text{FWHM} = 120^\circ$) gives $m = 1$ and $I(\theta)/\Phi = \frac{1}{\pi}\cos\theta$, matching textbook radiometry identically.

### Tabulated Polar Curves

Real secondary optics (TIR lenses, diffusers, ring bars) often deviate from pure $\cos^m\theta$. `BeamProfile::TabulatedPolar` accepts measured relative intensity arrays `(angles_deg, relative_intensity)` and numerically normalizes them via trapezoidal integration over $2\pi \sin\theta\,d\theta$ on $[0, \pi/2]$ so total emitted optical power $\Phi$ remains strictly conserved.

---

## Inverse-Square & Cosine-Incidence Irradiance

For a resolved source at $\mathbf{p}_s$ aiming along unit vector $\hat{\mathbf{a}}$ onto a surface point $\mathbf{p}$ with unit normal $\hat{\mathbf{n}}$:

$$
\mathbf{d} = \mathbf{p} - \mathbf{p}_s, \qquad r = \|\mathbf{d}\|, \qquad \hat{\mathbf{u}}_{\text{out}} = \frac{\mathbf{d}}{r}, \qquad \hat{\omega}_i = -\hat{\mathbf{u}}_{\text{out}}.
$$

Provided both $\cos\theta_{\text{emit}} = \hat{\mathbf{u}}_{\text{out}} \cdot \hat{\mathbf{a}} > 0$ and $\cos\theta_i = \hat{\mathbf{n}} \cdot \hat{\omega}_i > 0$, direct irradiance $E$ ($\text{W}/\text{m}^2$) is:

$$
E(\mathbf{p}) = \Phi_{\text{eff}} \, \frac{I(\theta_{\text{emit}})}{\Phi} \, \frac{\cos\theta_i}{r^2}.
$$

All enabled sources combine linearly by **optical superposition**:

$$
E_{\text{total}}(\mathbf{p}) = \sum_{g} \alpha_g \sum_{s \in g} E_s(\mathbf{p}),
$$

where $\alpha_g$ is the dimensionless dimmer multiplier for `group_id`. Both inverse-square/cosine exactness and linear group superposition are verified to $< 10^{-11}$ against closed-form expressions in `calib-light-core` unit tests.

---

## Finite Emitter Area Specular Softening

At short calibration working distances ($120\text{–}300\text{ mm}$), real MCPCB LEDs and diffusers are not infinitesimal points; an emitter of radius $r_{\text{emit}}$ (`emitter_radius_mm`, default $1.5\text{ mm}$) at distance $r$ subtends angular half-width:

$$
\delta_s = \arctan\!\left(\frac{r_{\text{emit}}}{r}\right).
$$

When evaluating specular microfacet reflection (`evaluate_brdf_with_source_angle`), CalibLight convolves the GGX slope width $\alpha_{\text{surf}} = \text{roughness}^2$ in quadrature with half the source angular radius:

$$
\alpha_{\text{eff}} = \sqrt{\alpha_{\text{surf}}^2 + \left(\tfrac{1}{2}\delta_s\right)^2}.
$$

Because the GGX normal distribution $D(\mathbf{h}; \alpha_{\text{eff}})$ is analytically normalized over the upper hemisphere for any $\alpha_{\text{eff}}$, this softens unrealistic razor-sharp pinpoint specular glints while conserving energy and leaving diffuse irradiance unaffected.

---

## Symmetrical Orientation, Dual-Bank Wavelengths & Optical Modifiers

To control direct specular reflections and serve heterogeneous camera fleets simultaneously, `LayoutGeneratorParams` provides three composable tools:

- **Symmetrical Aim Tilt (`aim_tilt_deg` = $[R_x, R_y, R_z]$)**: Applies mirrored/symmetric radial, tangential, and roll tilts relative to each emitter's nominal aim direction so operators can steer specular glare angles off the calibration target without per-LED manual tuning.
- **Dual-Bank Multi-Wavelength Split (`secondary_wavelength_nm`, `secondary_power_fraction`)**: Alternates emitters in symmetric layouts (`Ring`, `TargetMountedRing`, `DualBars`, `FourQuadrant`) between primary wavelength $\lambda_1$ (e.g., `405 nm`) and secondary wavelength $\lambda_2$ (e.g., `525 nm`), apportioning optical flux as $(1 - f_2)\,\Phi$ and $f_2\,\Phi$. This enables one physical rig to satisfy both bandpass-filtered and broad-spectrum cameras in a fleet.
- **Optical Modifiers (`OpticalModifierSpec`)**: Places `Diffuser` (expanding virtual emitter area & broadening beam FWHM with realistic transmission loss), `IndirectReflector` (bouncing light off matte panels to eliminate pinpoint source highlights), or `GlareBaffle` (occluding direct line-of-sight rays within steep grazing angles) in `World`, `Rig`, `Camera`, or `Target` frames.
