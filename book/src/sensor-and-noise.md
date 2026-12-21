# Sensor EMVA 1288 Model & Localization Bounds

*Implementation: `crates/calib-light-core/src/synth.rs`, `crates/calib-light-physics/src/sensor.rs`;
the readout's arithmetic (dark electrons, mean DN, digitisation, variance and SNR) is
`etendue-radiometry`'s `Readout` (ADR 0006 amendment), the noise draws are CalibLight's.*

---

## Linear Photon-to-DN Pipeline

After optical integration and spatially varying PSF/DoF convolution, each pixel holds expected photo-electrons $\mu_{\text{opt}}$ (sum of active diffuse, active specular, and ambient background electrons). CalibLight simulates an **EMVA 1288** linear monochrome sensor chain:

1. **Dark current accumulation**: $\mu_{\text{total}} = \mu_{\text{opt}} + I_{\text{dark}} \, t_{\text{exp}}$.
2. **Photon shot noise & temporal read noise**:
   $$e^- \sim \text{Poisson}(\mu_{\text{total}}) + \mathcal{N}(0, \sigma_{\text{read}}^2),$$
   sampled deterministically from `RenderOptions::seed` (exact Knuth sampling for $\mu < 30$, Gaussian-matched Poisson for $\mu \ge 30$).
3. **Full-well clipping & saturation mask**: $e^-_{\text{sat}} = \min(\max(e^-, 0), F_{\text{well}})$, recording `saturated_mask[i] = (e^- >= F_well)`.
4. **Analog-to-Digital Conversion**:
   $$\text{DN} = \operatorname{clamp}\!\left(\operatorname{round}\!\left(e^-_{\text{sat}} \, K + \text{DN}_{\text{black}}\right),\, 0,\, 2^{b}-1\right),$$
   where $K$ is system gain (`DN / e-`) and $b \in [8, 16]$ is ADC bit depth (default 12-bit for Sony IMX287 / IMX265 presets).

---

## Radiometric Calibration Quality Metrics

Every synthesized frame computes quantitative metrics strictly above `black_level_dn` over pixels landing on white vs. black target patches:

- **Michelson & Weber contrast**:
  $$C_M = \frac{\text{DN}_W - \text{DN}_B}{\text{DN}_W + \text{DN}_B}, \qquad C_W = \frac{\text{DN}_W - \text{DN}_B}{\text{DN}_B}.$$
- **Active-to-ambient ratio**: $\bar{e}_{\text{active}} / \bar{e}_{\text{ambient}}$ on white patches. An invariant test (`synth_linear_power_and_exposure_invariance_of_active_to_ambient`) confirms doubling optical power doubles this ratio while doubling exposure keeps it constant.
- **Glare & saturation**: 95th-percentile and mean specular glare fraction $e_{\text{spec}} / e_{\text{total}}$ across the target, plus saturated pixel fraction.
- **White SNR** (EMVA 1288): $\bar{s}_W / \sqrt{\bar{s}_W + I_{\text{dark}} t_{\text{exp}} + \sigma_{\text{read}}^2 + 1/(12 K^2)}$, with $\bar{s}_W$ the white signal electrons without the dark ones: dark current is noise, not signal, and the quantisation counts.

---

## Cramér–Rao-Inspired Localization Noise Floor Proxy

To provide an instantaneous sensitivity bound (`crlb_proxy_px`) even when running parameter sweeps without executing full feature detection at every grid step, CalibLight computes an edge-localization noise floor proxy scaling linearly with noise and effective PSF/DoF blur width $w_{\text{edge}} = \max(2\bar{\sigma}_{\text{eff}}, 1)$ and inversely with usable signal and $\sqrt{N_{\text{vis}}}$ visible features:

$$
\sigma_{\text{CRLB}} \approx \frac{\sigma_{\text{DN}} \, w_{\text{edge}}}{(\text{DN}_W - \text{DN}_B)\sqrt{N_{\text{vis}}}}.
$$

This captures the physical trade-off directly: closing down aperture $N$ reduces defocus blur $w_{\text{edge}}$ up to the diffraction limit $\sigma_{\text{diff}}$, beyond which lost photon flux shrinks usable signal $\text{DN}_W - \text{DN}_B$ and raises noise floor $\sigma_{\text{CRLB}}$.

**References:** [EMVA 1288](references.md#emva1288).
