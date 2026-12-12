# ADR 0002: Radiometric Units, BRDF, and Spectral Camera Pipeline

- **Status**: Accepted
- **Date**: 2026-12-01

## Context

Calibration lighting cannot be designed using human-perceived photometric units (lumens/lux), because industrial cameras (e.g., IMX287, IMX265) operate with specific spectral quantum efficiencies across UV/visible/NIR (405 nm to 850+ nm), and reflective displays (E Ink) exhibit both diffuse white/black reflectance and directional cover-layer specular glare.

## Decision

1. **Pure SI radiometric units**: All source powers are radiant flux in `W`, intensities in `W/sr`, irradiances in `W/m^2`, and radiances in `W/(m^2 sr)`.
2. **Strict hemispherical flux normalization**: Changing an LED's beam FWHM modifies peak axial radiant intensity $I_0 = (m+1)\Phi/(2\pi)$ while preserving total radiant flux $\Phi$. Tabulated polar curves are normalized numerically by $\int_0^{\pi/2} 2\pi I(\theta)\sin\theta\,d\theta = \Phi$.
3. **Empirical reflective BRDF**: Combine a wavelength-dependent Lambertian diffuse term ($\rho_{\text{white}}(\lambda), \rho_{\text{black}}(\lambda)$) with a shared cover-layer Cook-Torrance GGX microfacet specular lobe ($F_0(\lambda)$, roughness $r$, scale $s_{\text{spec}}$) and empirical polarization multipliers for unpolarized, parallel, and cross-polarized setups.
4. **Thin-lens & EMVA 1288 sensor pipeline**: Convert target radiance to sensor irradiance via $\frac{\pi}{4 N^2 (1+m)^2}\cos^4\theta_c$, integrate spectral QE and photon energy $hc/\lambda$ over exposure time and pixel area, optionally apply Gaussian PSF blur, then simulate deterministic seeded Poisson shot noise, Gaussian read noise, full-well saturation, and bit-depth quantization.

## Consequences

- **Positive**: Active-to-ambient ratio, exposure invariance, cross-polarization glare trade-offs, and wavelength selection (e.g., 405 nm vs 525 nm vs 850 nm) emerge naturally from first principles.
- **Negative**: Ignores inter-reflections, secondary baffle shading, and target occlusion in v1 (tracked for Phase 6 if measured discrepancies motivate them).

## Addendum (2026-12-10): diffuse/specular energy coupling

The additive Lambertian + GGX model of decision 3 conserves energy only if the parameters do; a conductor with a sizeable diffuse term beside its Fresnel reflectance reflects more light than it receives. `TargetMaterial` gains `diffuse_coupling` (`#[serde(default)]`, omitted from JSON when default): `Independent` keeps the additive model bit for bit (the default, so existing scenes and outputs are unchanged), `FresnelComplement` weights the diffuse lobe by $(1 - s F(\theta_i))(1 - s F(\theta_o))$ so it receives only what the specular interface does not reflect. `TargetMaterial::directional_albedo` provides the numerical hemisphere check, which every built-in preset passes from 0° to 85°. A `brushed_steel` preset with iron optical constants (Johnson & Christy 1974) and a sheen bounded by $(1 - s)R_0$ joins the presets.

