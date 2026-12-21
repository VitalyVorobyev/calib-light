# Multi-Layer Surface BRDF & Polarization

*Implementation: `crates/calib-light-physics/src/material.rs`. Fresnel, GGX, Smith, the print
under a cover and the cover's refraction shift are `etendue-radiometry`'s (ADR 0006 amendment).*

---

## Surface Stack Models (`SurfaceModel`)

Reflective targets differ fundamentally in how light enters and scatters:

1. **`LayeredDielectric`** (e.g., **E Ink AG** satin cover glass or **E Ink Gloss** bare glass): explicitly models an air–dielectric Fresnel interface of index $n_{\text{cover}}$ and thickness $d_{\text{cover}}$, optional anti-reflection scaling $s_{\text{AR}}$, optical spacer absorption $\alpha$, and an internal depolarizing pigment/microcapsule substrate.
2. **`EmpiricalDielectric`** (e.g., **Ceramic Matte**, **Matte Paper**): Lambertian spectral diffuse reflectance paired with a GGX microfacet cover lobe parameterized by normal reflectance $F_0(\lambda)$; its Fresnel term is the exact dielectric one at the index $n = (1 + \sqrt{F_0})/(1 - \sqrt{F_0})$.
3. **`Conductor`** (e.g., **Brushed Aluminum / Steel**): metallic reflection governed by complex refractive index $\tilde{n}(\lambda) = n(\lambda) + i k(\lambda)$. The **Brushed / Anodized Metal** preset uses aluminium constants (close to Rakić, *Appl. Opt.* 34, 4755 (1995); $R_0 \approx 0.92$), the **Brushed Steel** preset iron constants (Johnson & Christy, *Phys. Rev. B* 9, 5056 (1974); $R_0 \approx 0.51$ at 525 nm).

---

## Exact Polarization-Resolved Fresnel Reflectances

### Dielectric Interface ($s$ and $p$ Polarizations)

Given incidence cosine $\cos\theta_i = \hat{\mathbf{v}} \cdot \hat{\mathbf{h}}$ and cover refractive index $n_2$, Snell's law gives $\sin^2\theta_t = (1 - \cos^2\theta_i)/n_2^2$ and:

$$
R_s = \left|\frac{\cos\theta_i - n_2\cos\theta_t}{\cos\theta_i + n_2\cos\theta_t}\right|^2, \qquad
R_p = \left|\frac{n_2\cos\theta_i - \cos\theta_t}{n_2\cos\theta_i + \cos\theta_t}\right|^2.
$$

At Brewster's angle $\theta_B = \arctan(n_2)$, $R_p(\theta_B) = 0$ identically — verified in unit test `fresnel_layered_brdf_parallax_and_material_presets_behave_physically` to $< 10^{-12}$.

### Complex Conductor Fresnel

For conductive metals with $(n, k)$, `etendue_radiometry::fresnel_conductor_sp` evaluates the standard exact complex Fresnel equations using $a^2 + b^2 = \sqrt{(n^2 - k^2 - \sin^2\theta_i)^2 + 4 n^2 k^2}$ and $a = \sqrt{\frac{1}{2}(a^2+b^2 + n^2 - k^2 - \sin^2\theta_i)}$, capturing both high baseline reflectance and grazing-angle polarization dip without Schlick approximation error.

---

## The Print Under the Cover & Cross-Polarization

For `LayeredDielectric`, the pigment layer is bonded to the cover: its diffuse light leaves through
the cover's top face, and what that face reflects back inside (most of it, beyond the critical
angle) returns to the pigment and is scattered again. `etendue-radiometry`'s `PrintTransfer`
(Saunderson, with the cover's absorption $\alpha$ over its thickness $d$) gives the radiance over
$\rho E / \pi$ seen at $\theta_o$:

$$
T_{\text{print}}(\rho, \theta_o) = \frac{\bar T_{\text{in}} \, \bigl(1 - R(\theta_o)\bigr) \, \tau(\theta_o)}{n^2 \, \bigl(1 - \bar r_i \, \rho\bigr)},
$$

with $\bar T_{\text{in}}$ the cover's transmittance to diffuse light, $\tau$ the absorption along
the refracted ray and $\bar r_i$ the internal reflectance of the top face. At $\rho = 0.2$,
$n = 1.5$ it is 0.44: the old double-pass $(1 - R(\theta_i))(1 - R(\theta_o))$ was 1.8–2.3× too
bright because it let the trapped light escape. The anti-reflection scale $s_{\text{AR}}$ scales
the specular reflection only (the leaf has no coated top face yet).

The total bidirectional reflectance distribution function ($\text{sr}^{-1}$) splits cleanly into diffuse and Cook–Torrance GGX specular lobes:

$$
f_r(\hat{\omega}_i, \hat{\omega}_o, \lambda) =
\underbrace{p_{\text{diff}} \, T_{\text{print}}(\rho_d, \theta_o) \, \frac{\rho_d(w, \lambda)}{\pi}}_{\text{subsurface / substrate diffuse}}
\;+\;
\underbrace{p_{\text{spec}} \, k_s \, \frac{D_{\text{GGX}}(\hat{\mathbf{h}}; \alpha_{\text{eff}})\,F(\hat{\mathbf{v}}\cdot\hat{\mathbf{h}})\,G_{\text{Smith}}(\hat{\mathbf{n}},\hat{\omega}_i,\hat{\omega}_o)}{4(\hat{\mathbf{n}}\cdot\hat{\omega}_i)(\hat{\mathbf{n}}\cdot\hat{\omega}_o)}}_{\text{first-surface specular glare}}.
$$

Here $\rho_d(w, \lambda) = w\,\rho_{\text{white}}(\lambda) + (1-w)\,\rho_{\text{black}}(\lambda)$. Under cross-polarization (linearly polarized LED $\perp$ camera analyzer):
- Subsurface multiple scattering in E Ink microcapsules depolarizes light (`substrate_depolarization` $\approx 0.90\text{–}0.94$), passing nearly $\frac{1}{2}$ of the diffuse signal through the crossed analyzer.
- First-surface specular reflection preserves polarization state, so `cross_pol_specular_factor` attenuates glare by $90\text{–}98\%$.

---

## Energy Conservation & Diffuse Coupling

A passive surface reflects at most what it receives. The check is the directional–hemispherical reflectance (albedo) for a view direction $\hat{\omega}_o$,

$$
A(\hat{\omega}_o) = \int_{\Omega^+} \bigl(f_d + f_s\bigr)(\hat{\omega}_i, \hat{\omega}_o)\,\cos\theta_i\,d\omega_i \;\le\; 1,
$$

which by reciprocity is also the reflected fraction of a beam arriving from $\hat{\omega}_o$. `TargetMaterial::directional_albedo` evaluates it by deterministic quadrature: the diffuse lobe on a cosine-weighted grid, the specular lobe on a grid in half-vector space distributed as its own $D_{\text{GGX}}(\hat{\mathbf{h}})\,(\hat{\mathbf{n}}\cdot\hat{\mathbf{h}})$, so even the sharpest lobe is resolved (error $< 10^{-3}$, checked against a $4\times$ finer grid). The unit test `every_preset_conserves_energy` asserts $A \le 1 + 2\cdot10^{-3}$ for every built-in preset from $0^\circ$ to $85^\circ$, at 400–850 nm, for point and finite emitters.

By default (`DiffuseCoupling::Independent`) the Lambertian lobe is simply added to the specular lobe, so energy conservation is a property of the parameters: a conductor with $R_0 \approx 0.92$ and a paint-like $\rho_d = 0.28$ reflects about $1.05$ of the incident light at normal view. The opt-in `DiffuseCoupling::FresnelComplement` lets the diffuse lobe receive only the light the specular interface does not reflect, on the way in and out:

$$
f_d = \frac{\rho_d}{\pi}\,T(\theta_i)\,T(\theta_o), \qquad T(\theta) = \operatorname{clamp}\bigl(1 - s_{\text{spec}}\,F(\theta),\,0,\,1\bigr),
$$

with the exact dielectric $F$ for `EmpiricalDielectric` and the exact unpolarized conductor $F$ for `Conductor` (`LayeredDielectric` already carries the cover's losses in $T_{\text{print}}$). Any $\rho_d \le 1$ then conserves energy for $s_{\text{spec}} \le 1$ (checked over dielectric and conductor parameter sweeps). For a metal, $1 - F$ is refracted and absorbed within the skin depth, so the coupled diffuse lobe nearly vanishes; a brushed metal's broad sheen is *reflected* light scattered out of the GGX lobe, which the **Brushed Steel** preset models with the independent lobe bounded by $\rho_d \le (1 - s_{\text{spec}})\,R_0$ — its total albedo stays at or below the Fresnel reflectance of iron.

---

## Optical Cover-Glass Refraction Parallax

When a planar calibration pattern lies beneath a cover glass of thickness $d$ and refractive index $n$, oblique viewing rays at angle $\theta_v$ refract inside the glass to $\theta_t = \arcsin(\sin\theta_v / n)$, creating an apparent radial shift of features across the glass–pigment interface:

$$
\Delta x_{\text{parallax}}(\theta_v) = d \left(\tan\theta_v - \tan\theta_t\right).
$$

For $n = 1.51$, $d = 0.8\text{ mm}$ at $\theta_v = 30^\circ$, $\Delta x \approx 224\,\mu\text{m}$ — comparable to entire RingGrid sub-pixel tolerances. CalibLight reports this shift analytically in **Surface Lab** and can inject it directly into image synthesis (`Cover Refr.` toggle / `RenderOptions::apply_cover_parallax`) so users can quantify oblique calibration bias.

**References:** [Saunderson 1942](references.md#saunderson1942); [Cook and Torrance 1981](references.md#cook1982); [Walter et al. 2007](references.md#walter2007); [Reh et al. 2014](references.md#reh2014).
