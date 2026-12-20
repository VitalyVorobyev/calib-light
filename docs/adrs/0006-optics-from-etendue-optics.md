# ADR 0006: Lens and Blur Math Come from `etendue-optics` (and Light Transport from `etendue-radiometry`)

- **Status**: Proposed
- **Date**: 2026-12-12

## Context

CalibLight had its own depth-of-field model in `calib-light-physics`: a thin lens at the centre of
projection with no pupils, the focus distance measured from it, a first-order circle of confusion on a
tilted sensor with an empirical oblique factor (`(n_z / cos α)^0.65`), a Scheimpflug plane of sharp
focus, and the thin-lens depth of field. To turn the circle of confusion `c` into a blur σ it used
`κ c` with `κ = 0.38` (pillbox kernel) or `0.30` (Gaussian kernel), and it stretched σ along the tilt
by another empirical factor.

The ecosystem's blur study (etendue P25) found that:

- this closed form is 0.6 % RMS from a ray trace without the oblique factor, and 2.6–4.3 % over it
  with the factor;
- the factor `κ` was not a second moment. A uniform disc of diameter `c` has σ = `c/4`, and a
  detector's edge fit reads about `0.27 c` on it. An image rendered with `κ = 0.38` reads `0.337 c`,
  24 % more;
- real Scheimpflug cameras need pupil magnification `m_p ≈ 2.2–3` to put the plane of best focus
  where their blur shows it (13–20° off with `m_p = 1`).

etendue now has one home for lens and blur math, the leaf crate `etendue-optics` (etendue ADR 0012).
It models a thick lens with pupils and a tilted sensor, and gives the exact defocus footprint (second
moments and centroid, gated against a ray trace to about 1e-12). It speaks calibration-rs's detector
vocabulary (`PointBlur`: Σ in px² including the pixel's 1/12, `σ = √(tr Σ / 2)`).

## Decision

1. **`calib-light-physics` calls `etendue-optics` for every lens, focus, depth-of-field and
   diffraction quantity, and never reimplements one.** The adapter (`calib_light_physics::optics`)
   does four things:
   - it builds the crate's `Lens` and `CameraOptics` from a `CameraSpec`;
   - it moves points from the camera frame (origin at the entrance pupil, the centre of projection)
     into the crate's mechanical frame;
   - it adds CalibLight's two empirical terms;
   - it turns the covariance into the image kernel's σ.

   The deleted formulas are the thin-lens circle of confusion, the oblique factor, the anisotropic
   stretch, `κ`, the plane of sharp focus, the thin-lens depth of field, the planar depth-of-field
   wedge and the diffraction σ. Their replacements are in the table below.

   | Deleted | Replacement |
   |---|---|
   | thin-lens CoC with oblique factor | `coc_px`, 4σ of the exact footprint |
   | `κ c` defocus σ | the second moment, times the detector constant `k_d` |
   | plane of sharp focus | `plane_of_best_focus` |
   | depth-of-field wedge | the limits found on the crate's CoC along three rays |
   | `0.42 λ N / p` | `0.42 λ N_w / p`, the working f-number |

2. **The lens.** The lens is `Lens::new(f, N).with_pupil_magnification(m_p)`, with the new optional
   `CameraSpec::pupil_magnification` (default 1, the old model).
   - **Focus:** the focus distance is measured from the entrance pupil
     (`FocusReference::EntrancePupil`), as every camera-frame depth is. With `m_p = 1` this is the
     thin lens's "from the lens".
   - **Tilt:** `SensorTilt` stays the calibrated (calibration-rs model) tilt that the projection
     uses. The physical tilt is the crate's `physical_tilt_from_model`.

3. **The blur budget** is the crate's, in the detectors' vocabulary, plus two isotropic terms the
   crate does not own:

   ```text
   Σ = k_d² Σ_defocus + (σ_airy² + σ_floor² + 1/12) I + (σ_field² + σ_cra²) I
   ```

   - **`σ_floor` is `CameraSpec::psf_sigma_px`.** That field already was the camera's base blur
     ("lens + pixel sampling"), so no second floor field was added.
   - **`k_d` is `DofModelConfig::detector_ratio`.** It was `coc_blur_scale` before scene version 3;
     the old name is still read. Its default is the crate's `DEFAULT_DETECTOR_RATIO` (1): the
     physical second moment.
   - **`σ_field` and `σ_cra`** (the off-axis aberration and the tilted sensor's chief-ray-angle
     softness) stay CalibLight's empirical terms. They are documented as additions.

4. **The image operator** keeps CalibLight's separable convolution and its multi-level stack for
   now. It is fed the optical part `Σ − I/12`, because the renderer integrates each pixel over its
   area and so already applies the pixel's `1/12`. The shared image operator that etendue-synth is
   building replaces it in a later step.

5. **The dependency.**
   - Until `etendue-optics` 0.4.0 is on crates.io, it is a git revision of etendue main. After
     that, it is the crates.io release.
   - Its public types are nalgebra 0.34's, the same nalgebra calib-light-physics uses.

## Consequences

- Untilted cameras keep their circle of confusion to about 1e-12 px. Tilted cameras lose the
  first-order error and the oblique factor.
- Defocus blur in images and metrics is the second moment. It is about 34 % below the old `0.38 c`
  when defocus dominates and `k_d = 1`. Detector results on rendered images change with it; the
  measurements are in `docs/etendue_optics_parity.md`.
- A camera with `m_p ≠ 1` gets the plane of best focus a real lens has.
- The radiometric throughput (`electrons_per_unit_radiance`) still uses the thin-lens
  magnification `(1 + M)²` without `m_p`. Moving it to the crate's working f-number is a separate
  step (done by the amendment below).
- `CameraSpec::defocus_coc_px`, `effective_psf_aniso_px` and `effective_psf_sigma_px` remain as
  deprecated wrappers over the new API, for vision-guidance.

## Amendment 2026-12-20: light transport and readout come from `etendue-radiometry`

etendue ADR 0013 sets the ecosystem's dependency rules: calib-light designs the light, etendue
judges it, and the formulas both need live once, in two leaf crates on nalgebra 0.34 and libm only:
`etendue-optics` (lens and blur, this ADR) and `etendue-radiometry` (light transport and readout).
calib-light depends on etendue through these two leaves only, never on `etendue-core` or the
rest, and etendue reads calib-light's results only as versioned documents.

6. **`calib-light-physics` and `calib-light-core` call `etendue-radiometry` for every transport
   and readout formula it has, and never reimplement one.** Adaptors that hold calib-light's
   units and clamps are allowed (mm → m, a FWHM in degrees, a `Tagged` value); a second copy of a
   formula is not. What moved:

   | Deleted | Now |
   |---|---|
   | `fresnel_dielectric_sp`, `fresnel_unpolarized`, `fresnel_hemispherical`, `normal_incidence_fresnel` | `fresnel_reflectance_sp`, `fresnel_reflectance`, `fresnel_hemispherical_reflectance`, `fresnel_f0` |
   | `fresnel_conductor_sp` | `fresnel_conductor_sp` |
   | `fresnel_amplitudes` | `fresnel_amplitudes_sp` (a private adaptor keeps the tuple) |
   | Schlick Fresnel of `EmpiricalDielectric` | `fresnel_reflectance` at the index its `F0` gives |
   | GGX `D`, Schlick–Smith `G` | `ggx_ndf`, `smith_g1` (exact Smith) |
   | lobe FWHM → GGX `α` | `principled_roughness` |
   | `cover_double_pass_transmittance` (`LayeredDielectric`), `DiffuseOptics` (station panels) | `PrintTransfer` (`covered`, `air_gap`, `bare`, `with_front`, `with_absorption`): Saunderson under a bonded cover, the plate's exchange over an air gap, the ink's glossy front |
   | Snell cover parallax | `cover_refraction_shift` |
   | point-source irradiance, `cosine_exponent`, the cosine-power intensity | `point_irradiance`, `cosine_power_exponent`, `cosine_power_intensity`, `cosine_power_irradiance` |
   | `lambertian_polygon_irradiance` (and its horizon clip) | `polygon_irradiance` |
   | flat-ring flux and irradiance quadrature, the raised-cosine `ramp` | `tapered_annulus_area`, `tapered_annulus_irradiance_at`, `raised_cosine_ramp` |
   | mirror at the ink plane | `Plane::of_frame(target, −t)`: the cover's top face, where etendue mirrors |
   | `electrons_per_unit_radiance` (thin lens, magnification at the target, `cos⁴`) | `CameraSpec::photometry()`: `sensor_irradiance_per_radiance` through the `etendue-optics` lens at a pixel, or `paraxial_irradiance_per_radiance(N_w) · relative_illumination` for a chief ray; `electrons_per_radiance_s` |
   | `HC_J_NM`, `PLANCK_H`, `SPEED_OF_LIGHT_C` | the leaf's photon energy |
   | readout arithmetic of `readout_pixel_emva1288`, SNR and noise of the renderer and the suite | `Readout`, `readout` (dark current is noise, quantisation counts); the noise draws stay calib-light's |

7. **What stays calib-light's until the leaf has it** (etendue ADR 0013, part C, and what this
   migration found), each marked in the code as awaiting the leaf:
   - C3 polarisers (`polarization.rs`, `polarizer.rs`); C6 the revolved emitter family beyond a
     flat ring without windows or sectors (cones, walls, windows, sectors, overlapping ramps);
     C7 the anti-glare lobe (Gaussian, not GGX); C8 radiosity on arbitrary patches
     (`transport.rs`; the leaf's box solver does not fit an annular station, so its 12-sweep cap
     stays with it).
   - The air-gap plate's specular reflectance and transmittance per direction (the leaf keeps
     its `plate` private), `LayeredDielectric`'s coated top face (`ar_reflectance_scale`, which
     now scales only the specular reflection) and a directional-in print transfer (the leaf's
     assumes diffuse light in).
   - The ink's front under a bonded cover: the leaf's `with_front` charges the 1.57/1.5
     interface its hemispherical reflectance (1.3 % a pass, 2.8 % darker ink at ρ = 0.2); the
     panels take no front there, as before, until etendue decides it.
   - The study KPIs' contrast-to-noise ratio (`study_camera_kpi`, `(e_w − e_b)/√(e_w + σ²)`) is a
     figure of merit of its own, not the readout's SNR; it is unchanged.

8. **Pins.** Both leaves come from one etendue revision, bumped together, until they are on
   crates.io; then the release.

The expected consequences were measured before and after on the nominal-rig station ranking and
the volume study (the real-rig joint ranking was not re-run); the numbers are in
`docs/station_design_report.md` (§12).
