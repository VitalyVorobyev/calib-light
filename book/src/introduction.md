# CalibLight Handbook

**CalibLight** is a quantitative radiometric simulation, optical imaging, and illumination-design workbench written in Rust and React (`@vitavision/*` / `lab-ui`) for high-precision machine-vision camera calibration.

The project originates from a concrete metrology problem: an upward-looking industrial sensor (or multi-camera / Scheimpflug rig) observes a **cobot-carried reflective calibration target** — originally a programmable E Ink display behind an optically thick cover glass, and more generally ceramic plates, matte paper, or brushed metal targets — moved across a full 6-DoF calibration envelope.

---

## Why Uniform Irradiance Is Not Enough

In many vision setups, LED rings or bars are evaluated solely by whether target irradiance $E(x, y)$ looks bright and uniform. For sub-0.1 px camera calibration, irradiance uniformity alone is misleading:

1. **Specular glare collapses local edge contrast.** A cover glass or glossy surface creates narrow Cook–Torrance / Fresnel highlights at oblique cobot angles where white-to-black Michelson contrast drops even if total irradiance is high.
2. **Ambient suppression drives active-to-ambient ratio.** Short exposures ($\le 2\text{ ms}$) freeze cobot motion and keep ambient light negligible only when LED radiant flux, beam divergence, lens $f/\#$, and bandpass filtering stay aligned.
3. **Scheimpflug tilt & depth of field reshape edge sharpness.** Tilted sensors shift the 3D Plane of Sharp Focus (PoSF) drastically via the hinge rule; parts of a planar target outside the depth of field suffer spatially varying blur that increases feature localization variance.
4. **Detector physics decides accuracy, not visual beauty.** CalibLight renders calibrated 12-bit/16-bit synthetic frames and evaluates them directly with production Rust detectors (`ringgrid` with `CircleRefinementMethod::Photometric`, and `calib-targets` `PuzzleBoard`) against analytical projected ground truth.

---

## Model Scope & Honest Physical Boundaries

CalibLight is engineered as a fast, deterministic, analytical/first-principles engineering simulator — **not** an offline Monte Carlo path tracer. Every assumption and boundary is documented explicitly:

| Subsystem | First-Principles Model Implemented | Explicit Boundary / Idealization |
|---|---|---|
| **Emitters** | SI radiant flux (W), exact normalized $\cos^m\theta$ or tabulated polar intensity, inverse-square falloff, $\cos\theta_i$, finite emitter radius GGX broadening | No LED junction heating/thermal droop; no multi-bounce enclosure inter-reflections |
| **Targets** | 3-layer `LayeredDielectric` (Fresnel + the print under a bonded cover with absorption, Saunderson + depolarizing substrate + Snell cover parallax; from `etendue-radiometry`), `Conductor` complex Fresnel, `EmpiricalDielectric` + GGX | Single-scattering cover model (no volumetric subsurface BSSRDF); no micro-facet shadowing between printed black/white ink |
| **Optics** | Pinhole + Brown-Conrady 5 (exact Jacobian undistort), OpenCV Scheimpflug homography, the camera equation of `etendue-radiometry` (working $f/\#$, exit pupil, tilted sensor), bandpass OD, exact defocus footprint, plane of best focus and blur budget from `etendue-optics` (pupil magnification), Airy diffraction | Ideal lens (no longitudinal chromatic aberration or Petzval field curvature); separable PSF blur stack rather than wave-optics FFT |
| **Sensor** | Spectral QE ($\text{e}^-/\gamma$), dark current, Poisson shot noise, Gaussian read noise, full-well clipping, gain & black level | Fixed-pattern noise (PRNU/DSNU) not injected by default |
| **Detectors** | Real `ringgrid` & `calib-targets` binaries run on synthesized frames vs exact analytical `project_world` ground truth | Detector input is linear 8-bit `gray_u8` (`Synth::to_gray_image`) matching standard detector crate APIs |

---

## Built-In Verification Suite

Every claim in this handbook maps directly to code in `crates/calib-light-core` and `crates/calib-light-eval` and is covered by automated Rust unit and integration tests (`cargo test --workspace`):

- **12 analytical & synthesis physics tests** in `calib-light-core` (inverse-square, incidence cosine, Brewster-angle extinction, complex conductor Fresnel, rotational symmetry, linear superposition, mount-frame invariance, OpenCV Scheimpflug roundtrips, cross-polarization glare suppression, group uniformity optimization, thin-lens PoSF CoC extinction, and cover-glass refraction parallax).
- **6 end-to-end detector localization tests** in `calib-light-eval` (`RingGrid` coded & plain origin-dots with photometric refinement, `PuzzleBoard`, Scheimpflug tilted sensors, stereo 50 mm C-mount rigs at `< 0.08 px` RMS, defocus degradation, and saturation failure).
