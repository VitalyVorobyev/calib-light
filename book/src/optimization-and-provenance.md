# Optimization, Provenance & Verification

*Implementation: `crates/calib-light-core/src/optimize.rs`, `crates/calib-light-core/src/units.rs`*

---

## Linear-Superposition Group Balance Optimizer

When multiple LED groups illuminate an angled target, symmetry breaks: nearer bars over-illuminate one edge while distant bars fall off by $1/r^2$. Because irradiance combines linearly across groups ($\mathbf{E}(\boldsymbol{\alpha}) = \sum_g \alpha_g \mathbf{e}_g$), `optimize_group_scales` computes each group's spatial basis map $\mathbf{e}_g \in \mathbb{R}^{N_x N_y}$ **once** and solves a projected gradient / Gauss–Newton problem to minimize the irradiance coefficient of variation (CV):

$$
\min_{\boldsymbol{\alpha} \in [0.05, 4]^G} \frac{\operatorname{std}\!\left(\sum_g \alpha_g \mathbf{e}_g\right)}{\operatorname{mean}\!\left(\sum_g \alpha_g \mathbf{e}_g\right)},
$$

optionally re-normalizing $\boldsymbol{\alpha}$ after each step so total emitted optical power matches the baseline (`preserve_total_power = true`). This achieves tighter uniformity across tilted targets in `< 5 ms` without changing electrical power budgets.

---

## Auto-Exposure & Spectral Mismatch Diagnostics

`suggest_camera_exposure` solves for the exposure duration $t_{\text{exp}} \in [0.05, 50.0]\text{ ms}$ that places mean target white DN at $70\%$ of usable ADC dynamic range (preserving headroom against specular highlights while maximizing SNR).

Before rendering, `check_filter_led_mismatch` evaluates every active source's wavelength against `camera.filter.transmission(wavelength_nm)`. If all active LEDs suffer $< 10\%$ transmission (for example, driving $525\text{ nm}$ LEDs behind a $405\text{ nm}$ OD 3.0 bandpass filter), CalibLight immediately flags the mismatch in both the UI and API rather than silently returning dark frames. For heterogeneous camera fleets combining bandpass-filtered and visible-band sensors, enabling **Dual-Bank** wavelengths ($\lambda_1 + \lambda_2$) lets one physical layout satisfy every station without filter swaps.

---

## Multi-Device Fleet Evaluation & System Optimizer

Rather than tuning lighting for a single pose in isolation, `evaluate_fleet_lighting` evaluates one candidate `LightingLayout` across a fleet of multiple calibration rigs and sweep poses (`FleetEntry`), scoring both **integral** (mean uniformity CV, mean contrast, pass rate) and **worst-case** (`worst_glare_p95`, `min_contrast`, `max_coc_p95_px`) objectives.

`optimize_lighting_system` searches over physical lighting geometry and beam parameters (standoff, ring radius, FWHM, aiming tilt, total optical power, and dual-bank split) via coordinate refinement / Nelder–Mead simplex to maximize worst-case contrast and uniformity while suppressing `glare_p95` and saturation. Alongside the single best configuration, the optimizer retains a non-dominated **Pareto frontier** (`pareto_front: Vec<ParetoPoint>`) trading worst-case glare against contrast, irradiance uniformity, and required optical power, and pairs with `POST /api/optimize/verify-detector` to verify before/after detection accuracy on the production `ringgrid` and `calib-targets` Rust detectors.

---

## Provenance Tagging Discipline

Every uncertain physical constant in `calib-light-core` carries a `Tagged<T>` wrapper recording its `Provenance`:

- **`Measured`**: Fitted directly from laboratory measurements on target hardware (photometer, integrating sphere, goniometer, or EMVA 1288 PTC bench).
- **`Datasheet`**: Sourced from public manufacturer component specifications (e.g., Sony IMX287 $6.9\,\mu\text{m}$ pitch, $33\,\text{ke}^-$ full well; IMX265 $3.45\,\mu\text{m}$ pitch; BK7 $n = 1.51$).
- **`Assumed`**: Engineering prior awaiting measurement (e.g., cover AR factor, GGX roughness, uncalibrated LED flux, ambient indoor irradiance).

Outputs surface `is_radiometrically_calibrated` (`true` only if all active sources and ambient irradiance are `Measured` or `Datasheet`), preventing uncalibrated priors from being mistaken for absolute hardware truth.

---

## Automated Verification Matrix

| Test Name | Crate | Property Verified |
|---|---|---|
| `analytical_single_led_on_axis_inverse_square_and_cosine` | `core` | Closed-form $I(\theta)/r^2$ & $\cos\theta_i$ to $< 10^{-12}$ |
| `ring_rotational_symmetry_and_linear_superposition` | `core` | Symmetry & exact $\mathbf{E}_{A+B} = \mathbf{E}_A + \mathbf{E}_B$ |
| `fixed_leds_stay_stationary_while_target_mounted_leds_move` | `core` | Strict `World`/`Rig`/`Camera` vs `Target` invariance |
| `scheimpflug_matches_opencv_and_project_unproject_roundtrip` | `core` | OpenCV tilted-sensor parity & $< 10^{-10}\text{ m}$ roundtrip |
| `fresnel_layered_brdf_parallax_and_material_presets_behave_physically` | `core` | Brewster $R_p = 0$, conductor $(n,k)$, parallax shift |
| `thin_lens_dof_diffraction_scheimpflug_posf_and_finite_led_physics` | `core` | Zero CoC on Scheimpflug PoSF, $N^2$/$N$ scaling, finite LED softening |
| `cover_glass_refraction_shifts_oblique_pattern` | `core` | Snell's law pattern shift on oblique layered dielectric |
| `group_optimizer_improves_tilted_uniformity_and_auto_expose_hits_target` | `core` | CV reduction, power preservation, filter-mismatch detection |
| `clean_fronto_parallel_ringgrid_detects_accurately` | `eval` | Coded RingGrid detection + photometric refinement |
| `stereo_50mm_plain_origin_dots_detects_with_photometric_refinement` | `eval` | 85/85 markers, $< 0.08\text{ px}$ RMS on 50 mm stereo rig |
| `clean_fronto_parallel_puzzleboard_detects_accurately` | `eval` | Self-identifying PuzzleBoard corner localization |
| `scheimpflug_tilted_sensor_matches_ground_truth` | `eval` | Tilted sensor PuzzleBoard agreement with analytical GT |
| `dof_defocus_degrades_ringgrid_rms_and_cover_parallax_adds_bias` | `eval` | Defocus CoC increase & oblique cover-glass bias |
