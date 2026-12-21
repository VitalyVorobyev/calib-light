# CalibLight Development Roadmap

This roadmap tracks the incremental vertical slices from initial architecture through quantitative multi-camera simulation, real detector evaluation, interactive 3D studio, Surface/BRDF Lab, and hardware-grounded optimization.

## Phase 0 — System Design, Roadmap & ADRs (`PR 1`)
- [x] Define generalized problem scope (mono, stereo, tri-camera, and Scheimpflug rigs; flexible mount frames; reflective E Ink and matte targets; RingGrid & PuzzleBoard patterns).
- [x] Document coordinate conventions, radiometric & BRDF equations, camera/Scheimpflug projection, and provenance discipline in [SYSTEM_DESIGN.md](SYSTEM_DESIGN.md).
- [x] Record foundational ADRs in [docs/adrs/](adrs/).

## Phase 1 — Core Physics, Multi-Camera Rigs & Importer (`PR 2`)
- [x] Cargo workspace setup and `calib-light-core` crate.
- [x] Provenance-tagged radiometric units (`Measured`, `Datasheet`, `Assumed`) and spectral curve interpolation.
- [x] 6-DoF transforms, pose sweeps, and strict mount-frame resolution (`World`, `Rig`, `Camera`, `Target`).
- [x] Cosine-power and tabulated polar LED emission profiles with exact hemispherical normalization and parametric layout builders.
- [x] Spectral Lambertian + GGX specular + empirical polarization BRDF and material presets.
- [x] Multi-camera rig model with Brown-Conrady 5 distortion, OpenCV Scheimpflug tilted-sensor homography, optical filters, and EMVA 1288 parameters.
- [x] `vision-calibration` JSON export importer (`rig_extrinsics`, `planar_intrinsics`, `rig_handeye`, `rig_laserline_device`).
- [x] Public datasheet presets (mono IMX287 upward E Ink, stereo IMX265 50 mm C-mount, tri-camera IMX287 rig, 6-camera Scheimpflug 405 nm rig).
- [x] Analytical physics unit tests (inverse-square, cosine incidence, symmetry, superposition, fixed-LED pose invariance, Scheimpflug roundtrips).

## Phase 2 — Patterns, Quantitative Camera Synth & Comparison (`PR 3`)
- [x] Analytic supersampled `RingGrid` (via `ringgrid` layout & codebook) and `PuzzleBoard` (via `calib-targets` code maps) pattern synthesis with ground-truth feature positions.
- [x] Quantitative camera synthesis: ray-plane intersection, BRDF, $\cos^4\theta$ & thin-lens throughput, spectral QE, PSF blur, deterministic Poisson/read noise, saturation, and CRLB localization proxy.
- [x] Parallel pose-sweep evaluator and A/B layout comparison (enforcing identical poses and shared irradiance scales, tracking total optical power).

## Phase 3 — Real Rust Detector Localization Evaluation (`PR 4`)
- [x] `calib-light-eval` crate wrapping `ringgrid` and `calib-targets` (`PuzzleBoard`).
- [x] Ground-truth correspondence matching reporting detection rate, signed bias `(dx, dy)`, RMS, p95, and max localization errors.
- [x] Integration tests covering clean fronto-parallel targets, tilted Scheimpflug cameras, and glare/saturation degradation.

## Phase 4 — Local Server & Headless CLI (`PR 5`)
- [x] `calib-light-server` (Axum HTTP/JSON server with static SPA hosting and REST endpoints).
- [x] `calib-light-cli` (`presets`, `dump-preset`, `render`, `sweep`, `compare`, `import-rig`; later `suite`, `optimize`, `derive-volume`, `annular-study`, `volume-study`, `table-sizing`, `verify-calibration`).

## Phase 5 — Interactive 3D Studio Built on `lab-ui` (`PR 6` & `PR 7`)
- [x] `web/` workspace using Bun, React 19, Vite 8, Tailwind v4, Zustand, and `@vitavision/*` packages (`ui`, `workbench`, `stage2d`, `overlays`, `charts`, `three`, `three-react`).
- [x] 3D rig/frustum/LED/target viewport, live irradiance heatmap + cursor readout, predicted camera image + saturation/glare/detector overlays.
- [x] Pose sweep dashboard, A/B layout comparison with locked color scales, scene save/load, `vision-calibration` JSON import, and CSV/JSON export.

## Phase 5.5 — Studio UX v2, Multi-Layer Surface/BRDF Lab & Group Optimizer
- [x] Zero-scroll tabbed Studio control panel with `Simple | Expert` complexity mode (`Z`-only working distance and unified power/wavelength in Simple mode; full 6-DoF pose and per-LED edits in Expert mode).
- [x] One-click button groups (`ChoiceGroup` / `SegmentedControl`) replacing all dropdown `<Select>` inputs, plus automatic LED/bandpass-filter mismatch detection and 1-click alignment.
- [x] Explicit multi-layer `LayeredDielectric` (cover Fresnel, Beer-Lambert spacer, depolarizing pigment substrate, cover refraction parallax) and `Conductor` (metallic complex Fresnel) BRDF models with 5 built-in presets (`E Ink AG`, `E Ink Gloss`, `Ceramic`, `Paper`, `Metal`).
- [x] Dedicated **Surface Lab** workspace (`SurfaceControls`, `SurfaceGoniometer3D` with live 3D BRDF lobes, `SurfaceChartsPanel` with angular/spectral/polarization analysis) and explicit **Apply to Studio** workflow.
- [x] Per-group LED uniformity optimizer (`optimize_group_scales` via linear superposition), camera auto-exposure solver (`suggest_camera_exposure`), and A/B synthesized **Camera Frame** comparison mode.

## Phase 6 — Optical Realism, Configurable Optics & Technical Handbook (`Stage 3`)
- [x] Configurable camera optical system (`focal_length_mm`, `focus_distance_m` + `Focus Z`, `f_number`, `pixel_pitch_um`, resolution, base PSF $\sigma$, `Sync to All` in multi-camera rigs) and `Light`/`Camera` controls in Studio (`SceneControls.tsx`).
- [x] Spatially varying thin-lens Depth-of-Field (`defocus_coc_px`) with exact 3D Scheimpflug Plane of Sharp Focus (`posf_plane_cam` + 3D focus-plane viewport overlay), Airy disk diffraction ($\sigma_{\text{diff}}$), and Gaussian blur stack (`convolve_spatially_varying_gaussian`).
- [x] Snell's law cover-glass refraction parallax shift integrated into synthetic frame rendering (`RenderOptions::apply_cover_parallax`) and finite LED emitter area GGX specular broadening (`emitter_radius_mm`).
- [x] Engineering **CalibLight Handbook** (`book/` built with `mdBook` + `mdbook-katex`) deployed via GitHub Pages (`.github/workflows/book.yml`), including a dedicated cobot/camera measurement protocol.

## Phase 7 — Multi-Device Fleet Optimization, Optical Modifiers & Hardware Grounding
- [x] Editable & documented hardware presets (`Rig` & `Camera` catalogs with notes, sensors, filters, and working-distance specs).
- [x] Symmetrical per-axis LED orientation (`aim_tilt_deg`: Rx, Ry, Rz), **Dual-Bank** alternating wavelength emission (`secondary_wavelength_nm`, `secondary_power_fraction`), and **Optical Modifiers** (`Diffuser`, `IndirectReflector`, `GlareBaffle`) for glare avoidance and beam shaping.
- [x] Configurable DoF & oblique tilted-sensor blur modeling (`DofModelConfig`, `Gaussian` / `PillboxDisk` CoC kernels, `oblique_tilt_blur_scale`) + 1D **DoF Wedge** focus-depth sweep profiler.
- [x] **Multi-Device Fleet Evaluation** (`evaluate_fleet_lighting`) scoring a single shared lighting setup integrals/worst-case across heterogeneous camera/target rigs, plus automated **System Optimizer** (`optimize_lighting_system`), live **Pareto frontier** trade-offs, and before/after **Rust detector verification** (`ringgrid` / `PuzzleBoard`).
- [ ] Empirical BRDF & spectral reflectance fitting from captured cobot + LED + reference-target frame sequences (moving parameters from `Assumed` to `Measured`, with goniometer JSON/CSV import in Surface Lab).
- [ ] Pose-dependent per-group LED power optimization across full pose sweeps for Pareto frontiers (exposure vs power vs worst-case localization error).
- [ ] Laser-line / illumination cross-talk checks and optional external ray-tracing validation (Mitsuba 3 / Optiland) for secondary reflectors and baffles.
- [x] **Current design in the Station workspace**: the soft-edged flat light table (`docs/assets/station_design/table_r90_350_z0_soft.json`, served embedded by `GET /api/station-design/soft-table`) opens by default as hardware in 3-D (diffuser with its radiance profile, sensor head, e-reader target, breadboard; working range, fields of view, mirror rays and a cutaway as toggles), with its rendered evidence and the light's levels over each rig's working range; any station document opens from a file (`POST /api/station-design/open`). The volume study's 8×3 table and the other candidates stay under *Earlier studies*.

## Phase 8 — Packaging, Cross-Platform Installers & Release Strategy
- [x] **Standalone Single-Binary Server & CLI**:
  - Embed built `web/dist` assets directly into `calib-light-server` (via `rust-embed` under feature `embed-web`, with `--open` browser launch and `--static-dir` override) so bench machines run the full Studio from a single binary with zero Node/Bun runtime requirements.
  - Ship prebuilt archives (`.tar.gz`, `.zip`) plus cross-platform one-line installers (`scripts/install.sh` for macOS arm64/x86_64 & Linux x86_64; `scripts/install.ps1` for Windows x86_64) with `SHA256SUMS.txt` verification (and future Homebrew tap formula).
- [ ] **Native Desktop Installers (Tauri v2 Shell)**:
  - Bundle `calib-light-core`, `calib-light-eval`, and the React/Vite Studio into a local-first desktop app (`calib-light-desktop`) with native file dialogs for project JSON / `vision-calibration` imports:
    - **macOS (`aarch64` & `x86_64` / Universal)**: signed & notarized `.dmg` and `.app`.
    - **Windows (`x86_64`)**: `.msi` (WiX) and `.exe` (NSIS) installers.
    - **Linux (`x86_64`)**: `.AppImage`, `.deb`, and `.rpm` packages.
- [x] **Versioning, CI/CD Matrix & Supply-Chain Integrity**:
  - Adopt Semantic Versioning (`v0.x` public previews through Phase 7 measurement-schema stabilization, then `v1.0.0`).
  - Tag-triggered (`v*`) GitHub Actions release pipeline (`.github/workflows/release.yml`) building across `macos-15` (`aarch64` & `x86_64`), `ubuntu-22.04` (`x86_64`), and `windows-latest` (`x86_64`) with `SHA256SUMS.txt` checksums and installers.
  - Publish `calib-light-core` and `calib-light-eval` crates to `crates.io` once `SceneConfig` and BRDF APIs reach `v1.0` stability.
