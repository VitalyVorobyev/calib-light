# CalibLight

[![Handbook](https://img.shields.io/badge/handbook-GitHub%20Pages-0ea5e9)](https://vitalyvorobyev.github.io/calib-light/)
[![License](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](#license)
[![Rust](https://img.shields.io/badge/rust-1.93%2B-orange.svg)](https://www.rust-lang.org)

**CalibLight** is a local-first radiometric illumination, optical imaging, and calibration-target workbench built in **Rust** and **React** (`@vitavision/*` / `lab-ui`) for high-precision machine-vision calibration.

It lets camera and optical engineers co-design LED geometry, wavelengths, polarization, lenses, apertures, focus planes, and reflective calibration targets across full **6-DoF pose envelopes** — and immediately verify feature localization accuracy with real Rust detectors (`ringgrid` photometric refinement and `calib-targets` `PuzzleBoard`) rather than guessing from irradiance maps alone.

![CalibLight Studio — Stereo 50mm C-Mount Rig with Photometric RingGrid Evaluation](docs/assets/studio-stereo-50mm.png)
*Stereo IMX265 50 mm C-mount rig (`120 mm` baseline, dual `630 nm` LED bars) illuminating a `9×10` hexagonal `RingGrid` (`Origin Dots`) target: live 3D irradiance overlay alongside synthesized 12-bit camera capture reaching `85/85 (100%)` photometric ring localization at `0.009 px` RMS.*

---

## Visual Tour

### Surface / BRDF Goniometer Lab

Calibration targets behave very differently at oblique angles: an E Ink display sits behind cover glass, whereas ceramic, paper, or bare metal respond completely differently to polarized light and grazing incidence. The dedicated **Surface Lab** provides a virtual 3D optical goniometer with movable test source/observer, explicit 3-layer `LayeredDielectric` (Fresnel + Beer–Lambert + depolarizing microcapsules + Snell cover parallax) and `Conductor` models, angular glare vs. contrast plots, and an explicit **Apply to Studio** workflow.

![CalibLight Surface Lab — 3D Optical Goniometer and Angular BRDF Analysis](docs/assets/surface-brdf-lab.png)
*Virtual optical goniometer inspecting `E Ink AG` (`LayeredDielectric`) at `30°` incidence: live diffuse/specular BRDF lobes, `157 µm` cover-glass refraction parallax readout, and specular contrast-collapse plot.*

### Configurable Optics, Depth of Field & Scheimpflug Focus Planes

Switch between **`Simple`** and **`Expert`** modes without leaving the workbench: adjust working distance, focal length, aperture (`f/2`–`f/11`), focus distance (`Focus Z`), pixel pitch, bandpass filters, polarizer orientation, Scheimpflug sensor tilts $(\tau_x, \tau_y)$, and preview the tilted **3D Plane of Sharp Focus** alongside spatially varying Circle-of-Confusion blur and cover-glass refraction shifts.

![CalibLight Studio — 6-Camera Scheimpflug 405nm Rig with Tilted Plane of Sharp Focus](docs/assets/studio-scheimpflug-focus.png)
*Six-camera IMX287 Scheimpflug rig ($\tau_y = 14.83^\circ$, `405 nm` bandpass) with **Focus Plane** (`PoSF 75.5°`), `PSF σ = 1.34 px`, and `calib-targets` PuzzleBoard detecting `63/63 (100%)` corners.*

---

## Key Capabilities

- **True SI Radiometry & Multi-Wavelength LED Emission**: Exact hemispherical normalization of $\cos^m\theta$ and tabulated polar curves, inverse-square falloff, $\cos\theta_i$ incidence, linear group superposition, finite emitter area GGX highlight softening, symmetrical per-axis `(Rx, Ry, Rz)` LED aim tilting, **Dual-Bank** alternating wavelength LEDs ($\lambda_1 + \lambda_2$), and optical modifiers (diffusers, indirect reflectors, glare baffles) with strict `World` / `Rig` / `Camera` / `Target` mount frames.
- **Explicit Multi-Layer BRDF & Polarization**: Exact $(R_s, R_p)$ Fresnel for dielectrics (Brewster extinction) and complex $(n, k)$ conductors, the print under a bonded cover (Saunderson), depolarizing subsurface substrates vs. polarized first-surface glare, and Snell's law cover-glass refraction parallax.
- **Depth of Field, Blur & Scheimpflug Optics**: Brown–Conrady 5 distortion with analytic-Jacobian undistortion, OpenCV Scheimpflug homography, the camera equation and EMVA 1288 readout from the ecosystem's light-transport leaf [`etendue-radiometry`](https://github.com/VitalyVorobyev/etendue/tree/main/crates/etendue-radiometry); focus, plane of best focus, exact defocus footprint, diffraction and the blur budget from the ecosystem's lens model [`etendue-optics`](https://github.com/VitalyVorobyev/etendue/tree/main/crates/etendue-optics) (pupil magnification included), configurable image kernels (`Gaussian` / `PillboxDisk`), and 1D DoF Wedge profiling.
- **EMVA 1288 Sensor Pipeline & Detector Evaluation**: Spectral QE ($\text{e}^-/\gamma$), dark current, deterministic Poisson shot + Gaussian read noise, full-well clipping, CRLB edge-localization noise floor proxy, and automated matching with `ringgrid` (`CircleRefinementMethod::Photometric`) and `calib-targets` (`PuzzleBoard`).
- **Multi-Device Fleet Evaluation & System Optimizer**: Integral pass-rate and worst-case metrics across heterogeneous camera/target rigs (with one-click Dual-Bank filter conflict fix), Nelder–Mead / coordinate-descent lighting & exposure optimization with live **Pareto frontier** trade-offs, before/after **Rust detector verification**, provenance tagging (`Measured`, `Datasheet`, `Assumed`), and `vision-calibration` JSON rig/pose import.

---

## Documentation & Technical Handbook

The physics derivations, explicit model boundaries, automated verification matrix, and step-by-step **Cobot & Camera Measurement Protocol** are published in the **CalibLight Handbook**:

- **[CalibLight Handbook (GitHub Pages)](https://vitalyvorobyev.github.io/calib-light/)** *(source in [`book/`](book/))*; frames, transform names (`a_se3_b`), units and wire formats are on its **[Conventions](https://vitalyvorobyev.github.io/calib-light/conventions.html)** page
- **[System Architecture & Design](docs/SYSTEM_DESIGN.md)**
- **[Station design report](docs/station_design_report.md)**: one static light station for three sensors (each in its own working range) and the display target, with station documents in [`docs/assets/station_design/`](docs/assets/station_design)
- **[Illumination concepts](docs/illumination_concepts.md)**: what a ring centre needs from light, what the target's glossy cover mirrors into the cameras, and a dozen ways to light a station compared from first principles before any tuning
- **[Cell objective record](docs/measurements/cell_objective_p29.md)**: a station's light judged analytically on the light field (`calib-light cell validate`), checked against rendered stations
- **[Cell light search record](docs/measurements/cell_search_p29.md)**: the light searched on what the cell objective validated (`calib-light cell optimize`), against the known stations on the same predictor
- **[Development & Release Roadmap](docs/ROADMAP.md)**
- **[Problem Scope](docs/PROBLEM.md)** · **[Research Notes](docs/RESEARCH.md)** · **[Architecture Decision Records](docs/adrs/)**

---

## Quick Install (Zero Dependencies)

Run the full **CalibLight Studio** web UI + Rust engine from a standalone prebuilt binary (no Git, Rust, or Bun required):

**macOS / Linux:**

```bash
curl -fsSL https://github.com/VitalyVorobyev/calib-light/releases/latest/download/install.sh | sh
calib-light-server --open
```

**Windows (PowerShell):**

```powershell
irm https://github.com/VitalyVorobyev/calib-light/releases/latest/download/install.ps1 | iex
calib-light-server --open
```

Both `calib-light-server` (with embedded Web UI) and `calib-light` (headless CLI) are installed along with SHA-256 verification.

---

## Quickstart (From Source)

### 1. Run All Rust Tests & Lints

```bash
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
```

### 2. Development Mode (Rust API + Hot-Reload Web Studio)

Start the local Rust simulation server:

```bash
cargo run -p calib-light-server
```

In a second terminal, start the frontend workbench (requires [Bun](https://bun.sh)):

```bash
cd web && bun install && bun run dev
```

Open `http://127.0.0.1:5173`.

### 3. Single-Server Production Mode

```bash
cd web && bun install && bun run build && cd ..
cargo run --release -p calib-light-server -- --static-dir web/dist
```

Open `http://127.0.0.1:3030`. The **Station** workspace opens on the current design, the soft-edged flat light table (luminous r 90–350 mm, 405 nm), drawn as hardware in 3-D with its rendered evidence and the levels its light gives each rig; *Open station document…* reads any document `calib-light station-design --export` writes.

### 4. Headless CLI

```bash
cargo run --release -p calib-light-cli -- presets
cargo run --release -p calib-light-cli -- dump-preset stereo_highres_cmount -o /tmp/scene.json
cargo run --release -p calib-light-cli -- render /tmp/scene.json --out-png /tmp/frame.png --eval-detector
cargo run --release -p calib-light-cli -- sweep /tmp/scene.json --out-csv /tmp/sweep.csv --eval-detector
cargo run --release -p calib-light-cli -- import-rig /path/to/calib_export.json --sensor imx287 -o /tmp/rig.json
```

---

## Workspace Layout

| Path | Role |
|---|---|
| [`crates/calib-light-physics`](crates/calib-light-physics) | Pure physics: poses, cameras (distortion, Scheimpflug; focus and blur through `etendue-optics`), LED sources, multi-layer BRDF and polarization, irradiance, EMVA 1288 readout |
| [`crates/calib-light-core`](crates/calib-light-core) | Scenes and presets, target patterns, image synthesis, sweeps, optimizers, station studies, `vision-calibration` importer |
| [`crates/calib-light-eval`](crates/calib-light-eval) | Production Rust detector evaluation (`ringgrid` photometric & `calib-targets` PuzzleBoard) |
| [`crates/calib-light-server`](crates/calib-light-server) | Local Axum REST API and static SPA host |
| [`crates/calib-light-cli`](crates/calib-light-cli) | Headless CLI for scripting sweeps, A/B comparisons, and CI regression checks |
| [`web/`](web) | React 19 + TypeScript + Tailwind v4 + Three.js interactive workbench (`@vitavision/*` / `lab-ui`) |
| [`book/`](book) | KaTeX-enabled `mdBook` technical handbook & cobot measurement protocol |
| [`docs/`](docs) | Architecture, ADRs, problem specification, screenshots, and roadmap |

---

## License

Dual-licensed under either of:

- **MIT License** ([`LICENSE-MIT`](LICENSE-MIT))
- **Apache License, Version 2.0** ([`LICENSE-APACHE`](LICENSE-APACHE))

at your option. Unless you explicitly state otherwise, any contribution intentionally submitted for inclusion in the work by you, as defined in the Apache-2.0 license, shall be dual licensed as above, without any additional terms or conditions.
