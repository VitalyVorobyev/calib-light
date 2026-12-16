# System Architecture, Server & CLI

---

## Cargo Workspace Layout

```text
calib-light/
├── crates/
│   ├── calib-light-physics/  # Pure physics: Pose3, cameras (BC5, Scheimpflug; DoF via etendue-optics), LED sources,
│   │                         #   BRDF/Fresnel/polarization, irradiance, EMVA 1288 readout
│   ├── calib-light-core/     # Scenes, presets, target patterns, image synthesis, sweeps, optimizers,
│   │                         #   station studies, vision-calibration importer
│   ├── calib-light-eval/     # Real ringgrid (photometric) & calib-targets PuzzleBoard evaluation,
│   │                         #   calibration round-trip
│   ├── calib-light-server/   # Axum REST + static SPA server (port 3030)
│   └── calib-light-cli/      # Headless CLI for scripting, sweeps, and CI benchmarks
├── web/                      # React 19 + TypeScript + Vite + @vitavision/* / lab-ui workbench
├── docs/                     # Problem statement, system design, ADRs, and roadmap
└── book/                     # This mdBook technical handbook
```

---

## Headless CLI (`calib-light-cli`)

Every simulation and detector pipeline runs reproducibly without launching a browser:

```bash
# List built-in public hardware presets
cargo run --release -p calib-light-cli -- presets

# Export a preset JSON for scripted modification
cargo run --release -p calib-light-cli -- dump-preset stereo_highres_cmount -o /tmp/scene.json

# Render a 12-bit/8-bit synthetic image + run detector evaluation
cargo run --release -p calib-light-cli -- render /tmp/scene.json --out-png /tmp/frame.png --eval-detector

# Evaluate an entire 6-DoF pose sweep across all cameras and write CSV
cargo run --release -p calib-light-cli -- sweep /tmp/scene.json --out-csv /tmp/sweep.csv --eval-detector

# Power-matched A/B comparison of two scene configs
cargo run --release -p calib-light-cli -- compare /tmp/base.json /tmp/cand.json

# Import calibrated rig extrinsics, intrinsics, distortion, Scheimpflug tilt & views
cargo run --release -p calib-light-cli -- import-rig /path/to/calib_export.json --sensor imx287 -o /tmp/rig.json
```

Further commands: `suite` (one lighting scene across several rigs), `optimize` (LED geometry and beam), `verify-calibration` (synthetic calibration round-trip), and the station studies `derive-volume`, `annular-study`, `volume-study`, `table-sizing` and `station-design` ([Station illumination](station-illumination.md)). `calib-light <command> --help` lists every option.

---

## REST Server & Interactive Studio (`calib-light-server` + `web/`)

`calib-light-server` exposes JSON endpoints powering the local workbench (`POST /api/irradiance`, `POST /api/render`, `POST /api/sweep`, `POST /api/compare`, `POST /api/material/evaluate`, `POST /api/lighting/optimize-groups`, `POST /api/camera/auto-expose`, `POST /api/import/vision-calibration`).

Inside the Studio UI:
- **`Simple | Expert`** mode switch keeps daily ergonomics focused (`Z` distance, total LED power, wavelength, aperture, focus distance) while unlocking full 6-DoF poses, focal length, pixel pitch, Scheimpflug angles, cover-refraction toggle, and 3D Focus Plane overlay in Expert mode.
- **`Surface Lab`** acts as a virtual optical goniometer sandbox for inspecting directional diffuse/specular lobes, Fresnel polarization suppression, and cover-glass parallax before clicking **Apply to Studio**.
- **`Keep target`** preserves your active target surface, pattern, and dimensions when swapping between hardware presets (`Mono E Ink`, `Stereo 50mm`, `Tri-Cam 405`, `6-Cam Tilt`).
