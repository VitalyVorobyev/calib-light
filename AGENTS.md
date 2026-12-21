# AGENTS.md — CalibLight Coding & Engineering Guide

## Workspace Layout

- `crates/calib-light-physics`: Pure physics, no I/O and no `getrandom` (consumed by vision-guidance by git rev): `Pose3`, `CameraSpec`/`CameraRig` (pinhole + Brown-Conrady 5, OpenCV Scheimpflug; focus and blur through `etendue-optics`), LED sources, optical modifiers and mount frames, BRDF/Fresnel/polarization (`EmpiricalDielectric`, `LayeredDielectric`, `Conductor`), irradiance, EMVA 1288 readout and PSF convolution (light transport and readout through `etendue-radiometry`), `Tagged<T>` provenance.
- `crates/calib-light-core`: Simulation on top of the physics: scenes and presets, target patterns and the target frame (`target_frame`), image synthesis, pose sweeps and metrics, fleet evaluation (`suite.rs`), optimizers, the `vision-calibration` importer, and the station studies (sector masks, transport, volume fields, KPIs, flat-table search), and the cell objective (`cell`: a station's light judged analytically on the light field, its validation against etendue's rendered stations, the light search on what validated).
- `crates/calib-light-eval`: Detector evaluation (`ringgrid` photometric refinement and `calib-targets` `PuzzleBoard`) against analytic ground truth, the calibration round-trip, and the station-study detector checks.
- `crates/calib-light-server`: Local Axum HTTP/JSON server (`/api/*`) and static SPA host.
- `crates/calib-light-cli`: Headless CLI `calib-light` (`presets`, `dump-preset`, `render`, `sweep`, `compare`, `import-rig`, `suite`, `optimize`, `derive-volume`, `annular-study`, `volume-study`, `table-sizing`, `station-design`, `cell`, `verify-calibration`).
- `web/`: React 19 + TypeScript + Vite 8 + Tailwind v4 + Zustand + `@vitavision/*` (`ui`, `workbench`, `stage2d`, `overlays`, `charts`, `three`, `three-react`).
- `book/`: KaTeX-enabled `mdBook` technical handbook & cobot measurement protocol.
- `docs/`: Architecture docs, ADRs, roadmap, and screenshots.

## Physics, Coordinates & Schema Invariants

1. **SI Units**: Internal computation uses meters (`m`), Watts (`W`), irradiance (`W/m^2`), radiance (`W/(m^2 sr)`), wavelengths (`nm`), exposure (`ms`), and micrometers (`um`) / millimeters (`mm`) / degrees (`deg`) only where explicitly suffixed in field names.
2. **Coordinate Frames** (reference: `book/src/conventions.md`):
   - Transforms are named `a_se3_b` and map `b` coordinates to `a` (calibration-rs ADR 0009): `world_se3_rig`, `cam_se3_rig`, `world_se3_target`, `station_se3_target`. Never name a transform by its inverse. A renamed serialized field keeps its old name as `#[serde(alias = …)]`.
   - `Pose3` is `{"rotation": [qx, qy, qz, qw], "translation": [tx, ty, tz]}` in meters (nalgebra `Isometry3` serde).
   - World is right-handed, `+Z` up. Camera frame follows OpenCV (`+X` right, `+Y` down, `+Z` forward).
   - Target frame: centred, `+X` print-right, `+Y` print-down, front face normal `(0, 0, -1)` (`target_frame::TARGET_FRONT_NORMAL`). etendue and lab-ui use `Rx(π)` of it (front `+Z`, print-down `-Y`); convert only through `calib_light_core::target_frame`.
3. **MountFrame Strictness**: `World`, `Rig`, and `Camera` mounted sources & modifiers stay stationary as the calibration target sweeps through poses; only `MountFrame::Target` moves with `target_pose`.
4. **Optics come from `etendue-optics`** (ADR 0006, `calib_light_physics::optics`): lens, focus, plane of best focus, circle of confusion, depth of field, diffraction and the blur budget are calls into the crate, never reimplemented here. Blur is a covariance in px² in calibration-rs's detector vocabulary (the pixel's `1/12` included, `σ = √(tr Σ / 2)`); CalibLight adds only `σ_field` and `σ_cra`, and the image kernel takes `Σ − I/12`. `focus_distance_m` is measured from the entrance pupil (the centre of projection); `sensor_tilt` is the calibrated tilt, and the physical one comes from the crate's conversion with `pupil_magnification`. Until etendue-optics is on crates.io it is a git revision of etendue main; its public types are nalgebra 0.34's, the version calib-light-physics uses.
5. **Light transport and readout come from `etendue-radiometry`** (ADR 0006 amendment, etendue ADR 0013): Fresnel (dielectric, conductor, hemispherical), GGX and Smith, the print under a cover (`PrintTransfer`), point, cosine-power, polygon and tapered-annulus irradiance, the camera equation (`CameraSpec::photometry`) and the EMVA readout (`CameraSpec::readout`) are calls into the leaf, never reimplemented here; thin adaptors for calib-light's units and clamps only. What the leaf does not have yet (polarisers, the revolved emitter family, the anti-glare lobe, radiosity on arbitrary patches, absorbers and discs inside the box radiosity, smooth wall radiance along a ray, bouncing lights that are not rectangles) stays here, marked as awaiting it. calib-light depends on etendue through `etendue-optics` and `etendue-radiometry` only (one etendue revision for both until they are on crates.io), never on `etendue-core`; etendue reads calib-light only through versioned documents and `calib-light-server`'s HTTP API (etendue ADR 0014: its studio runs the server as a child; a breaking API change is a breaking calib-light release).
6. **Provenance Discipline**: `Tagged<T>` carries `Measured | Datasheet | Assumed`. Never silently promote `Assumed` values to `Measured` or `Datasheet`.
7. **Serialized documents** (reference: `book/src/conventions.md`, "Serialized documents"): follow calibration-rs's serde contract. Enums are `#[serde(tag = …, rename_all = "snake_case")]` with the tag `type` for camera-model parameters (`DistortionModel`, `SensorTilt`), `mode`/`status` for a mode or status, and `kind` for every other document or API enum. Any new field on a serialized struct **must** carry `#[serde(default)]` (and `skip_serializing_if` where appropriate) so older files deserialize. A renamed field keeps the old name as `#[serde(alias = …)]`; a renamed tag key goes through `calib_light_physics::serde_compat` (`#[serde(remote = "Self")]` + `legacy_tag_serde!`) with a test that the old spelling reads and the new one is written. A renamed scene name bumps `SCENE_SCHEMA_VERSION` (documented on the constant and in the book) and is mirrored in `web/src/api/legacy.ts`.

## Frontend / UI Conventions

- Use `@vitavision/ui`, `@vitavision/workbench`, `@vitavision/stage2d`, `@vitavision/overlays`, `@vitavision/charts`, and `@vitavision/three-react` primitives.
- Prefer one-click `ChoiceGroup` / `SegmentedControl` over native `<select>` dropdowns.
- Keep the Studio left control rail ergonomic and zero-scroll across its outer shell (tabbed `Scene | Target | Light | Camera` with `Simple | Expert` complexity separation).
- When modifying `calib-light-core` or `calib-light-server` API payloads, keep `web/src/types/api.ts` and `web/src/api/client.ts` in lockstep using exact `snake_case` serde field names.

## Verification Commands

Always run these after changes before concluding:

```bash
cargo fmt --all --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
cd web && bun run typecheck && bun run build
mdbook build book   # mdbook 0.4.52 + mdbook-katex 0.9.4, as in CI
```

## Privacy

Never commit private datasets, their paths or their folder names, or local absolute paths (`/Users/…`, `/home/…`). Private rig exports are referred to by placeholders such as `<rig_3cam_export.json>`; `data/` and `privatedata/` are git-ignored (ADR 0004).
