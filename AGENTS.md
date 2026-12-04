# AGENTS.md — CalibLight Coding & Engineering Guide

## Workspace Layout

- `crates/calib-light-core`: Core physics & simulation library — SI radiometry, multi-layer BRDF (`EmpiricalDielectric`, `LayeredDielectric`, `Conductor`), symmetric LED layouts, optical modifiers (diffusers, indirect reflectors, glare baffles), thin-lens & Scheimpflug optics + DoF, EMVA 1288 camera synthesis, multi-device fleet evaluation (`suite.rs`), system optimization (`optimize.rs`), presets/rig generator (`presets.rs`), and `vision-calibration` importer.
- `crates/calib-light-eval`: Production Rust calibration target detector evaluation (`ringgrid` photometric refinement and `calib-targets` `PuzzleBoard`) matched against analytical ground-truth projections.
- `crates/calib-light-server`: Local Axum HTTP/JSON server (`/api/*`) and static SPA host.
- `crates/calib-light-cli`: Headless CLI (`presets`, `dump-preset`, `render`, `sweep`, `compare`, `suite`, `optimize`, `import-rig`).
- `web/`: React 19 + TypeScript + Vite 8 + Tailwind v4 + Zustand + `@vitavision/*` (`ui`, `workbench`, `stage2d`, `overlays`, `charts`, `three`, `three-react`).
- `book/`: KaTeX-enabled `mdBook` technical handbook & cobot measurement protocol.
- `docs/`: Architecture docs, ADRs, roadmap, and screenshots.

## Physics, Coordinates & Schema Invariants

1. **SI Units**: Internal computation uses meters (`m`), Watts (`W`), irradiance (`W/m^2`), radiance (`W/(m^2 sr)`), wavelengths (`nm`), exposure (`ms`), and micrometers (`um`) / millimeters (`mm`) / degrees (`deg`) only where explicitly suffixed in field names.
2. **Coordinate Frames**:
   - Camera frame follows OpenCV (`+X` right, `+Y` down, `+Z` forward).
   - Planar target front reflective face normal is `(0, 0, -1)` in Target frame.
   - `Pose3` stores quaternion `[qx, qy, qz, qw]` and translation `[tx, ty, tz]` in meters (`world_se3_target`, `rig_se3_world`, `cam_se3_rig`).
3. **MountFrame Strictness**: `World`, `Rig`, and `Camera` mounted sources & modifiers stay stationary as the calibration target sweeps through poses; only `MountFrame::Target` moves with `target_pose`.
4. **Provenance Discipline**: `Tagged<T>` carries `Measured | Datasheet | Assumed`. Never silently promote `Assumed` values to `Measured` or `Datasheet`.
5. **JSON Backwards Compatibility**: Any new field added to serialized core structs (`SceneConfig`, `CameraSpec`, `LightingLayout`, `LayoutGeneratorParams`, `CameraImageMetrics`, `SyntheticImage`, etc.) **must** carry `#[serde(default)]` (and `skip_serializing_if` where appropriate) so older `.scene.json` files deserialize cleanly.

## Frontend / UI Conventions

- Use `@vitavision/ui`, `@vitavision/workbench`, `@vitavision/stage2d`, `@vitavision/overlays`, `@vitavision/charts`, and `@vitavision/three-react` primitives.
- Prefer one-click `ChoiceGroup` / `SegmentedControl` over native `<select>` dropdowns.
- Keep the Studio left control rail ergonomic and zero-scroll across its outer shell (tabbed `Scene | Target | Light | Camera` with `Simple | Expert` complexity separation).
- When modifying `calib-light-core` or `calib-light-server` API payloads, keep `web/src/types/api.ts` and `web/src/api/client.ts` in lockstep using exact `snake_case` serde field names.

## Verification Commands

Always run these after changes before concluding:

```bash
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
cd web && bun run typecheck && bun run build
```
