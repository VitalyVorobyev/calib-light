# ADR 0001: Local-First Runtime Architecture & `lab-ui` Frontend Reuse

- **Status**: Accepted
- **Date**: 2026-12-01

## Context

CalibLight needs:
1. Fast numerical radiometric simulation, synthetic image rendering, and integration with native Rust calibration target detectors (`ringgrid`, `calib-targets`).
2. An interactive local UI with a 3D scene viewport, 2D zoomable image/heatmap inspection with calibration target overlays, charts, and scientific instrument controls.
3. A headless CLI for scripted batch sweeps and CI regression tests.

## Decision

1. **Workspace structure**: Split the Rust backend into clean crates:
   - `calib-light-core`: Pure simulation, camera/rig geometry, radiometry, pattern synthesis, sweeps, and `vision-calibration` JSON import.
   - `calib-light-eval`: Isolated wrapper around `ringgrid` and `calib-targets` detectors for localization evaluation.
   - `calib-light-server`: Local Axum HTTP/JSON server (`127.0.0.1:3030` by default) that also optionally serves the compiled static SPA (`--static-dir`).
   - `calib-light-cli`: Headless CLI sharing the exact same `calib-light-core` and `calib-light-eval` APIs.
2. **Frontend stack**: Build `web/` with Bun, React 19, TypeScript, Vite 8, Tailwind CSS v4, Zustand, and the `@vitavision/*` (`lab-ui`) package suite (`ui`, `workbench`, `stage2d`, `overlays`, `charts`, `three`, `three-react`).
3. **No UI duplication**: Generic UI widgets (shell, split panes, sliders, pose inputs, tables, 2D zoom/pan stages, colormaps, target overlays, 3D camera frusta, light gizmos) MUST come from `@vitavision/*` rather than being re-implemented in `web/`.

## Consequences

- **Positive**: Native multi-threaded `rayon` simulation and full native detector crates run with zero WASM/Tauri build-chain friction; `calib-light-core` remains clean and embeds easily into Tauri or WASM later if ever needed; the UI matches the rest of the vision tooling ecosystem out of the box.
- **Negative**: Requires running the local server alongside the Vite dev server during development (mitigated by `--static-dir` in production builds and a Vite `/api` proxy in dev).
