# CalibLight

An interactive lighting design and simulation tool for high-precision camera calibration.

## Problem

A stationary industrial sensor looks upwards from a horizontal surface. A cobot moves and tilts a PocketBook E Ink reader used as a programmable planar calibration target. External LED illumination is needed to reduce sensitivity to ambient light and enable short exposures without compromising calibration quality.

The goal is to design an illumination system that works across the actual calibration pose range, rather than optimizing lighting for a single target position.

## Product intent

Build a local interactive application that lets an engineer explore illumination geometry, LED wavelengths and power, target poses, and optical components; visualize irradiance and predicted camera images; and compare candidate designs quantitatively.

The ultimate objective is accurate and repeatable calibration feature localization, not merely uniform illumination or visually attractive rendering.

## Technology direction

- Prefer Rust for simulation, numerical computation, optimization, and integration with existing calibration and feature-detection libraries.
- Prefer React with TypeScript for the interactive UI. Use an existing 3D visualization library where useful.
- Keep the application local-first. A browser-based frontend with a Rust backend or a Tauri desktop application are both acceptable; choose the simpler fit.
- Avoid introducing Python, a separate rendering engine, or commercial optical-design software unless a demonstrated requirement cannot reasonably be met by the core stack. External solvers may be optional validation or high-fidelity tools later.
- Do not build a general-purpose ray tracer, distributed platform, plugin system, or elaborate framework upfront.

Read [PROBLEM.md](docs/PROBLEM.md) for the physical scope and [MVP.md](docs/MVP.md) for priorities and acceptance criteria. Read [RESEARCH.md](docs/RESEARCH.md) for promising physical models, experiments, and design hypotheses worth preserving beyond the MVP. See [SYSTEM_DESIGN.md](docs/SYSTEM_DESIGN.md), [ROADMAP.md](docs/ROADMAP.md), and [ADRs](docs/adrs/) for the architecture and implementation plan.
