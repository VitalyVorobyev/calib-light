# ADR 0004: Parameter Provenance & Privacy Boundary

- **Status**: Accepted
- **Date**: 2026-12-01

## Context

Before laboratory radiometric measurements are completed, many parameters (such as E Ink spectral reflectance, GGX cover-layer roughness, or uncalibrated LED beam flux) are engineering assumptions, whereas sensor pixel sizes or imported camera calibrations come from datasheets or real calibration runs. Additionally, private product names and proprietary datasets must never leak into this public repository.

## Decision

1. **Mandatory provenance tagging**: Wrap uncertain physical parameters in `Tagged<T> { value, provenance: Provenance, note }`, where `Provenance` is `Measured | Datasheet | Assumed`.
2. **Explicit calibration status**: `IrradianceGrid` and UI readouts propagate whether a result relies purely on `Measured`/`Datasheet` inputs (`is_calibrated_absolute = true`) or includes `Assumed` values (`Nominal / Assumed`).
3. **Strict public-only repository boundary**: Built-in presets use only public component datasheets (IMX287, IMX265, generic 8 mm S-mount / 50 mm C-mount lenses, generic Scheimpflug rig specs) and generic anonymized names. Private calibration files can be loaded locally at runtime via the `vision-calibration` importer without ever being committed.

## Consequences

- **Positive**: Prevents mistaking nominal assumptions for calibrated ground truth and guarantees safe public open-source hosting.
- **Negative**: Slightly more verbose JSON serialization for tagged fields (kept clean with concise serde helpers).
