# ADR 0005: Analytic Pattern Synthesis & Real Detector Evaluation

- **Status**: Accepted
- **Date**: 2026-12-01

## Context

Contrast and irradiance uniformity are only proxies; the real objective of CalibLight is reliable, unbiased, repeatable localization of calibration features across the target pose range.

## Decision

1. **Analytic target patterns**: Implement `TargetPattern::RingGrid` and `TargetPattern::PuzzleBoard` in `calib-light-core` using the exact codebook and geometry from `ringgrid` and edge-bit code maps from `calib-targets`. Evaluating subpixel rays directly against analytic shapes avoids raster texture aliasing before camera sampling.
2. **Independent ground truth**: Project ground-truth 3D feature coordinates (`position_target_m` on $z=0$) directly through the exact camera + distortion + Scheimpflug model, completely independent of image synthesis and detector output.
3. **Isolated evaluation crate**: Place the `ringgrid` and `calib-targets` detector wrappers inside `crates/calib-light-eval` so `calib-light-core` stays fast to compile and detector-backend agnostic.

## Consequences

- **Positive**: Real localization failure modes (glare washing out PuzzleBoard dots, saturation clipping RingGrid annulus edges, underexposure, or Scheimpflug perspective blur) show up directly as detection-rate drops, signed bias, and RMS localization error.
- **Negative**: Adds `ringgrid` and `calib-targets` as dependencies in `calib-light-core` (for codebooks/layouts) and `calib-light-eval` (for detection).
