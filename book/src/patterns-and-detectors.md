# Calibration Targets & Photometric Detectors

*Implementation: `crates/calib-light-core/src/pattern.rs`, `crates/calib-light-eval/src/`*

---

## Analytic Calibration Target Patterns (`CompiledPattern`)

CalibLight never rasterizes patterns into temporary textures before raycasting. Instead, every ray hit on the target board evaluates an exact **continuous analytic coverage fraction** $w(x, y) \in [0, 1]$ inside sub-pixel supersampling (`2x2` default):

### 1. `RingGrid` (Coded & Plain Origin Dots)

Constructed directly via the official `ringgrid` layout generator over **Hexagonal** or **Rectangular** lattices:
- **`RingGridCoding::Coded`**: 16-sector binary radial/angular codes around concentric rings, enabling self-identification under partial occlusion.
- **`RingGridCoding::PlainOriginDots`**: markerless black rings with a central triad of origin-axis dots. Ideal for high-magnification stereo C-mount views where all rings are visible and photometric gradient energy is focused cleanly on symmetric circle boundaries.

### 2. `PuzzleBoard`

Constructed via `calib-targets` (`calib-targets-puzzleboard` code map): an inverted/standard chessboard with self-identifying edge-midpoint circular code dots scaled by `dot_diameter_rel`.

Every target configuration simultaneously extracts its **exact metric ground-truth feature list** (`TargetFeatureGt`), which `render_camera_image` projects analytically through the full camera distortion and Scheimpflug pipeline (`CameraSpec::project_world`).

---

## Real Rust Detector Evaluation (`calib-light-eval`)

When **Detector** evaluation is active, CalibLight invokes production Rust detectors on the synthesized `gray_u8` image and pairs each detected feature with its independent analytical ground truth:

### Scale-Aware RingGrid & Photometric Refinement

Standard `ringgrid` defaults (`MarkerScalePrior` $[14, 66]\text{ px}$) fail or require slow brute-force sweeps when evaluating 2048×1536 50 mm stereo images vs. 720×540 8 mm rigs. `calib-light-eval` computes the exact projected outer ring diameter $(d_{\min}, d_{\max}, d_{\text{med}})$ in pixels using the lattice spacing convention ($\sqrt{3}\,p$ for `Hex`, $p$ for `Rect`), builds a tight `MarkerScalePrior`, and enables:

```rust
config.circle_refinement = CircleRefinementMethod::Photometric;
```

If severe perspective foreshortening drops initial detections below 50% of visible markers, it automatically falls back to `detect_multiscale` using `detector.adaptive_tiers(&gray, hint)`. Every matched ring tracks whether its center came from `CenterSource::Photometric`.

### Accuracy Metrics

Both `ringgrid` and `calib-targets` (`PuzzleBoardDetector`) report:
- `detection_rate` (`matched / expected_visible`),
- Signed mean bias $(\Delta \bar{x}, \Delta \bar{y})$ in pixels,
- Radial `rms_error_px`, `p95_error_px`, and `max_error_px`.

On clean 50 mm stereo `PlainOriginDots` frames with realistic shot/read noise, photometric refinement achieves **$< 0.08\text{ px}$ RMS error**. Meanwhile, intentionally enabling extreme defocus, saturation glare, or 2 mm oblique cover-glass refraction produces quantifiable, physically realistic degradation and radial bias.

**References:** [Mallon and Whelan 2007](references.md#mallon2007); [Heikkilä 2000](references.md#heikkila2000); [Ahn et al. 1999](references.md#ahn1999); [Schmalz et al. 2011](references.md#schmalz2011); [Ha et al. 2015](references.md#ha2015); [Bell et al. 2016](references.md#bell2016); [Cai et al. 2017](references.md#cai2017); [Schmalenberg and Zelek 2024](references.md#schmalenberg2024).
