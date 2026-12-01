# MVP and success criteria

## First usable version

Implement a small end-to-end application before investing in advanced optics or architecture.

1. Interactive 3D view of the sensor, planar target, and multiple configurable LEDs. Edit target pose, source placement, orientation, beam width, and optical power. Include representative ring and bar layouts.
2. Fast direct-illumination calculation and target-plane irradiance heatmap. Display absolute values where inputs are calibrated and clearly label assumed or normalized values otherwise.
3. Simple reflected-light and camera model, with configurable black/white reflectance, glare, wavelength-dependent parameters, and exposure. Generate a predicted linear grayscale camera image of a calibration pattern using a documented simplified camera model. Keep the physical signal distinct from the display tone mapping.
4. Evaluate the same lighting configuration over a configurable set of target poses. Compare irradiance uniformity, usable signal, contrast, glare/saturation, and worst-case performance. Allow a fixed optical power budget when comparing layouts. Save and reload configurations and export numerical results.

Keep the UI responsive while editing parameters. A simple working implementation is more valuable than a complete but unfinished optical framework.

## Acceptance criteria

- An engineer can create or modify a lighting arrangement, move the target, and immediately understand how the predicted illumination changes.
- A single LED calculation agrees with analytical reference cases; symmetry, inverse-square falloff for a point source, incidence-angle dependence, and linear superposition are covered by automated tests.
- Pose sweeps do not silently re-aim or move fixed LEDs. Source optical power and total power are handled consistently when comparing layouts.
- Two candidate lighting configurations can be compared over the same poses, including the worst-case result. Heatmaps use comparable scales and documented units.
- Synthetic camera images respond plausibly to target pose, LED intensity, reflectance, glare, and exposure; assumed parameters are distinguishable from measured data.
- The project can be built and run locally with a documented, uncomplicated workflow, primarily using Rust and React.

## Next steps, guided by evidence

- Measure the actual LED and PocketBook response and validate predictions on held-out poses.
- Improve the material and camera models as needed (spectral response, non-Lambertian reflection, blur, noise, optical layers).
- Integrate existing Rust feature detectors and calibration libraries, where practical. Measure localization bias, repeatability, detection failures, and calibration impact using synthetic ground truth and real images.
- Add optimization of source geometry and power across poses, with constraints on total optical power, exposure, mechanical clearances, and glare.
- Add secondary optics, occlusion, multiple reflections, or a more complete ray-tracing backend if justified by measured discrepancies or design needs.

The final project's success is a validated lighting design that achieves reliable calibration images across the working pose range, with low ambient-light sensitivity and short exposure. Numerical performance targets must be established from actual hardware measurements and calibration requirements; no unverified subpixel-accuracy or exposure guarantee is implied by the MVP.

The hypotheses and experiments in [RESEARCH.md](RESEARCH.md) guide these extensions; do not make all of them prerequisites for the first usable version.

## Implementation guidance

Use the simplest implementation that satisfies the acceptance criteria. Make reasonable engineering decisions independently, document meaningful assumptions, and avoid speculative abstractions. Prefer reusable libraries where they genuinely reduce effort. Deliver vertical slices that are testable and useful on their own.
