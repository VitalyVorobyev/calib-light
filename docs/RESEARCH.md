# Research directions and design opportunities

These notes preserve the useful hypotheses from the initial discussion. They are a research backlog, not an architecture or a commitment to implement every idea. Prioritize experiments that can change the lighting design or improve calibration accuracy.

## 1. Spectral lighting and exposure

- Compare actual available LED wavelengths using radiant power, E Ink white/black reflectance, lens/filter transmission, camera quantum efficiency and photon energy. A wavelength that looks bright to humans need not produce a useful camera signal. Narrowband sources can initially be represented by wavelength-specific coefficients; integrate over the measured spectra when necessary.
- Investigate visible and near-infrared LEDs without assuming NIR has adequate E Ink contrast or camera sensitivity. Compare alternatives at matched optical power and, for the practical design, matched electrical/thermal constraints.
- Evaluate synchronized pulsed lighting, narrowband filters, and ambient-light shielding. Measure ambient-only and LED-on/off images. Shorter exposure alone does not improve the active-to-ambient signal ratio; increased active irradiance or spectral rejection does. Account for LED pulse limits, heating, camera trigger timing, and applicable optical safety constraints.
- If the sensor normally operates at a particular laser wavelength, test calibration illumination at or near that wavelength to reduce chromatic focus or geometric differences. Measure rather than assume the effect; adding a filter can itself change the optical path.

## 2. E Ink as an optical calibration target

- Treat the display as a reflective optical stack, not a conventional emissive screen. Begin with wavelength-dependent white/black diffuse reflectance plus directional glare, e.g. a Lambertian component and a microfacet lobe such as GGX. A common cover-surface reflection may affect both states and reduce contrast disproportionately in black regions. Add more complexity only if supported by measurements.
- Characterize the real PocketBook using the cobot and camera: white, black and intermediate gray fields; multiple LED wavelengths, incidence directions, viewing angles and azimuths. The camera and a single fixed LED cannot independently sample the full BRDF through target rotation alone. Reposition the source or use several independently calibrated source positions. Include reference diffuse material, dark frames, linear raw data, and repeat captures to distinguish illumination, sensor gain and reflectance. Disable the built-in frontlight for the external-light baseline.
- Compare cross-polarized, parallel-polarized and unpolarized configurations. Measure glare reduction, retained diffuse signal, and exposure cost; do not assume the screen behaves like a simple dielectric.
- Investigate spatial effects of the display stack: lateral scattering, cover-layer refraction/parallax, viewing-angle-dependent apparent feature positions, and the pixel grid itself. Measure edge spread and feature shifts across angles and wavelengths. Distinguish display blur from lens blur and target geometry error. This matters when subpixel accuracy is more important than visual image quality.

## 3. Source geometry and secondary optics

- Compare fixed rings, opposing bars, four independently controlled groups, large diffuse sources, and a fixture-mounted light moving with the target. For fixture-mounted lighting, examine occlusion, direct light entering the camera, payload, collision envelope and wiring. Stable target irradiance does not guarantee stable observed radiance as viewing angle changes.
- Model source beam profiles with a normalized cosine-power distribution as a starting point, then measured polar intensity curves, finite emitting areas, or manufacturer ray files when justified. Retain the distinction between optical power and peak radiant intensity when varying beam width.
- Explore simple reflector shapes, baffles, diffusers and commercially available TIR optics before custom freeform designs. Optimize the required output distribution before committing to a particular reflector geometry. Compare throughput, uniformity, glare and sensitivity to alignment.
- A fast analytic solver should remain the default for interactive exploration. Add occlusion, finite sources, single-bounce reflector models or more complete non-sequential/spectral ray tracing incrementally when design decisions require them. Mitsuba 3, Optiland, Raysect or commercial optical-design tools are optional independent reference/validation tools, not required application dependencies. Avoid building a general-purpose renderer.

## 4. Adaptive illumination and robust optimization

- Evaluate the same physical layout over the actual robot pose distribution, including extremes in distance, tilt and lateral offset. Inspect per-pose and worst-case maps and images; averages alone can hide unacceptable poses.
- Compare a fixed lighting setting with pose-dependent control of independent LED groups. With a linear unsaturated camera model, per-group contributions can be simulated or measured once per pose and combined efficiently to explore power allocations. Optimize exposure and group powers under practical limits, including total power, saturation, glare and driver constraints. Consider a simple lookup table or interpolation over robot poses rather than a complex controller.
- Compare designs on a Pareto basis: shorter exposure, lower localization error, lower power, smaller hardware envelope, and robustness. Start with simple parameter sweeps and numerical optimization. Keep useful design variables and constraints explicit; no specific optimizer is mandated.

## 5. Calibration-driven image quality

- Produce synthetic camera images with known projected feature locations, not just target irradiance maps. Include perspective, lens distortion, spatially varying PSF/defocus, vignetting, photon and read noise, saturation, quantization and motion blur as their impact becomes relevant. Model the finite display pixel grid where required. Keep ground truth defined independently of image artifacts.
- Evaluate existing Rust chessboard/ring detectors and calibration routines on these images. Track detection failures, signed localization bias, repeatability and calibration parameter errors against known truth, not reprojection RMS alone. Contrast and uniformity are proxies, not the ultimate objective.
- Consider Fisher information or a Cramér–Rao bound for feature localization under the assumed signal/noise model as a fast optimization proxy. It predicts attainable precision under model assumptions, not systematic bias; validate against actual detector output. A spatially nonuniform or specularly contaminated image can have good mean brightness but poor feature localization.
- Validate against measured images and held-out poses. Distinguish model uncertainty from detector error. Use an approximately 0.01 px localization/calibration research ambition only where relevant, not as a promised result or an MVP acceptance threshold.

## Useful starting references

These are optional reference points for models and measurements, not technology requirements.

- EMVA 1288: camera sensitivity, linearity and noise characterization — https://www.emva.org/standards-technology/emva-1288/
- ISO/TR 9241-313:2025: optical measurement methods for reflective displays.
- *Optical measurement standards for reflective e-paper to predict colors displayed in ambient illumination environments* — https://doi.org/10.1002/col.22279
- Mitsuba 3: spectral and differentiable rendering — https://github.com/mitsuba-renderer/mitsuba3
- Optiland: optical design and ray tracing — https://github.com/optiland/optiland

A particularly useful later experiment is fitting a small empirical material model to measured images, then testing whether it predicts unseen lighting configurations. Differentiable rendering is one possible tool for this inverse problem, but a conventional Rust numerical fit should be sufficient for many low-dimensional models.
