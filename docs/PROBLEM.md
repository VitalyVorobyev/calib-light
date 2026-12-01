# Physical problem and scope

## Setup

- Fixed upward-looking industrial camera or optical sensor.
- Cobot-mounted PocketBook E Ink target with configurable calibration patterns.
- External LEDs with different wavelengths, positions, orientations, beam profiles, and optical powers.
- Candidate lighting arrangements include rings, bars, independently controlled LED groups, diffusers, reflectors, and optionally illumination attached to the target fixture.
- The target moves through a range of distances, lateral offsets, and orientations. A candidate lighting design must remain mechanically fixed during a pose sweep unless its mounting or active control explicitly allows movement.

Exact dimensions, sensor and lens characteristics, PocketBook model, LED specifications, and robot poses will be supplied as they become available. Do not treat illustrative defaults as measured hardware properties.

## Modeling intent

Start with a fast, physically interpretable direct-light model: LED angular emission, distance falloff, surface incidence angle, and additive contributions from multiple sources. Use radiometric units, not human-perceived brightness. Support actual LED emission profiles when available.

Distinguish three quantities: incident irradiance on the target, reflected radiance toward the camera, and the resulting camera signal. The E Ink surface should have separate white and black reflectance parameters and a direction-dependent specular component. Allow wavelength dependence. Begin with a simple empirical reflectance model; refine it using real measurements rather than assuming a detailed proprietary display construction.

The camera model should eventually account for spectral sensitivity, optical throughput, exposure, blur, noise, and saturation. Synthetic images should contain a known calibration pattern and known feature coordinates, enabling localization error measurements. Image generation should be quantitative, not merely photorealistic.

Ambient light, narrowband filters, pulsed LEDs, and cross-polarization are candidate approaches to improving contrast and reducing glare. Short exposure alone does not improve the LED-to-ambient signal ratio. Wavelength choice must consider both E Ink contrast and camera/lens response; do not assume infrared or any visible wavelength is inherently best.

## Questions the tool should help answer

- Where should LEDs be placed and aimed, and how much optical power is needed?
- How do beam width, wavelength, target pose, and surface reflection affect the camera image?
- Which geometry is most robust over the calibration pose range?
- Can independently controlled LED groups improve worst-case image quality?
- Are reflectors, diffusers, filters, polarization, or target-mounted lighting worth their cost and complexity?
- Which designs are most likely to enable short exposures and unbiased, repeatable feature localization?

## Experimental grounding

Use the existing camera, cobot, and LEDs to measure the PocketBook's white/black response across wavelengths and viewing/illumination angles. Capture dark and ambient-only frames; use a reference reflectance target for radiometric measurements where available. Vary illumination direction independently when characterizing directional reflectance. Compare predicted and measured images and refine the model accordingly.

Treat unmeasured material and camera parameters as assumptions. High-fidelity optical components and detailed ray tracing should be introduced only when simpler models demonstrably fail to answer a relevant design question.
