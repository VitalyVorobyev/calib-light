# The cell objective: light judged on the light field

A calibration station's light can be judged without rendering a single image. For one camera
and one target pose, everything a ring-grid detector depends on follows from closed forms: how
much light falls on each marker, how bright its white and black print are through the cover,
what the cover mirrors into the camera, how blurred the marker is, and how much sensor noise
rides on it. `calib_light_core::cell` computes these per marker, in milliseconds per view, and
turns them into numbers with a physical meaning. `calib-light cell validate` checks them
against etendue's rendered stations.

Every formula comes from etendue's leaf crates (`etendue-radiometry` for light transport and
readout, `etendue-optics` for the lens and blur). What the leaves do not yet have is written in
`cell/` and marked there as "added here".

## The cell

A **cell document** (`CellDocument`, versioned, `kind`-tagged like the rest of calib-light)
describes what surrounds the sensor:

- an **enclosure**: a box with one reflectance, a face can be matte with its own reflectance or
  open;
- **discs**: horizontal matte discs (a dark disc on the floor, the top of the sensor's housing,
  a pedestal), each with its reflectance;
- **absorbers**: everything else that takes light (a robot, a housing's sides), as an area and a
  reflectance;
- **lights**: a soft annulus table (with tapered edges), rectangular panels anywhere with any
  orientation, LED rings (a cosine-power beam per LED, aimed, with a phase), each with its
  radiant power and optical efficiency.

A station document (version 2) carries an optional `cell`.

## Solving the cell once

The enclosure's radiosity is the leaf's box solve (`solve_radiosity`, coarse 8 or fine 16
patches per edge, a few hundred ms). Absorbers and discs enter through the power balance: with
`A_abs = Σ A_k (1 − ρ_k) + Σ_discs A_d (ρ_floor − ρ_d)`, each face's reflectance is scaled by
`s = 1 − A_abs / Σ A_i ρ_i` (an integrating-sphere argument), and the wall radiance is the
solve's divided by `s`. Each face's irradiance is gathered at its patch centres and interpolated,
so the radiance a ray meets is smooth. A disc adds its own radiance against what it hides; a
disc on another disc (a camera's front on the housing) hides that one. The target plate shades
the discs below it by its view factor.

## One view

For each marker in the image:

- **Irradiance**: the lights' closed forms (exact on a tilted element) plus what the walls and
  discs return.
- **Levels**: white and black radiance `ρ E / π` through the cover (`PrintTransfer`), electrons
  through the camera equation, DN through the measured readout.
- **Veil**: the cover's top face mirrors the cell into the camera: Fresnel `R(θ)` times the
  radiance the mirrored ray meets. A ray that meets an emitting surface is **glare**.
- **Blur**: σ of the tilted lens at that point (the leaf's blur budget, pixel included).

## What a marker allows

**Precision.** The marker's image along a radial cut is two dark rings blurred by σ,
`I(r) = W − ΔI · T(r)`, with each ink edge a Gaussian step. A fit of the centre is at best as
precise as the Cramér–Rao bound under the sensor's noise `v(I)` (shot, read, quantisation, at
each pixel's own level):

```text
J = π ∫ I′(r)² / v(I(r)) r dr,     σ_centre ≥ 1 / √J   (per axis),
```

half the angle on a cut through a white code sector, half through a black one. The detector
falls short of the bound by an efficiency κ, one number for every set-up.

**Light structure.** ringgrid refines each centre by fitting the blurred printed pattern with
paper and contrast levels that are affine in the image, so a light that changes linearly across
a marker moves nothing. What moves the centre is the odd, non-affine part of the light across
the marker, above all the veil's structure: mirrored edges (a housing against bright walls, the
cameras' own dark fronts) crossing the rings, blurred by the camera's defocus of that virtual
image (the veil is averaged over the entrance pupil's rim). With that residual field `R`
sampled on the four ink edges `r_e` (signs `s_e`, weights `w_e`),

```text
δ = Σ_e s_e w_e r_e ∮ R(r_e, φ) û dφ / (π ΔI Σ_e w_e r_e / (2 √π σ)).
```

Over a view, the part of these shifts that is affine in the image is absorbed by a calibration;
the rest is the **light structure** error.

**Detectability.** ringgrid reads the code band on circles at 0.9, 1 and 1.1 of its middle
radius, 16 sectors, and rejects a marker whose sector contrast is under 3 % of full scale. Blur
takes the band's contrast first: `C = ΔI · mean [T_black − T_white]` on those circles. A marker
decodes with probability `Φ((C − C_min)/(√2 σ_s)) · (1 − Φ(−C/(2σ_s)))¹⁶`.

## The score

Over a working volume (every camera at every target pose):

- **expected yield**: the share of whole markers expected to decode;
- **centre noise**: κ × the Cramér–Rao RMS over the whole markers;
- **light structure**: the RMS of the light's centre shifts after each view's affine part;
- **light error** = `√(noise² + structure²)`: what the light adds to a centre that a
  calibration cannot take out (the detector's own bias, the same under any light, is not in
  it);
- the worst view, views lost (at least 20 whole markers, under 80 % expected), glare, saturation,
  radiant and electrical power (radiant over optical efficiency over wall-plug efficiency).

## How well it predicts

`calib-light cell validate --manifest <manifest.json>` runs the predictor on etendue's rendered
stations (the P29 arms: a soft table, a white cell, the white cell with a dark disc, a white
kit; two rigs) and prints the comparison. The measured record is
`docs/measurements/cell_objective_p29.md`. In short: levels, contrast and veil follow the
renders; the six-camera rig's loss at the far end and the soft table's lead on both rigs are
predicted; the three-camera rig's ranking is reproduced; the six-camera white-kit arm is not
(the predictor ranks it second, the renders last). The free search of the lights waits until
it is.
