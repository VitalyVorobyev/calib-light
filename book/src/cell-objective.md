# The cell objective: light judged on the light field

A calibration station's light can be judged without rendering a single image. For one camera
and one target pose, everything a ring-grid detector depends on follows from closed forms: how
much light falls on each marker, how bright its white and black print are through the cover,
what the cover mirrors into the camera, how blurred the marker is, and how much sensor noise
rides on it. `calib_light_core::cell` computes these per marker, in milliseconds per view, and
turns them into numbers with a physical meaning. `calib-light cell validate` checks them
against etendue's rendered stations; `calib-light cell optimize` searches the light on what
validated.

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

**Whether it is found.** The chance that a marker is found was refitted on etendue's renders
of the soft-table arm, at its exposure and at 2.5 × it, 9974 markers (`cell::yield_model`, the
record `docs/measurements/cell_yield_refit.md`). It is a logistic function of four things:

- the **relative blur** `r = σ / (outer radius in px along the marker's most foreshortened
  axis)`, piecewise linear with hinges at 0.16 and 0.25. Markers are found almost always below
  r ≈ 0.15, half the time near 0.27, and never above 0.3;
- whether the marker's paper level **clips**;
- the **veil step** across its footprint, as a share of its white–black difference (where a
  mirrored edge crosses it);
- the **obliquity** of its line of sight.

The level matters only through clipping and a floor of 3 % of full scale on the white–black
difference. The decoding model this replaced (the code band keeping 3 % of full scale after
blur, `cell::marker`, kept as a diagnostic) made the yield grow with exposure, and a render at
2.5 × the exposure refuted that.

**Where the camera sees it.** etendue's ground truth places each printed point where its
refracted ray leaves the target's clear cover, and so does the predictor (`view::cover`).
Projecting the print directly put the markers 2 px off (median).

## The score

Over a working volume (every camera at every target pose):

- **expected yield**: the share of whole markers expected to be found;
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
(the predictor ranks it second, the renders last). With the refitted yield model, the predicted
share of markers found is within 3.3 points of the renders for each of the eight arms, against
8–15 points high before. Only one arm was in the fit.

## Searching the light

`calib-light cell optimize --manifest <manifest.json> --rigs rig6,rig3 --out <dir>` searches the
light of one station serving every rig named, on the parts of the predictor that validated, and
leaves out the part that did not.

**The objective** is the expected yield of whole markers and the noise part of the centre error
(κ × the Cramér–Rao RMS), worst rig first:
`loss = max over rigs [100 (1 − yield) + 1000 · noise_px] + penalties`, so one point of yield
weighs as much as 0.001 px of noise. The penalties are the constraints:

- glare is judged by what it does to the image, not by geometry. A mirrored emitter's radiance
  is part of the veil, and so of the levels, the contrast, the yield, the noise and the veil
  ceiling below; its saturation counts in the saturation limit; and where its mirror image puts
  a **step** on the pattern the view is penalised near-hard. The step is looked for at the
  emitters' mirror images: each LED and points spread over each flat emitter (an annulus's
  edges, its tapers' middles and its middle; a panel's centre and perimeter) are reflected in
  the cover's plane and the camera's line of sight to the image is met with the plane
  (`cell::glare`), with the pattern widened by 10 mm so that a set-up does not sit on the edge
  of a step. There, the veil (through four points of the pupil's rim, as the validated veil) is
  sampled along four diameters of a marker's footprint at a quarter of its radius; a step is the
  largest change between neighbouring samples, and a view has a veil step when it exceeds
  **0.5 of the marker's white–black difference** there (`--veil-step-max-share`). An LED or a
  small bright source is many times over (the first search's LED ring: 255 DN, the full scale;
  a hard 4 cm ring: 4–6 × the contrast), a hard-edged table about 1 ×, arm A's soft table at
  most 0.37 × (rig 6; 0.23 on rig 3), and A was best in the renders on both rigs. The veil's
  spread over a whole footprint cannot tell these apart: where A's outer taper is mirrored onto
  the pattern at grazing incidence a 5 mm marker spans 5–10 cm of the table, the taper's own
  scale, and the veil rises by up to 110 DN across it, as much as at a hard edge, but without a
  step. It is printed as a diagnostic, and so is whether an emitter is mirrored at all;
- saturation: at most 1 % of the markers clipped, judged with a 10 % drive margin (a marker
  whose white level × 1.1 reaches full scale counts); near-hard;
- a veil ceiling (25 DN, the median over the views), soft;
- an electrical power cap (60 W by default, `--power-cap-w`);
- the keep-outs: the cameras' views of the target over every pose (the box the target plate
  spans and the rig's top, padded), the robot's base (a column 0.10 m in radius: arm A's table
  passed 0.11 m from its axis in the twin), the robot's wrist at every capture (a capsule 0.10 m
  in radius from the flange 0.25 m back along the tool's axis: the predictor has no kinematics),
  the enclosure, and a panel facing an enclosure face from closer than 0.12 m (one radiosity
  patch at 8 divisions: the grid cannot resolve the spot it lights); near-hard. Every finalist's
  least distance from an emitter to the target plate and to the flange over the captures is
  printed.

**The light structure is not in it.** The structure term (the light's non-affine part moving a
centre) is computed for every finalist and printed as a diagnostic column, because the
validation found it about twice too large on the white cells and wrong for the white kit. A
search on it would chase a model error.

**What varies**: one to four emitters, each a soft annulus table about the rig's axis (radii,
height and both tapers), a
rectangular panel anywhere in the enclosure in any orientation, or a ring of LEDs about the axis
(radius, height, aim, beam width), with its position, size and radiant power; each wall's and
the floor's reflectance (walls and ceiling may be open); a dark disc on the floor under the rig
(radius and reflectance). **What does not**: the kit's and the robot's finishes, which stay as
the base cell has them, because the predictor mis-ranks a white kit.

**How**: calib-light's hybrid minimiser (a Latin hypercube in parallel, then bounded
Nelder–Mead in parallel from the best samples that lie apart), deterministic from its seed,
on a unit-cube encoding
(`cell::space`); the cell is solved at 8 radiosity divisions in the loop. The best distinct
set-ups are then solved again at 16 divisions, with the structure diagnostic, and judged once
more under eight perturbations (each emitter moved by up to ±10 mm per axis, its power scaled
by up to ±10 %): a set-up whose score falls apart there is a knife-edge, not a winner. Each is
also checked against the region the predictor was validated in (white cell walls at ρ 0.9,
strips facing up, the dark disc of B90d, a soft table without an enclosure, 6.9–40 W radiant,
veil steps up to arm A's 0.37 of a marker's contrast),
and every departure is printed and written into its station document's assumptions. The
finalists are written as station documents (version 2, the light in `cell`), and the four known
arms are scored on the same predictor beside them. For a station serving several rigs,
`--start-from <rig6_search.json>,<rig3_search.json>` adds each rig's own finalists to the
samples, so that the joint search judges them too (each rig's keep-outs and veil steps apply
to all: a winner of one rig may stand in another's working volume); `--start-arms A` adds a
known arm's light, encoded on the base (a table-lit arm), and `--seeds 29,30,31` runs one
search per seed and ranks their finalists together. The measured record is
`docs/measurements/cell_search_p29.md`.

The server exposes the same for the studio: `POST /api/cell/score` (an etendue station's files
and, optionally, a cell document to score it in instead of its own; the score components, every
view's figures, the cell's departures from the validated region and the import's notes out) and
`POST /api/cell/optimize/start`, `GET /api/cell/optimize/{job_id}` (status, the best set-up so
far, the finished result) and `POST /api/cell/optimize/{job_id}/cancel`. The score endpoint
also takes the bar search's switching and exposure: `exposure` (`as_given`, `scaled`, or
`auto` with `white_dn` and `max_ms`), `switching` (`static`, `per_pose`, `per_camera`) with
`switch_margin_m`, `entry_fresnel`, `noise_of_found` and `per_marker`. Every view in the response
carries the exposure it was predicted at, the lights on for it when they are switched, and with
`per_marker` every marker's levels, veil, saturation, bound and decoding chance. A station's
paths (a part's mesh, a robot's manifest) are relative to its scene's folder, as etendue reads
them. etendue's studio runs the server and scores its open cell with it (its ADR 0014); it
frames the app opened on a tab by `?tab=station` (any workspace tab's name).

## Exposure, switching and the yield against the marker pitch

The predictor can also do the following:

- **Choose each view's exposure** (`ViewOptions::exposure`). `Auto` sets the median paper level
  of the markers in view (white ink plus veil, above black) to a target, 200 DN by default. It
  lowers it until no marker clips, with the peak veil included, and stops at a ceiling (100 ms
  by default, `DEFAULT_MAX_EXPOSURE_MS`). The camera stands still while it captures, so time
  costs little, and ambient light is taken as cut by the band-pass filter. One frame with the
  station light off at the working exposure checks that. Exposure buys no yield. It keeps
  markers below clipping and lowers the noise.
- **Weight each light by the cover's entry loss at its own incidence** (`entry_fresnel`). The
  validated transfer uses the hemispherical average. Grazing light loses 15–40 % more than
  that.
- **Weight the noise by the chance of being found** (`noise_of_found`).
- **Return every marker** (`per_marker`): pixel, levels, veil and its step, blur, scale,
  foreshortening, obliquity, distance to the nearest emitter image, bound, and chance of being
  found. `calib-light cell markers` writes them for a station, to fit against a rendered
  dataset.
- **Switch lights per pose or per camera** (`cell::switching`). A light is off for a view when
  the camera would see it mirrored within a margin of the pattern.

`calib-light cell pitch --plans <plans.json> --rigs rig6,rig3` tabulates the share and the number
of markers found per view, and the noise-limited centre error per marker, for other pitches of
the same display area. The e-reader shows any pattern, so the pitch is free. The table covers
each rig's full pose plan with its own light at its present exposure; it is a table, not a
search. The measured table, and what it cannot say, is in `docs/measurements/cell_yield_refit.md`.

**References:** [Goral et al. 1984](references.md#goral1984).
